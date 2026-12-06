//! Play a scenario on one library through its C functions, and record the log.
//!
//! The runner gets the library only through a [`DcmApi`]. Thus it plays the same scenario on the
//! original library and on `libdcm_capi.so`. It records each C call and its return, and the callbacks
//! between them, in one sequence.

mod api_steps;
pub mod backdoors;
mod pgm_steps;

pub(crate) use api_steps::{
    CONIC_ARRAYS, CONIC_SCALARS, MAX_CONTROL_POINTS, SPLINE_ARRAYS, SPLINE_SCALARS, SPLINE_WEIGHTS, in_directory,
};

use std::collections::HashMap;
use std::ffi::{CString, c_int, c_void};
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};

use dcm_types::ffi;

use crate::api::{DcmApi, Nodes};
use crate::calls::{self, Arg, CallAddresses};
use crate::curves::{
    ConicArrays, EnquiryArrays, SplineArrays, add_spline_args, conic_args, spline_args, spline_values,
};
use crate::frustum::{self, ActiveSession, Session, ValueReader, with_session};
use crate::loader::{Error, Library, Oracle};
use crate::log::{Entry, F64, Log, Value};
use crate::model::{Model, Node, Pattern, Term, app_pointer};
use crate::scenario::{
    ConicSpec, Drag, EnumValue, OUT_SENTINEL, PatternKind, Scenario, Shape, SplineSpec, Step, VERSION_BUFFER,
    WALK_BUFFER,
};

/// A node of the library, by the kind of its pointer.
#[derive(Clone, Copy, Debug)]
enum NodePtr {
    /// A geometry node from `DCM_add_g`
    G(*mut ffi::g_node),
    /// A dimension node from `DCM_add_d` or `DCM_add_d3`
    D(*mut ffi::d_node),
    /// A dimension node on one geometry from `DCM_add_r`
    R(*mut ffi::r_node),
    /// A variable from `DCM_add_v`, `DCM_add_vd`, or `DCM_add_vr`
    V(*mut ffi::v_node),
    /// An equation from `DCM_add_e`
    E(*mut ffi::e_node),
    /// A p node from `DCM_parameter_node` or `DCM_parameter_node_at_end`
    P(*mut ffi::p_node),
}

impl NodePtr {
    /// Return the node pointer with no type.
    fn raw(self) -> *mut c_void {
        match self {
            Self::G(node) => node.cast(),
            Self::D(node) => node.cast(),
            Self::R(node) => node.cast(),
            Self::V(node) => node.cast(),
            Self::E(node) => node.cast(),
            Self::P(node) => node.cast(),
        }
    }
}

/// Plays scenarios on one library.
#[derive(Clone, Debug)]
pub struct Runner<'a> {
    /// The C functions of the library
    api: &'a DcmApi,
    /// The text for the header of each log
    label: String,
    /// The backdoor `DCM2_set_all_numerical(ds, on)` (0x2aeeb0), if the library exports it
    all_numerical: Option<SetAllNumerical>,
    /// The functions of [`crate::calls::CALLS`] that the library exports, for the step `call`
    calls: CallAddresses,
    /// `true` if the step `call` stops before a stub of `dcm-capi` (refer to [`Runner::stop_at_stubs`])
    stop_at_stubs: bool,
}

/// The function that [`Runner::run_with_steps`] calls after each step: the index of the step, and the system.
type AfterStep<'f> = dyn FnMut(usize, &Hook) + 'f;

/// The type of the backdoor `DCM2_set_all_numerical(void *ds, int on)`.
pub type SetAllNumerical = unsafe extern "C" fn(*mut c_void, c_int);

/// The name of [`SetAllNumerical`] in the log, and the mangled name in the library.
pub const SET_ALL_NUMERICAL: (&str, &std::ffi::CStr) = ("DCM2_set_all_numerical", c"_Z22DCM2_set_all_numericalPvi");

impl<'a> Runner<'a> {
    /// Make a runner for the C functions `api`. The label goes into the header of each log. The runner has no
    /// backdoor: a scenario with `all_numerical` gives an error. It has no library for the step `call`: each such step
    /// gives an error entry.
    #[must_use]
    pub fn new(api: &'a DcmApi, label: impl Into<String>) -> Self {
        Self {
            api,
            label: label.into(),
            all_numerical: None,
            calls: CallAddresses::default(),
            stop_at_stubs: false,
        }
    }

    /// Return the runner, changed so that a step `call` of a stub of `dcm-capi` (refer to
    /// [`crate::calls::capi_stubs`]) stops the run before the call. The log then gets an error entry with the name of
    /// the function, and the runner deletes the system. Use it for `libdcm_capi.so` and the drop-in `libdcu2d.so`,
    /// whose stubs stop the process.
    #[must_use]
    pub fn stop_at_stubs(mut self) -> Self {
        self.stop_at_stubs = true;
        self
    }

    /// Return the runner, changed so that the step `call` and the steps of the API profile call the C++ method of
    /// `dimension_system` of each C function of [`crate::cpp::CALL_METHODS`] that `library` exports, in place of the C
    /// function. With a table of [`DcmApi::load_cpp`], the runner then plays a scenario through the C++ interface only,
    /// but for the C functions whose wrapper gives a fixed argument. O(n) in the methods.
    #[must_use]
    pub fn cpp_calls(mut self, library: &Library) -> Self {
        for (name, symbol) in crate::cpp::CALL_METHODS {
            if let Ok(address) = library.symbol(symbol) {
                // SAFETY: the address is an exported method of the library with the signature of the C function `name`
                // (refer to `CALL_METHODS`). The step gives it that signature before a call.
                let method = unsafe { std::mem::transmute::<*mut c_void, calls::RawFn>(address.as_ptr()) };
                self.calls.replace(name, method);
            }
        }
        self
    }

    /// Make a runner for the original library, with its backdoor `DCM2_set_all_numerical`.
    #[must_use]
    pub fn original(oracle: &'a Oracle) -> Self {
        let all_numerical = oracle.library().symbol(SET_ALL_NUMERICAL.1).ok().map(|address| {
            // SAFETY: the original exports the function with this mangled name and this signature (0x2aeeb0).
            unsafe { std::mem::transmute::<*mut c_void, SetAllNumerical>(address.as_ptr()) }
        });
        Self {
            all_numerical,
            calls: CallAddresses::load(oracle.library()),
            ..Self::new(oracle.api(), oracle.label())
        }
    }

    /// Make a runner for the C functions `api` of `library`, with the backdoor `DCM2_set_all_numerical` if the
    /// library exports it. The label goes into the header of each log. `libdcm_capi.so` exports the backdoor.
    #[must_use]
    pub fn with_library(api: &'a DcmApi, label: impl Into<String>, library: &Library) -> Self {
        let all_numerical = library.symbol(SET_ALL_NUMERICAL.1).ok().map(|address| {
            // SAFETY: a library that exports this mangled name gives the function with the signature of the
            // original (0x2aeeb0).
            unsafe { std::mem::transmute::<*mut c_void, SetAllNumerical>(address.as_ptr()) }
        });
        Self {
            all_numerical,
            calls: CallAddresses::load(library),
            ..Self::new(api, label)
        }
    }

    /// Play `scenario` on a new dimension system, then delete the system.
    ///
    /// A problem of the library, for example a null node, is an [`Entry::Error`] in the log. Then the
    /// runner does not do the steps that use the node. Examine [`Log::errors`] after the run.
    ///
    /// # Errors
    ///
    /// If the scenario is not correct, if a different run is active on this thread, or if the library
    /// gives no dimension system.
    pub fn run(&self, scenario: &Scenario) -> Result<Log, Error> {
        self.run_with(scenario, |_| ()).map(|(log, ())| log)
    }

    /// Play `scenario` as [`Runner::run`] does, and call `hook` after the last step, before
    /// `DCM_delete_dimension_system`. The session is active during the hook, thus a callback that the hook causes
    /// goes into the log.
    ///
    /// # Errors
    ///
    /// As [`Runner::run`].
    pub fn run_with<R>(&self, scenario: &Scenario, hook: impl FnOnce(&Hook) -> R) -> Result<(Log, R), Error> {
        self.play(scenario, None, hook).map(|(log, answer, _)| (log, answer))
    }

    /// Play `scenario` as [`Runner::run_with`] does, and call `after_step` with the index of each step after the
    /// public calls of the step return. The session is active during each call of `after_step`, as for the hook.
    /// The runner makes a [`Hook`] for each step, thus each step costs O(n) more in the nodes.
    ///
    /// # Errors
    ///
    /// As [`Runner::run`].
    pub fn run_with_steps<R>(
        &self,
        scenario: &Scenario,
        mut after_step: impl FnMut(usize, &Hook),
        hook: impl FnOnce(&Hook) -> R,
    ) -> Result<(Log, R), Error> {
        self.play(scenario, Some(&mut after_step), hook)
            .map(|(log, answer, _)| (log, answer))
    }

    /// Play `scenario` as [`Runner::run`] does, and give the text of the journal file of each `journal` step, in the
    /// sequence of the steps. The runner removes the files at the end of the run.
    ///
    /// # Errors
    ///
    /// As [`Runner::run`].
    pub fn run_journals(&self, scenario: &Scenario) -> Result<(Log, Vec<String>), Error> {
        self.play(scenario, None, |_| ())
            .map(|(log, (), journals)| (log, journals))
    }

    /// Play `scenario`, call `after_step` after each step, call `hook` before the delete, and read the journal files
    /// after the delete.
    fn play<R>(
        &self,
        scenario: &Scenario,
        mut after_step: Option<&mut AfterStep<'_>>,
        hook: impl FnOnce(&Hook) -> R,
    ) -> Result<(Log, R, Vec<String>), Error> {
        let model = Model::from_scenario(scenario)?;
        validate_steps(scenario, &model)?;
        let (mut table, registered) = frustum::table(scenario.profile, &scenario.callbacks)?;
        let active = ActiveSession::start(Session::new(model))?;
        let mut play = Play {
            api: self.api,
            ds: std::ptr::null_mut(),
            nodes: HashMap::new(),
            journals: JournalFiles::default(),
            calls: &self.calls,
            stop_at_stubs: self.stop_at_stubs,
            stopped: false,
            table,
            pgm: None,
        };
        play.create(scenario.resolutions)?;
        let ds = play.ds;
        let value = self.api.value;
        with_session(|session| {
            session.values = Some(ValueReader {
                value,
                ds,
                nodes: HashMap::new(),
            });
        });
        let update_conic = self.api.update_conic;
        with_session(|session| {
            session.conics = Some(frustum::misc::ConicUpdater {
                update: update_conic,
                ds,
                nodes: HashMap::new(),
            });
        });
        let _tasks = frustum::misc::start_tasks(frustum::misc::TaskRunner {
            run: self.api.run_single_task,
            ds,
        });
        let register = self.api.register_frustum_functions;
        let result = play.call("DCM_register_frustum_functions", Vec::new(), || {
            // SAFETY: `ds` is an active system, and `table` is a table of 976 bytes. The library copies it.
            unsafe { register(ds, &raw mut table) }
        });
        play.finish_return(Some(int(result)), Vec::new());
        if scenario.all_numerical {
            let set = self.all_numerical.ok_or_else(|| {
                Error::new(format!(
                    "the scenario {} needs {}, but the library does not export it. Use the original library",
                    scenario.name, SET_ALL_NUMERICAL.0
                ))
            })?;
            play.call(SET_ALL_NUMERICAL.0, vec![int(1)], || {
                // SAFETY: `ds` is an active system. The function writes one byte of its manager globals.
                unsafe { set(ds.cast(), 1) };
            });
            play.finish_return(None, Vec::new());
        }
        for (index, step) in scenario.steps.iter().enumerate() {
            play.step(step)?;
            if play.stopped {
                break;
            }
            if let Some(after_step) = after_step.as_mut() {
                after_step(index, &play.hook());
            }
        }
        let answer = hook(&play.hook());
        let delete = self.api.delete_dimension_system;
        play.call("DCM_delete_dimension_system", Vec::new(), || {
            // SAFETY: `ds` is an active system, and the runner does not use it after this call.
            unsafe { delete(ds) };
        });
        play.finish_return(None, Vec::new());
        let journals = play.journals.texts();
        let session = active
            .finish()
            .ok_or_else(|| Error::new("the session of the run is missing at the end of the run"))?;
        let log = Log {
            scenario: scenario.name.clone(),
            library: self.label.clone(),
            callbacks: registered,
            entries: session.entries,
        };
        Ok((log, answer, journals))
    }
}

/// The journal files of one run: a new directory in the temporary directory of the system. The drop removes the
/// directory with its files.
#[derive(Debug, Default)]
pub(crate) struct JournalFiles {
    /// The directory, after the first journal step
    directory: Option<PathBuf>,
    /// The file of each journal step, in sequence
    files: Vec<PathBuf>,
}

impl JournalFiles {
    /// Return a new file for a journal step. The first call makes the directory. The library appends to a file name
    /// that the process opened before, thus each run gets a new directory.
    pub(crate) fn next(&mut self) -> Result<PathBuf, Error> {
        self.next_with("jou")
    }

    /// Return a new file for a step, as [`Self::next`] does, with the extension `extension`: `jou` for a journal step
    /// and `xmt` for a transmit step. The files of the two kinds are in one sequence.
    pub(crate) fn next_with(&mut self, extension: &str) -> Result<PathBuf, Error> {
        /// The number of the next directory of this process
        static RUNS: AtomicU32 = AtomicU32::new(0);
        let directory = match &self.directory {
            Some(directory) => directory.clone(),
            None => {
                let run = RUNS.fetch_add(1, Ordering::Relaxed);
                let directory = std::env::temp_dir().join(format!("dcm-oracle-{}-{run}", std::process::id()));
                std::fs::create_dir_all(&directory).map_err(|error| {
                    Error::new(format!(
                        "cannot make the journal directory {}: {error}",
                        directory.display()
                    ))
                })?;
                self.directory = Some(directory.clone());
                directory
            }
        };
        let path = directory.join(format!("{}.{extension}", self.files.len()));
        self.files.push(path.clone());
        Ok(path)
    }

    /// Return the text of each file. A file that the library did not make gives an empty text. O(n) in the bytes.
    pub(crate) fn texts(&self) -> Vec<String> {
        self.files
            .iter()
            .map(|path| std::fs::read(path).map(|bytes| String::from_utf8_lossy(&bytes).into_owned()))
            .map(Result::unwrap_or_default)
            .collect()
    }
}

impl Drop for JournalFiles {
    fn drop(&mut self) {
        if let Some(directory) = &self.directory {
            // A directory that stays is a small leak in the temporary directory, not an error of the run.
            let _ = std::fs::remove_dir_all(directory);
        }
    }
}

/// The active system of a run and its nodes, for the hook of [`Runner::run_with`].
#[derive(Debug)]
pub struct Hook {
    /// The system
    ds: *mut ffi::dimension_system,
    /// The node of the library of each scenario id: a g node, a d node, or an r node, or null
    nodes: HashMap<u32, *mut c_void>,
}

impl Hook {
    /// Return the system. It stays active until the hook returns.
    #[must_use]
    pub const fn ds(&self) -> *mut ffi::dimension_system {
        self.ds
    }

    /// Return the node of the library for a scenario id, or `None` if the run did not add the node. The pointer is
    /// null if the library rejected the node. A term has no node.
    #[must_use]
    pub fn node(&self, id: u32) -> Option<*mut c_void> {
        self.nodes.get(&id).copied()
    }

    /// Return each scenario id and its node of the library, in no specified order. A rejected node is null.
    pub fn nodes(&self) -> impl Iterator<Item = (u32, *mut c_void)> + '_ {
        self.nodes.iter().map(|(&id, &node)| (id, node))
    }
}

/// Make sure that each step refers to a node of the model of the correct kind.
pub(crate) fn validate_steps(scenario: &Scenario, model: &Model) -> Result<(), Error> {
    /// The kinds of nodes that a step accepts.
    #[derive(Clone, Copy, PartialEq, Eq)]
    enum Accept {
        /// Each node
        All,
        /// Each node with a node of the library: not a term
        Nodes,
        /// A geometry or a p node
        Fixable,
        /// A geometry
        Geometry,
        /// A variable
        Variable,
    }
    let need = |id: u32, accept: Accept, op: &str| -> Result<(), Error> {
        let Some(node) = model.node(id) else {
            return Err(Error::new(format!(
                "the step {op} refers to {id}, but the scenario has no node {id}"
            )));
        };
        let accepted = match node {
            Node::Geometry(_) => accept != Accept::Variable,
            Node::Pattern(_) => matches!(accept, Accept::All | Accept::Nodes | Accept::Fixable),
            Node::Dimension(_) | Node::Equation(_) => matches!(accept, Accept::All | Accept::Nodes),
            Node::Variable(_) => matches!(accept, Accept::All | Accept::Nodes | Accept::Variable),
            Node::Parameter(_) => matches!(accept, Accept::All | Accept::Nodes | Accept::Fixable),
            Node::Term(_) => accept == Accept::All,
        };
        if accepted {
            Ok(())
        } else {
            Err(Error::new(format!(
                "the step {op} cannot use the node {id} of this kind. Give the id of a different node"
            )))
        }
    };
    let need_dimension = |id: u32, op: &str| -> Result<(), Error> {
        if matches!(model.node(id), Some(Node::Dimension(_))) {
            Ok(())
        } else {
            Err(Error::new(format!(
                "the step {op} needs a dimension, but {id} is not a dimension"
            )))
        }
    };
    for step in &scenario.steps {
        match step {
            Step::Add { id } => need(*id, Accept::All, "add")?,
            Step::Erase { id } => need(*id, Accept::Nodes, "erase")?,
            Step::Status { id } => need(*id, Accept::Nodes, "status")?,
            Step::Fix { id } => need(*id, Accept::Fixable, "fix")?,
            Step::Value { id } => need(*id, Accept::Variable, "value")?,
            Step::SetShape { id, .. } => need(*id, Accept::Geometry, "set_shape")?,
            Step::SetValue { id, .. } => {
                if !matches!(model.node(*id), Some(Node::Dimension(_))) {
                    return Err(Error::new(format!(
                        "the step set_value is for a dimension, but {id} is not a dimension"
                    )));
                }
            }
            Step::DynamicEvaluate { drags, .. } => {
                for drag in drags {
                    need(drag.id, Accept::Geometry, "dynamic_evaluate")?;
                }
            }
            Step::HelpParameter { geometry, dimension } => {
                need(*geometry, Accept::Geometry, "help_parameter")?;
                need_dimension(*dimension, "help_parameter")?;
            }
            Step::HelpParameters { dimension } => need_dimension(*dimension, "help_parameters")?,
            Step::SetHelpPoint {
                dimension, geometry, ..
            } => {
                need(*geometry, Accept::Geometry, "set_help_point")?;
                need_dimension(*dimension, "set_help_point")?;
            }
            Step::SetHelpParameter {
                dimension, geometry, ..
            } => {
                need(*geometry, Accept::Geometry, "set_help_parameter")?;
                need_dimension(*dimension, "set_help_parameter")?;
            }
            Step::SetConstant { id, .. } => {
                if !matches!(model.node(*id), Some(Node::Equation(_))) {
                    return Err(Error::new(format!(
                        "the step set_constant is for an equation, but {id} is not an equation"
                    )));
                }
            }
            Step::ApplicationPointer { id } => need(*id, Accept::Nodes, "application_pointer")?,
            Step::ChangePointer { id, .. } => need(*id, Accept::Nodes, "change_pointer")?,
            Step::LastEvaluationType { id: Some(id) } => need(*id, Accept::Nodes, "last_evaluation_type")?,
            Step::SetLabel { id, .. } => need(*id, Accept::Nodes, "set_label")?,
            Step::ResetNode { id } => need(*id, Accept::Nodes, "reset_node")?,
            Step::GetNodes { n, .. } | Step::ListNodes { n, .. } => {
                if let Step::GetNodes { id, .. } = step {
                    need(*id, Accept::Nodes, "get_nodes")?;
                }
                if usize::try_from(*n).is_ok_and(|n| n > WALK_BUFFER) {
                    return Err(Error::new(format!(
                        "the step has n = {n}. Give {WALK_BUFFER} or less: each buffer has room for \
                         {WALK_BUFFER} entries"
                    )));
                }
            }
            Step::AllBehaviourVersions { n } => {
                if usize::try_from(*n).is_ok_and(|n| n > VERSION_BUFFER) {
                    return Err(Error::new(format!(
                        "the step all_behaviour_versions has n = {n}. Give {VERSION_BUFFER} or less: the buffer has \
                         room for {VERSION_BUFFER} versions"
                    )));
                }
            }
            Step::SplineEvaluator {
                geometry, derivatives, ..
            } => {
                need(*geometry, Accept::Geometry, "spline_evaluator")?;
                if !(0..=2).contains(derivatives) {
                    return Err(Error::new(format!(
                        "the step spline_evaluator has {derivatives} derivatives. Give 0, 1, or 2: the buffer has room \
                         for 2 (n + 1) values"
                    )));
                }
            }
            Step::EnquireSpline { geometry, .. } => need(*geometry, Accept::Geometry, "enquire_spline")?,
            Step::ReplaceSpline { geometry, spline } | Step::UpdateSpline { geometry, spline } => {
                need(*geometry, Accept::Geometry, "replace_spline")?;
                let interp_nodes = spline
                    .interpolation
                    .iter()
                    .filter_map(|condition| condition.node.as_ref());
                for g in spline.control_nodes.iter().chain(interp_nodes) {
                    need(*g, Accept::Geometry, "replace_spline")?;
                }
            }
            Step::ListSingular { n, .. } => {
                if usize::try_from(*n).is_ok_and(|n| n > WALK_BUFFER) {
                    return Err(Error::new(format!(
                        "the step list_singular has n = {n}. Give {WALK_BUFFER} or less: each buffer has room for \
                         {WALK_BUFFER} entries"
                    )));
                }
            }
            Step::MeasuredValue { id: Some(id), .. } => need_dimension(*id, "measured_value")?,
            Step::Satisfied { id: Some(id), .. } => need(*id, Accept::Nodes, "satisfied")?,
            Step::Freeze { id } => need(*id, Accept::Geometry, "freeze")?,
            Step::UnderdefinedStatus { id: Some(id) } => need(*id, Accept::Nodes, "underdefined_status")?,
            Step::Call { function, args } => {
                crate::calls::validate(function, args, model)?;
                crate::calls::validate_callbacks(function, |name| scenario.registers(name))?;
            }
            Step::Autoconstrain2 { lists, .. } => {
                for id in lists.iter().flatten() {
                    need(*id, Accept::Geometry, "autoconstrain2")?;
                }
                crate::calls::validate_callbacks("DCM_autoconstrain", |name| scenario.registers(name))?;
            }
            Step::EnquireCurve { geometry, .. } => need(*geometry, Accept::Geometry, "enquire_curve")?,
            Step::FileOutput { function, .. } => {
                if !matches!(
                    function.as_str(),
                    "DCM_journal" | "DCM_journal2" | "DCM_journal_by_ptr" | "DCM_debug_xmit" | "DCM_debug_xmit_opts"
                ) {
                    return Err(Error::new(format!(
                        "the step file_output names {function}. Give DCM_journal, DCM_journal2, DCM_journal_by_ptr, \
                         DCM_debug_xmit, or DCM_debug_xmit_opts"
                    )));
                }
            }
            Step::Backdoor { function, args } => {
                if backdoors::find(function).is_none() {
                    return Err(Error::new(format!(
                        "the step backdoor names {function}, which is not a row of dcm_oracle::runner::backdoors"
                    )));
                }
                for arg in args {
                    if let Arg::Node(id) = arg {
                        need(*id, Accept::Nodes, "backdoor")?;
                    }
                }
            }
            Step::CppObject { class, node } => {
                let known = backdoors::CLASSES.iter().any(|(name, _)| name == class);
                if !known && class != backdoors::RIGIDITY {
                    return Err(Error::new(format!(
                        "the step cpp_object names the class {class}, which is not known"
                    )));
                }
                if let Some(id) = node {
                    need(*id, Accept::Geometry, "cpp_object")?;
                }
            }
            Step::Pgm { slot, args } => crate::pgm::validate(*slot, args, model)?,
            Step::OtherSystem { form } if !matches!(form, 0 | 2 | 4) => {
                return Err(Error::new(format!(
                    "the step other_system has the form {form}. Give 0, 2, or 4"
                )));
            }
            _ => {}
        }
    }
    Ok(())
}

/// The state of one run.
struct Play<'a> {
    /// The C functions of the library
    api: &'a DcmApi,
    /// The dimension system of the run
    ds: *mut ffi::dimension_system,
    /// The active nodes of the library, by scenario id
    nodes: HashMap<u32, NodePtr>,
    /// The journal files of the run
    journals: JournalFiles,
    /// The functions of the step `call` in the library
    calls: &'a CallAddresses,
    /// `true` if a step `call` of a stub of `dcm-capi` stops the run
    stop_at_stubs: bool,
    /// `true` after a step that stops the run
    stopped: bool,
    /// A copy of the registered frustum table, for the step `enquire_frustum`
    table: ffi::DCM_frustum_functions,
    /// The PGM interface and the profile manager of a step `pgm_setup`. The manager lives until the end of the run,
    /// because the library calls it at the delete of the system
    pgm: Option<(*mut c_void, Box<crate::pgm::mock::Manager>)>,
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

/// Record that the runner does not do a step, and the cause.
fn not_done(op: &str, cause: String) {
    push(Entry::Error {
        context: op.to_owned(),
        text: format!("{cause}. The runner does not do the step"),
    });
}

impl Play<'_> {
    /// Return the system and the active nodes of the run, for a hook. O(n) in the nodes.
    fn hook(&self) -> Hook {
        Hook {
            ds: self.ds,
            nodes: self.nodes.iter().map(|(&id, &node)| (id, node.raw())).collect(),
        }
    }

    /// Record a call, run it, and return its result. The caller records the return.
    fn call<R>(&self, name: &str, args: Vec<Value>, run: impl FnOnce() -> R) -> R {
        push(Entry::Call {
            name: name.to_owned(),
            args,
        });
        run()
    }

    /// Record the return of the last call that has no return. A callback can make a call with its return inside the
    /// call, for example `DCM_run_single_task` in `run_multiple_tasks`. O(n) in the entries after the call.
    fn finish_return(&self, result: Option<Value>, out: Vec<Value>) {
        let name = with_session(|session| {
            let mut returns = 0_usize;
            session.entries.iter().rev().find_map(|entry| match entry {
                Entry::Return { .. } => {
                    returns += 1;
                    None
                }
                Entry::Call { name, .. } if returns == 0 => Some(name.clone()),
                Entry::Call { .. } => {
                    returns -= 1;
                    None
                }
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
                self.call("DCM_dimension_system3", args, || {
                    // SAFETY: the function gets two values and an opaque application pointer.
                    unsafe { make(linear, size, system) }
                })
            }
            None => {
                let make = self.api.dimension_system1;
                self.call("DCM_dimension_system1", vec![Value::App(0)], || {
                    // SAFETY: the function gets an opaque application pointer.
                    unsafe { make(system) }
                })
            }
        };
        self.finish_return(Some(pointer_value(ds.cast())), Vec::new());
        if ds.is_null() {
            return Err(Error::new("the library gave no dimension system"));
        }
        self.ds = ds;
        Ok(())
    }

    /// Return the g node of a geometry id, or record why the runner does not do the step.
    fn g_node(&self, id: u32, op: &str) -> Option<*mut ffi::g_node> {
        match self.nodes.get(&id) {
            Some(NodePtr::G(node)) if !node.is_null() => Some(*node),
            Some(_) => {
                not_done(op, format!("the library gave a null node for {id}"));
                None
            }
            None => {
                not_done(op, format!("the geometry {id} is not in the system"));
                None
            }
        }
    }

    /// Return the node of the dimension `id` as a `d_node`, or record why the runner does not do the step. An r node
    /// passes as a `d_node`, as COMSOL passes it (`CGParameter::getParVal`, BCH 0x803e0).
    fn d_node(&self, id: u32) -> Option<*mut ffi::d_node> {
        match self.nodes.get(&id) {
            Some(NodePtr::D(node)) if !node.is_null() => Some(*node),
            Some(NodePtr::R(node)) if !node.is_null() => Some(node.cast()),
            _ => {
                not_done("help_parameter", format!("the dimension {id} has no live node"));
                None
            }
        }
    }

    /// Play one step.
    fn step(&mut self, step: &Step) -> Result<(), Error> {
        let api = self.api;
        let ds = self.ds;
        self.sync_pgm();
        match step {
            Step::Add { id } => self.add(*id),
            Step::AddAll => {
                let ids: Vec<u32> = with_session(|session| session.model.add_order()).unwrap_or_default();
                for id in ids {
                    self.add(id);
                }
            }
            Step::Fix { id } => match self.nodes.get(id).copied() {
                Some(NodePtr::P(node)) if !node.is_null() => {
                    self.void_call("DCM_fix_p", vec![pointer_value(node.cast())], || {
                        // SAFETY: `ds` is active, and `node` is an active p node of it.
                        unsafe { (api.fix_p)(ds, node) }
                    });
                }
                Some(NodePtr::P(_)) => not_done("fix", format!("the library gave a null node for {id}")),
                _ => {
                    if let Some(node) = self.g_node(*id, "fix") {
                        self.void_call("DCM_fix", vec![pointer_value(node.cast())], || {
                            // SAFETY: `ds` is active, and `node` is an active g node of it.
                            unsafe { (api.fix)(ds, node) }
                        });
                    }
                }
            },
            Step::Value { id } => match self.nodes.get(id).copied() {
                Some(NodePtr::V(node)) if !node.is_null() => {
                    let value = self.call("DCM_value", vec![pointer_value(node.cast())], || {
                        // SAFETY: `ds` is active, and `node` is an active v node of it.
                        unsafe { (api.value)(ds, node) }
                    });
                    self.finish_return(Some(Value::F64(value.into())), Vec::new());
                }
                _ => not_done("value", format!("the variable {id} is not in the system")),
            },
            Step::Erase { id } => self.erase(*id),
            Step::SetOption { option } => {
                let value = option.resolve_int("DCM_option")?;
                self.void_call("DCM_set_option", vec![int(value)], || {
                    // SAFETY: `ds` is active. The library ignores an option value that it does not know.
                    unsafe { (api.set_option)(ds, ffi::DCM_option(value)) }
                });
            }
            Step::SetOption2 { key, value } => {
                self.int_call("DCM_set_option2", vec![int(*key), int(*value)], || {
                    // SAFETY: `ds` is active. The library returns an error code for an incorrect key or value.
                    unsafe { (api.set_option2)(ds, *key, *value).0 }
                });
            }
            Step::Evaluate => {
                self.int_call("DCM_evaluate", Vec::new(), || {
                    // SAFETY: `ds` is active.
                    unsafe { (api.evaluate)(ds).0 }
                });
            }
            Step::ReEvaluate { flag } => {
                self.int_call("DCM_re_evaluate", vec![int(*flag)], || {
                    // SAFETY: `ds` is active.
                    unsafe { (api.re_evaluate)(ds, *flag).0 }
                });
            }
            Step::Reset { n } => {
                self.void_call("DCM_reset", vec![int(*n)], || {
                    // SAFETY: `ds` is active.
                    unsafe { (api.reset)(ds, *n) }
                });
            }
            Step::UndoEvaluation { mode } => {
                let mode = mode.resolve_int("DCM_undo_mode")?;
                self.void_call("DCM_undo_evaluation", vec![int(mode)], || {
                    // SAFETY: `ds` is active.
                    unsafe { (api.undo_evaluation)(ds, ffi::DCM_undo_mode(mode)) }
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
            Step::SetHelpPoint {
                dimension,
                geometry,
                point,
            } => {
                with_session(|session| -> Result<(), String> {
                    session.model.set_help_point(*dimension, *geometry, *point)?;
                    session.push(crate::log::help_point_edit(*dimension, *geometry, *point));
                    Ok(())
                })
                .transpose()
                .map_err(Error::new)?;
            }
            Step::SetHelpParameter {
                dimension,
                geometry,
                value,
            } => {
                with_session(|session| -> Result<(), String> {
                    session.model.set_help_parameter(*dimension, *geometry, *value)?;
                    session.push(crate::log::help_parameter_edit(*dimension, *geometry, *value));
                    Ok(())
                })
                .transpose()
                .map_err(Error::new)?;
            }
            Step::SetConstant { id, value } => {
                with_session(|session| -> Result<(), String> {
                    session.model.equation_mut(*id)?.constant = *value;
                    session.push(Entry::Edit {
                        id: *id,
                        values: vec![F64::new(*value)],
                    });
                    Ok(())
                })
                .transpose()
                .map_err(Error::new)?;
            }
            Step::ConstraintBalance => {
                let mut counts: [c_int; 3] = [-1; 3];
                let [n1, n2, n3] = counts.each_mut().map(std::ptr::from_mut);
                let result = self.call("DCM_constraint_balance", Vec::new(), || {
                    // SAFETY: `ds` is active, and each pointer points to one writable `int` of `counts`.
                    unsafe { (api.constraint_balance)(ds, n1, n2, n3) }
                });
                self.finish_return(Some(int(result.0)), counts.map(int).to_vec());
            }
            Step::HelpParameter { geometry, dimension } => {
                let (Some(g), Some(d)) = (self.g_node(*geometry, "help_parameter"), self.d_node(*dimension)) else {
                    return Ok(());
                };
                let args = vec![pointer_value(g.cast()), pointer_value(d.cast())];
                let value = self.call("DCM_help_parameter", args, || {
                    // SAFETY: `ds` is active, and `g` and `d` are active nodes of it.
                    unsafe { (api.help_parameter)(ds, g, d) }
                });
                self.finish_return(Some(Value::F64(value.into())), Vec::new());
            }
            Step::HelpParameters { dimension } => {
                let Some(d) = self.d_node(*dimension) else {
                    return Ok(());
                };
                let mut values = [f64::NAN; 2];
                let result = self.call("DCM_help_parameters", vec![pointer_value(d.cast())], || {
                    // SAFETY: `ds` is active, `d` is an active node of it, and `values` has room for two values.
                    unsafe { (api.help_parameters)(ds, d, values.as_mut_ptr()) }
                });
                self.finish_return(Some(int(result)), vec![Value::doubles(&values)]);
            }
            Step::SplineEvaluator {
                geometry,
                parameter,
                derivatives,
                side,
            } => {
                let Some(g) = self.g_node(*geometry, "spline_evaluator") else {
                    return Ok(());
                };
                let side = ffi::DCM_discontinuity_side(side.resolve_int("DCM_discontinuity_side")?);
                let count = spline_values(*derivatives);
                let mut values = vec![0.0; count];
                let args = vec![
                    pointer_value(g.cast()),
                    Value::F64((*parameter).into()),
                    int(*derivatives),
                    int(side.0),
                ];
                let result = self.call("DCM_spline_evaluator", args, || {
                    // SAFETY: `ds` is active, `g` is an active node of it, and `values` has room for 2 (n + 1) values.
                    unsafe { (api.spline_evaluator)(ds, g, *parameter, *derivatives, side, values.as_mut_ptr()) }
                });
                self.finish_return(Some(int(result.0)), vec![Value::doubles(&values)]);
            }
            Step::ApplicationPointer { id } => self.application_pointer(*id),
            Step::ChangePointer { id, app } => self.change_pointer(*id, *app),
            Step::LastEvaluationType { id } => self.last_evaluation_type(*id),
            Step::GetVersion => self.get_version(),
            Step::BehaviourVersion => self.behaviour_version(),
            Step::SetBehaviourVersion { version } => {
                let info = version_info(*version);
                let args = version.iter().copied().map(int).collect();
                // SAFETY: `ds` is active. The struct goes by value.
                self.int_call("DCM_set_behaviour_version", args, || unsafe {
                    (api.set_behaviour_version)(ds, info).0
                });
            }
            Step::AllBehaviourVersions { n } => self.all_behaviour_versions(*n),
            Step::GetNodes { id, to, n, nodes, apps } => self.get_nodes(*id, *to, *n, [*nodes, *apps]),
            Step::ListNodes {
                kind,
                n,
                nodes,
                variables,
                apps,
            } => self.list_nodes(*kind, *n, [*nodes, *variables, *apps]),
            Step::SetLabel { id, text } => self.set_label(*id, text.as_deref())?,
            Step::ResetNode { id } => self.reset_node(*id),
            Step::ListSingular { kind, n, nodes, apps } => self.list_singular(*kind, *n, [*nodes, *apps]),
            Step::IsEvaluated => {
                // SAFETY: `ds` is active.
                self.int_call("DCM_is_evaluated", Vec::new(), || unsafe { (api.is_evaluated)(ds).0 });
            }
            Step::MeasuredValue { id, winding } => self.measured_value(*id, *winding),
            Step::UnderdefinedStatus { id } => self.underdefined_status(*id),
            Step::Satisfied { id, linear, size, all } => self.satisfied(*id, *linear, *size, *all),
            Step::Freeze { id } => {
                if let Some(g) = self.g_node(*id, "freeze") {
                    // SAFETY: `ds` is active, and `g` is an active g node of it.
                    self.void_call("DCM_freeze", vec![pointer_value(g.cast())], || unsafe {
                        (api.freeze)(ds, g);
                    });
                }
            }
            Step::EraseAll => self.erase_all(),
            Step::DegreeOfSingularity => {
                let mut degree: c_int = OUT_SENTINEL;
                // SAFETY: `ds` is active, and `degree` is one writable `int`.
                let result = self.call("DCM_degree_of_singularity", Vec::new(), || unsafe {
                    (api.degree_of_singularity)(ds, &raw mut degree)
                });
                self.finish_return(Some(int(result.0)), vec![int(degree)]);
            }
            Step::Journal { options, n } => {
                let path = self.journals.next()?;
                let name = CString::new(path.to_string_lossy().into_owned())
                    .map_err(|_| Error::new(format!("the journal path {} has a zero byte", path.display())))?;
                let journal = api.journal_by_name;
                let args = vec![Value::Int((*options).into()), int(*n)];
                // SAFETY: `ds` is active, and `name` is a zero-terminated text that lives until the return.
                self.int_call("DCM_journal_by_name", args, || unsafe {
                    journal(ds, name.as_ptr(), *options, *n)
                });
            }
            Step::DebugXmit { n, flush } => {
                let path = self.journals.next_with("xmt")?;
                let name = CString::new(path.to_string_lossy().into_owned())
                    .map_err(|_| Error::new(format!("the transmit path {} has a zero byte", path.display())))?;
                let xmit = api.debug_xmit_opts2;
                // SAFETY: `ds` is active, and `name` is a zero-terminated text that lives until the return.
                self.int_call("DCM_debug_xmit_opts2", vec![int(*n), int(*flush)], || unsafe {
                    xmit(ds, name.as_ptr(), *n, *flush)
                });
            }
            Step::OptionQuery { key, default } => {
                let (name, query) = if *default {
                    ("DCM_option_default", api.option_default)
                } else {
                    ("DCM_option_state", api.option_state)
                };
                let mut value: c_int = -7;
                // SAFETY: `ds` is active, and `value` is one writable `int`.
                let result = self.call(name, vec![int(*key)], || unsafe { query(ds, *key, &raw mut value) });
                self.finish_return(Some(int(result.0)), vec![int(value)]);
            }
            Step::ReplaceSpline { geometry, spline } => self.replace_spline(*geometry, spline, false),
            Step::UpdateSpline { geometry, spline } => self.replace_spline(*geometry, spline, true),
            Step::EnquireSpline { geometry, mask } => self.enquire_spline(*geometry, *mask),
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
            )?,
            Step::EnquireCurve { geometry, conic } => self.enquire_curve(*geometry, *conic),
            Step::OtherSystem { form } => self.other_system(*form),
            Step::Thread => self.thread(),
            Step::EnquireFrustum => self.enquire_frustum(),
            Step::MathsFrustum { empty } => self.maths_frustum(*empty),
            Step::FileOutput { function, n } => self.file_output(function, *n)?,
            Step::Backdoor { function, args } => self.backdoor(function, args),
            Step::CppObject { class, node } => self.cpp_object(class, *node),
            Step::PgmSetup { active, partitioning } => self.pgm_setup(*active, *partitioning),
            Step::Pgm { slot, args } => self.pgm(*slot, args),
        }
        Ok(())
    }

    /// The step `call`: the C function `function` of [`calls::CALLS`] with the arguments `args`. The log gives the
    /// inputs, the return value, and the values of the outputs. A stub of `dcm-capi` stops the run before the call if
    /// the runner stops at stubs. O(n) in the arguments.
    fn call_function(&mut self, function: &str, args: &[Arg]) {
        const OP: &str = "call";
        let Some(spec) = calls::find(function) else {
            not_done(
                OP,
                format!("the function {function} is not in the table of the step call"),
            );
            return;
        };
        if self.stop_before_stub(OP, function) {
            return;
        }
        let Some(address) = self.calls.get(function) else {
            not_done(OP, format!("the library of the runner does not export {function}"));
            return;
        };
        let nodes = &self.nodes;
        let mut node = |id: u32, letter: char| match nodes.get(&id).copied() {
            Some(node) if node.raw().is_null() => Err(format!("the library gave a null node for {id}")),
            Some(node) if node_letter(node) == letter || (letter == 'd' && matches!(node, NodePtr::R(_))) => {
                Ok(node.raw())
            }
            Some(node) => Err(format!(
                "the node {id} is a node of the kind {}, not {letter}",
                node_letter(node)
            )),
            None => Err(format!("the node {id} is not in the system")),
        };
        let prepared = match calls::prepare(spec, args, &mut node, &mut |pointer| pointer_value(pointer)) {
            Ok(prepared) => prepared,
            Err(cause) => {
                not_done(OP, cause);
                return;
            }
        };
        let ds = self.ds;
        // SAFETY: `address` is the exported function of the row in the library of `ds`, `ds` is active, and each node of
        // the words is an active node of it (`node` gives only live nodes of the run).
        let returned = self.call(function, prepared.inputs.clone(), || unsafe {
            prepared.invoke(spec, address, ds)
        });
        let Some(returned) = returned else {
            not_done(
                OP,
                format!("the words of {function} do not agree with its row in CALLS"),
            );
            return;
        };
        let result = calls::returned_value(returned, &mut |pointer| pointer_value(pointer));
        match prepared.outputs(function) {
            Ok(out) => self.finish_return(result, out),
            Err(cause) => {
                self.finish_return(result, Vec::new());
                push(Entry::Error {
                    context: OP.to_owned(),
                    text: cause,
                });
            }
        }
    }

    /// Stop the run before a call of `function` in the step `op`, if the runner stops at stubs and `function` is a stub
    /// of `dcm-capi`, and return `true`. The stub stops the process, thus the C path and the C++ path do not call it.
    fn stop_before_stub(&mut self, op: &str, function: &str) -> bool {
        if !(self.stop_at_stubs && calls::is_capi_stub(function)) {
            return false;
        }
        push(Entry::Error {
            context: op.to_owned(),
            text: format!("{}. The runner stops before the call", calls::stub_cause(function)),
        });
        self.stopped = true;
        true
    }

    /// Add the node `id`: a geometry, or a dimension on one, two, three, or four geometries.
    fn add(&mut self, id: u32) {
        let api = self.api;
        let ds = self.ds;
        let app = app_pointer(id);
        if let Some(pair) = with_session(|session| session.model.parameter_pair(id)).flatten() {
            if let Some(added) = self.add_dp(id, pair) {
                self.finish_return(Some(pointer_value(added.cast())), Vec::new());
                self.nodes.insert(id, NodePtr::D(added));
            }
            return;
        }
        let node = with_session(|session| session.model.node(id).cloned()).flatten();
        let added = match node {
            Some(Node::Geometry(Shape::Spline(spline))) => {
                if let Some(node) = self.add_spline(id, &spline) {
                    self.nodes.insert(id, NodePtr::G(node));
                }
                return;
            }
            Some(Node::Geometry(Shape::Conic(conic))) => {
                if let Some(node) = self.add_conic(id, &conic) {
                    self.nodes.insert(id, NodePtr::G(node));
                }
                return;
            }
            Some(Node::Geometry(Shape::Offset(offset))) => {
                let Some(parent) = self.g_node(offset.parent, "add") else {
                    return;
                };
                if self.stop_before_stub("add", "DCM_add_offset_g") {
                    return;
                }
                let args = vec![Value::App(id), pointer_value(parent.cast())];
                NodePtr::G(self.call("DCM_add_offset_g", args, || {
                    // SAFETY: `ds` is active, `parent` is an active g node of it, and the application pointer is opaque.
                    unsafe { (api.add_offset_g)(ds, app, parent) }
                }))
            }
            Some(Node::Geometry(_)) => NodePtr::G(self.call("DCM_add_g", vec![Value::App(id)], || {
                // SAFETY: `ds` is active, and the application pointer is opaque to the library.
                unsafe { (api.add_g)(ds, app) }
            })),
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
                    [g1] => NodePtr::R(self.call("DCM_add_r", args, || {
                        // SAFETY: `ds` is active, and `g1` is an active g node of it.
                        unsafe { (api.add_r)(ds, app, *g1) }
                    })),
                    [g1, g2] => NodePtr::D(self.call("DCM_add_d", args, || {
                        // SAFETY: `ds` is active, and `g1` and `g2` are active g nodes of it.
                        unsafe { (api.add_d)(ds, app, *g1, *g2) }
                    })),
                    [g1, g2, g3] => NodePtr::D(self.call("DCM_add_d3", args, || {
                        // SAFETY: `ds` is active, and `g1`, `g2`, and `g3` are active g nodes of it.
                        unsafe { (api.add_d3)(ds, app, *g1, *g2, *g3) }
                    })),
                    [g1, g2, g3, g4] => NodePtr::D(self.call("DCM_add_d4", args, || {
                        // SAFETY: `ds` is active, and `g1` thru `g4` are active g nodes of it.
                        unsafe { (api.add_d4)(ds, app, *g1, *g2, *g3, *g4) }
                    })),
                    _ => return,
                }
            }
            Some(Node::Variable(variable)) => match variable.dimension.map(|d| self.live(d, "add")) {
                None => NodePtr::V(self.call("DCM_add_v", vec![Value::App(id)], || {
                    // SAFETY: `ds` is active, and the application pointer is opaque to the library.
                    unsafe { (api.add_v)(ds, app) }
                })),
                Some(Some(NodePtr::D(d))) => {
                    NodePtr::V(
                        self.call("DCM_add_vd", vec![Value::App(id), pointer_value(d.cast())], || {
                            // SAFETY: `ds` is active, and `d` is an active d node of it.
                            unsafe { (api.add_vd)(ds, app, d) }
                        }),
                    )
                }
                Some(Some(NodePtr::R(r))) => {
                    NodePtr::V(
                        self.call("DCM_add_vr", vec![Value::App(id), pointer_value(r.cast())], || {
                            // SAFETY: `ds` is active, and `r` is an active r node of it.
                            unsafe { (api.add_vr)(ds, app, r) }
                        }),
                    )
                }
                Some(_) => return,
            },
            Some(Node::Parameter(parameter)) => {
                let Some(NodePtr::D(d)) = self.live(parameter.dimension, "add") else {
                    return;
                };
                if let Some(gid) = parameter.geometry {
                    let Some(g) = self.g_node(gid, "add") else {
                        return;
                    };
                    let args = vec![Value::App(id), pointer_value(g.cast()), pointer_value(d.cast())];
                    NodePtr::P(self.call("DCM_parameter_node", args, || {
                        // SAFETY: `ds` is active, and `g` and `d` are active nodes of it.
                        unsafe { (api.parameter_node)(ds, app, g, d) }
                    }))
                } else {
                    let end = parameter.end;
                    let args = vec![Value::App(id), pointer_value(d.cast()), int(end)];
                    NodePtr::P(self.call("DCM_parameter_node_at_end", args, || {
                        // SAFETY: `ds` is active, and `d` is an active d node of it.
                        unsafe { (api.parameter_node_at_end)(ds, app, d, ffi::DCM_constraint_end(end)) }
                    }))
                }
            }
            Some(Node::Pattern(pattern)) => match self.add_pattern(id, &pattern) {
                Some(node) => NodePtr::G(node),
                None => return,
            },
            Some(Node::Equation(_)) => NodePtr::E(self.call("DCM_add_e", vec![Value::App(id)], || {
                // SAFETY: `ds` is active, and the application pointer is opaque to the library.
                unsafe { (api.add_e)(ds, app) }
            })),
            Some(Node::Term(term)) => {
                self.add_term(&term);
                return;
            }
            None => return,
        };
        self.finish_return(Some(pointer_value(added.raw())), Vec::new());
        self.nodes.insert(id, added);
        if let NodePtr::V(v) = added
            && !v.is_null()
        {
            with_session(|session| session.values.as_mut().map(|reader| reader.nodes.insert(id, v)));
        }
    }

    /// Call `DCM_add_spline_g` with the `DCM_bs_data` of the spline `id`, record the call and its return, and return
    /// the g node. The return gives the status and the mask of the bad fields (offset 4) as out values. Return `None`,
    /// and record the cause, if a control node is not in the system. O(n) in the control points.
    fn add_spline(&self, id: u32, spline: &SplineSpec) -> Option<*mut ffi::g_node> {
        let api = self.api;
        let ds = self.ds;
        let (arrays, values) = self.spline_arrays(spline, "add")?;
        let args = match add_spline_args(id, spline, values) {
            Ok(args) => args,
            Err(error) => {
                not_done("add", error.to_string());
                return None;
            }
        };
        let mut arrays = arrays;
        let mut data = match arrays.data(spline) {
            Ok(data) => data,
            Err(error) => {
                not_done("add", error.to_string());
                return None;
            }
        };
        // The library writes no status on some paths. -1 shows that case in the log.
        let mut status = ffi::DCM_bs_status(-1);
        let app = app_pointer(id);
        let node = self.call("DCM_add_spline_g", args, || {
            // SAFETY: `ds` is active, `data` is a 184-byte `DCM_bs_data` whose arrays live in `arrays` during the
            // call, and `status` is one writable `DCM_bs_status`.
            unsafe { (api.add_spline_g)(ds, app, (&raw mut data).cast(), &raw mut status) }
        });
        // The lifetime rule of the arrays: the library must not read them after the add.
        arrays.poison();
        self.finish_return(
            Some(pointer_value(node.cast())),
            vec![int(status.0), Value::Int(data.bad_mask.into())],
        );
        Some(node)
    }

    /// Call `DCM_add_conic_g` with the `DCM_conic_data` of the conic `id`, record the call and its return, and return
    /// the g node. The return gives the status and the mask of the bad fields (offset 4) as out values. Return `None`,
    /// and record the cause, if a control node is not in the system or if the runner stops before the stub of
    /// `dcm-capi`. O(n) in the control points.
    fn add_conic(&mut self, id: u32, conic: &ConicSpec) -> Option<*mut ffi::g_node> {
        let (api, ds) = (self.api, self.ds);
        let mut nodes = Vec::with_capacity(conic.control_nodes.len());
        for g in &conic.control_nodes {
            nodes.push(self.g_node(*g, "add")?);
        }
        if self.stop_before_stub("add", "DCM_add_conic_g") {
            return None;
        }
        let values = nodes.iter().map(|node| pointer_value(node.cast())).collect();
        let mut arrays = ConicArrays::new(conic, nodes);
        let (args, mut data) = match (conic_args(id, conic, values), arrays.data(conic)) {
            (Ok(args), Ok(data)) => (args, data),
            (Err(error), _) | (_, Err(error)) => {
                not_done("add", error.to_string());
                return None;
            }
        };
        // The library writes no status on some paths. -1 shows that case in the log.
        let mut status = ffi::DCM_conic_status(-1);
        let app = app_pointer(id);
        let node = self.call("DCM_add_conic_g", args, || {
            // SAFETY: `ds` is active, `data` is a 112-byte `DCM_conic_data` whose arrays live in `arrays` during the
            // call, and `status` is one writable `DCM_conic_status`.
            unsafe { (api.add_conic_g)(ds, app, (&raw mut data).cast(), &raw mut status) }
        });
        // The original copies the control points into its `DCM2_conic` during the add (`update_conic`, 0x30ae40).
        arrays.poison();
        if !node.is_null() {
            with_session(|session| session.conics.as_mut().map(|conics| conics.nodes.insert(id, node)));
        }
        self.finish_return(
            Some(pointer_value(node.cast())),
            vec![int(status.0), Value::Int(data.bad_mask.into())],
        );
        Some(node)
    }

    /// Return the arrays of the spline data and the log values of its g nodes: the control nodes, then the nodes of
    /// the conditions (null for a condition with no node). Return `None`, and record the cause for the step `step`, if
    /// a node is not in the system. O(n) in the control points and the conditions.
    fn spline_arrays(&self, spline: &SplineSpec, step: &str) -> Option<(SplineArrays, Vec<Value>)> {
        let mut nodes = Vec::with_capacity(spline.control_nodes.len());
        for g in &spline.control_nodes {
            nodes.push(self.g_node(*g, step)?);
        }
        let mut interp_nodes = Vec::with_capacity(spline.interpolation.len());
        for condition in &spline.interpolation {
            interp_nodes.push(match condition.node {
                Some(g) => self.g_node(g, step)?,
                None => std::ptr::null_mut(),
            });
        }
        let values = nodes
            .iter()
            .chain(&interp_nodes)
            .map(|node| pointer_value(node.cast()))
            .collect();
        Some((SplineArrays::new(spline, nodes, interp_nodes), values))
    }

    /// Call `DCM_enquire_spline` with the data of [`EnquiryArrays`] and the mask `mask`. The log gives the status and the
    /// values of [`EnquiryArrays::values`]. A write outside the room of an array gives an error entry.
    fn enquire_spline(&self, geometry: u32, mask: u32) {
        const OP: &str = "enquire_spline";
        let (api, ds) = (self.api, self.ds);
        let Some(g) = self.g_node(geometry, OP) else {
            return;
        };
        let mut arrays = EnquiryArrays::new();
        let mut data = arrays.data(mask);
        let args = vec![pointer_value(g.cast()), Value::Int(mask.into())];
        let status = self.call("DCM_enquire_spline", args, || {
            // SAFETY: `ds` is active, `g` is an active g node of it, and `data` is a 184-byte `DCM_bs_data` whose arrays
            // live in `arrays` during the call, each with room for `ENQUIRY_ROOM` entries and a guard.
            unsafe { (api.enquire_spline)(ds, g, (&raw mut data).cast()) }
        });
        match arrays.values(&data, mask, |p| pointer_value(p.cast_const())) {
            Ok(out) => self.finish_return(Some(int(status.0)), out),
            Err(cause) => {
                self.finish_return(Some(int(status.0)), Vec::new());
                push(Entry::Error {
                    context: OP.to_owned(),
                    text: cause,
                });
            }
        }
    }

    /// Call `DCM_replace_spline`, or `DCM_update_spline` with `update`, on the spline `geometry` with the
    /// `DCM_bs_data` of `spline`, and record the call and its return. The return gives the status as the result and
    /// the mask of the bad fields (offset 4) as an out value. Record the cause, and do nothing, if a node is not in the
    /// system. O(n) in the control points.
    fn replace_spline(&self, geometry: u32, spline: &SplineSpec, update: bool) {
        let (api, ds) = (self.api, self.ds);
        let name = if update {
            "DCM_update_spline"
        } else {
            "DCM_replace_spline"
        };
        let Some(g) = self.g_node(geometry, "replace_spline") else {
            return;
        };
        let Some((mut arrays, values)) = self.spline_arrays(spline, "replace_spline") else {
            return;
        };
        let (args, mut data) = match (
            spline_args(pointer_value(g.cast()), spline, values),
            arrays.data(spline),
        ) {
            (Ok(args), Ok(data)) => (args, data),
            (Err(error), _) | (_, Err(error)) => {
                not_done("replace_spline", error.to_string());
                return;
            }
        };
        let function = if update { api.update_spline } else { api.replace_spline };
        let status = self.call(name, args, || {
            // SAFETY: `ds` is active, `g` is an active g node of it, and `data` is a 184-byte `DCM_bs_data` whose
            // arrays live in `arrays` during the call.
            unsafe { function(ds, g, (&raw mut data).cast()) }
        });
        // The lifetime rule of the arrays: the library must not read them after the call.
        arrays.poison();
        self.finish_return(Some(int(status.0)), vec![Value::Int(data.bad_mask.into())]);
    }

    /// Call the add function of a pattern, relative transform, or copy node, and return its g node. Return `None`, and
    /// record the cause, if a geometry of the node is not in the system.
    fn add_pattern(&self, id: u32, pattern: &Pattern) -> Option<*mut ffi::g_node> {
        let api = self.api;
        let ds = self.ds;
        let app = app_pointer(id);
        let mut g = Vec::with_capacity(pattern.geometry.len());
        for gid in &pattern.geometry {
            g.push(self.g_node(*gid, "add")?);
        }
        let mut args = vec![Value::App(id)];
        args.extend(g.iter().map(|node| pointer_value(node.cast())));
        let node = match (pattern.kind, g.as_slice()) {
            (PatternKind::Pattern, &[g1]) => self.call("DCM_add_pattern", args, || {
                // SAFETY: `ds` is active, and `g1` is an active g node of it.
                unsafe { (api.add_pattern)(ds, app, g1) }
            }),
            (PatternKind::Pattern2d, &[g1, g2]) => self.call("DCM_add_pattern_2d", args, || {
                // SAFETY: `ds` is active, and `g1` and `g2` are active g nodes of it.
                unsafe { (api.add_pattern_2d)(ds, app, g1, g2) }
            }),
            (PatternKind::RelativeTransform, &[]) => self.call("DCM_add_relative_transform", args, || {
                // SAFETY: `ds` is active, and the application pointer is opaque to the library.
                unsafe { (api.add_relative_transform)(ds, app) }
            }),
            (PatternKind::Copy, &[g1]) => self.call("DCM_add_copy_g", args, || {
                // SAFETY: `ds` is active, and `g1` is an active g node of it.
                unsafe { (api.add_copy_g)(ds, app, g1) }
            }),
            _ => return None,
        };
        Some(node)
    }

    /// Call `DCM_add_dp(ds, app, p1, p2)` for the dimension `id` between the p nodes `pair`, and return the d node.
    /// A null p node also goes to the library: the manager (0x68ef00) gives null for it, with no other step. Return
    /// `None`, and record the cause, if a p node is not in the system.
    fn add_dp(&self, id: u32, pair: [u32; 2]) -> Option<*mut ffi::d_node> {
        let api = self.api;
        let ds = self.ds;
        let app = app_pointer(id);
        let mut p = [std::ptr::null_mut::<ffi::p_node>(); 2];
        for (slot, pid) in p.iter_mut().zip(pair) {
            let Some(NodePtr::P(node)) = self.nodes.get(&pid).copied() else {
                not_done("add", format!("the node {pid} is not in the system"));
                return None;
            };
            *slot = node;
        }
        let [p1, p2] = p;
        let args = vec![Value::App(id), pointer_value(p1.cast()), pointer_value(p2.cast())];
        Some(self.call("DCM_add_dp", args, || {
            // SAFETY: `ds` is active, and `p1` and `p2` are null or active p nodes of it.
            unsafe { (api.add_dp)(ds, app, p1, p2) }
        }))
    }

    /// Return the active node of the library for the scenario id `id`, or record why the runner does not do the step.
    fn live(&self, id: u32, op: &str) -> Option<NodePtr> {
        match self.nodes.get(&id).copied() {
            Some(node) if !node.raw().is_null() => Some(node),
            Some(_) => {
                not_done(op, format!("the library gave a null node for {id}"));
                None
            }
            None => {
                not_done(op, format!("the node {id} is not in the system"));
                None
            }
        }
    }

    /// Add a term to its equation: `DCM_add_v_to_e`, `DCM_add_g_to_e`, or `DCM_add_p_to_e` with the application
    /// pointer of the term (refer to [`Term::pointer`]).
    fn add_term(&self, term: &Term) {
        let api = self.api;
        let ds = self.ds;
        let app = app_pointer(term.pointer);
        let Some(NodePtr::E(e)) = self.live(term.equation, "add") else {
            return;
        };
        let args = |node: *mut c_void| vec![Value::App(term.pointer), pointer_value(e.cast()), pointer_value(node)];
        let result = match self.live(term.node, "add") {
            Some(NodePtr::V(v)) => self.call("DCM_add_v_to_e", args(v.cast()), || {
                // SAFETY: `ds` is active, and `e` and `v` are active nodes of it.
                unsafe { (api.add_v_to_e)(ds, app, e, v) }
            }),
            Some(NodePtr::G(g)) => self.call("DCM_add_g_to_e", args(g.cast()), || {
                // SAFETY: `ds` is active, and `e` and `g` are active nodes of it.
                unsafe { (api.add_g_to_e)(ds, app, e, g) }
            }),
            Some(NodePtr::P(p)) => self.call("DCM_add_p_to_e", args(p.cast()), || {
                // SAFETY: `ds` is active, and `e` and `p` are active nodes of it.
                unsafe { (api.add_p_to_e)(ds, app, e, p) }
            }),
            _ => return,
        };
        self.finish_return(Some(int(result)), Vec::new());
    }

    /// Erase the node `id`. Then forget each node that the library erased: the node and its dependent nodes.
    fn erase(&mut self, id: u32) {
        let api = self.api;
        let ds = self.ds;
        let Some(node) = self.nodes.get(&id).copied() else {
            not_done("erase", format!("the node {id} is not in the system"));
            return;
        };
        let start = with_session(|session| session.entries.len()).unwrap_or_default();
        match node {
            NodePtr::G(g) => self.void_call("DCM_erase_g", vec![pointer_value(g.cast())], || {
                // SAFETY: `ds` is active, and `g` is an active g node of it. The runner forgets it after the call.
                unsafe { (api.erase_g)(ds, g) }
            }),
            NodePtr::D(d) => self.void_call("DCM_erase_d", vec![pointer_value(d.cast())], || {
                // SAFETY: `ds` is active, and `d` is an active d node of it. The runner forgets it after the call.
                unsafe { (api.erase_d)(ds, d) }
            }),
            NodePtr::R(r) => self.void_call("DCM_erase_r", vec![pointer_value(r.cast())], || {
                // SAFETY: `ds` is active, and `r` is an active r node of it. The runner forgets it after the call.
                unsafe { (api.erase_r)(ds, r) }
            }),
            NodePtr::V(v) => self.void_call("DCM_erase_v", vec![pointer_value(v.cast())], || {
                // SAFETY: `ds` is active, and `v` is an active v node of it. The runner forgets it after the call.
                unsafe { (api.erase_v)(ds, v) }
            }),
            NodePtr::E(e) => self.void_call("DCM_erase_e", vec![pointer_value(e.cast())], || {
                // SAFETY: `ds` is active, and `e` is an active e node of it. The runner forgets it after the call.
                unsafe { (api.erase_e)(ds, e) }
            }),
            NodePtr::P(p) => self.void_call("DCM_erase_p", vec![pointer_value(p.cast())], || {
                // SAFETY: `ds` is active, and `p` is an active p node of it. The runner forgets it after the call.
                unsafe { (api.erase_p)(ds, p) }
            }),
        }
        let erased: Vec<u32> = with_session(|session| {
            session.entries[start..]
                .iter()
                .filter_map(|entry| match entry {
                    Entry::Callback { name, args, .. } if name == "erased_node" => match args.get(2) {
                        Some(Value::App(erased)) => Some(*erased),
                        _ => None,
                    },
                    _ => None,
                })
                .collect()
        })
        .unwrap_or_default();
        self.nodes.remove(&id);
        for erased in &erased {
            self.nodes.remove(erased);
        }
        with_session(|session| {
            if let Some(reader) = session.values.as_mut() {
                reader.nodes.remove(&id);
                for erased in &erased {
                    reader.nodes.remove(erased);
                }
            }
            if let Some(conics) = session.conics.as_mut() {
                conics.nodes.remove(&id);
                for erased in &erased {
                    conics.nodes.remove(erased);
                }
            }
        });
    }

    /// The step `erase_all`: `DCM_erase_all`, then the runner forgets each node.
    fn erase_all(&mut self) {
        let (api, ds) = (self.api, self.ds);
        // SAFETY: `ds` is active. The runner forgets each node after the call.
        self.void_call("DCM_erase_all", Vec::new(), || unsafe { (api.erase_all)(ds) });
        self.nodes.clear();
        with_session(|session| {
            if let Some(reader) = session.values.as_mut() {
                reader.nodes.clear();
            }
        });
    }

    /// Ask the status of the node `id`. A node whose add gave null gets no call: the original crashes in
    /// `DCM2_idim_sys_manager::status` for a null d node.
    fn status(&self, id: u32) {
        let api = self.api;
        let ds = self.ds;
        match self.nodes.get(&id).copied() {
            Some(NodePtr::G(g)) if !g.is_null() => self.int_call("DCM_status_g", vec![pointer_value(g.cast())], || {
                // SAFETY: `ds` is active, and `g` is an active g node of it.
                unsafe { (api.status_g)(ds, g).0 }
            }),
            Some(NodePtr::D(d)) if !d.is_null() => self.int_call("DCM_status_d", vec![pointer_value(d.cast())], || {
                // SAFETY: `ds` is active, and `d` is an active d node of it.
                unsafe { (api.status_d)(ds, d).0 }
            }),
            Some(NodePtr::R(r)) if !r.is_null() => self.int_call("DCM_status_r", vec![pointer_value(r.cast())], || {
                // SAFETY: `ds` is active, and `r` is an active r node of it.
                unsafe { (api.status_r)(ds, r).0 }
            }),
            Some(NodePtr::V(v)) if !v.is_null() => self.int_call("DCM_status_v", vec![pointer_value(v.cast())], || {
                // SAFETY: `ds` is active, and `v` is an active v node of it.
                unsafe { (api.status_v)(ds, v).0 }
            }),
            Some(NodePtr::E(e)) if !e.is_null() => self.int_call("DCM_status_e", vec![pointer_value(e.cast())], || {
                // SAFETY: `ds` is active, and `e` is an active e node of it.
                unsafe { (api.status_e)(ds, e).0 }
            }),
            Some(NodePtr::P(p)) if !p.is_null() => self.int_call("DCM_status_p", vec![pointer_value(p.cast())], || {
                // SAFETY: `ds` is active, and `p` is an active p node of it.
                unsafe { (api.status_p)(ds, p).0 }
            }),
            Some(_) => not_done("status", format!("the library gave a null node for {id}")),
            None => not_done("status", format!("the node {id} is not in the system")),
        }
    }

    /// Call `DCM_dynamic_evaluateg` with the drags.
    fn drag(&mut self, drags: &[Drag], option: &EnumValue, mode: &EnumValue) -> Result<(), Error> {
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
        let count =
            c_int::try_from(drags.len()).map_err(|_| Error::new("the number of drags is too large for a C int"))?;
        let mut outcome = ffi::DCM_dragging_result(-1);
        let mut args = vec![int(count)];
        args.extend(nodes.iter().map(|node| pointer_value(node.cast())));
        args.extend(matrices.iter().map(|m| Value::doubles(m.as_flattened())));
        args.push(Value::doubles(&values));
        args.extend(kinds.iter().map(|kind| int(kind.0)));
        args.push(int(option));
        args.push(int(mode));
        let result = self.call("DCM_dynamic_evaluateg", args, || {
            // SAFETY: `ds` is active. Each array has `count` elements, each matrix pointer points to the three
            // rows of an active matrix, and `outcome` is one writable value.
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

/// The steps of the accessors: `application_pointer`, `change_pointer`, and `last_evaluation_type`.
impl Play<'_> {
    /// Return the live node of an id, or record why the runner does not do the step. The port runner writes the same
    /// texts.
    fn live_node(&self, id: u32, op: &str) -> Option<NodePtr> {
        match self.nodes.get(&id).copied() {
            Some(node) if !node.raw().is_null() => Some(node),
            Some(_) => {
                not_done(op, format!("the library gave a null node for {id}"));
                None
            }
            None => {
                not_done(op, format!("the node {id} is not in the system"));
                None
            }
        }
    }

    /// The step `application_pointer`: `DCM_application_*_pointer` by the kind of the node.
    fn application_pointer(&self, id: u32) {
        let Some(node) = self.live_node(id, "application_pointer") else {
            return;
        };
        let (api, ds) = (self.api, self.ds);
        let (name, run): (&str, Box<dyn FnOnce() -> *mut c_void>) = match node {
            // SAFETY (each closure): `ds` is active, and the node is an active node of it of the kind of the function.
            NodePtr::G(g) => (
                "DCM_application_g_pointer",
                Box::new(move || unsafe { (api.application_g_pointer)(ds, g) }),
            ),
            NodePtr::D(d) => (
                "DCM_application_d_pointer",
                Box::new(move || unsafe { (api.application_d_pointer)(ds, d) }),
            ),
            NodePtr::R(r) => (
                "DCM_application_r_pointer",
                Box::new(move || unsafe { (api.application_r_pointer)(ds, r) }),
            ),
            NodePtr::V(v) => (
                "DCM_application_v_pointer",
                Box::new(move || unsafe { (api.application_v_pointer)(ds, v) }),
            ),
            NodePtr::E(e) => (
                "DCM_application_e_pointer",
                Box::new(move || unsafe { (api.application_e_pointer)(ds, e) }),
            ),
            NodePtr::P(p) => (
                "DCM_application_p_pointer",
                Box::new(move || unsafe { (api.application_p_pointer)(ds, p) }),
            ),
        };
        let pointer = self.call(name, vec![pointer_value(node.raw())], run);
        self.finish_return(Some(pointer_value(pointer)), Vec::new());
    }

    /// The step `change_pointer`: `DCM_change_*_pointer` by the kind of the node, with the application pointer of the
    /// id `app`.
    fn change_pointer(&self, id: u32, app: u32) {
        let Some(node) = self.live_node(id, "change_pointer") else {
            return;
        };
        let (api, ds, to) = (self.api, self.ds, app_pointer(app));
        let (name, run): (&str, Box<dyn FnOnce()>) = match node {
            // SAFETY (each closure): `ds` is active, and the node is an active node of it of the kind of the function.
            // The scenario changes the pointer back before a callback of the node.
            NodePtr::G(g) => (
                "DCM_change_g_pointer",
                Box::new(move || unsafe { (api.change_g_pointer)(ds, g, to) }),
            ),
            NodePtr::D(d) => (
                "DCM_change_d_pointer",
                Box::new(move || unsafe { (api.change_d_pointer)(ds, d, to) }),
            ),
            NodePtr::R(r) => (
                "DCM_change_r_pointer",
                Box::new(move || unsafe { (api.change_r_pointer)(ds, r, to) }),
            ),
            NodePtr::V(v) => (
                "DCM_change_v_pointer",
                Box::new(move || unsafe { (api.change_v_pointer)(ds, v, to) }),
            ),
            NodePtr::E(e) => (
                "DCM_change_e_pointer",
                Box::new(move || unsafe { (api.change_e_pointer)(ds, e, to) }),
            ),
            NodePtr::P(p) => (
                "DCM_change_p_pointer",
                Box::new(move || unsafe { (api.change_p_pointer)(ds, p, to) }),
            ),
        };
        self.void_call(name, vec![pointer_value(node.raw()), Value::App(app)], run);
    }

    /// The step `last_evaluation_type`: `DCM_last_evaluation_type`, or `DCM_last_evaluation_type_*` by the kind of the
    /// node.
    fn last_evaluation_type(&self, id: Option<u32>) {
        let (api, ds) = (self.api, self.ds);
        let Some(id) = id else {
            // SAFETY: `ds` is active.
            self.int_call("DCM_last_evaluation_type", Vec::new(), || unsafe {
                (api.last_evaluation_type)(ds).0
            });
            return;
        };
        let Some(node) = self.live_node(id, "last_evaluation_type") else {
            return;
        };
        let (name, run): (&str, Box<dyn FnOnce() -> c_int>) = match node {
            // SAFETY (each closure): `ds` is active, and the node is an active node of it of the kind of the function.
            NodePtr::G(g) => (
                "DCM_last_evaluation_type_g",
                Box::new(move || unsafe { (api.last_evaluation_type_g)(ds, g).0 }),
            ),
            NodePtr::D(d) => (
                "DCM_last_evaluation_type_d",
                Box::new(move || unsafe { (api.last_evaluation_type_d)(ds, d).0 }),
            ),
            NodePtr::R(r) => (
                "DCM_last_evaluation_type_r",
                Box::new(move || unsafe { (api.last_evaluation_type_r)(ds, r).0 }),
            ),
            NodePtr::V(v) => (
                "DCM_last_evaluation_type_v",
                Box::new(move || unsafe { (api.last_evaluation_type_v)(ds, v).0 }),
            ),
            NodePtr::E(e) => (
                "DCM_last_evaluation_type_e",
                Box::new(move || unsafe { (api.last_evaluation_type_e)(ds, e).0 }),
            ),
            NodePtr::P(p) => (
                "DCM_last_evaluation_type_p",
                Box::new(move || unsafe { (api.last_evaluation_type_p)(ds, p).0 }),
            ),
        };
        self.int_call(name, vec![pointer_value(node.raw())], run);
    }

    /// The step `get_version`: `DCM_get_version`. The struct holds −1 at the start.
    fn get_version(&self) {
        let (api, ds) = (self.api, self.ds);
        let mut info = version_info([-1; 3]);
        // SAFETY: `ds` is active, and `info` is one writable struct.
        self.call("DCM_get_version", Vec::new(), || unsafe {
            (api.get_version)(ds, &raw mut info)
        });
        self.finish_return(None, version_values(&info));
    }

    /// The step `behaviour_version`: `DCM_get_behaviour_version`. The struct holds −1 at the start.
    fn behaviour_version(&self) {
        let (api, ds) = (self.api, self.ds);
        let mut info = version_info([-1; 3]);
        // SAFETY: `ds` is active, and `info` is one writable struct.
        let result = self.call("DCM_get_behaviour_version", Vec::new(), || unsafe {
            (api.get_behaviour_version)(ds, &raw mut info)
        });
        self.finish_return(Some(int(result.0)), version_values(&info));
    }

    /// The step `all_behaviour_versions`: `DCM_get_all_behaviour_versions` with a buffer of [`VERSION_BUFFER`]
    /// versions, each −1 at the start.
    fn all_behaviour_versions(&self, n: c_int) {
        let (api, ds) = (self.api, self.ds);
        let mut buffer = [version_info([-1; 3]); VERSION_BUFFER];
        // SAFETY: `ds` is active, and the buffer has room for the versions that the library copies: `n` is
        // `VERSION_BUFFER` or less (`validate_steps`), and a negative `n` copies all the versions, one in 78.3.0.
        let result = self.call("DCM_get_all_behaviour_versions", vec![int(n)], || unsafe {
            (api.get_all_behaviour_versions)(ds, n, buffer.as_mut_ptr())
        });
        self.finish_return(Some(int(result)), buffer.iter().flat_map(version_values).collect());
    }
}

/// One walk `DCM_get_X_of_Y` of the table: a function with a count n, or a function with no count.
#[derive(Clone, Copy)]
enum WalkFn {
    /// `DCM_get_X_of_Y(ds, node, n, nodes, app_ptrs)`
    Counted(unsafe extern "C" fn(*mut ffi::dimension_system, *mut c_void, c_int, Nodes, Nodes) -> c_int),
    /// `DCM_get_X_of_Y(ds, node, nodes, app_ptrs)`
    Single(unsafe extern "C" fn(*mut ffi::dimension_system, *mut c_void, Nodes, Nodes) -> c_int),
}

/// The 20 walks of the C interface: the letter X of the result, the letter Y of the node, and `true` for a function
/// with a count n. The port runner uses the same list.
pub(crate) const WALKS: [(char, char, bool); 20] = [
    ('d', 'g', true),
    ('d', 'p', true),
    ('d', 'v', true),
    ('e', 'g', true),
    ('e', 'p', true),
    ('e', 'v', true),
    ('g', 'd', true),
    ('g', 'e', true),
    ('g', 'g', true),
    ('g', 'p', false),
    ('g', 'r', false),
    ('p', 'd', true),
    ('p', 'e', true),
    ('p', 'g', true),
    ('r', 'g', true),
    ('r', 'v', false),
    ('s', 'g', false),
    ('v', 'd', false),
    ('v', 'e', true),
    ('v', 'r', false),
];

/// Return the walk of the table for the letters `to` and `from`, or `None` if the library has no such function.
fn walk_function(api: &DcmApi, to: char, from: char) -> Option<WalkFn> {
    use WalkFn::{Counted, Single};
    Some(match (to, from) {
        ('d', 'g') => Counted(api.get_d_of_g),
        ('d', 'p') => Counted(api.get_d_of_p),
        ('d', 'v') => Counted(api.get_d_of_v),
        ('e', 'g') => Counted(api.get_e_of_g),
        ('e', 'p') => Counted(api.get_e_of_p),
        ('e', 'v') => Counted(api.get_e_of_v),
        ('g', 'd') => Counted(api.get_g_of_d),
        ('g', 'e') => Counted(api.get_g_of_e),
        ('g', 'g') => Counted(api.get_g_of_g),
        ('g', 'p') => Single(api.get_g_of_p),
        ('g', 'r') => Single(api.get_g_of_r),
        ('p', 'd') => Counted(api.get_p_of_d),
        ('p', 'e') => Counted(api.get_p_of_e),
        ('p', 'g') => Counted(api.get_p_of_g),
        ('r', 'g') => Counted(api.get_r_of_g),
        ('r', 'v') => Single(api.get_r_of_v),
        ('s', 'g') => Single(api.get_s_of_g),
        ('v', 'd') => Single(api.get_v_of_d),
        ('v', 'e') => Counted(api.get_v_of_e),
        ('v', 'r') => Single(api.get_v_of_r),
        _ => return None,
    })
}

/// Return the letter of the kind of a node in the names of the C functions, for example `g` in `DCM_get_d_of_g`.
const fn node_letter(node: NodePtr) -> char {
    match node {
        NodePtr::G(_) => 'g',
        NodePtr::D(_) => 'd',
        NodePtr::R(_) => 'r',
        NodePtr::V(_) => 'v',
        NodePtr::E(_) => 'e',
        NodePtr::P(_) => 'p',
    }
}

/// The step `get_nodes`.
impl Play<'_> {
    /// The step `get_nodes`: `DCM_get_<to>_of_<kind of the node>` with two buffers of [`WALK_BUFFER`] null entries.
    /// `arrays` gives `false` for a null array: the nodes first, then the application pointers. The log gives the
    /// call arguments (the node, the count of a counted function, and the two flags), the result, and all the entries
    /// of the two buffers.
    fn get_nodes(&self, id: u32, to: char, n: c_int, arrays: [bool; 2]) {
        let Some(node) = self.live_node(id, "get_nodes") else {
            return;
        };
        let from = node_letter(node);
        let Some(walk) = walk_function(self.api, to, from) else {
            not_done(
                "get_nodes",
                format!("the library has no function DCM_get_{to}_of_{from}"),
            );
            return;
        };
        let mut buffers = [[std::ptr::null_mut::<c_void>(); WALK_BUFFER]; 2];
        let [node_array, app_array] = [0, 1].map(|index| {
            if arrays[index] {
                buffers[index].as_mut_ptr()
            } else {
                std::ptr::null_mut()
            }
        });
        let mut args = vec![pointer_value(node.raw())];
        if matches!(walk, WalkFn::Counted(_)) {
            args.push(int(n));
        }
        args.extend(arrays.map(|array| int(array.into())));
        let ds = self.ds;
        let result = self.call(&format!("DCM_get_{to}_of_{from}"), args, || match walk {
            // SAFETY: `ds` is active, the node is an active node of it of the kind of the function, and each array is
            // null or has room for WALK_BUFFER entries: n is WALK_BUFFER or less (`validate_steps`), and a function
            // with no count writes one entry.
            WalkFn::Counted(f) => unsafe { f(ds, node.raw(), n, node_array, app_array) },
            // SAFETY: as above.
            WalkFn::Single(f) => unsafe { f(ds, node.raw(), node_array, app_array) },
        });
        let out = buffers
            .iter()
            .flatten()
            .map(|pointer| pointer_value(*pointer))
            .collect();
        self.finish_return(Some(int(result)), out);
    }

    /// The step `set_label`: `DCM_set_<kind>_label` with the text, or with a null text. The log gives the node and the
    /// text (null for a null text).
    ///
    /// # Errors
    ///
    /// If the text has a zero byte: a C string cannot hold it.
    fn set_label(&self, id: u32, text: Option<&str>) -> Result<(), Error> {
        let Some(node) = self.live_node(id, "set_label") else {
            return Ok(());
        };
        let text = text
            .map(std::ffi::CString::new)
            .transpose()
            .map_err(|error| Error::new(format!("the label of the node {id} has a zero byte: {error}")))?;
        let api = self.api;
        let function = match node {
            NodePtr::G(_) => api.set_g_label,
            NodePtr::D(_) => api.set_d_label,
            NodePtr::R(_) => api.set_r_label,
            NodePtr::V(_) => api.set_v_label,
            NodePtr::E(_) => api.set_e_label,
            NodePtr::P(_) => api.set_p_label,
        };
        let argument = text
            .as_ref()
            .map_or(Value::Null, |text| Value::Text(text.to_string_lossy().into_owned()));
        let pointer = text.as_ref().map_or(std::ptr::null(), |text| text.as_ptr());
        let name = format!("DCM_set_{}_label", node_letter(node));
        let ds = self.ds;
        // SAFETY: `ds` is active, the node is an active node of it of the kind of the function, and the text is null or
        // a C string that lives until the end of the call.
        self.void_call(&name, vec![pointer_value(node.raw()), argument], || unsafe {
            function(ds, node.raw(), pointer);
        });
        Ok(())
    }

    /// The step `reset_node`: `DCM_reset_<kind>` of the node.
    fn reset_node(&self, id: u32) {
        let Some(node) = self.live_node(id, "reset_node") else {
            return;
        };
        let api = self.api;
        let function = match node {
            NodePtr::G(_) => api.reset_g,
            NodePtr::D(_) => api.reset_d,
            NodePtr::R(_) => api.reset_r,
            NodePtr::V(_) => api.reset_v,
            NodePtr::E(_) => api.reset_e,
            NodePtr::P(_) => api.reset_p,
        };
        let name = format!("DCM_reset_{}", node_letter(node));
        let ds = self.ds;
        // SAFETY: `ds` is active, and the node is an active node of it of the kind of the function.
        self.void_call(&name, vec![pointer_value(node.raw())], || unsafe {
            function(ds, node.raw());
        });
    }

    /// The step `list_nodes`: `DCM_list_<kind>_nodes` with buffers of [`WALK_BUFFER`] null entries. `arrays` gives
    /// `false` for a null array: the nodes, the variables, and the application pointers. Only the lists of the d
    /// nodes and the r nodes have the array of the variables. The log gives the call arguments (the count and the
    /// flags of the arrays of the function), the result, and all the entries of the buffers of the function.
    fn list_nodes(&self, kind: char, n: c_int, arrays: [bool; 3]) {
        let api = self.api;
        let (plain, with_variables) = match kind {
            'g' => (Some(api.list_g_nodes), None),
            'e' => (Some(api.list_e_nodes), None),
            'v' => (Some(api.list_v_nodes), None),
            'p' => (Some(api.list_p_nodes), None),
            'd' => (None, Some(api.list_d_nodes)),
            'r' => (None, Some(api.list_r_nodes)),
            _ => {
                not_done(
                    "list_nodes",
                    format!("the library has no function DCM_list_{kind}_nodes"),
                );
                return;
            }
        };
        let mut buffers = [[std::ptr::null_mut::<c_void>(); WALK_BUFFER]; 3];
        let [node_array, variable_array, app_array] = [0, 1, 2].map(|index| {
            if arrays[index] {
                buffers[index].as_mut_ptr()
            } else {
                std::ptr::null_mut()
            }
        });
        let mut args = vec![int(n), int(arrays[0].into())];
        if with_variables.is_some() {
            args.push(int(arrays[1].into()));
        }
        args.push(int(arrays[2].into()));
        let ds = self.ds;
        let result = self.call(&format!("DCM_list_{kind}_nodes"), args, || {
            match (plain, with_variables) {
                // SAFETY: `ds` is active, and each array is null or has room for WALK_BUFFER entries: n is WALK_BUFFER or
                // less (`validate_steps`).
                (Some(f), _) => unsafe { f(n, ds, node_array, app_array) },
                // SAFETY: as above.
                (None, Some(f)) => unsafe { f(n, ds, node_array, variable_array, app_array) },
                (None, None) => unreachable!("each kind has one function"),
            }
        });
        let used: &[usize] = if with_variables.is_some() { &[0, 1, 2] } else { &[0, 2] };
        let out = (used.iter())
            .flat_map(|&index| buffers[index])
            .map(|pointer| pointer_value(pointer))
            .collect();
        self.finish_return(Some(int(result)), out);
    }

    /// The step `list_singular`: `DCM_list_singular_<kind>_nodes` with the count [`OUT_SENTINEL`] and two buffers of
    /// [`WALK_BUFFER`] null entries. `arrays` gives `false` for a null array: the nodes, then the application
    /// pointers. The log gives the status, then the count and all the entries of the two buffers.
    fn list_singular(&self, kind: char, n: c_int, arrays: [bool; 2]) {
        let api = self.api;
        let function = match kind {
            'd' => api.list_singular_d_nodes,
            'r' => api.list_singular_r_nodes,
            'e' => api.list_singular_e_nodes,
            _ => {
                not_done(
                    "list_singular",
                    format!("the library has no function DCM_list_singular_{kind}_nodes"),
                );
                return;
            }
        };
        let mut buffers = [[std::ptr::null_mut::<c_void>(); WALK_BUFFER]; 2];
        let [node_array, app_array] = [0, 1].map(|index| {
            if arrays[index] {
                buffers[index].as_mut_ptr()
            } else {
                std::ptr::null_mut()
            }
        });
        let mut count: c_int = OUT_SENTINEL;
        let args = vec![int(n), int(arrays[0].into()), int(arrays[1].into())];
        let ds = self.ds;
        let result = self.call(&format!("DCM_list_singular_{kind}_nodes"), args, || {
            // SAFETY: `ds` is active, `count` is one writable `int`, and each array is null or has room for
            // WALK_BUFFER entries: n is WALK_BUFFER or less (`validate_steps`).
            unsafe { function(&raw mut count, n, ds, node_array, app_array) }
        });
        let mut out = vec![int(count)];
        out.extend(buffers.iter().flatten().map(|&pointer| pointer_value(pointer)));
        self.finish_return(Some(int(result.0)), out);
    }

    /// The step `measured_value`: `DCM_measured_value`, or `DCM_enquire_winding_angle` if `winding` is true, of the d
    /// node `id` or of a null node. The value starts at [`OUT_SENTINEL`].
    fn measured_value(&self, id: Option<u32>, winding: bool) {
        let node = match id {
            None => std::ptr::null_mut(),
            Some(id) => match self.live_node(id, "measured_value") {
                Some(NodePtr::D(d)) => d,
                Some(_) => {
                    not_done("measured_value", format!("the node {id} is not a d node"));
                    return;
                }
                None => return,
            },
        };
        let (api, ds) = (self.api, self.ds);
        let mut value = f64::from(OUT_SENTINEL);
        let name = if winding {
            "DCM_enquire_winding_angle"
        } else {
            "DCM_measured_value"
        };
        let result = self.call(name, vec![pointer_value(node.cast())], || {
            if winding {
                // SAFETY: `ds` is active, the node is null or an active d node of it, and `value` is one writable
                // double.
                unsafe { (api.enquire_winding_angle)(ds, node, &raw mut value) }
            } else {
                // SAFETY: as above.
                unsafe { (api.measured_value)(ds, node, &raw mut value).0 }
            }
        });
        self.finish_return(Some(int(result)), vec![Value::F64(value.into())]);
    }

    /// The step `satisfied`: `DCM_<kind>_satisfied` of the node `id` by its kind, or `DCM_model_satisfied` with no
    /// node.
    fn satisfied(&self, id: Option<u32>, linear: f64, size: f64, all: bool) {
        let (api, ds) = (self.api, self.ds);
        let values = [Value::F64(linear.into()), Value::F64(size.into())];
        let Some(id) = id else {
            let args = [vec![int(all.into())], values.to_vec()].concat();
            // SAFETY: `ds` is active.
            self.int_call("DCM_model_satisfied", args, || unsafe {
                (api.model_satisfied)(ds, all.into(), linear, size).0
            });
            return;
        };
        let Some(node) = self.live_node(id, "satisfied") else {
            return;
        };
        if !matches!(node, NodePtr::D(_) | NodePtr::R(_) | NodePtr::E(_)) {
            not_done(
                "satisfied",
                format!("the node {id} is not a d node, an r node, or an e node"),
            );
            return;
        }
        let name = format!("DCM_{}_satisfied", node_letter(node));
        let args = [vec![pointer_value(node.raw())], values.to_vec()].concat();
        let result = self.call(&name, args, || match node {
            // SAFETY: `ds` is active, and the node is an active d node of it.
            NodePtr::D(d) => unsafe { (api.d_satisfied)(ds, d, linear, size) },
            // SAFETY: as above, for an r node.
            NodePtr::R(r) => unsafe { (api.r_satisfied)(ds, r, linear, size) },
            // SAFETY: as above, for an e node.
            NodePtr::E(e) => unsafe { (api.e_satisfied)(ds, e, linear, size) },
            _ => unreachable!("the test before the call accepts only these kinds"),
        });
        self.finish_return(Some(int(result.0)), Vec::new());
    }

    /// The step `underdefined_status`: `DCM_underdefined_status` of the g node or the variable `id`, or of a null
    /// node.
    fn underdefined_status(&self, id: Option<u32>) {
        let node: *mut ffi::g_node = match id {
            None => std::ptr::null_mut(),
            Some(id) => match self.live_node(id, "underdefined_status") {
                Some(NodePtr::G(g)) => g,
                Some(NodePtr::V(v)) => v.cast(),
                Some(_) => {
                    not_done(
                        "underdefined_status",
                        format!("the node {id} is not a g node or a variable"),
                    );
                    return;
                }
                None => return,
            },
        };
        let (api, ds) = (self.api, self.ds);
        // SAFETY: `ds` is active, and the node is null or an active g node or variable of it.
        self.int_call("DCM_underdefined_status", vec![pointer_value(node.cast())], || unsafe {
            (api.underdefined_status)(ds, node)
        });
    }
}

/// Return the C struct of a version.
const fn version_info(version: [c_int; 3]) -> ffi::DCM_version_info {
    ffi::DCM_version_info {
        major: version[0],
        minor: version[1],
        patch: version[2],
    }
}

/// Return the three log values of a version: the major, minor, and patch values.
pub(crate) fn version_values(info: &ffi::DCM_version_info) -> Vec<Value> {
    [info.major, info.minor, info.patch].map(int).to_vec()
}
