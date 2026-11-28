//! The callbacks of the test application for the conics, the splines, the variables, the inequalities, the scaling, and
//! the other optional fields (tasks CB.C1 thru CB.X6).
//!
//! Each callback records its entry with [`super::callback`], as the other callbacks of [`super`] do. Each one is
//! optional: a scenario lists it in `callbacks`. A callback with a default function in the original gives the answer
//! of that default when the scenario gives no answer. The address of each default is in the documentation of the
//! callback.
//!
//! `run_multiple_tasks` is different: it calls `DCM_run_single_task` of the library for each task. The library calls
//! other callbacks during a task, thus the callback records its entry first and then releases the session (refer to
//! [`run_multiple_tasks`]).

use std::cell::Cell;
use std::collections::HashMap;
use std::ffi::{c_int, c_uint, c_void};

use dcm_types::ffi;

use super::{Record, app, callback, pointer_only, query, value_output, with_session, write_out};
use crate::curves::ConicData;
use crate::log::{Entry, Value};
use crate::model::app_id;
use crate::scenario::TaskOrder;

/// The type of `DCM_run_single_task`.
type RunSingleTask = unsafe extern "C" fn(*mut ffi::dimension_system, *mut c_void, c_int) -> ffi::DCM_task_outcome;

/// The function `DCM_run_single_task` of the library of a run, and the system of the run.
#[derive(Clone, Copy, Debug)]
pub(crate) struct TaskRunner {
    /// `DCM_run_single_task` of the library of the run
    pub(crate) run: RunSingleTask,
    /// The system of the run
    pub(crate) ds: *mut ffi::dimension_system,
}

thread_local! {
    /// The task runner of the run on this thread, refer to [`start_tasks`]
    static TASKS: Cell<Option<TaskRunner>> = const { Cell::new(None) };
}

/// Remove the task runner of [`start_tasks`] at the drop.
#[derive(Debug)]
pub(crate) struct TasksGuard(());

impl Drop for TasksGuard {
    fn drop(&mut self) {
        TASKS.with(|cell| cell.set(None));
    }
}

/// Give `run_multiple_tasks` the function `DCM_run_single_task` and the system of a run on this thread, until the
/// guard drops.
pub(crate) fn start_tasks(runner: TaskRunner) -> TasksGuard {
    TASKS.with(|cell| cell.set(Some(runner)));
    TasksGuard(())
}

/// Return the log value of an unsigned mask of the library.
fn mask(value: c_uint) -> Value {
    Value::Int(value.into())
}

/// The type of `DCM_update_conic`.
type UpdateConic = unsafe extern "C" fn(
    *mut ffi::dimension_system,
    *mut ffi::g_node,
    *mut ffi::DCM_conic_data,
) -> ffi::DCM_conic_status;

/// The function `DCM_update_conic` of a run, its system, and the g node of each conic of the run. The runner removes
/// each erased node from `nodes`.
#[derive(Debug)]
pub(crate) struct ConicUpdater {
    /// `DCM_update_conic` of the library of the run
    pub(crate) update: UpdateConic,
    /// The system of the run
    pub(crate) ds: *mut ffi::dimension_system,
    /// The active g node of each conic, by scenario id
    pub(crate) nodes: HashMap<u32, *mut ffi::g_node>,
}

/// `DCM_conic_update` (field 85, method 0x545b10, default 0x541140 with no effect): record the conic and the mask of
/// the data that the library asks for.
///
/// The callback returns no value. Its answer is a call of `DCM_update_conic` in the callback:
/// `DCM2_conic_g_node_data::conic_update` (0x30e6d0) puts a descriptor of the conic at +2736 of the system, and
/// `DCM2_idimension_system::update_conic` (0x30ba60) then sends the data to `frustum_response_update_conic` (0x30b550).
/// That function accepts only the bits of the mask of the callback. With one value of the scenario for the conic, the
/// callback records its entry, releases the session, and calls `DCM_update_conic` with that rho (BEZIER_RHO), between
/// an entry `Call` and an entry `Return`. Without a value, it calls nothing, as the default.
pub(super) unsafe extern "C" fn conic_update(pointer: *mut c_void, n: c_uint) {
    let answer = callback("conic_update", None, |session| {
        let record = Record::args(vec![session.pointer(pointer), mask(n)]);
        let Some(id) = app_id(pointer) else {
            return Ok((record, None));
        };
        match session.model.values(id, "conic_update") {
            None => Ok((record, None)),
            Some(&[rho]) => {
                let updater = session.conics.as_ref().ok_or("the runner gave no DCM_update_conic")?;
                let g = *updater
                    .nodes
                    .get(&id)
                    .ok_or_else(|| format!("the conic app#{id} has no active g node"))?;
                Ok((record, Some((updater.update, updater.ds, g, rho))))
            }
            Some(other) => Err(format!(
                "conic_update needs one value (the rho), and the scenario gives {other:?}"
            )),
        }
    });
    let Some((update, ds, g, rho)) = answer else {
        return;
    };
    let mut data = ConicData::with_rho(rho);
    with_session(|session| {
        let args = vec![session.pointer(g.cast()), mask(data.mask), Value::doubles(&[rho])];
        session.push(Entry::Call {
            name: "DCM_update_conic".to_owned(),
            args,
        });
    });
    // SAFETY: the runner keeps `ds` active during the run and removes each erased conic from the updater, `g` is the
    // active g node of the conic of this callback, and `data` is a 112-byte `DCM_conic_data`. The session is not
    // borrowed, thus a callback of the update finds it.
    let status = unsafe { update(ds, g, (&raw mut data).cast()) };
    with_session(|session| {
        session.push(Entry::Return {
            name: "DCM_update_conic".to_owned(),
            out: vec![mask(data.bad_mask)],
            result: Some(Value::Int(status.0.into())),
        });
    });
}

/// `DCM_conic_changed` (field 86, method 0x54dfe0): record that the library changed a conic.
pub(super) unsafe extern "C" fn conic_changed(pointer: *mut c_void) {
    pointer_only("conic_changed", pointer);
}

/// `DCM_scaling_centre` (field 14, method `get_scaling_centre` 0x550940): give the centre of a scalable set, spline,
/// or conic, and the code `DCM_scaling_centre_return`.
///
/// The answer of the scenario for the geometry is `DCM_SCALING_CENTRE_ORIGIN` or `DCM_SCALING_CENTRE_DEFAULT`: the
/// callback writes the null geometry and gives that code. Without an answer, the callback does the same as
/// `default_scaling_centre_default` (0x540e10), which the library calls for an unregistered field with the option
/// 10210 `FSCALING_CENTRE_ORIGIN` at its default: the null geometry and `DCM_SCALING_CENTRE_DEFAULT`. The test
/// application gives no `DCM_SCALING_CENTRE_SPECIFIED`, because the library reads the written pointer as its own
/// `DCM2_g_node *` (`update_scaling_centre_cache` of a spline 0x989660 and of a conic 0x3085c0 keep it at +56).
pub(super) unsafe extern "C" fn scaling_centre(
    pointer: *mut c_void,
    centre: *mut *mut c_void,
) -> ffi::DCM_scaling_centre_return {
    let default = ffi::DCM_scaling_centre_return::DCM_SCALING_CENTRE_DEFAULT;
    callback("scaling_centre", default, |session| {
        let node = session.pointer(pointer);
        let answer = match app_id(pointer).and_then(|id| session.model.answer(id, "scaling_centre")) {
            Some(answer) => ffi::DCM_scaling_centre_return(
                answer
                    .resolve_int("DCM_scaling_centre_return")
                    .map_err(|error| error.to_string())?,
            ),
            None => default,
        };
        if answer == ffi::DCM_scaling_centre_return::DCM_SCALING_CENTRE_SPECIFIED {
            return Err(
                "the test application gives no DCM_SCALING_CENTRE_SPECIFIED: it has no g node of a centre".to_owned(),
            );
        }
        if centre.is_null() {
            return Err("the library gave a null output for the centre".to_owned());
        }
        // SAFETY: the library gives a pointer to one of its `DCM2_g_node *` variables (the signature has `void **`).
        unsafe { centre.write(std::ptr::null_mut()) };
        Ok((
            Record::args(vec![node])
                .out(vec![Value::Null])
                .result(Value::Int(answer.0.into())),
            answer,
        ))
    })
}

/// `DCM_scale_direction` (field 15, method 0x5421c0): give the scale direction of a set with one scale direction. The
/// callback writes the direction of the set of the scenario, or the zero vector, and gives 0
/// (`DCM_SCALING_DIRECTION_SPECIFIED`), as `default_scale_direction` (0x540e20) does with the zero vector.
pub(super) unsafe extern "C" fn scale_direction(
    pointer: *mut c_void,
    values: *mut f64,
) -> ffi::DCM_scaling_direction_return {
    let specified = ffi::DCM_scaling_direction_return::DCM_SCALING_DIRECTION_SPECIFIED;
    callback("scale_direction", specified, |session| {
        let node = session.pointer(pointer);
        let direction = match app_id(pointer).map(|id| session.model.shape(id)) {
            Some(Ok(crate::scenario::Shape::Set(set))) => set.direction.unwrap_or_default(),
            _ => [0.0; 2],
        };
        // SAFETY: the library gives room for two values (the default writes two).
        unsafe { write_out(values, direction)? };
        Ok((
            Record::args(vec![node])
                .out(vec![Value::doubles(&direction)])
                .result(Value::Int(specified.0.into())),
            specified,
        ))
    })
}

/// `DCM_size_start_value` (field 20, method 0x549810): give the start value of a `DCM_DISTANCE_SIZE` geometry. The
/// original has no default: `DCM2_idimension_system::add_g` (0x650250) asks `size_start_value_fn_registered` first,
/// and with no field it sends the debug message "missing frustum function" and gives a null node.
pub(super) unsafe extern "C" fn size_start_value(pointer: *mut c_void) -> f64 {
    callback("size_start_value", 0.0, |session| {
        let id = app(pointer)?;
        let crate::scenario::Shape::Size(value) = *session.model.shape(id)? else {
            return Err(format!("app#{id} is not a size, and size_start_value does not apply"));
        };
        Ok((
            Record::args(vec![Value::App(id)]).result(Value::F64(value.into())),
            value,
        ))
    })
}

/// `DCM_spline_update` (field 82, method 0x545960, default 0x540f60 with no effect): record the spline and the mask of
/// the data that the library asks for (for example 0x400, `CP_VECTORS`).
pub(super) unsafe extern "C" fn spline_update(pointer: *mut c_void, n: c_uint) {
    callback("spline_update", (), |session| {
        Ok((Record::args(vec![session.pointer(pointer), mask(n)]), ()))
    });
}

/// `DCM_spline_status` (field 84, method 0x54de00, default 0x541300 with no effect): record that a spline has a new
/// status.
pub(super) unsafe extern "C" fn spline_status(pointer: *mut c_void) {
    pointer_only("spline_status", pointer);
}

/// `DCM_variable_dist_start_sign` (field 90, method 0x546610): give the start sign of the variable of a distance. The
/// answer is the answer of the scenario, or 2 (`DCM_VDIST_KEEP`) as `default_variable_dist_start_sign` (0x5412f0).
pub(super) unsafe extern "C" fn variable_dist_start_sign(pointer: *mut c_void) -> ffi::DCM_var_dist_sign {
    let keep = ffi::DCM_var_dist_sign::DCM_VDIST_KEEP.0;
    ffi::DCM_var_dist_sign(query(
        "variable_dist_start_sign",
        "DCM_var_dist_sign",
        keep.into(),
        pointer,
    ))
}

/// `DCM_variable_angle_value` (field 92, method 0x5467d0): give the start value of the variable of an angle.
///
/// With the value of the scenario, the callback writes it and gives 1 (`DCM_VARIABLE_ANGLE_VALUE`). Without it, the
/// callback writes nothing and gives 0 (`DCM_VARIABLE_ANGLE_KEEP`), as `default_variable_angle_value` (0x540fc0).
pub(super) unsafe extern "C" fn variable_angle_value(
    pointer: *mut c_void,
    values: *mut f64,
) -> ffi::DCM_variable_angle_return {
    let keep = ffi::DCM_variable_angle_return::DCM_VARIABLE_ANGLE_KEEP;
    callback("variable_angle_value", keep, |session| {
        let node = session.pointer(pointer);
        let value = app_id(pointer).and_then(|id| session.model.values(id, "variable_angle_value"));
        match value {
            Some(&[angle]) => {
                // SAFETY: the library gives room for one value (the signature has one `double *`).
                unsafe { write_out(values, [angle])? };
                let answer = ffi::DCM_variable_angle_return::DCM_VARIABLE_ANGLE_VALUE;
                Ok((
                    Record::args(vec![node])
                        .out(vec![Value::doubles(&[angle])])
                        .result(Value::Int(answer.0.into())),
                    answer,
                ))
            }
            Some(other) => Err(format!(
                "variable_angle_value needs one value, and the scenario gives {other:?}"
            )),
            None => Ok((Record::args(vec![node]).result(Value::Int(keep.0.into())), keep)),
        }
    })
}

/// The body of the two inequality callbacks: the bound of the scenario with `DCM_TRUE`, or `DCM_FALSE` with no write.
/// The original has no default for the two fields.
fn bound(name: &'static str, values: *mut f64, pointer: *mut c_void) -> c_int {
    callback(name, 0, |session| {
        let id = app(pointer)?;
        match session.model.values(id, name) {
            Some(&[value]) => {
                // SAFETY: the library gives room for one value (the signature has one `double *`).
                unsafe { write_out(values, [value])? };
                Ok((
                    Record::args(vec![Value::App(id)])
                        .out(vec![Value::doubles(&[value])])
                        .result(Value::Int(1)),
                    1,
                ))
            }
            Some(other) => Err(format!("{name} needs one value, and the scenario gives {other:?}")),
            None => Ok((Record::args(vec![Value::App(id)]).result(Value::Int(0)), 0)),
        }
    })
}

/// `DCM_inequality_minimum` (field 100, method 0x5475a0): give the minimum of an inequality, if it has one.
pub(super) unsafe extern "C" fn inequality_minimum(values: *mut f64, pointer: *mut c_void) -> c_int {
    bound("inequality_minimum", values, pointer)
}

/// `DCM_inequality_maximum` (field 101, method 0x547780): give the maximum of an inequality, if it has one.
pub(super) unsafe extern "C" fn inequality_maximum(values: *mut f64, pointer: *mut c_void) -> c_int {
    bound("inequality_maximum", values, pointer)
}

/// `DCM_winding_angle_new_value` (field 43, method 0x550130, default 0x5411a0 with no effect): record the solved
/// value of a winding angle.
pub(super) unsafe extern "C" fn winding_angle_new_value(value: f64, pointer: *mut c_void) {
    value_output("winding_angle_new_value", value, pointer);
}

/// `DCM_equal_derivative_alignment` (field 33, method 0x547ff0): give the alignment of an equal derivative. The
/// answer is the answer of the scenario, or 2 (`DCM_ED_ALIGNMENT_CURRENT`) as `default_equal_derivative_alignment`
/// (0x5412b0).
pub(super) unsafe extern "C" fn equal_derivative_alignment(pointer: *mut c_void) -> ffi::DCM_ed_alignment {
    let current = ffi::DCM_ed_alignment::DCM_ED_ALIGNMENT_CURRENT.0;
    ffi::DCM_ed_alignment(query(
        "equal_derivative_alignment",
        "DCM_ed_alignment",
        current.into(),
        pointer,
    ))
}

/// `DCM_equal_value_dimension_type` (field 22, method 0x542d30): give the type of the value of an equal value
/// dimension. The original has no default: the answer of the scenario is necessary.
pub(super) unsafe extern "C" fn equal_value_dimension_type(pointer: *mut c_void) -> ffi::DCM_d_type {
    let fallback = ffi::DCM_d_type::DCM_DISTANCE;
    callback("equal_value_dimension_type", fallback, |session| {
        let id = app(pointer)?;
        let answer = session
            .model
            .answer(id, "equal_value_dimension_type")
            .ok_or_else(|| format!("the scenario gives no answer of equal_value_dimension_type for app#{id}"))?
            .resolve_int("DCM_d_type")
            .map_err(|error| error.to_string())?;
        Ok((
            Record::args(vec![Value::App(id)]).result(Value::Int(answer.into())),
            ffi::DCM_d_type(answer),
        ))
    })
}

/// `DCM_equal_distance_half_space` (field 41, method 0x549520): give the half spaces of an equal distance.
///
/// As the default of the library (`default_half_space`), the callback does not change the two outputs. The log
/// records the values that the outputs hold, as `dimension_half_space` of [`super`] does.
pub(super) unsafe extern "C" fn equal_distance_half_space(
    pointer1: *mut c_void,
    pointer2: *mut c_void,
    pointer3: *mut c_void,
    half_space1: *mut ffi::DCM_half_space,
    half_space2: *mut ffi::DCM_half_space,
) {
    callback("equal_distance_half_space", (), |session| {
        let args = vec![
            session.pointer(pointer1),
            session.pointer(pointer2),
            session.pointer(pointer3),
        ];
        let read = |h: *mut ffi::DCM_half_space| {
            if h.is_null() {
                Value::Null
            } else {
                // SAFETY: the library gives a pointer to one of its `DCM_half_space` variables, or null.
                Value::Int(unsafe { h.read() }.0.into())
            }
        };
        Ok((Record::args(args).out(vec![read(half_space1), read(half_space2)]), ()))
    });
}

/// `DCM_resolve_zero_diamond` (field 32, method 0x547d90): give the resolution of a zero diamond of four geometries.
///
/// The answer is the answer of the scenario for the first geometry, or 0 (`DCM_ZD_DEFAULT`) as
/// `default_resolve_zero_diamond` (0x541160). The default does not read the fifth argument.
pub(super) unsafe extern "C" fn resolve_zero_diamond(
    pointer1: *mut c_void,
    pointer2: *mut c_void,
    pointer3: *mut c_void,
    pointer4: *mut c_void,
    diamond: ffi::DCM_diamond_type,
) -> ffi::DCM_diamond_type {
    let default = ffi::DCM_diamond_type::DCM_ZD_DEFAULT;
    callback("resolve_zero_diamond", default, |session| {
        let mut args: Vec<Value> = [pointer1, pointer2, pointer3, pointer4]
            .iter()
            .map(|&pointer| session.pointer(pointer))
            .collect();
        args.push(Value::Int(diamond.0.into()));
        let answer = match app_id(pointer1).and_then(|id| session.model.answer(id, "resolve_zero_diamond")) {
            Some(answer) => ffi::DCM_diamond_type(
                answer
                    .resolve_int("DCM_diamond_type")
                    .map_err(|error| error.to_string())?,
            ),
            None => default,
        };
        Ok((Record::args(args).result(Value::Int(answer.0.into())), answer))
    })
}

/// `DCM_run_multiple_tasks` (field 119, method 0x54b850): run the tasks of the library as the scenario tells (refer
/// to [`TaskOrder`]).
///
/// The callback records its entry with the arguments and the result first. Then it releases the session and calls
/// `DCM_run_single_task(ds, tasks, n)` for each task, with an entry `Call` and an entry `Return` of
/// `DCM_run_single_task` around each call. Thus the callbacks of each task go into the log between the two entries.
/// The log does not give the pointer of the task set: it is the address of an object of the library
/// (`DCM2_task_manager`), which the application only gives back.
pub(super) unsafe extern "C" fn run_multiple_tasks(
    ds: *mut c_void,
    n: c_int,
    tasks: *mut c_void,
) -> ffi::DCM_f_outcome {
    let error = ffi::DCM_f_outcome::DCM_F_OUTCOME_ERROR;
    let order = callback("run_multiple_tasks", None, |session| {
        let order = session.model.task_order();
        let outcome = match order {
            TaskOrder::Forward | TaskOrder::Reverse => ffi::DCM_f_outcome::DCM_F_OUTCOME_OK,
            TaskOrder::NotImplemented => ffi::DCM_f_outcome::DCM_F_OUTCOME_NOT_IMPLEMENTED,
        };
        let args = vec![session.pointer(ds), Value::Int(n.into())];
        Ok((
            Record::args(args).result(Value::Int(outcome.0.into())),
            Some((order, outcome)),
        ))
    });
    let Some((order, outcome)) = order else {
        return error;
    };
    let indices: Vec<c_int> = match order {
        TaskOrder::Forward => (0..n).collect(),
        TaskOrder::Reverse => (0..n).rev().collect(),
        TaskOrder::NotImplemented => Vec::new(),
    };
    let Some(runner) = TASKS.with(Cell::get) else {
        with_session(|session| {
            session.push(Entry::Error {
                context: "run_multiple_tasks".to_owned(),
                text: "the runner gave no DCM_run_single_task".to_owned(),
            });
        });
        return error;
    };
    for index in indices {
        with_session(|session| {
            session.push(Entry::Call {
                name: "DCM_run_single_task".to_owned(),
                args: vec![Value::Int(index.into())],
            });
        });
        // SAFETY: the runner keeps the system active during the run, and `tasks` is the task set that the library
        // gave to this call. The session is not borrowed, thus the callbacks of the task find it.
        let result = unsafe { (runner.run)(runner.ds, tasks, index) };
        with_session(|session| {
            session.push(Entry::Return {
                name: "DCM_run_single_task".to_owned(),
                out: Vec::new(),
                result: Some(Value::Int(result.0.into())),
            });
        });
    }
    outcome
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frustum::{ActiveSession, Session};
    use crate::model::{Model, app_pointer};
    use crate::scenario::Scenario;

    /// Start a session with the model of a small scenario with a variable 3 and an equation 4.
    fn session() -> ActiveSession {
        let scenario = Scenario::from_json(
            r#"{ "name": "t", "geometry": [ { "id": 1, "point": [0, 0] } ],
                "variables": [ { "id": 3, "values": { "variable_angle_value": [0.5] },
                    "answers": { "variable_dist_start_sign": "DCM_VDIST_NEGATIVE" } } ],
                "equations": [ { "id": 4, "type": "DCM_INEQUALITY", "values": { "inequality_maximum": [2.5] } } ],
                "steps": [] }"#,
        )
        .unwrap();
        ActiveSession::start(Session::new(Model::from_scenario(&scenario).unwrap())).unwrap()
    }

    #[test]
    fn the_variable_callbacks_give_the_answers_of_the_scenario_or_the_defaults() {
        let active = session();
        let (mut angle, mut none) = (0.0, 9.0);
        // SAFETY: each output has room for one value.
        let answers = unsafe {
            (
                variable_angle_value(app_pointer(3), &raw mut angle),
                variable_angle_value(app_pointer(1), &raw mut none),
                variable_dist_start_sign(app_pointer(3)),
                variable_dist_start_sign(app_pointer(1)),
            )
        };
        assert_eq!((answers.0.0, answers.1.0, answers.2.0, answers.3.0), (1, 0, 1, 2));
        assert_eq!((angle, none), (0.5, 9.0));
        let session = active.finish().unwrap();
        assert_eq!(session.entries.len(), 4);
    }

    #[test]
    fn an_inequality_gives_its_bound_or_false() {
        let active = session();
        let (mut maximum, mut minimum) = (0.0, 7.0);
        // SAFETY: each output has room for one value.
        let answers = unsafe {
            (
                inequality_maximum(&raw mut maximum, app_pointer(4)),
                inequality_minimum(&raw mut minimum, app_pointer(4)),
            )
        };
        assert_eq!((answers, maximum, minimum), ((1, 0), 2.5, 7.0));
        let session = active.finish().unwrap();
        assert!(!session.entries.iter().any(|entry| matches!(entry, Entry::Error { .. })));
    }

    #[test]
    fn the_defaults_agree_with_the_original() {
        let active = session();
        let p = app_pointer(1);
        // SAFETY: the callbacks only read the pointer values.
        let (alignment, diamond) = unsafe {
            (
                equal_derivative_alignment(p),
                resolve_zero_diamond(p, p, p, p, ffi::DCM_diamond_type::DCM_ZD_LINES),
            )
        };
        assert_eq!((alignment.0, diamond.0), (2, 0));
        drop(active);
    }

    #[test]
    fn run_multiple_tasks_with_no_runner_gives_an_error() {
        let active = session();
        // SAFETY: with no runner, the callback calls no function of a library.
        let outcome = unsafe { run_multiple_tasks(app_pointer(0), 2, std::ptr::null_mut()) };
        assert_eq!(outcome, ffi::DCM_f_outcome::DCM_F_OUTCOME_ERROR);
        let session = active.finish().unwrap();
        assert!(matches!(&session.entries[1], Entry::Error { context, .. } if context == "run_multiple_tasks"));
    }
}
