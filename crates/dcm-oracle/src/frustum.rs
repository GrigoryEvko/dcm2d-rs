//! The callbacks of the test application, and the session that records them.
//!
//! The library calls a callback on the thread that called the library: the library makes no thread,
//! and the default `run_multiple_tasks` runs the tasks serially (notes, section 16). Thus each thread
//! has its own session, and a callback finds it with no lock.
//!
//! Each callback records its name, its arguments in the C sequence, the values that it writes through
//! output pointers, and its return value. A problem, for example an unknown application pointer,
//! becomes an [`Entry::Error`], and the callback returns a fixed value.
//!
//! The runner registers only the callbacks in [`CALLBACKS`]. A registered callback can change the
//! behaviour of the library, because the library can ask if a field is registered (notes, section 12.3).
//! Thus the base set holds the inputs of points, lines, circles, and dimensions, and all outputs. A
//! query with a default of the library is optional, and a scenario must list it.

use std::any::Any;
use std::cell::RefCell;
use std::collections::HashMap;
use std::ffi::{CStr, c_char, c_int, c_longlong, c_void};
use std::io::Write as _;
use std::marker::PhantomData;
use std::panic::{AssertUnwindSafe, catch_unwind};

use dcm_types::ffi;

use crate::loader::Error;
use crate::log::{Entry, Value};
use crate::model::{Model, app_id};
use crate::scenario::Shape;

/// The state of one run: the model, the entries of the log, and the numbers of the other pointers.
#[derive(Debug)]
pub(crate) struct Session {
    pub(crate) model: Model,
    pub(crate) entries: Vec<Entry>,
    pointers: HashMap<usize, u32>,
}

impl Session {
    /// Make a session with an empty log.
    pub(crate) fn new(model: Model) -> Self {
        Self {
            model,
            entries: Vec::new(),
            pointers: HashMap::new(),
        }
    }

    /// Add an entry to the log.
    pub(crate) fn push(&mut self, entry: Entry) {
        self.entries.push(entry);
    }

    /// Return the log value of a pointer: null, an application pointer, or the number of a different pointer.
    ///
    /// A different pointer gets the next number at its first occurrence. Thus the numbers do not depend
    /// on the addresses.
    pub(crate) fn pointer(&mut self, pointer: *const c_void) -> Value {
        if pointer.is_null() {
            return Value::Null;
        }
        if let Some(id) = app_id(pointer) {
            return Value::App(id);
        }
        let next = u32::try_from(self.pointers.len()).unwrap_or(u32::MAX);
        Value::Ptr(*self.pointers.entry(pointer.addr()).or_insert(next))
    }
}

/// Return the id of an application pointer of the model.
fn app(pointer: *const c_void) -> Result<u32, String> {
    app_id(pointer).ok_or_else(|| format!("the pointer {pointer:p} is not an application pointer of the model"))
}

thread_local! {
    static SESSION: RefCell<Option<Session>> = const { RefCell::new(None) };
}

/// Run `f` on the session of this thread. The result is `None` if no session is active or if it is in use.
pub(crate) fn with_session<R>(f: impl FnOnce(&mut Session) -> R) -> Option<R> {
    SESSION.with(|cell| {
        let mut slot = cell.try_borrow_mut().ok()?;
        slot.as_mut().map(f)
    })
}

/// The active session of this thread. The drop removes the session.
#[derive(Debug)]
pub(crate) struct ActiveSession {
    _not_send: PhantomData<*const ()>,
}

impl ActiveSession {
    /// Make `session` the session of this thread.
    pub(crate) fn start(session: Session) -> Result<Self, Error> {
        SESSION.with(|cell| {
            let mut slot = cell
                .try_borrow_mut()
                .map_err(|_| Error::new("a callback is active on this thread. Do not start a run in a callback"))?;
            if slot.is_some() {
                return Err(Error::new(
                    "a run is active on this thread. Do not start a run in a different run",
                ));
            }
            *slot = Some(session);
            Ok(Self { _not_send: PhantomData })
        })
    }

    /// Remove the session from this thread and return it.
    pub(crate) fn finish(self) -> Option<Session> {
        SESSION.with(|cell| cell.try_borrow_mut().ok().and_then(|mut slot| slot.take()))
    }
}

impl Drop for ActiveSession {
    fn drop(&mut self) {
        SESSION.with(|cell| {
            if let Ok(mut slot) = cell.try_borrow_mut() {
                slot.take();
            }
        });
    }
}

/// What one callback records.
struct Record {
    args: Vec<Value>,
    out: Vec<Value>,
    result: Option<Value>,
}

impl Record {
    /// A record with arguments only.
    const fn args(args: Vec<Value>) -> Self {
        Self {
            args,
            out: Vec::new(),
            result: None,
        }
    }

    /// Add the values that the callback writes through output pointers.
    fn out(mut self, out: Vec<Value>) -> Self {
        self.out = out;
        self
    }

    /// Add the return value.
    fn result(mut self, result: Value) -> Self {
        self.result = Some(result);
        self
    }
}

/// Return the text of a panic payload.
fn panic_text(payload: &(dyn Any + Send)) -> String {
    payload
        .downcast_ref::<&str>()
        .map(|text| (*text).to_owned())
        .or_else(|| payload.downcast_ref::<String>().cloned())
        .unwrap_or_else(|| "a panic with no text".to_owned())
}

/// Run the body of a callback in the session, record it, and return its answer.
///
/// No panic leaves this function, because a panic must not go through a C frame.
fn callback<R: Copy>(
    name: &'static str,
    fallback: R,
    body: impl FnOnce(&mut Session) -> Result<(Record, R), String>,
) -> R {
    let outcome = catch_unwind(AssertUnwindSafe(|| {
        with_session(|session| match body(session) {
            Ok((record, answer)) => {
                session.push(Entry::Callback {
                    name: name.to_owned(),
                    args: record.args,
                    out: record.out,
                    result: record.result,
                });
                answer
            }
            Err(text) => {
                session.push(Entry::Error {
                    context: name.to_owned(),
                    text,
                });
                fallback
            }
        })
    }));
    match outcome {
        Ok(Some(answer)) => answer,
        Ok(None) => {
            let _ = writeln!(
                std::io::stderr(),
                "dcm-oracle: the library called {name} outside a run, or in a different callback. The call is not recorded."
            );
            fallback
        }
        Err(payload) => {
            let text = format!("the callback panicked: {}", panic_text(payload.as_ref()));
            with_session(|session| {
                session.push(Entry::Error {
                    context: name.to_owned(),
                    text,
                });
            });
            fallback
        }
    }
}

/// Write `N` values into an output buffer of the library.
///
/// # Safety
///
/// `values` must be null or valid for `N` writes of `f64`.
unsafe fn write_out<const N: usize>(values: *mut f64, data: [f64; N]) -> Result<(), String> {
    if values.is_null() {
        return Err("the library gave a null output pointer".to_owned());
    }
    // SAFETY: the pointer is not null, and the caller guarantees room for N values.
    unsafe { std::ptr::copy_nonoverlapping(data.as_ptr(), values, N) };
    Ok(())
}

/// Return the text of a C string of the library, or `None` for a null pointer.
///
/// # Safety
///
/// `text` must be null or a valid zero-terminated text.
unsafe fn text(text: *const c_char) -> Value {
    if text.is_null() {
        Value::Null
    } else {
        // SAFETY: the pointer is not null, and the caller guarantees a zero-terminated text.
        Value::Text(unsafe { CStr::from_ptr(text) }.to_string_lossy().into_owned())
    }
}

/// The body of the callbacks that write one vector of a geometry: a point or a direction.
///
/// # Safety
///
/// `values` must be null or valid for two writes of `f64`.
unsafe fn vector(name: &'static str, values: *mut f64, pointer: *mut c_void, select: fn(&Shape) -> Option<[f64; 2]>) {
    callback(name, (), |session| {
        let id = app(pointer)?;
        let shape = session.model.shape(id)?;
        let vector = select(shape).ok_or_else(|| format!("app#{id} is a {shape:?}, and {name} does not apply"))?;
        // SAFETY: the library gives room for two values (the journal writes them with `vector2`).
        unsafe { write_out(values, vector)? };
        Ok((
            Record::args(vec![Value::App(id)]).out(vec![Value::doubles(&vector)]),
            (),
        ))
    });
}

unsafe extern "C" fn g_identify(pointer: *mut c_void) -> ffi::DCM_g_type {
    callback("g_identify", ffi::DCM_g_type::DCM_POINT, |session| {
        let id = app(pointer)?;
        let kind = match session.model.shape(id)? {
            Shape::Point(_) => ffi::DCM_g_type::DCM_POINT,
            Shape::Line { .. } => ffi::DCM_g_type::DCM_LINE,
            Shape::Circle { .. } => ffi::DCM_g_type::DCM_CIRCLE,
        };
        Ok((
            Record::args(vec![Value::App(id)]).result(Value::Int(kind.0.into())),
            kind,
        ))
    })
}

unsafe extern "C" fn point_point(values: *mut f64, pointer: *mut c_void) {
    // SAFETY: the library gives a buffer of two values.
    unsafe {
        vector("point_point", values, pointer, |shape| match shape {
            Shape::Point(p) => Some(*p),
            _ => None,
        });
    }
}

unsafe extern "C" fn line_point(values: *mut f64, pointer: *mut c_void) {
    // SAFETY: the library gives a buffer of two values.
    unsafe {
        vector("line_point", values, pointer, |shape| match shape {
            Shape::Line { point, .. } => Some(*point),
            _ => None,
        });
    }
}

unsafe extern "C" fn line_direction(values: *mut f64, pointer: *mut c_void) {
    // SAFETY: the library gives a buffer of two values.
    unsafe {
        vector("line_direction", values, pointer, |shape| match shape {
            Shape::Line { direction, .. } => Some(*direction),
            _ => None,
        });
    }
}

unsafe extern "C" fn circle_center(values: *mut f64, pointer: *mut c_void) {
    // SAFETY: the library gives a buffer of two values.
    unsafe {
        vector("circle_center", values, pointer, |shape| match shape {
            Shape::Circle { center, .. } => Some(*center),
            _ => None,
        });
    }
}

unsafe extern "C" fn circle_radius(pointer: *mut c_void) -> f64 {
    callback("circle_radius", 0.0, |session| {
        let id = app(pointer)?;
        match session.model.shape(id)? {
            Shape::Circle { radius, .. } => Ok((
                Record::args(vec![Value::App(id)]).result(Value::F64((*radius).into())),
                *radius,
            )),
            other => Err(format!("app#{id} is a {other:?}, not a circle")),
        }
    })
}

unsafe extern "C" fn dimension_type(pointer: *mut c_void) -> ffi::DCM_d_type {
    callback("dimension_type", ffi::DCM_d_type::DCM_DISTANCE, |session| {
        let id = app(pointer)?;
        let d_type = session.model.dimension(id)?.d_type;
        Ok((
            Record::args(vec![Value::App(id)]).result(Value::Int(d_type.into())),
            ffi::DCM_d_type(d_type),
        ))
    })
}

unsafe extern "C" fn dimension_value(pointer: *mut c_void) -> f64 {
    callback("dimension_value", 0.0, |session| {
        let id = app(pointer)?;
        let value = session.model.dimension(id)?.value;
        Ok((
            Record::args(vec![Value::App(id)]).result(Value::F64(value.into())),
            value,
        ))
    })
}

unsafe extern "C" fn transform(values: *mut f64, pointer: *mut c_void) {
    callback("transform", (), |session| {
        if values.is_null() {
            return Err("the library gave a null matrix".to_owned());
        }
        // SAFETY: the library gives `double[3][3]` (frustum method `transform` at 0x54d180, which writes the
        // matrix with `DCM2_transform_2d::output` into a local array of 16 values).
        let m: [f64; 9] = unsafe { values.cast::<[f64; 9]>().read_unaligned() };
        let id = app(pointer)?;
        session.model.apply_transform(id, &m)?;
        Ok((Record::args(vec![Value::doubles(&m), Value::App(id)]), ()))
    });
}

unsafe extern "C" fn set_radius(value: f64, pointer: *mut c_void) {
    callback("set_radius", (), |session| {
        let id = app(pointer)?;
        match session.model.shape_mut(id)? {
            Shape::Circle { radius, .. } => *radius = value,
            other => return Err(format!("app#{id} is a {other:?}, and set_radius does not apply")),
        }
        Ok((Record::args(vec![Value::F64(value.into()), Value::App(id)]), ()))
    });
}

/// The body of the output callbacks with one `double` and the application pointer, which the model does not use.
fn value_output(name: &'static str, value: f64, pointer: *mut c_void) {
    callback(name, (), |session| {
        let node = session.pointer(pointer);
        Ok((Record::args(vec![Value::F64(value.into()), node]), ()))
    });
}

unsafe extern "C" fn scale_transform(value: f64, pointer: *mut c_void) {
    value_output("scale_transform", value, pointer);
}

unsafe extern "C" fn set_major_radius(value: f64, pointer: *mut c_void) {
    value_output("set_major_radius", value, pointer);
}

unsafe extern "C" fn set_minor_radius(value: f64, pointer: *mut c_void) {
    value_output("set_minor_radius", value, pointer);
}

unsafe extern "C" fn bi_scale_transform(value1: f64, value2: f64, pointer: *mut c_void) {
    callback("bi_scale_transform", (), |session| {
        let node = session.pointer(pointer);
        Ok((
            Record::args(vec![Value::F64(value1.into()), Value::F64(value2.into()), node]),
            (),
        ))
    });
}

unsafe extern "C" fn size_transform(pointer: *mut c_void, value: f64) {
    callback("size_transform", (), |session| {
        let node = session.pointer(pointer);
        Ok((Record::args(vec![node, Value::F64(value.into())]), ()))
    });
}

/// The body of the callbacks with two integers and the application pointer: the status changes.
fn two_ints(name: &'static str, first: c_int, second: c_int, pointer: *mut c_void) {
    callback(name, (), |session| {
        let node = session.pointer(pointer);
        Ok((
            Record::args(vec![Value::Int(first.into()), Value::Int(second.into()), node]),
            (),
        ))
    });
}

unsafe extern "C" fn g_status(old: ffi::g_node_status, new: ffi::g_node_status, pointer: *mut c_void) {
    two_ints("g_status", old.0, new.0, pointer);
}

unsafe extern "C" fn new_underdefined_status(old: c_int, new: c_int, pointer: *mut c_void) {
    two_ints("new_underdefined_status", old, new, pointer);
}

unsafe extern "C" fn d_status(old: ffi::d_node_status, new: ffi::d_node_status, pointer: *mut c_void) {
    two_ints("d_status", old.0, new.0, pointer);
}

unsafe extern "C" fn p_status(old: ffi::g_node_status, new: ffi::g_node_status, pointer: *mut c_void) {
    two_ints("p_status", old.0, new.0, pointer);
}

unsafe extern "C" fn v_status(old: ffi::g_node_status, new: ffi::g_node_status, pointer: *mut c_void) {
    two_ints("v_status", old.0, new.0, pointer);
}

unsafe extern "C" fn e_status(old: ffi::d_node_status, new: ffi::d_node_status, pointer: *mut c_void) {
    two_ints("e_status", old.0, new.0, pointer);
}

/// The body of the callbacks with one integer and the application pointer.
fn one_int(name: &'static str, value: c_int, pointer: *mut c_void) {
    callback(name, (), |session| {
        let node = session.pointer(pointer);
        Ok((Record::args(vec![Value::Int(value.into()), node]), ()))
    });
}

unsafe extern "C" fn d_satisfied_status(status: ffi::DCM_satisfied_status, pointer: *mut c_void) {
    one_int("d_satisfied_status", status.0, pointer);
}

unsafe extern "C" fn r_satisfied_status(status: ffi::DCM_satisfied_status, pointer: *mut c_void) {
    one_int("r_satisfied_status", status.0, pointer);
}

unsafe extern "C" fn e_satisfied_status(status: ffi::DCM_satisfied_status, pointer: *mut c_void) {
    one_int("e_satisfied_status", status.0, pointer);
}

/// The body of the callbacks with only the application pointer and no result.
fn pointer_only(name: &'static str, pointer: *mut c_void) {
    callback(name, (), |session| {
        let node = session.pointer(pointer);
        Ok((Record::args(vec![node]), ()))
    });
}

unsafe extern "C" fn circle_inverted(pointer: *mut c_void) {
    pointer_only("circle_inverted", pointer);
}

unsafe extern "C" fn circle_just_inverted(pointer: *mut c_void) {
    pointer_only("circle_just_inverted", pointer);
}

unsafe extern "C" fn erased_node(node_type: ffi::DCM_node_type, pointer1: *mut c_void, pointer2: *mut c_void) {
    callback("erased_node", (), |session| {
        let first = session.pointer(pointer1);
        let second = session.pointer(pointer2);
        Ok((Record::args(vec![Value::Int(node_type.0.into()), first, second]), ()))
    });
}

/// Write the end of the log and stop the process, because the library calls an unregistered callback.
///
/// After the message "unregistered frustum function", the library calls the null field (notes, section
/// 12.3). A clear stop is better than a segmentation fault with no message.
fn stop_for_unregistered(session: &Session, function: &Value) -> ! {
    let mut stderr = std::io::stderr().lock();
    let _ = writeln!(
        stderr,
        "dcm-oracle: the library calls the frustum function {function}, which the application did not register \
         and which has no default. Register it in crates/dcm-oracle/src/frustum.rs, or list it in the \
         \"callbacks\" of the scenario. The last entries of the log:"
    );
    let start = session.entries.len().saturating_sub(20);
    for (index, entry) in session.entries.iter().enumerate().skip(start) {
        let _ = writeln!(stderr, "{index:5} {entry}");
    }
    std::process::abort()
}

/// The value of `DCM_debug_message_type` for an unregistered function.
const UNREGISTERED: c_int = ffi::DCM_debug_message_type::DCM_DEBUG_MESSAGE_UNREGISTERED_FRUSTUM_FUNCTION.0;

unsafe extern "C" fn integration_debug_message(
    pointer: *mut c_void,
    message_type: ffi::DCM_debug_message_type,
    text1: *const c_char,
    text2: *const c_char,
) {
    callback("integration_debug_message", (), |session| {
        let system = session.pointer(pointer);
        // SAFETY: the library gives null or zero-terminated texts.
        let (first, second) = unsafe { (text(text1), text(text2)) };
        if message_type.0 == UNREGISTERED {
            stop_for_unregistered(session, &second);
        }
        Ok((
            Record::args(vec![system, Value::Int(message_type.0.into()), first, second]),
            (),
        ))
    });
}

unsafe extern "C" fn debug_message(
    message_type: ffi::DCM_debug_message_type,
    text1: *const c_char,
    text2: *const c_char,
) {
    callback("debug_message", (), |session| {
        // SAFETY: the library gives null or zero-terminated texts.
        let (first, second) = unsafe { (text(text1), text(text2)) };
        if message_type.0 == UNREGISTERED {
            stop_for_unregistered(session, &second);
        }
        Ok((Record::args(vec![Value::Int(message_type.0.into()), first, second]), ()))
    });
}

/// The body of the optional queries that return an enum value: the answer of the scenario, or the default.
fn query(name: &'static str, enum_name: &str, default: i64, pointer: *mut c_void) -> c_int {
    let fallback = c_int::try_from(default).unwrap_or_default();
    callback(name, fallback, |session| {
        let node = session.pointer(pointer);
        let answer = match app_id(pointer).and_then(|id| session.model.answer(id, name)) {
            Some(answer) => answer.resolve_int(enum_name).map_err(|error| error.to_string())?,
            None => fallback,
        };
        Ok((Record::args(vec![node]).result(Value::Int(answer.into())), answer))
    })
}

unsafe extern "C" fn dd_alignment(pointer: *mut c_void) -> ffi::DCM_alignment {
    ffi::DCM_alignment(query("dd_alignment", "DCM_alignment", 0, pointer))
}

unsafe extern "C" fn dimension_alignment(pointer: *mut c_void) -> ffi::DCM_alignment {
    ffi::DCM_alignment(query("dimension_alignment", "DCM_alignment", 0, pointer))
}

unsafe extern "C" fn symmetry_alignment(pointer: *mut c_void) -> ffi::DCM_sym_alignment {
    ffi::DCM_sym_alignment(query("symmetry_alignment", "DCM_sym_alignment", 0, pointer))
}

unsafe extern "C" fn tangent_alignment(pointer: *mut c_void) -> ffi::DCM_tan_alignment {
    let free = ffi::DCM_tan_alignment::DCM_TAN_ALIGNMENT_FREE.0;
    ffi::DCM_tan_alignment(query("tangent_alignment", "DCM_tan_alignment", free.into(), pointer))
}

unsafe extern "C" fn circle_allow_zero_radius(pointer: *mut c_void) -> ffi::DCM_allow_zero_radius {
    let default = ffi::DCM_allow_zero_radius::DCM_ALLOW_ZERO_RADIUS_DEFAULT.0;
    ffi::DCM_allow_zero_radius(query(
        "circle_allow_zero_radius",
        "DCM_allow_zero_radius",
        default.into(),
        pointer,
    ))
}

unsafe extern "C" fn circle_allow_inversion(pointer: *mut c_void) -> ffi::DCM_allow_circle_inversion {
    let default = ffi::DCM_allow_circle_inversion::DCM_ALLOW_CIRCLE_INVERSION_DEFAULT.0;
    ffi::DCM_allow_circle_inversion(query(
        "circle_allow_inversion",
        "DCM_allow_circle_inversion",
        default.into(),
        pointer,
    ))
}

unsafe extern "C" fn dimension_rigid(pointer: *mut c_void) -> ffi::DCM_d_rigidity {
    ffi::DCM_d_rigidity(query("dimension_rigid", "DCM_d_rigidity", 0, pointer))
}

unsafe extern "C" fn directed_distance(
    pointer: *mut c_void,
    _values: *mut f64,
    _pointers: *mut *mut c_void,
) -> ffi::DCM_directed_type {
    // The application gives no direction, thus only `DCM_NOT_DIRECTED`, the default of the library, is possible.
    callback(
        "directed_distance",
        ffi::DCM_directed_type::DCM_NOT_DIRECTED,
        |session| {
            let node = session.pointer(pointer);
            let answer = ffi::DCM_directed_type::DCM_NOT_DIRECTED;
            Ok((Record::args(vec![node]).result(Value::Int(answer.0.into())), answer))
        },
    )
}

unsafe extern "C" fn dimension_point(_values: *mut f64, pointer1: *mut c_void, pointer2: *mut c_void) -> c_longlong {
    // The library has no default for this field, and it calls it in `DCM_add_d` for a tangent (measured).
    // The application gives no help point: the result is `DCM_FALSE`, and the buffer does not change.
    callback("dimension_point", 0, |session| {
        let first = session.pointer(pointer1);
        let second = session.pointer(pointer2);
        Ok((Record::args(vec![first, second]).result(Value::Int(0)), 0))
    })
}

unsafe extern "C" fn abort_dcm(pointer: *mut c_void) -> c_longlong {
    callback("abort_dcm", 0, |session| {
        let system = session.pointer(pointer);
        Ok((Record::args(vec![system]).result(Value::Int(0)), 0))
    })
}

unsafe extern "C" fn abort() -> c_int {
    callback("abort", 0, |_| Ok((Record::args(Vec::new()).result(Value::Int(0)), 0)))
}

/// One callback of the application.
#[derive(Clone, Copy)]
pub struct CallbackInfo {
    /// The field name in `DCM_frustum_functions`
    pub name: &'static str,
    /// `true` if the runner registers the callback only when the scenario lists it
    pub optional: bool,
    /// Put the callback into its field
    install: fn(&mut ffi::DCM_frustum_functions),
}

impl std::fmt::Debug for CallbackInfo {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CallbackInfo")
            .field("name", &self.name)
            .field("optional", &self.optional)
            .finish_non_exhaustive()
    }
}

/// The callbacks of the application, in the sequence of the fields of `DCM_frustum_functions`.
///
/// The base set (`optional: false`) holds the geometry and dimension inputs, all outputs and statuses,
/// `erased_node`, and the two debug messages. The optional queries answer with the value of the
/// scenario (`answers`), or with the default of the library (notes, section 12.3).
pub const CALLBACKS: &[CallbackInfo] = &[
    CallbackInfo {
        name: "g_identify",
        optional: false,
        install: |t| t.g_identify = Some(g_identify),
    },
    CallbackInfo {
        name: "point_point",
        optional: false,
        install: |t| t.point_point = Some(point_point),
    },
    CallbackInfo {
        name: "line_point",
        optional: false,
        install: |t| t.line_point = Some(line_point),
    },
    CallbackInfo {
        name: "line_direction",
        optional: false,
        install: |t| t.line_direction = Some(line_direction),
    },
    CallbackInfo {
        name: "circle_center",
        optional: false,
        install: |t| t.circle_center = Some(circle_center),
    },
    CallbackInfo {
        name: "circle_radius",
        optional: false,
        install: |t| t.circle_radius = Some(circle_radius),
    },
    CallbackInfo {
        name: "circle_allow_zero_radius",
        optional: true,
        install: |t| t.circle_allow_zero_radius = Some(circle_allow_zero_radius),
    },
    CallbackInfo {
        name: "circle_allow_inversion",
        optional: true,
        install: |t| t.circle_allow_inversion = Some(circle_allow_inversion),
    },
    CallbackInfo {
        name: "dimension_type",
        optional: false,
        install: |t| t.dimension_type = Some(dimension_type),
    },
    CallbackInfo {
        name: "dimension_value",
        optional: false,
        install: |t| t.dimension_value = Some(dimension_value),
    },
    CallbackInfo {
        name: "dimension_point",
        optional: false,
        install: |t| t.dimension_point = Some(dimension_point),
    },
    CallbackInfo {
        name: "directed_distance",
        optional: true,
        install: |t| t.directed_distance = Some(directed_distance),
    },
    CallbackInfo {
        name: "dd_alignment",
        optional: true,
        install: |t| t.dd_alignment = Some(dd_alignment),
    },
    CallbackInfo {
        name: "tangent_alignment",
        optional: true,
        install: |t| t.tangent_alignment = Some(tangent_alignment),
    },
    CallbackInfo {
        name: "dimension_alignment",
        optional: true,
        install: |t| t.dimension_alignment = Some(dimension_alignment),
    },
    CallbackInfo {
        name: "symmetry_alignment",
        optional: true,
        install: |t| t.symmetry_alignment = Some(symmetry_alignment),
    },
    CallbackInfo {
        name: "dimension_rigid",
        optional: true,
        install: |t| t.dimension_rigid = Some(dimension_rigid),
    },
    CallbackInfo {
        name: "transform",
        optional: false,
        install: |t| t.transform = Some(transform),
    },
    CallbackInfo {
        name: "scale_transform",
        optional: false,
        install: |t| t.scale_transform = Some(scale_transform),
    },
    CallbackInfo {
        name: "bi_scale_transform",
        optional: false,
        install: |t| t.bi_scale_transform = Some(bi_scale_transform),
    },
    CallbackInfo {
        name: "set_radius",
        optional: false,
        install: |t| t.set_radius = Some(set_radius),
    },
    CallbackInfo {
        name: "set_major_radius",
        optional: false,
        install: |t| t.set_major_radius = Some(set_major_radius),
    },
    CallbackInfo {
        name: "set_minor_radius",
        optional: false,
        install: |t| t.set_minor_radius = Some(set_minor_radius),
    },
    CallbackInfo {
        name: "g_status",
        optional: false,
        install: |t| t.g_status = Some(g_status),
    },
    CallbackInfo {
        name: "new_underdefined_status",
        optional: false,
        install: |t| t.new_underdefined_status = Some(new_underdefined_status),
    },
    CallbackInfo {
        name: "d_status",
        optional: false,
        install: |t| t.d_status = Some(d_status),
    },
    CallbackInfo {
        name: "circle_inverted",
        optional: false,
        install: |t| t.circle_inverted = Some(circle_inverted),
    },
    CallbackInfo {
        name: "circle_just_inverted",
        optional: false,
        install: |t| t.circle_just_inverted = Some(circle_just_inverted),
    },
    CallbackInfo {
        name: "size_transform",
        optional: false,
        install: |t| t.size_transform = Some(size_transform),
    },
    CallbackInfo {
        name: "d_satisfied_status",
        optional: false,
        install: |t| t.d_satisfied_status = Some(d_satisfied_status),
    },
    CallbackInfo {
        name: "r_satisfied_status",
        optional: false,
        install: |t| t.r_satisfied_status = Some(r_satisfied_status),
    },
    CallbackInfo {
        name: "e_satisfied_status",
        optional: false,
        install: |t| t.e_satisfied_status = Some(e_satisfied_status),
    },
    CallbackInfo {
        name: "p_status",
        optional: false,
        install: |t| t.p_status = Some(p_status),
    },
    CallbackInfo {
        name: "v_status",
        optional: false,
        install: |t| t.v_status = Some(v_status),
    },
    CallbackInfo {
        name: "e_status",
        optional: false,
        install: |t| t.e_status = Some(e_status),
    },
    CallbackInfo {
        name: "abort_dcm",
        optional: true,
        install: |t| t.abort_dcm = Some(abort_dcm),
    },
    CallbackInfo {
        name: "abort",
        optional: true,
        install: |t| t.abort = Some(abort),
    },
    CallbackInfo {
        name: "erased_node",
        optional: false,
        install: |t| t.erased_node = Some(erased_node),
    },
    CallbackInfo {
        name: "integration_debug_message",
        optional: false,
        install: |t| t.integration_debug_message = Some(integration_debug_message),
    },
    CallbackInfo {
        name: "debug_message",
        optional: false,
        install: |t| t.debug_message = Some(debug_message),
    },
];

/// Make the callback table: the base set and the optional callbacks in `optional`.
///
/// The result also gives the names of the registered fields, in the sequence of [`CALLBACKS`].
///
/// # Errors
///
/// If a name in `optional` is not an optional callback of [`CALLBACKS`].
pub fn table(optional: &[String]) -> Result<(ffi::DCM_frustum_functions, Vec<String>), Error> {
    if let Some(unknown) = optional
        .iter()
        .find(|name| !CALLBACKS.iter().any(|info| info.optional && info.name == name.as_str()))
    {
        let names: Vec<&str> = CALLBACKS
            .iter()
            .filter(|info| info.optional)
            .map(|info| info.name)
            .collect();
        return Err(Error::new(format!(
            "{unknown} is not an optional callback of the application. Use one of: {}",
            names.join(", ")
        )));
    }
    let mut table = ffi::DCM_frustum_functions::default();
    let mut names = Vec::new();
    for info in CALLBACKS
        .iter()
        .filter(|info| !info.optional || optional.iter().any(|name| name == info.name))
    {
        (info.install)(&mut table);
        names.push(info.name.to_owned());
    }
    Ok((table, names))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_names_agree_with_the_fields() {
        for info in CALLBACKS {
            let mut table = ffi::DCM_frustum_functions::default();
            (info.install)(&mut table);
            let text = format!("{table:?}");
            assert!(
                text.contains(&format!("{}: Some", info.name)),
                "{} sets a different field",
                info.name
            );
            assert_eq!(
                text.matches(": Some").count(),
                1,
                "{} sets more than one field",
                info.name
            );
        }
    }

    #[test]
    fn table_rejects_unknown_and_base_names() {
        assert!(table(&["g_identify".to_owned()]).is_err());
        assert!(table(&["no_such_callback".to_owned()]).is_err());
        let (table, names) = table(&["abort_dcm".to_owned()]).unwrap();
        assert!(table.abort_dcm.is_some());
        assert!(table.dd_alignment.is_none());
        assert!(names.contains(&"abort_dcm".to_owned()));
        assert!(!names.contains(&"dd_alignment".to_owned()));
    }

    #[test]
    fn a_callback_outside_a_run_returns_the_fallback() {
        // SAFETY: the callback only reads the pointer value.
        let kind = unsafe { g_identify(crate::model::app_pointer(1)) };
        assert_eq!(kind, ffi::DCM_g_type::DCM_POINT);
    }

    #[test]
    fn a_session_records_callbacks_and_errors() {
        let scenario = crate::scenario::Scenario::from_json(
            r#"{ "name": "t", "geometry": [ { "id": 1, "point": [3.0, 4.0] } ], "steps": [] }"#,
        )
        .unwrap();
        let active = ActiveSession::start(Session::new(Model::from_scenario(&scenario).unwrap())).unwrap();
        assert!(ActiveSession::start(Session::new(Model::default())).is_err());
        let mut point = [0.0; 2];
        // SAFETY: `point` has room for two values.
        unsafe {
            point_point(point.as_mut_ptr(), crate::model::app_pointer(1));
            point_point(point.as_mut_ptr(), crate::model::app_pointer(7));
        }
        assert_eq!(point, [3.0, 4.0]);
        let session = active.finish().unwrap();
        assert!(matches!(&session.entries[0], Entry::Callback { name, out, .. }
            if name == "point_point" && out == &vec![Value::doubles(&[3.0, 4.0])]));
        assert!(matches!(&session.entries[1], Entry::Error { context, .. } if context == "point_point"));
        assert!(with_session(|_| ()).is_none());
    }
}
