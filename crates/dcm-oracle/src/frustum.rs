//! The callbacks of the test application, and the session that records them.
//!
//! The library calls a callback on the thread that called the library: the library makes no thread,
//! and the default `run_multiple_tasks` runs the tasks serially (notes, section 16). Thus each thread
//! has a different session, and a callback finds it with no lock.
//!
//! Each callback records its name, its arguments in the C sequence, the values that it writes through
//! output pointers, and its return value. A problem, for example an unknown application pointer,
//! becomes an [`Entry::Error`], and the callback returns a constant value.
//!
//! The runner registers only the callbacks in [`CALLBACKS`]. A registered callback can change the
//! behaviour of the library, because the library can ask if a field is registered (notes, section 12.3).
//! Thus the base set holds the inputs of points, lines, circles, and dimensions, and all outputs. A
//! query with a default of the library is optional, and a scenario must list it.
//!
//! A scenario with the profile [`Profile::Comsol`] has a different base set: the 57 fields of COMSOL in
//! [`COMSOL_CALLBACKS`]. Then some callbacks give the answers of COMSOL in place of the defaults of the library:
//! `circle_allow_zero_radius`, `relative_transform_transform`, and `dimension_half_space`.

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
use crate::scenario::{Profile, Shape};

pub(crate) mod auto;
mod offset;
mod parametric;

unsafe extern "C" {
    /// The C function `_exit`: stop the process at once, with no exit handler and no core dump.
    fn _exit(status: c_int) -> !;
}

pub(crate) mod misc;

/// The exit status of the process when the library calls an unregistered callback.
const EXIT_UNREGISTERED: c_int = 70;

/// The state of one run: the model, the entries of the log, and the numbers of the other pointers.
#[derive(Debug)]
pub(crate) struct Session {
    /// The data of the application
    pub(crate) model: Model,
    /// The log, in sequence
    pub(crate) entries: Vec<Entry>,
    /// The number of each active pointer that is not an application pointer, by address
    pointers: HashMap<usize, u32>,
    /// The number of the next new pointer
    next_pointer: u32,
    /// The reader of the values of the variables for `equation_residual`, if the run gives one
    pub(crate) values: Option<ValueReader>,
    /// The function that `conic_update` calls as its answer, if the run gives one
    pub(crate) conics: Option<misc::ConicUpdater>,
    /// The state of the profile manager of the PGM interface, after a step `pgm_setup`
    pub(crate) pgm: Option<crate::pgm::mock::State>,
}

/// The function `DCM_value` of a run, its system, and the v node of each variable of the run.
///
/// The residual callback of COMSOL (`CGVarParLinEquation::equation_residual`) calls `dimension_system::value` for
/// each variable. The callback `equation_residual` of this module does the same with this reader.
#[derive(Debug)]
pub(crate) struct ValueReader {
    /// `DCM_value` of the library of the run
    pub(crate) value: unsafe extern "C" fn(*mut ffi::dimension_system, *mut ffi::v_node) -> f64,
    /// The system of the run
    pub(crate) ds: *mut ffi::dimension_system,
    /// The active v node of each variable, by scenario id
    pub(crate) nodes: HashMap<u32, *mut ffi::v_node>,
}

impl ValueReader {
    /// Return the value of the variable `id` from the library, or `None` if the variable has no active v node.
    fn read(&self, id: u32) -> Option<f64> {
        let node = *self.nodes.get(&id)?;
        // SAFETY: the runner keeps `ds` active during the run, and it removes each erased v node from `nodes`.
        // `DCM_value` makes no callback, thus the call in a callback does not use the session again.
        Some(unsafe { (self.value)(self.ds, node) })
    }
}

impl Session {
    /// Make a session with an empty log.
    pub(crate) fn new(model: Model) -> Self {
        Self {
            model,
            entries: Vec::new(),
            pointers: HashMap::new(),
            next_pointer: 0,
            values: None,
            conics: None,
            pgm: None,
        }
    }

    /// Add an entry to the log.
    pub(crate) fn push(&mut self, entry: Entry) {
        self.entries.push(entry);
    }

    /// Return the log value of a pointer: null, an application pointer, or the number of a different pointer.
    ///
    /// A new pointer gets the next number, and the numbers only increase. Thus the numbers do not depend
    /// on the addresses, also when the library uses the address of an erased node again.
    pub(crate) fn pointer(&mut self, pointer: *const c_void) -> Value {
        if pointer.is_null() {
            return Value::Null;
        }
        if let Some(id) = app_id(pointer) {
            return Value::App(id);
        }
        let number = *self.pointers.entry(pointer.addr()).or_insert_with(|| {
            let number = self.next_pointer;
            self.next_pointer = self.next_pointer.saturating_add(1);
            number
        });
        Value::Ptr(number)
    }

    /// Forget the number of a pointer, because the library erased the object at that address.
    pub(crate) fn forget(&mut self, pointer: *const c_void) {
        self.pointers.remove(&pointer.addr());
    }
}

/// Return the id of an application pointer of the model.
fn app(pointer: *const c_void) -> Result<u32, String> {
    app_id(pointer).ok_or_else(|| format!("the pointer {pointer:p} is not an application pointer of the model"))
}

thread_local! {
    /// The session of the run on this thread
    static SESSION: RefCell<Option<Session>> = const { RefCell::new(None) };
    /// The observer of the callbacks on this thread, refer to [`observe_callbacks`]
    static OBSERVER: RefCell<Option<Observer>> = const { RefCell::new(None) };
}

/// A function that gets the name of each callback, refer to [`observe_callbacks`].
type Observer = Box<dyn FnMut(&str)>;

/// Remove the observer of [`observe_callbacks`] at the drop.
#[derive(Debug)]
pub struct ObserverGuard {
    /// The observer belongs to one thread, thus this value must stay on that thread
    _not_send: PhantomData<*const ()>,
}

impl Drop for ObserverGuard {
    fn drop(&mut self) {
        OBSERVER.with(|cell| {
            if let Ok(mut slot) = cell.try_borrow_mut() {
                slot.take();
            }
        });
    }
}

/// Call `observer` with the name of each callback of the library on this thread, after the callback records its
/// entry, until the guard drops. A probe uses it to read the memory of the library at a point inside a solve.
///
/// A panic of the observer does not leave the callback: the callback records it as an error.
///
/// # Panics
///
/// If an observer is active on this thread.
pub fn observe_callbacks(observer: impl FnMut(&str) + 'static) -> ObserverGuard {
    OBSERVER.with(|cell| {
        let mut slot = cell.borrow_mut();
        assert!(slot.is_none(), "an observer of the callbacks is active on this thread");
        *slot = Some(Box::new(observer));
    });
    ObserverGuard { _not_send: PhantomData }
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
    /// The session belongs to one thread, thus this value must stay on that thread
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
pub(crate) struct Record {
    /// The input arguments, in the C sequence
    args: Vec<Value>,
    /// The values that the callback writes through output pointers
    out: Vec<Value>,
    /// The return value, if the callback has one
    result: Option<Value>,
}

impl Record {
    /// A record with arguments only.
    pub(crate) const fn args(args: Vec<Value>) -> Self {
        Self {
            args,
            out: Vec::new(),
            result: None,
        }
    }

    /// Add the values that the callback writes through output pointers.
    pub(crate) fn out(mut self, out: Vec<Value>) -> Self {
        self.out = out;
        self
    }

    /// Add the return value.
    pub(crate) fn result(mut self, result: Value) -> Self {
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
pub(crate) fn callback<R: Copy>(
    name: &'static str,
    fallback: R,
    body: impl FnOnce(&mut Session) -> Result<(Record, R), String>,
) -> R {
    let outcome = catch_unwind(AssertUnwindSafe(|| {
        let answer = with_session(|session| match body(session) {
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
        });
        OBSERVER.with(|cell| {
            if let Ok(mut slot) = cell.try_borrow_mut()
                && let Some(observer) = slot.as_mut()
            {
                observer(name);
            }
        });
        answer
    }));
    match outcome {
        Ok(Some(answer)) => answer,
        Ok(None) => {
            let _ = writeln!(
                std::io::stderr(),
                "dcm-oracle: the library called {name} with no active run on this thread, or during a \
                 different callback. The log does not include the call."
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
/// `values` must be null or point to `N` writable `f64` values.
unsafe fn write_out<const N: usize>(values: *mut f64, data: [f64; N]) -> Result<(), String> {
    if values.is_null() {
        return Err("the library gave a null output pointer".to_owned());
    }
    // SAFETY: the pointer is not null, and the caller guarantees room for N values.
    unsafe { std::ptr::copy_nonoverlapping(data.as_ptr(), values, N) };
    Ok(())
}

/// Return the log value of a C string of the library: a text, or null.
///
/// # Safety
///
/// `text` must be null or point to a zero-terminated text.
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
/// `values` must be null or point to two writable `f64` values.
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

/// `DCM_g_identify`: give the type of a geometry.
unsafe extern "C" fn g_identify(pointer: *mut c_void) -> ffi::DCM_g_type {
    callback("g_identify", ffi::DCM_g_type::DCM_POINT, |session| {
        let id = app(pointer)?;
        let kind = match session.model.shape(id)? {
            Shape::Point(_) => ffi::DCM_g_type::DCM_POINT,
            Shape::Line { .. } => ffi::DCM_g_type::DCM_LINE,
            Shape::Circle { .. } => ffi::DCM_g_type::DCM_CIRCLE,
            Shape::Ellipse { .. } => ffi::DCM_g_type::DCM_ELLIPSE,
            Shape::Spline(_) => ffi::DCM_g_type::DCM_SPLINE,
            Shape::Parametric(_) => ffi::DCM_g_type::DCM_PARAMETRIC,
            Shape::Offset(_) => return Err(format!("app#{id} is an offset curve, which has no g_identify")),
            Shape::Conic(_) => {
                return Err(format!(
                    "app#{id} is a conic, which has no g_identify: DCM_g_type has no member 6"
                ));
            }
            Shape::Set(set) => ffi::DCM_g_type(set.kind.resolve_int("DCM_g_type").map_err(|error| error.to_string())?),
            Shape::Size(_) => ffi::DCM_g_type::DCM_DISTANCE_SIZE,
        };
        Ok((
            Record::args(vec![Value::App(id)]).result(Value::Int(kind.0.into())),
            kind,
        ))
    })
}

/// `DCM_point_point`: write the position of a point.
unsafe extern "C" fn point_point(values: *mut f64, pointer: *mut c_void) {
    // SAFETY: the library gives a buffer of two values.
    unsafe {
        vector("point_point", values, pointer, |shape| match shape {
            Shape::Point(p) => Some(*p),
            _ => None,
        });
    }
}

/// `DCM_line_point`: write a point on a line.
unsafe extern "C" fn line_point(values: *mut f64, pointer: *mut c_void) {
    // SAFETY: the library gives a buffer of two values.
    unsafe {
        vector("line_point", values, pointer, |shape| match shape {
            Shape::Line { point, .. } => Some(*point),
            _ => None,
        });
    }
}

/// `DCM_line_direction`: write the direction of a line.
unsafe extern "C" fn line_direction(values: *mut f64, pointer: *mut c_void) {
    // SAFETY: the library gives a buffer of two values.
    unsafe {
        vector("line_direction", values, pointer, |shape| match shape {
            Shape::Line { direction, .. } => Some(*direction),
            _ => None,
        });
    }
}

/// `DCM_circle_center`: write the center of a circle.
unsafe extern "C" fn circle_center(values: *mut f64, pointer: *mut c_void) {
    // SAFETY: the library gives a buffer of two values.
    unsafe {
        vector("circle_center", values, pointer, |shape| match shape {
            Shape::Circle { center, .. } => Some(*center),
            _ => None,
        });
    }
}

/// `DCM_circle_radius`: give the radius of a circle.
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

/// `DCM_dimension_type`: give the type of a dimension.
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

/// `DCM_dimension_value`: give the value of a dimension.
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

/// `DCM_transform`: move a geometry with a rigid transform, and record the 3×3 matrix.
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

/// `DCM_set_radius`: change the radius of a circle.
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

/// `DCM_scale_transform`: record the scale of a scalable set.
unsafe extern "C" fn scale_transform(value: f64, pointer: *mut c_void) {
    value_output("scale_transform", value, pointer);
}

/// The body of `set_major_radius` and `set_minor_radius`: record the radius and write it into the ellipse of the
/// model, as COMSOL does (BCH 0x46620, 0x46650).
fn ellipse_radius_output(name: &'static str, major: bool, value: f64, pointer: *mut c_void) {
    callback(name, (), |session| {
        let id = app(pointer)?;
        session.model.set_ellipse_radius(id, major, value)?;
        Ok((Record::args(vec![Value::F64(value.into()), Value::App(id)]), ()))
    });
}

/// `DCM_set_major_radius`: record the major radius of an ellipse and write it into the model.
unsafe extern "C" fn set_major_radius(value: f64, pointer: *mut c_void) {
    ellipse_radius_output("set_major_radius", true, value, pointer);
}

/// `DCM_set_minor_radius`: record the minor radius of an ellipse and write it into the model.
unsafe extern "C" fn set_minor_radius(value: f64, pointer: *mut c_void) {
    ellipse_radius_output("set_minor_radius", false, value, pointer);
}

/// `DCM_bi_scale_transform`: record the two scales of a set with two scales.
unsafe extern "C" fn bi_scale_transform(value1: f64, value2: f64, pointer: *mut c_void) {
    callback("bi_scale_transform", (), |session| {
        let node = session.pointer(pointer);
        Ok((
            Record::args(vec![Value::F64(value1.into()), Value::F64(value2.into()), node]),
            (),
        ))
    });
}

/// `DCM_size_transform`: record the change of a size. For a size of the model (`DCM_DISTANCE_SIZE`), add the change to
/// its value: `cb_distance_size` measures the change 1.5 for a size from 2.5 to 4, thus the value is a difference, as
/// the matrix of `transform` is a move from the last position.
unsafe extern "C" fn size_transform(pointer: *mut c_void, value: f64) {
    callback("size_transform", (), |session| {
        let node = session.pointer(pointer);
        if let Some(id) = app_id(pointer)
            && let Ok(Shape::Size(size)) = session.model.shape_mut(id)
        {
            *size += value;
        }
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

/// `DCM_g_status`: record the change of the status of a geometry.
unsafe extern "C" fn g_status(old: ffi::g_node_status, new: ffi::g_node_status, pointer: *mut c_void) {
    two_ints("g_status", old.0, new.0, pointer);
}

/// `DCM_new_underdefined_status`: record the change of the under-defined bits of a geometry.
unsafe extern "C" fn new_underdefined_status(old: c_int, new: c_int, pointer: *mut c_void) {
    two_ints("new_underdefined_status", old, new, pointer);
}

/// `DCM_d_status`: record the change of the status of a dimension.
unsafe extern "C" fn d_status(old: ffi::d_node_status, new: ffi::d_node_status, pointer: *mut c_void) {
    two_ints("d_status", old.0, new.0, pointer);
}

/// `DCM_p_status`: record the change of the status of a p node.
unsafe extern "C" fn p_status(old: ffi::g_node_status, new: ffi::g_node_status, pointer: *mut c_void) {
    two_ints("p_status", old.0, new.0, pointer);
}

/// `DCM_v_status`: record the change of the status of a variable.
unsafe extern "C" fn v_status(old: ffi::g_node_status, new: ffi::g_node_status, pointer: *mut c_void) {
    two_ints("v_status", old.0, new.0, pointer);
}

/// `DCM_e_status`: record the change of the status of an equation.
unsafe extern "C" fn e_status(old: ffi::d_node_status, new: ffi::d_node_status, pointer: *mut c_void) {
    two_ints("e_status", old.0, new.0, pointer);
}

/// `DCM_variable_start_value`: give the value of a variable of the model.
unsafe extern "C" fn variable_start_value(pointer: *mut c_void) -> f64 {
    callback("variable_start_value", 0.0, |session| {
        let id = app(pointer)?;
        let value = session.model.variable_mut(id)?.value;
        Ok((
            Record::args(vec![Value::App(id)]).result(Value::F64(value.into())),
            value,
        ))
    })
}

/// `DCM_variable_new_value`: record the solved value of a variable, and keep it in the model.
unsafe extern "C" fn variable_new_value(value: f64, pointer: *mut c_void) {
    callback("variable_new_value", (), |session| {
        let id = app(pointer)?;
        session.model.variable_mut(id)?.value = value;
        Ok((Record::args(vec![Value::F64(value.into()), Value::App(id)]), ()))
    });
}

/// Return the `N` multipliers of the patterned dimension `d` for the geometries `g1` and `g2`: the values of the
/// scenario for the sequence of the first two geometries, and their negative values for the opposite sequence.
fn multipliers<const N: usize>(session: &Session, d: u32, g1: u32, g2: u32) -> Result<[i32; N], String> {
    let dimension = session.model.dimension(d)?;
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

/// `DCM_pattern_multiplier`: give the multiplier of a patterned dimension for two of its geometries.
unsafe extern "C" fn pattern_multiplier(d: *mut c_void, g1: *mut c_void, g2: *mut c_void) -> c_int {
    callback("pattern_multiplier", 0, |session| {
        let (d, g1, g2) = (app(d)?, app(g1)?, app(g2)?);
        let [m] = multipliers::<1>(session, d, g1, g2)?;
        let args = vec![Value::App(d), Value::App(g1), Value::App(g2)];
        Ok((Record::args(args).result(Value::Int(m.into())), m))
    })
}

/// `DCM_pattern_2d_multipliers`: write the two multipliers of a 2D patterned dimension for two of its geometries.
unsafe extern "C" fn pattern_2d_multipliers(
    d: *mut c_void,
    g1: *mut c_void,
    g2: *mut c_void,
    m1: *mut c_int,
    m2: *mut c_int,
) {
    callback("pattern_2d_multipliers", (), |session| {
        let (d, g1, g2) = (app(d)?, app(g1)?, app(g2)?);
        let [first, second] = multipliers::<2>(session, d, g1, g2)?;
        if m1.is_null() || m2.is_null() {
            return Err("the library gave a null output pointer".to_owned());
        }
        // SAFETY: the two pointers are not null, and the library gives one writable `int` for each.
        unsafe {
            m1.write(first);
            m2.write(second);
        }
        let args = vec![Value::App(d), Value::App(g1), Value::App(g2)];
        let out = vec![Value::Int(first.into()), Value::Int(second.into())];
        Ok((Record::args(args).out(out), ()))
    });
}

/// The body of `pattern_start_value` and `pattern_2d_start_value`: write the `N` start values of the scenario and
/// give 1 (`DCM_PATTERN_START_VALUE_SPECIFIED`), or write nothing and give 0 (`DCM_PATTERN_START_VALUE_DEFAULT`).
///
/// # Safety
///
/// Each pointer of `values` must be null or point to one writable `f64`.
unsafe fn start_values<const N: usize>(name: &'static str, values: [*mut f64; N], pointer: *mut c_void) -> c_int {
    callback(name, 0, |session| {
        let id = app(pointer)?;
        let start = &session.model.pattern(id)?.start;
        let record = Record::args(vec![Value::App(id)]);
        if start.is_empty() {
            return Ok((record.result(Value::Int(0)), 0));
        }
        let start: [f64; N] = start
            .as_slice()
            .try_into()
            .map_err(|_| format!("app#{id} has {} start values, and {name} needs {N}", start.len()))?;
        for (value, target) in start.iter().zip(values) {
            // SAFETY: the caller guarantees that each pointer is null or points to one writable `f64`.
            unsafe { write_out(target, [*value])? };
        }
        Ok((record.out(vec![Value::doubles(&start)]).result(Value::Int(1)), 1))
    })
}

/// `DCM_pattern_start_value`: give the start value of a pattern.
unsafe extern "C" fn pattern_start_value(value: *mut f64, pointer: *mut c_void) -> ffi::DCM_pattern_start_value_return {
    // SAFETY: the library gives one writable `double`.
    ffi::DCM_pattern_start_value_return(unsafe { start_values("pattern_start_value", [value], pointer) })
}

/// `DCM_pattern_2d_start_value`: give the two start values of a 2D pattern.
unsafe extern "C" fn pattern_2d_start_value(
    value1: *mut f64,
    value2: *mut f64,
    pointer: *mut c_void,
) -> ffi::DCM_pattern_start_value_return {
    // SAFETY: the library gives two writable `double` values.
    ffi::DCM_pattern_start_value_return(unsafe { start_values("pattern_2d_start_value", [value1, value2], pointer) })
}

/// `DCM_pattern_value_update`: record the solved value of a pattern.
unsafe extern "C" fn pattern_value_update(pointer: *mut c_void, value: f64) {
    callback("pattern_value_update", (), |session| {
        let node = session.pointer(pointer);
        Ok((Record::args(vec![node, Value::F64(value.into())]), ()))
    });
}

/// `DCM_pattern_2d_value_update`: record the two solved values of a 2D pattern.
unsafe extern "C" fn pattern_2d_value_update(pointer: *mut c_void, value1: f64, value2: f64) {
    callback("pattern_2d_value_update", (), |session| {
        let node = session.pointer(pointer);
        Ok((
            Record::args(vec![node, Value::F64(value1.into()), Value::F64(value2.into())]),
            (),
        ))
    });
}

/// `DCM_circular_pattern_alignment`: give the alignment of a circular pattern.
unsafe extern "C" fn circular_pattern_alignment(pointer: *mut c_void) -> ffi::DCM_circ_patt_alignment {
    ffi::DCM_circ_patt_alignment(query(
        "circular_pattern_alignment",
        "DCM_circ_patt_alignment",
        0,
        pointer,
    ))
}

/// The identity 3×3 transform in row order.
const IDENTITY: [f64; 9] = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];

/// `DCM_relative_transform_transform`: write the transform of a relative transform node and give 0
/// (`DCM_RELATIVE_TRANSFORM_TRANSFORM_SPECIFIED`), or write nothing and give 1 (`..._IDENTITY`).
///
/// With a profile of COMSOL ([`Profile::is_comsol`]), the callback always writes a transform (the identity if the
/// scenario gives none) and gives 0, as `BasicCGHandler::DCM_relative_transform_transform` (BCH 0x46960) does.
unsafe extern "C" fn relative_transform_transform(
    matrix: *mut [f64; 3],
    pointer: *mut c_void,
) -> ffi::DCM_relative_transform_transform_return {
    let code = callback("relative_transform_transform", 1, |session| {
        let id = app(pointer)?;
        let record = Record::args(vec![Value::App(id)]);
        let comsol = session.model.profile().is_comsol();
        let given = session.model.pattern(id)?.matrix;
        let Some(m) = given.or_else(|| comsol.then_some(IDENTITY)) else {
            return Ok((record.result(Value::Int(1)), 1));
        };
        // SAFETY: the library gives `double[3][3]`, nine writable values in row order.
        unsafe { write_out(matrix.cast::<f64>(), m)? };
        Ok((record.out(vec![Value::doubles(&m)]).result(Value::Int(0)), 0))
    });
    ffi::DCM_relative_transform_transform_return(code)
}

/// `DCM_copy_transform`: write the transform from the original to the copy, and give 0. Without a matrix in the
/// scenario, the callback writes the identity, as the default of the library does.
unsafe extern "C" fn copy_transform(copy: *mut c_void, original: *mut c_void, matrix: *mut [f64; 3]) -> c_int {
    callback("copy_transform", 0, |session| {
        let id = app(copy)?;
        let m = session.model.pattern(id)?.matrix.unwrap_or(IDENTITY);
        // SAFETY: the library gives `double[3][3]`, nine writable values in row order.
        unsafe { write_out(matrix.cast::<f64>(), m)? };
        let args = vec![Value::App(id), session.pointer(original)];
        Ok((
            Record::args(args).out(vec![Value::doubles(&m)]).result(Value::Int(0)),
            0,
        ))
    })
}

/// `DCM_update_copy_transform`: record the solved transform from the original to the copy.
unsafe extern "C" fn update_copy_transform(copy: *mut c_void, original: *mut c_void, matrix: *mut [f64; 3]) {
    callback("update_copy_transform", (), |session| {
        if matrix.is_null() {
            return Err("the library gave a null matrix".to_owned());
        }
        // SAFETY: the library gives `double[3][3]`, nine values in row order.
        let m: [f64; 9] = unsafe { matrix.cast::<[f64; 9]>().read_unaligned() };
        let args = vec![session.pointer(copy), session.pointer(original), Value::doubles(&m)];
        Ok((Record::args(args), ()))
    });
}

/// `DCM_equation_type`: give the `DCM_e_type` of an equation of the model.
unsafe extern "C" fn equation_type(pointer: *mut c_void) -> ffi::DCM_e_type {
    let linear = ffi::DCM_e_type::DCM_LINEAR_EQUATION;
    callback("equation_type", linear, |session| {
        let id = app(pointer)?;
        let kind = session.model.equation(id)?.e_type;
        Ok((
            Record::args(vec![Value::App(id)]).result(Value::Int(kind.into())),
            ffi::DCM_e_type(kind),
        ))
    })
}

/// `DCM_equation_constant_value`: give the constant k of an equation of the model.
unsafe extern "C" fn equation_constant_value(pointer: *mut c_void) -> f64 {
    callback("equation_constant_value", 0.0, |session| {
        let id = app(pointer)?;
        let constant = session.model.equation(id)?.constant;
        Ok((
            Record::args(vec![Value::App(id)]).result(Value::F64(constant.into())),
            constant,
        ))
    })
}

/// Return the coefficient of the first term of the model among `pointers`, or of the first term of an equation
/// among `pointers` whose node is among `pointers`. O(n) in the terms of the equation.
fn coefficient(session: &Session, pointers: &[*mut c_void]) -> Result<f64, String> {
    let ids: Vec<u32> = pointers.iter().filter_map(|&pointer| app_id(pointer)).collect();
    if let Some(term) = ids.iter().find_map(|&id| session.model.term(id).ok()) {
        return Ok(term.coefficient);
    }
    for &id in &ids {
        if let Ok(equation) = session.model.equation(id) {
            for &term_id in &equation.terms {
                let term = session.model.term(term_id)?;
                if ids.contains(&term.node) {
                    return Ok(term.coefficient);
                }
            }
        }
    }
    Err(format!("the pointers {ids:?} give no term of the model"))
}

/// `DCM_equation_coefficient_value`: give the coefficient of a term. The library gives three pointers (notes,
/// section 47.3), and the callback finds the term from them.
unsafe extern "C" fn equation_coefficient_value(
    pointer1: *mut c_void,
    pointer2: *mut c_void,
    pointer3: *mut c_void,
) -> f64 {
    callback("equation_coefficient_value", 0.0, |session| {
        let args = vec![
            session.pointer(pointer1),
            session.pointer(pointer2),
            session.pointer(pointer3),
        ];
        let value = coefficient(session, &[pointer1, pointer2, pointer3])?;
        Ok((Record::args(args).result(Value::F64(value.into())), value))
    })
}

/// `DCM_equation_residual`: write the residual r = k + Σ c·x of an equation. As COMSOL does, the callback reads the
/// value of each variable with `DCM_value` (refer to [`ValueReader`]).
unsafe extern "C" fn equation_residual(pointer: *mut c_void, values: *mut f64) -> ffi::DCM_equation_status {
    let fail = ffi::DCM_equation_status::DCM_EQUATION_FAIL;
    callback("equation_residual", fail, |session| {
        let id = app(pointer)?;
        let reader = session.values.as_ref();
        let residual = session
            .model
            .residual(id, |v| reader.and_then(|reader| reader.read(v)))?;
        // SAFETY: the library gives room for the residual (`DCM2_non_linear_equation::residual`, 0x45c9c0).
        unsafe { write_out(values, [residual])? };
        let ok = ffi::DCM_equation_status::DCM_EQUATION_OK;
        Ok((
            Record::args(vec![Value::App(id)])
                .out(vec![Value::doubles(&[residual])])
                .result(Value::Int(ok.0.into())),
            ok,
        ))
    })
}

/// The body of the two derivative callbacks: write the coefficient of the term that the three pointers give.
fn derivative(name: &'static str, pointers: [*mut c_void; 3], values: *mut f64) -> ffi::DCM_equation_status {
    let fail = ffi::DCM_equation_status::DCM_EQUATION_FAIL;
    callback(name, fail, |session| {
        let args = pointers.iter().map(|&pointer| session.pointer(pointer)).collect();
        let value = coefficient(session, &pointers)?;
        // SAFETY: the library gives room for one derivative (the frustum signature has one `double *`).
        unsafe { write_out(values, [value])? };
        let ok = ffi::DCM_equation_status::DCM_EQUATION_OK;
        Ok((
            Record::args(args)
                .out(vec![Value::doubles(&[value])])
                .result(Value::Int(ok.0.into())),
            ok,
        ))
    })
}

/// `DCM_equation_derivative_value`: write the derivative of an equation for a term, which is its coefficient.
unsafe extern "C" fn equation_derivative_value(
    pointer1: *mut c_void,
    pointer2: *mut c_void,
    pointer3: *mut c_void,
    values: *mut f64,
) -> ffi::DCM_equation_status {
    derivative("equation_derivative_value", [pointer1, pointer2, pointer3], values)
}

/// `DCM_equation_p_node_derivative_value`: write the derivative of an equation for a p node term, which is its
/// coefficient.
unsafe extern "C" fn equation_p_node_derivative_value(
    pointer1: *mut c_void,
    pointer2: *mut c_void,
    pointer3: *mut c_void,
    values: *mut f64,
) -> ffi::DCM_equation_status {
    derivative(
        "equation_p_node_derivative_value",
        [pointer1, pointer2, pointer3],
        values,
    )
}

/// The body of the callbacks with one integer and the application pointer.
fn one_int(name: &'static str, value: c_int, pointer: *mut c_void) {
    callback(name, (), |session| {
        let node = session.pointer(pointer);
        Ok((Record::args(vec![Value::Int(value.into()), node]), ()))
    });
}

/// `DCM_d_satisfied_status`: record the satisfied status of a dimension.
unsafe extern "C" fn d_satisfied_status(status: ffi::DCM_satisfied_status, pointer: *mut c_void) {
    one_int("d_satisfied_status", status.0, pointer);
}

/// `DCM_r_satisfied_status`: record the satisfied status of an r node.
unsafe extern "C" fn r_satisfied_status(status: ffi::DCM_satisfied_status, pointer: *mut c_void) {
    one_int("r_satisfied_status", status.0, pointer);
}

/// `DCM_e_satisfied_status`: record the satisfied status of an equation.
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

/// `DCM_circle_inverted`: record that a circle is inverted.
unsafe extern "C" fn circle_inverted(pointer: *mut c_void) {
    pointer_only("circle_inverted", pointer);
}

/// `DCM_circle_just_inverted`: record that a circle became inverted in this solve.
unsafe extern "C" fn circle_just_inverted(pointer: *mut c_void) {
    pointer_only("circle_just_inverted", pointer);
}

/// `DCM_erased_node`: record an erased node, and forget the number of its library pointer.
///
/// The arguments are the node type, the node of the library, and the application pointer (measured).
unsafe extern "C" fn erased_node(node_type: ffi::DCM_node_type, pointer1: *mut c_void, pointer2: *mut c_void) {
    callback("erased_node", (), |session| {
        let first = session.pointer(pointer1);
        let second = session.pointer(pointer2);
        session.forget(pointer1);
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
    let _ = stderr.flush();
    // SAFETY: `_exit` stops the process at once. It runs no destructor of the original, because the state
    // of the original is not known at this point. After this callback, the library calls a null pointer.
    unsafe { _exit(EXIT_UNREGISTERED) }
}

/// The value of `DCM_debug_message_type` for an unregistered function.
const UNREGISTERED: c_int = ffi::DCM_debug_message_type::DCM_DEBUG_MESSAGE_UNREGISTERED_FRUSTUM_FUNCTION.0;

/// `DCM_integration_debug_message`: record a message of the library.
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

/// `DCM_debug_message`: record a message of the library.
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

/// The body of the optional queries that return an enum value: the answer of the scenario, or the answer of the
/// profile (refer to [`Profile::answer`]), or the default of the library.
fn query(name: &'static str, enum_name: &str, default: i64, pointer: *mut c_void) -> c_int {
    let fallback = c_int::try_from(default).unwrap_or_default();
    callback(name, fallback, |session| {
        let node = session.pointer(pointer);
        let answer = match app_id(pointer).and_then(|id| session.model.answer(id, name)) {
            Some(answer) => answer.resolve_int(enum_name).map_err(|error| error.to_string())?,
            None => session.model.profile().answer(name).unwrap_or(fallback),
        };
        Ok((Record::args(vec![node]).result(Value::Int(answer.into())), answer))
    })
}

/// `DCM_dd_alignment`: give the alignment of a directed distance.
unsafe extern "C" fn dd_alignment(pointer: *mut c_void) -> ffi::DCM_alignment {
    ffi::DCM_alignment(query("dd_alignment", "DCM_alignment", 0, pointer))
}

/// `DCM_dimension_alignment`: give the alignment of a dimension.
unsafe extern "C" fn dimension_alignment(pointer: *mut c_void) -> ffi::DCM_alignment {
    ffi::DCM_alignment(query("dimension_alignment", "DCM_alignment", 0, pointer))
}

/// `DCM_symmetry_alignment`: give the alignment of a symmetric constraint.
unsafe extern "C" fn symmetry_alignment(pointer: *mut c_void) -> ffi::DCM_sym_alignment {
    ffi::DCM_sym_alignment(query("symmetry_alignment", "DCM_sym_alignment", 0, pointer))
}

/// `DCM_tangent_alignment`: give the alignment of a tangent.
unsafe extern "C" fn tangent_alignment(pointer: *mut c_void) -> ffi::DCM_tan_alignment {
    let free = ffi::DCM_tan_alignment::DCM_TAN_ALIGNMENT_FREE.0;
    ffi::DCM_tan_alignment(query("tangent_alignment", "DCM_tan_alignment", free.into(), pointer))
}

/// `DCM_circle_allow_zero_radius`: tell if a circle can have the radius zero.
unsafe extern "C" fn circle_allow_zero_radius(pointer: *mut c_void) -> ffi::DCM_allow_zero_radius {
    let default = ffi::DCM_allow_zero_radius::DCM_ALLOW_ZERO_RADIUS_DEFAULT.0;
    ffi::DCM_allow_zero_radius(query(
        "circle_allow_zero_radius",
        "DCM_allow_zero_radius",
        default.into(),
        pointer,
    ))
}

/// `DCM_circle_allow_inversion`: tell if a circle can become inverted.
unsafe extern "C" fn circle_allow_inversion(pointer: *mut c_void) -> ffi::DCM_allow_circle_inversion {
    let default = ffi::DCM_allow_circle_inversion::DCM_ALLOW_CIRCLE_INVERSION_DEFAULT.0;
    ffi::DCM_allow_circle_inversion(query(
        "circle_allow_inversion",
        "DCM_allow_circle_inversion",
        default.into(),
        pointer,
    ))
}

/// `DCM_dimension_rigid`: tell if a dimension is rigid.
unsafe extern "C" fn dimension_rigid(pointer: *mut c_void) -> ffi::DCM_d_rigidity {
    ffi::DCM_d_rigidity(query("dimension_rigid", "DCM_d_rigidity", 0, pointer))
}

/// `DCM_normal_alignment`: give the alignment of a normal constraint. The default of the library is `FREE`.
unsafe extern "C" fn normal_alignment(
    pointer1: *mut c_void,
    pointer2: *mut c_void,
    pointer3: *mut c_void,
) -> ffi::DCM_norm_alignment {
    let free = ffi::DCM_norm_alignment::DCM_NORM_ALIGNMENT_FREE;
    callback("normal_alignment", free, |session| {
        let args = vec![
            session.pointer(pointer1),
            session.pointer(pointer2),
            session.pointer(pointer3),
        ];
        let answer = match app_id(pointer1).and_then(|id| session.model.answer(id, "normal_alignment")) {
            Some(answer) => ffi::DCM_norm_alignment(
                answer
                    .resolve_int("DCM_norm_alignment")
                    .map_err(|error| error.to_string())?,
            ),
            None => free,
        };
        Ok((Record::args(args).result(Value::Int(answer.0.into())), answer))
    })
}

/// `DCM_dimension_half_space`: give the half spaces of a dimension.
///
/// As the default of the library (`default_half_space`), the callback does not change the two outputs. The log
/// records the values that the outputs hold.
///
/// With a profile of COMSOL ([`Profile::is_comsol`]), the callback writes 0 (`DCM_HALF_SPACE_NOT_SPECIFIED`) into
/// each output that is not null, as `CGDimension::half_space` (BCH 0x6a460) and the 5-argument `CGDistance` (BCH
/// 0x6f900) do.
unsafe extern "C" fn dimension_half_space(
    pointer1: *mut c_void,
    pointer2: *mut c_void,
    pointer3: *mut c_void,
    half_space1: *mut ffi::DCM_half_space,
    half_space2: *mut ffi::DCM_half_space,
) {
    callback("dimension_half_space", (), |session| {
        let args = vec![
            session.pointer(pointer1),
            session.pointer(pointer2),
            session.pointer(pointer3),
        ];
        if session.model.profile().is_comsol() {
            for h in [half_space1, half_space2] {
                if !h.is_null() {
                    // SAFETY: the library gives a pointer to one of its `DCM_half_space` variables, or null.
                    unsafe { h.write(ffi::DCM_half_space(0)) };
                }
            }
        }
        let read = |h: *mut ffi::DCM_half_space| {
            if h.is_null() {
                Value::Null
            } else {
                // SAFETY: the library gives a pointer to one of its `DCM_half_space` variables, or null.
                Value::Int(unsafe { h.read() }.0.into())
            }
        };
        let out = vec![read(half_space1), read(half_space2)];
        Ok((Record::args(args).out(out), ()))
    });
}

/// The query callbacks of the second variant of each scenario: the read callbacks with a default of the library
/// that `add_d` and the cache refresh call (notes, sections 96.5 and 97.4).
pub const QUERY_CALLBACKS: [&str; 7] = [
    "directed_distance",
    "dd_alignment",
    "dimension_alignment",
    "tangent_alignment",
    "dimension_rigid",
    "dimension_half_space",
    "normal_alignment",
];

/// `DCM_directed_distance`: tell if a distance has a direction. For a dimension with a direction in the model
/// ([`crate::model::Dimension::direction`]), the callback writes the direction and gives `DCM_FIXED_DIRECTION` (1).
/// COMSOL does the same for the displacement of a `Copy`. A different node gives `DCM_NOT_DIRECTED`, the default of
/// the library. The callback does not write the line output, which only the other directed types use.
unsafe extern "C" fn directed_distance(
    pointer: *mut c_void,
    values: *mut f64,
    _pointers: *mut *mut c_void,
) -> ffi::DCM_directed_type {
    callback(
        "directed_distance",
        ffi::DCM_directed_type::DCM_NOT_DIRECTED,
        |session| {
            let direction = app_id(pointer).and_then(|id| session.model.dimension(id).ok()?.direction);
            let node = session.pointer(pointer);
            let Some(direction) = direction else {
                let answer = ffi::DCM_directed_type::DCM_NOT_DIRECTED;
                return Ok((Record::args(vec![node]).result(Value::Int(answer.0.into())), answer));
            };
            // SAFETY: the library gives room for two values (the direction of `DCM2_dimension_data`, 0x385520).
            unsafe { write_out(values, direction)? };
            let record = Record::args(vec![node]).out(vec![Value::doubles(&direction)]);
            Ok((record.result(Value::Int(1)), ffi::DCM_directed_type(1)))
        },
    )
}

/// `DCM_dimension_point`: tell if the application has a help point of the dimension `pointer1` on the geometry
/// `pointer2`. For a geometry in the help points of the dimension ([`Model::help_point`]), the callback writes the
/// point and gives `DCM_TRUE`, as `CGDimension::dimension_point` of COMSOL (BCH 0x6b830) does. For a different
/// geometry, it gives `DCM_FALSE` and does not change the buffer.
unsafe extern "C" fn dimension_point(values: *mut f64, pointer1: *mut c_void, pointer2: *mut c_void) -> c_longlong {
    // The library has no default for this field, and it calls it in `DCM_add_d` for a tangent (measured).
    callback("dimension_point", 0, |session| {
        let first = session.pointer(pointer1);
        let second = session.pointer(pointer2);
        let known = app_id(pointer1)
            .zip(app_id(pointer2))
            .and_then(|(d, g)| session.model.help_point(d, g));
        let record = Record::args(vec![first, second]);
        let Some(point) = known else {
            return Ok((record.result(Value::Int(0)), 0));
        };
        // SAFETY: the library gives room for two values (the journal writes them with `vector2`).
        unsafe { write_out(values, point)? };
        Ok((record.out(vec![Value::doubles(&point)]).result(Value::Int(1)), 1))
    })
}

/// `DCM_abort_dcm`: tell if the library must stop. The answer is always `DCM_FALSE`.
unsafe extern "C" fn abort_dcm(pointer: *mut c_void) -> c_longlong {
    callback("abort_dcm", 0, |session| {
        let system = session.pointer(pointer);
        Ok((Record::args(vec![system]).result(Value::Int(0)), 0))
    })
}

/// `DCM_abort`: tell if the library must stop. The answer is always `DCM_FALSE`.
unsafe extern "C" fn abort() -> c_int {
    callback("abort", 0, |_| Ok((Record::args(Vec::new()).result(Value::Int(0)), 0)))
}

/// `DCM_ellipse_center`: write the center of an ellipse. For a geometry that is not an ellipse, the call records an
/// error.
unsafe extern "C" fn ellipse_center(values: *mut f64, pointer: *mut c_void) {
    // SAFETY: the library gives a buffer of two values.
    unsafe {
        vector("ellipse_center", values, pointer, |shape| match shape {
            Shape::Ellipse { center, .. } => Some(*center),
            _ => None,
        });
    }
}

/// `DCM_ellipse_direction`: write the major direction of an ellipse. For a geometry that is not an ellipse, the call
/// records an error.
unsafe extern "C" fn ellipse_direction(values: *mut f64, pointer: *mut c_void) {
    // SAFETY: the library gives a buffer of two values.
    unsafe {
        vector("ellipse_direction", values, pointer, |shape| match shape {
            Shape::Ellipse { direction, .. } => Some(*direction),
            _ => None,
        });
    }
}

/// Return the major radius (`major` true) or the minor radius of an ellipse shape, or `None` for a different shape.
#[must_use]
pub fn ellipse_radius_of(shape: &Shape, major: bool) -> Option<f64> {
    match shape {
        Shape::Ellipse {
            major_radius,
            minor_radius,
            ..
        } => Some(if major { *major_radius } else { *minor_radius }),
        _ => None,
    }
}

/// The body of `ellipse_major_radius` and `ellipse_minor_radius`. For a geometry that is not an ellipse, the call
/// records an error and gives 0.
fn ellipse_radius(name: &'static str, major: bool, pointer: *mut c_void) -> f64 {
    callback(name, 0.0, |session| {
        let id = app(pointer)?;
        let shape = session.model.shape(id)?;
        let radius = ellipse_radius_of(shape, major)
            .ok_or_else(|| format!("app#{id} is a {shape:?}, and {name} does not apply"))?;
        Ok((
            Record::args(vec![Value::App(id)]).result(Value::F64(radius.into())),
            radius,
        ))
    })
}

/// `DCM_ellipse_major_radius`: give the major radius of an ellipse.
unsafe extern "C" fn ellipse_major_radius(pointer: *mut c_void) -> f64 {
    ellipse_radius("ellipse_major_radius", true, pointer)
}

/// `DCM_ellipse_minor_radius`: give the minor radius of an ellipse.
unsafe extern "C" fn ellipse_minor_radius(pointer: *mut c_void) -> f64 {
    ellipse_radius("ellipse_minor_radius", false, pointer)
}

/// The body of `g_transform_bias` and `v_transform_bias`: write the weight 0 and give 0 (`DCM_TRANSFORM_BIAS_NONE`).
///
/// The defaults of the library (0x541040, 0x541290) give the same answer. `ClientCGHandler::DCM_transform_bias` of
/// COMSOL (CDE 0x2aa70) gives it for an entity with no value in its bias map. The scenario format has no bias value.
///
/// # Safety
///
/// `weight` must be null or point to one writable `f64`.
unsafe fn transform_bias(name: &'static str, pointer: *mut c_void, weight: *mut f64) -> ffi::DCM_transform_bias {
    let none = ffi::DCM_transform_bias(0);
    callback(name, none, |session| {
        let node = session.pointer(pointer);
        // SAFETY: the caller guarantees that `weight` is null or points to one writable `f64`.
        unsafe { write_out(weight, [0.0])? };
        Ok((
            Record::args(vec![node])
                .out(vec![Value::doubles(&[0.0])])
                .result(Value::Int(0)),
            none,
        ))
    })
}

/// `DCM_g_transform_bias`: give the transform bias of a geometry.
unsafe extern "C" fn g_transform_bias(pointer: *mut c_void, weight: *mut f64) -> ffi::DCM_transform_bias {
    // SAFETY: the library gives one writable `double` (`DCM2_resolving_bias::update_cache`, 0x8fc1f0).
    unsafe { transform_bias("g_transform_bias", pointer, weight) }
}

/// `DCM_v_transform_bias`: give the transform bias of a variable.
unsafe extern "C" fn v_transform_bias(pointer: *mut c_void, weight: *mut f64) -> ffi::DCM_transform_bias {
    // SAFETY: the library gives one writable `double`, as for `g_transform_bias`.
    unsafe { transform_bias("v_transform_bias", pointer, weight) }
}

/// Return the log values of the library pointers `pointers`.
fn pointers<const N: usize>(session: &mut Session, pointers: [*mut c_void; N]) -> Vec<Value> {
    pointers.iter().map(|&pointer| session.pointer(pointer)).collect()
}

/// Read `N` values of an input buffer of the library for the log, or null for a null pointer.
///
/// # Safety
///
/// `values` must be null or point to `N` readable `f64` values.
unsafe fn read_in<const N: usize>(values: *const f64) -> Value {
    if values.is_null() {
        return Value::Null;
    }
    // SAFETY: the pointer is not null, and the caller guarantees `N` readable values.
    let data: [f64; N] = unsafe { values.cast::<[f64; N]>().read_unaligned() };
    Value::doubles(&data)
}

/// `DCM_equal_distance_dimension_point`: tell if the application has a help point of an EQUAL_DISTANCE dimension. The
/// answer is always `DCM_FALSE`, as the default of the library (0x540f10) gives.
///
/// `CGEqDistance::dimension_point` of COMSOL (BCH 0x755a0) reads a map of the dimension. The scenario format has no
/// stored help point.
unsafe extern "C" fn equal_distance_dimension_point(
    _values: *mut f64,
    d: *mut c_void,
    g1: *mut c_void,
    g2: *mut c_void,
) -> c_longlong {
    callback("equal_distance_dimension_point", 0, |session| {
        let args = pointers(session, [d, g1, g2]);
        Ok((Record::args(args).result(Value::Int(0)), 0))
    })
}

/// `DCM_dimension_point_update`: record the new help point of a dimension on a geometry.
///
/// `CGDimension::dimension_point_update` of COMSOL (BCH 0x6b8c0) writes the point into the entry (geometry id, -1) of
/// the map at +0x40 of the dimension. If the map has no such entry, it throws `flbase::Exception` through the library.
/// The callback changes a help point of the model ([`Model::update_help_point`]) only. For a geometry with no help
/// point, it keeps no point, thus `dimension_point` stays `DCM_FALSE`.
unsafe extern "C" fn dimension_point_update(values: *mut f64, d: *mut c_void, g: *mut c_void) -> c_int {
    callback("dimension_point_update", 0, |session| {
        // SAFETY: the library gives the two values of the help point.
        let point = unsafe { read_in::<2>(values) };
        if let (Value::Doubles(xy), Some(d), Some(g)) = (&point, app_id(d), app_id(g)) {
            session.model.update_help_point(d, g, [xy[0].value(), xy[1].value()]);
        }
        let mut args = vec![point];
        args.extend(pointers(session, [d, g]));
        Ok((Record::args(args), 0))
    })
}

/// `DCM_equal_distance_dimension_point_update`: record the new help point of an EQUAL_DISTANCE dimension.
unsafe extern "C" fn equal_distance_dimension_point_update(
    values: *mut f64,
    d: *mut c_void,
    g1: *mut c_void,
    g2: *mut c_void,
) {
    callback("equal_distance_dimension_point_update", (), |session| {
        // SAFETY: the library gives the two values of the help point.
        let point = unsafe { read_in::<2>(values) };
        let mut args = vec![point];
        args.extend(pointers(session, [d, g1, g2]));
        Ok((Record::args(args), ()))
    })
}

/// `DCM_winding_angle_start_value`: give the start value of a winding angle. The answer is always 0 with no value, as
/// the default of the library (0x541030) gives. The scenario format has no `CGArcLength`.
unsafe extern "C" fn winding_angle_start_value(_values: *mut f64, pointer: *mut c_void) -> c_int {
    callback("winding_angle_start_value", 0, |session| {
        let node = session.pointer(pointer);
        Ok((Record::args(vec![node]).result(Value::Int(0)), 0))
    })
}

/// Return the help parameter of the model for the application pointers `d` and `g`, or `None`.
fn model_help_parameter(session: &Session, d: *mut c_void, g: *mut c_void) -> Option<f64> {
    session.model.help_parameter(app_id(d)?, app_id(g)?)
}

/// `DCM_dimension_parameter`: give the parameter of the help point of a dimension on a parametric geometry. The
/// original has no default. The answer is the help parameter of the scenario, or 0 with no value. COMSOL throws with
/// no value (notes, section 123.5).
unsafe extern "C" fn dimension_parameter(d: *mut c_void, g: *mut c_void) -> f64 {
    callback("dimension_parameter", 0.0, |session| {
        let value = model_help_parameter(session, d, g).unwrap_or(0.0);
        let args = pointers(session, [d, g]);
        Ok((Record::args(args).result(Value::F64(value.into())), value))
    })
}

/// `DCM_dimension_parameters`: write the two parameters of a dimension. With no value in the scenario, the callback
/// writes two zero values, as the default of the library (0x540f70) does.
unsafe extern "C" fn dimension_parameters(d: *mut c_void, values: *mut f64) {
    callback("dimension_parameters", (), |session| {
        let pair = app_id(d).map_or([0.0; 2], |id| session.model.parameters(id));
        let node = session.pointer(d);
        // SAFETY: the library gives room for two values (the default writes 16 bytes).
        unsafe { write_out(values, pair)? };
        Ok((Record::args(vec![node]).out(vec![Value::doubles(&pair)]), ()))
    });
}

/// `DCM_equal_distance_dimension_parameter`: write the parameter 0 and give 1, as the default of the library
/// (0x540f90) does.
unsafe extern "C" fn equal_distance_dimension_parameter(
    d: *mut c_void,
    g1: *mut c_void,
    g2: *mut c_void,
    values: *mut f64,
) -> ffi::DCM_equal_distance_parameter {
    let answer = ffi::DCM_equal_distance_parameter(1);
    callback("equal_distance_dimension_parameter", answer, |session| {
        let args = pointers(session, [d, g1, g2]);
        // SAFETY: the library gives one writable `double`.
        unsafe { write_out(values, [0.0])? };
        Ok((
            Record::args(args)
                .out(vec![Value::doubles(&[0.0])])
                .result(Value::Int(1)),
            answer,
        ))
    })
}

/// `DCM_ellipse_dimension_parameter`: with a help parameter in the scenario, write it and give 0
/// (`DCM_ELLIPSE_PARAMETER_PARAMETER`), as COMSOL does (BCH 0x6a480). Else give 1 with no value, as the default of
/// the library (0x540fb0) does.
unsafe extern "C" fn ellipse_dimension_parameter(
    d: *mut c_void,
    g: *mut c_void,
    values: *mut f64,
) -> ffi::DCM_ellipse_parameter {
    let vector = ffi::DCM_ellipse_parameter(1);
    callback("ellipse_dimension_parameter", vector, |session| {
        let value = model_help_parameter(session, d, g);
        let args = pointers(session, [d, g]);
        let Some(value) = value else {
            return Ok((Record::args(args).result(Value::Int(1)), vector));
        };
        // SAFETY: the library gives one writable `double` (0x546270 writes 0 into it before the call).
        unsafe { write_out(values, [value])? };
        Ok((
            Record::args(args)
                .out(vec![Value::doubles(&[value])])
                .result(Value::Int(0)),
            ffi::DCM_ellipse_parameter(0),
        ))
    })
}

/// `DCM_dimension_parameter_update`: record the new parameter of the help point of a dimension, and write it into
/// the model.
unsafe extern "C" fn dimension_parameter_update(value: f64, d: *mut c_void, g: *mut c_void) {
    callback("dimension_parameter_update", (), |session| {
        if let (Some(d), Some(g)) = (app_id(d), app_id(g)) {
            session.model.set_help_parameter(d, g, value)?;
        }
        let mut args = vec![Value::F64(value.into())];
        args.extend(pointers(session, [d, g]));
        Ok((Record::args(args), ()))
    });
}

/// `DCM_dimension_parameters_update`: record the two new parameters of a dimension, and write them into the model.
unsafe extern "C" fn dimension_parameters_update(d: *mut c_void, values: *mut f64) {
    callback("dimension_parameters_update", (), |session| {
        let node = session.pointer(d);
        if let Some(id) = app_id(d)
            && !values.is_null()
        {
            // SAFETY: the pointer is not null, and the library gives the two values that `dimension_parameters` gets.
            let pair = unsafe { values.cast::<[f64; 2]>().read_unaligned() };
            session.model.set_parameters(id, pair)?;
        }
        // SAFETY: the library gives the two values that `dimension_parameters` gets.
        let data = unsafe { read_in::<2>(values) };
        Ok((Record::args(vec![node, data]), ()))
    });
}

/// `DCM_equal_distance_dimension_parameter_update`: record the new parameter of an EQUAL_DISTANCE dimension.
unsafe extern "C" fn equal_distance_dimension_parameter_update(
    value: f64,
    d: *mut c_void,
    g1: *mut c_void,
    g2: *mut c_void,
) {
    callback("equal_distance_dimension_parameter_update", (), |session| {
        let mut args = vec![Value::F64(value.into())];
        args.extend(pointers(session, [d, g1, g2]));
        Ok((Record::args(args), ()))
    });
}

/// `DCM_spline_changed`: record that the library changed a spline.
unsafe extern "C" fn spline_changed(pointer: *mut c_void) {
    pointer_only("spline_changed", pointer);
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

/// The callbacks of the application, in the sequence of the fields of `DCM_frustum_functions`, then the optional
/// callbacks of the module `misc` (tasks CB.C1 thru CB.X6) in the sequence of their tasks.
///
/// The base set (`optional: false`) holds the geometry and dimension inputs, `dimension_point`, all
/// outputs and statuses, `erased_node`, and `integration_debug_message`. The optional queries answer with
/// the value of the scenario (`answers`), or with the default of the library (notes, section 12.3).
///
/// `debug_message` is optional: when `integration_debug_message` is registered, the library does not
/// use `debug_message`. If the two are registered, the registration gives a message of type 1,
/// "integration_debug_message hides deprecated function debug_message" (measured).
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
        name: "ellipse_center",
        optional: true,
        install: |t| t.ellipse_center = Some(ellipse_center),
    },
    CallbackInfo {
        name: "ellipse_direction",
        optional: true,
        install: |t| t.ellipse_direction = Some(ellipse_direction),
    },
    CallbackInfo {
        name: "ellipse_major_radius",
        optional: true,
        install: |t| t.ellipse_major_radius = Some(ellipse_major_radius),
    },
    CallbackInfo {
        name: "ellipse_minor_radius",
        optional: true,
        install: |t| t.ellipse_minor_radius = Some(ellipse_minor_radius),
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
        name: "g_transform_bias",
        optional: true,
        install: |t| t.g_transform_bias = Some(g_transform_bias),
    },
    CallbackInfo {
        name: "v_transform_bias",
        optional: true,
        install: |t| t.v_transform_bias = Some(v_transform_bias),
    },
    CallbackInfo {
        name: "relative_transform_transform",
        optional: true,
        install: |t| t.relative_transform_transform = Some(relative_transform_transform),
    },
    CallbackInfo {
        name: "copy_transform",
        optional: true,
        install: |t| t.copy_transform = Some(copy_transform),
    },
    CallbackInfo {
        name: "pattern_start_value",
        optional: true,
        install: |t| t.pattern_start_value = Some(pattern_start_value),
    },
    CallbackInfo {
        name: "pattern_2d_start_value",
        optional: true,
        install: |t| t.pattern_2d_start_value = Some(pattern_2d_start_value),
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
        name: "dimension_point_update",
        optional: true,
        install: |t| t.dimension_point_update = Some(dimension_point_update),
    },
    CallbackInfo {
        name: "equal_distance_dimension_point",
        optional: true,
        install: |t| t.equal_distance_dimension_point = Some(equal_distance_dimension_point),
    },
    CallbackInfo {
        name: "equal_distance_dimension_point_update",
        optional: true,
        install: |t| t.equal_distance_dimension_point_update = Some(equal_distance_dimension_point_update),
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
        name: "pattern_multiplier",
        optional: true,
        install: |t| t.pattern_multiplier = Some(pattern_multiplier),
    },
    CallbackInfo {
        name: "pattern_2d_multipliers",
        optional: true,
        install: |t| t.pattern_2d_multipliers = Some(pattern_2d_multipliers),
    },
    CallbackInfo {
        name: "tangent_alignment",
        optional: true,
        install: |t| t.tangent_alignment = Some(tangent_alignment),
    },
    CallbackInfo {
        name: "normal_alignment",
        optional: true,
        install: |t| t.normal_alignment = Some(normal_alignment),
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
        name: "circular_pattern_alignment",
        optional: true,
        install: |t| t.circular_pattern_alignment = Some(circular_pattern_alignment),
    },
    CallbackInfo {
        name: "dimension_rigid",
        optional: true,
        install: |t| t.dimension_rigid = Some(dimension_rigid),
    },
    CallbackInfo {
        name: "dimension_half_space",
        optional: true,
        install: |t| t.dimension_half_space = Some(dimension_half_space),
    },
    CallbackInfo {
        name: "winding_angle_start_value",
        optional: true,
        install: |t| t.winding_angle_start_value = Some(winding_angle_start_value),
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
        name: "pattern_value_update",
        optional: true,
        install: |t| t.pattern_value_update = Some(pattern_value_update),
    },
    CallbackInfo {
        name: "pattern_2d_value_update",
        optional: true,
        install: |t| t.pattern_2d_value_update = Some(pattern_2d_value_update),
    },
    CallbackInfo {
        name: "size_transform",
        optional: false,
        install: |t| t.size_transform = Some(size_transform),
    },
    CallbackInfo {
        name: "update_copy_transform",
        optional: true,
        install: |t| t.update_copy_transform = Some(update_copy_transform),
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
    // The parametric curves (fields 62 to 73): refer to `frustum/parametric.rs`.
    CallbackInfo {
        name: "parametric_limits",
        optional: true,
        install: |t| t.parametric_limits = Some(parametric::parametric_limits),
    },
    CallbackInfo {
        name: "parametric_period",
        optional: true,
        install: |t| t.parametric_period = Some(parametric::parametric_period),
    },
    CallbackInfo {
        name: "parametric_direction",
        optional: true,
        install: |t| t.parametric_direction = Some(parametric::parametric_direction),
    },
    CallbackInfo {
        name: "parametric_evaluator",
        optional: true,
        install: |t| t.parametric_evaluator = Some(parametric::parametric_evaluator),
    },
    CallbackInfo {
        name: "parametric_n_discons",
        optional: true,
        install: |t| t.parametric_n_discons = Some(parametric::parametric_n_discons),
    },
    CallbackInfo {
        name: "parametric_discon_data",
        optional: true,
        install: |t| t.parametric_discon_data = Some(parametric::parametric_discon_data),
    },
    CallbackInfo {
        name: "p_node_discon_side",
        optional: true,
        install: |t| t.p_node_discon_side = Some(parametric::p_node_discon_side),
    },
    CallbackInfo {
        name: "parametric_extension_data",
        optional: true,
        install: |t| t.parametric_extension_data = Some(parametric::parametric_extension_data),
    },
    CallbackInfo {
        name: "parametric_extension_parameters",
        optional: true,
        install: |t| t.parametric_extension_parameters = Some(parametric::parametric_extension_parameters),
    },
    CallbackInfo {
        name: "parametric_extension_evaluator",
        optional: true,
        install: |t| t.parametric_extension_evaluator = Some(parametric::parametric_extension_evaluator),
    },
    CallbackInfo {
        name: "parametric_regenerate",
        optional: true,
        install: |t| t.parametric_regenerate = Some(parametric::parametric_regenerate),
    },
    CallbackInfo {
        name: "parametric_undo_regenerate",
        optional: true,
        install: |t| t.parametric_undo_regenerate = Some(parametric::parametric_undo_regenerate),
    },
    CallbackInfo {
        name: "dimension_parameter",
        optional: true,
        install: |t| t.dimension_parameter = Some(dimension_parameter),
    },
    CallbackInfo {
        name: "dimension_parameters",
        optional: true,
        install: |t| t.dimension_parameters = Some(dimension_parameters),
    },
    CallbackInfo {
        name: "equal_distance_dimension_parameter",
        optional: true,
        install: |t| t.equal_distance_dimension_parameter = Some(equal_distance_dimension_parameter),
    },
    CallbackInfo {
        name: "dimension_parameter_update",
        optional: true,
        install: |t| t.dimension_parameter_update = Some(dimension_parameter_update),
    },
    CallbackInfo {
        name: "dimension_parameters_update",
        optional: true,
        install: |t| t.dimension_parameters_update = Some(dimension_parameters_update),
    },
    CallbackInfo {
        name: "equal_distance_dimension_parameter_update",
        optional: true,
        install: |t| t.equal_distance_dimension_parameter_update = Some(equal_distance_dimension_parameter_update),
    },
    CallbackInfo {
        name: "ellipse_dimension_parameter",
        optional: true,
        install: |t| t.ellipse_dimension_parameter = Some(ellipse_dimension_parameter),
    },
    CallbackInfo {
        name: "p_status",
        optional: false,
        install: |t| t.p_status = Some(p_status),
    },
    CallbackInfo {
        name: "spline_changed",
        optional: true,
        install: |t| t.spline_changed = Some(spline_changed),
    },
    // The offset curves (fields 87 to 89): refer to `frustum/offset.rs`.
    CallbackInfo {
        name: "offset_orientation",
        optional: true,
        install: |t| t.offset_orientation = Some(offset::offset_orientation),
    },
    CallbackInfo {
        name: "offset_distance",
        optional: true,
        install: |t| t.offset_distance = Some(offset::offset_distance),
    },
    CallbackInfo {
        name: "update_offset_data",
        optional: true,
        install: |t| t.update_offset_data = Some(offset::update_offset_data),
    },
    CallbackInfo {
        name: "variable_start_value",
        optional: true,
        install: |t| t.variable_start_value = Some(variable_start_value),
    },
    CallbackInfo {
        name: "variable_new_value",
        optional: true,
        install: |t| t.variable_new_value = Some(variable_new_value),
    },
    CallbackInfo {
        name: "equation_type",
        optional: true,
        install: |t| t.equation_type = Some(equation_type),
    },
    CallbackInfo {
        name: "equation_constant_value",
        optional: true,
        install: |t| t.equation_constant_value = Some(equation_constant_value),
    },
    CallbackInfo {
        name: "equation_coefficient_value",
        optional: true,
        install: |t| t.equation_coefficient_value = Some(equation_coefficient_value),
    },
    CallbackInfo {
        name: "equation_residual",
        optional: true,
        install: |t| t.equation_residual = Some(equation_residual),
    },
    CallbackInfo {
        name: "equation_derivative_value",
        optional: true,
        install: |t| t.equation_derivative_value = Some(equation_derivative_value),
    },
    CallbackInfo {
        name: "equation_p_node_derivative_value",
        optional: true,
        install: |t| t.equation_p_node_derivative_value = Some(equation_p_node_derivative_value),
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
    // The fields of auto-constrain, auto-dimension, and deduce (refer to [`auto`]), in the sequence of the table.
    CallbackInfo {
        name: "autodim_weight",
        optional: true,
        install: |t| t.autodim_weight = Some(auto::autodim_weight),
    },
    CallbackInfo {
        name: "autodim_dir_weight",
        optional: true,
        install: |t| t.autodim_dir_weight = Some(auto::autodim_dir_weight),
    },
    CallbackInfo {
        name: "automatic_dimension",
        optional: true,
        install: |t| t.automatic_dimension = Some(auto::automatic_dimension),
    },
    CallbackInfo {
        name: "automatic_dir_dimension",
        optional: true,
        install: |t| t.automatic_dir_dimension = Some(auto::automatic_dir_dimension),
    },
    CallbackInfo {
        name: "autocon_weight",
        optional: true,
        install: |t| t.autocon_weight = Some(auto::autocon_weight),
    },
    CallbackInfo {
        name: "autocon_weight3",
        optional: true,
        install: |t| t.autocon_weight3 = Some(auto::autocon_weight3),
    },
    CallbackInfo {
        name: "automatic_class",
        optional: true,
        install: |t| t.automatic_class = Some(auto::automatic_class),
    },
    CallbackInfo {
        name: "automatic_constraint",
        optional: true,
        install: |t| t.automatic_constraint = Some(auto::automatic_constraint),
    },
    CallbackInfo {
        name: "automatic_constraint3",
        optional: true,
        install: |t| t.automatic_constraint3 = Some(auto::automatic_constraint3),
    },
    CallbackInfo {
        name: "deduced_class",
        optional: true,
        install: |t| t.deduced_class = Some(auto::deduced_class),
    },
    CallbackInfo {
        name: "deduced_constraint",
        optional: true,
        install: |t| t.deduced_constraint = Some(auto::deduced_constraint),
    },
    CallbackInfo {
        name: "deduced_constraint4",
        optional: true,
        install: |t| t.deduced_constraint4 = Some(auto::deduced_constraint4),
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
        optional: true,
        install: |t| t.debug_message = Some(debug_message),
    },
    // The callbacks of the conics, the splines, the variables, the inequalities, the scaling, and the others (tasks
    // CB.C1 thru CB.X6). Refer to the module `misc`.
    CallbackInfo {
        name: "conic_update",
        optional: true,
        install: |t| t.conic_update = Some(misc::conic_update),
    },
    CallbackInfo {
        name: "conic_changed",
        optional: true,
        install: |t| t.conic_changed = Some(misc::conic_changed),
    },
    CallbackInfo {
        name: "scaling_centre",
        optional: true,
        install: |t| t.scaling_centre = Some(misc::scaling_centre),
    },
    CallbackInfo {
        name: "scale_direction",
        optional: true,
        install: |t| t.scale_direction = Some(misc::scale_direction),
    },
    CallbackInfo {
        name: "size_start_value",
        optional: true,
        install: |t| t.size_start_value = Some(misc::size_start_value),
    },
    CallbackInfo {
        name: "spline_update",
        optional: true,
        install: |t| t.spline_update = Some(misc::spline_update),
    },
    CallbackInfo {
        name: "spline_status",
        optional: true,
        install: |t| t.spline_status = Some(misc::spline_status),
    },
    CallbackInfo {
        name: "variable_dist_start_sign",
        optional: true,
        install: |t| t.variable_dist_start_sign = Some(misc::variable_dist_start_sign),
    },
    CallbackInfo {
        name: "variable_angle_value",
        optional: true,
        install: |t| t.variable_angle_value = Some(misc::variable_angle_value),
    },
    CallbackInfo {
        name: "inequality_minimum",
        optional: true,
        install: |t| t.inequality_minimum = Some(misc::inequality_minimum),
    },
    CallbackInfo {
        name: "inequality_maximum",
        optional: true,
        install: |t| t.inequality_maximum = Some(misc::inequality_maximum),
    },
    CallbackInfo {
        name: "winding_angle_new_value",
        optional: true,
        install: |t| t.winding_angle_new_value = Some(misc::winding_angle_new_value),
    },
    CallbackInfo {
        name: "equal_derivative_alignment",
        optional: true,
        install: |t| t.equal_derivative_alignment = Some(misc::equal_derivative_alignment),
    },
    CallbackInfo {
        name: "equal_value_dimension_type",
        optional: true,
        install: |t| t.equal_value_dimension_type = Some(misc::equal_value_dimension_type),
    },
    CallbackInfo {
        name: "equal_distance_half_space",
        optional: true,
        install: |t| t.equal_distance_half_space = Some(misc::equal_distance_half_space),
    },
    CallbackInfo {
        name: "resolve_zero_diamond",
        optional: true,
        install: |t| t.resolve_zero_diamond = Some(misc::resolve_zero_diamond),
    },
    CallbackInfo {
        name: "run_multiple_tasks",
        optional: true,
        install: |t| t.run_multiple_tasks = Some(misc::run_multiple_tasks),
    },
];

/// The 57 fields that COMSOL 6.4 registers, by group (notes, section 6.6).
///
/// `BasicCGHandler::registerFrustum` (BCH 0x3e9b0) writes the first 55 fields into the table of
/// `enquire_frustum_functions` and registers it. `ClientCGHandler::ClientCGHandler` (CDE 0x2a8dd and 0x2a912) adds
/// `g_transform_bias` and `v_transform_bias` and registers the table again. Each `c8_` scenario drags, thus it
/// simulates a `ClientCGHandler`. COMSOL writes no status field and no other field.
pub const COMSOL_CALLBACKS: [&str; 57] = [
    // The geometry inputs (14)
    "g_identify",
    "point_point",
    "line_point",
    "line_direction",
    "circle_center",
    "circle_radius",
    "ellipse_center",
    "ellipse_direction",
    "ellipse_major_radius",
    "ellipse_minor_radius",
    "circle_allow_zero_radius",
    "circle_allow_inversion",
    "relative_transform_transform",
    "copy_transform",
    // The dimension inputs (17)
    "dimension_type",
    "dimension_value",
    "dimension_point",
    "equal_distance_dimension_point",
    "directed_distance",
    "dd_alignment",
    "pattern_multiplier",
    "pattern_2d_multipliers",
    "tangent_alignment",
    "dimension_alignment",
    "dimension_rigid",
    "dimension_half_space",
    "winding_angle_start_value",
    "dimension_parameter",
    "dimension_parameters",
    "equal_distance_dimension_parameter",
    "ellipse_dimension_parameter",
    // The outputs (13)
    "transform",
    "set_radius",
    "set_major_radius",
    "set_minor_radius",
    "pattern_value_update",
    "pattern_2d_value_update",
    "update_copy_transform",
    "dimension_point_update",
    "equal_distance_dimension_point_update",
    "dimension_parameter_update",
    "dimension_parameters_update",
    "equal_distance_dimension_parameter_update",
    "spline_changed",
    // The variables and the equations (8)
    "variable_start_value",
    "variable_new_value",
    "equation_type",
    "equation_constant_value",
    "equation_coefficient_value",
    "equation_residual",
    "equation_derivative_value",
    "equation_p_node_derivative_value",
    // The other fields (3)
    "erased_node",
    "abort_dcm",
    "integration_debug_message",
    // The two fields of `ClientCGHandler` (`ClientCGHandler::DCM_transform_bias`, CDE 0x2aa70)
    "g_transform_bias",
    "v_transform_bias",
];

/// Return `true` if the profile registers the callback `name` with no request of the scenario. O(n) in the callbacks.
#[must_use]
pub fn in_base_set(profile: Profile, name: &str) -> bool {
    match profile {
        Profile::Oracle => CALLBACKS.iter().any(|info| !info.optional && info.name == name),
        Profile::Comsol => COMSOL_CALLBACKS.contains(&name),
        Profile::ComsolBatch => COMSOL_BATCH_CALLBACKS.contains(&name),
    }
}

/// The 55 fields that COMSOL 6.4 registers in batch mode: the fields of `BasicCGHandler::registerFrustum` (BCH
/// 0x3e9b0), with no transform bias field (measured in the journals of `comsol batch`, task X.2).
pub const COMSOL_BATCH_CALLBACKS: &[&str] = COMSOL_CALLBACKS.split_at(55).0;

/// Make the callback table: the base set of `profile` and the callbacks in `optional`.
///
/// The result also gives the names of the registered fields, in the sequence of [`CALLBACKS`]. O(n·m) in the
/// callbacks and the names.
///
/// # Errors
///
/// If a name in `optional` is not a callback of [`CALLBACKS`], or if the base set of `profile` has it.
pub fn table(profile: Profile, optional: &[String]) -> Result<(ffi::DCM_frustum_functions, Vec<String>), Error> {
    let available = |name: &str| CALLBACKS.iter().any(|info| info.name == name) && !in_base_set(profile, name);
    if let Some(unknown) = optional.iter().find(|name| !available(name)) {
        let names: Vec<&str> = CALLBACKS
            .iter()
            .map(|info| info.name)
            .filter(|name| available(name))
            .collect();
        return Err(Error::new(format!(
            "{unknown} is not a callback that the profile {profile:?} can add. Use one of: {}",
            names.join(", ")
        )));
    }
    let mut table = ffi::DCM_frustum_functions::default();
    let mut names = Vec::new();
    for info in CALLBACKS
        .iter()
        .filter(|info| in_base_set(profile, info.name) || optional.iter().any(|name| name == info.name))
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
        assert!(table(Profile::Oracle, &["g_identify".to_owned()]).is_err());
        assert!(table(Profile::Oracle, &["no_such_callback".to_owned()]).is_err());
        assert!(table(Profile::Comsol, &["dd_alignment".to_owned()]).is_err());
        let (table, names) = table(Profile::Oracle, &["abort_dcm".to_owned()]).unwrap();
        assert!(table.abort_dcm.is_some());
        assert!(table.dd_alignment.is_none());
        assert!(table.debug_message.is_none());
        assert!(names.contains(&"abort_dcm".to_owned()));
        assert!(!names.contains(&"dd_alignment".to_owned()));
    }

    #[test]
    fn the_comsol_profile_registers_the_57_fields_of_comsol_and_no_status() {
        let mut unique = COMSOL_CALLBACKS.to_vec();
        unique.sort_unstable();
        unique.dedup();
        assert_eq!(unique.len(), 57);
        let (table, names) = table(Profile::Comsol, &[]).unwrap();
        let mut sorted = names.clone();
        sorted.sort_unstable();
        assert_eq!(sorted, unique);
        assert!(table.g_status.is_none() && table.symmetry_alignment.is_none());
        // The base set of the oracle has 14 fields that COMSOL leaves null: the statuses and the scale outputs.
        let oracle_only: Vec<&str> = CALLBACKS
            .iter()
            .filter(|info| !info.optional && !COMSOL_CALLBACKS.contains(&info.name))
            .map(|info| info.name)
            .collect();
        assert_eq!(
            oracle_only,
            [
                "scale_transform",
                "bi_scale_transform",
                "g_status",
                "new_underdefined_status",
                "d_status",
                "circle_inverted",
                "circle_just_inverted",
                "size_transform",
                "d_satisfied_status",
                "r_satisfied_status",
                "e_satisfied_status",
                "p_status",
                "v_status",
                "e_status"
            ]
        );
        let (_, with_normal) = super::table(Profile::Comsol, &["normal_alignment".to_owned()]).unwrap();
        assert_eq!(with_normal.len(), 58);
    }

    #[test]
    fn the_batch_profile_registers_the_55_fields_of_register_frustum_and_no_bias() {
        let (table, names) = table(Profile::ComsolBatch, &[]).unwrap();
        assert_eq!(names.len(), 55);
        assert_eq!(COMSOL_BATCH_CALLBACKS.len(), 55);
        assert!(names.iter().all(|name| COMSOL_BATCH_CALLBACKS.contains(&name.as_str())));
        assert!(table.g_transform_bias.is_none() && table.v_transform_bias.is_none());
        assert!(table.dimension_point.is_some() && table.integration_debug_message.is_some());
        assert!(super::table(Profile::ComsolBatch, &["g_transform_bias".to_owned()]).is_ok());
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

    #[test]
    fn the_added_callbacks_give_the_defaults_of_the_library() {
        let scenario = crate::scenario::Scenario::from_json(
            r#"{ "name": "t", "geometry": [ { "id": 1, "point": [3.0, 4.0] } ], "steps": [] }"#,
        )
        .unwrap();
        let active = ActiveSession::start(Session::new(Model::from_scenario(&scenario).unwrap())).unwrap();
        let p = crate::model::app_pointer;
        let mut weight = 5.0;
        let mut parameters = [7.0; 2];
        let mut point = [9.0; 2];
        // SAFETY: each output has room for the values that the callback writes.
        let (bias, radius) = unsafe {
            ellipse_center(point.as_mut_ptr(), p(1));
            dimension_parameters(p(1), parameters.as_mut_ptr());
            (g_transform_bias(p(1), &raw mut weight), ellipse_major_radius(p(1)))
        };
        assert_eq!(
            (bias.0, weight, radius, parameters, point),
            (0, 0.0, 0.0, [0.0; 2], [9.0; 2])
        );
        let session = active.finish().unwrap();
        let names: Vec<String> = session
            .entries
            .iter()
            .map(|entry| match entry {
                Entry::Callback { name, .. } => name.clone(),
                Entry::Error { context, .. } => format!("error {context}"),
                other => format!("{other:?}"),
            })
            .collect();
        assert_eq!(
            names,
            [
                "error ellipse_center",
                "dimension_parameters",
                "g_transform_bias",
                "error ellipse_major_radius"
            ]
        );
    }

    #[test]
    fn the_multipliers_change_sign_with_the_sequence_of_the_geometries() {
        let scenario = crate::scenario::Scenario::from_json(
            r#"{ "name": "t", "callbacks": ["pattern_multiplier", "pattern_2d_multipliers"],
                "geometry": [ { "id": 1, "point": [0, 0] }, { "id": 2, "point": [1, 0] } ],
                "patterns": [ { "id": 3, "type": "pattern", "geometry": [1] } ],
                "dimensions": [ { "id": 4, "type": "DCM_PATTERNED", "geometry": [1, 2, 3], "multipliers": [2] },
                    { "id": 5, "type": "DCM_PATTERNED_2D", "geometry": [2, 1, 3], "multipliers": [1, -3] } ],
                "steps": [] }"#,
        )
        .unwrap();
        let active = ActiveSession::start(Session::new(Model::from_scenario(&scenario).unwrap())).unwrap();
        let p = crate::model::app_pointer;
        let (mut m1, mut m2) = (0, 0);
        // SAFETY: the callbacks only read the pointer values and write the two `int` values.
        let (forward, back) = unsafe {
            pattern_2d_multipliers(p(5), p(1), p(2), &raw mut m1, &raw mut m2);
            (
                pattern_multiplier(p(4), p(1), p(2)),
                pattern_multiplier(p(4), p(2), p(1)),
            )
        };
        assert_eq!((forward, back, m1, m2), (2, -2, -1, 3));
        let session = active.finish().unwrap();
        assert!(!session.entries.iter().any(|entry| matches!(entry, Entry::Error { .. })));
    }

    #[test]
    fn a_used_address_again_gets_a_new_number() {
        let mut session = Session::new(Model::default());
        let address = std::ptr::without_provenance::<c_void>(0x1000);
        let other = std::ptr::without_provenance::<c_void>(0x2000);
        assert_eq!(session.pointer(address), Value::Ptr(0));
        assert_eq!(session.pointer(other), Value::Ptr(1));
        assert_eq!(session.pointer(address), Value::Ptr(0));
        session.forget(address);
        assert_eq!(session.pointer(address), Value::Ptr(2));
        assert_eq!(session.pointer(std::ptr::null()), Value::Null);
        assert_eq!(session.pointer(crate::model::app_pointer(4)), Value::App(4));
    }
}
