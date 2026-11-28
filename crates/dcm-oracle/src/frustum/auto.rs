//! The callbacks of auto-constrain, auto-dimension, and deduce (tasks CB.A1 to CB.A12).
//!
//! The library calls these twelve fields from `DCM_autoconstrain`, `DCM_autodimension`, and the five
//! `DCM_deduce_constraints` functions. Each field is optional in [`super::CALLBACKS`]: a scenario lists the fields that
//! it registers.
//!
//! # The arguments
//!
//! The callers give the g nodes of the library first and the application pointers of the same geometries after them.
//! For example `DCM2_autocon_output_equiv_class` (0x298ee0) gives `automatic_class` the array of g nodes and then the
//! array of the application pointers. Thus each callback records each pointer with [`Session::pointer`]: a g node gets
//! the number of the library pointer, and an application pointer gets its id. A `double *` argument is a help point:
//! the method of `DCM2_application_frustum` copies two values from it into a local buffer (for example
//! `automatic_constraint`, 0x54bdf0), or gives null. The log records the two values, or null.
//!
//! # The answers
//!
//! The library does not read the result of the eight fields with no default (notes, section 13.2). They tell the
//! application a constraint, a dimension, or a class, and the callback only records them.
//!
//! The four weight fields return a `double`. The default of the library gives 0.0 (`default_autocon_weight`,
//! 0x5410a0). The callback gives the integer answer of the scenario for the field, from the first application pointer
//! of the call that has one, or [`DEFAULT_WEIGHT`]. `DCM2_idimension_system::check_and_add_constraint` (0x29b690)
//! keeps a candidate constraint only if its weight is not less than minus the value at manager globals +96. Thus a
//! negative answer, for example `"answers": { "autocon_weight": -1 }`, refuses each candidate on that geometry.

use std::ffi::{c_int, c_void};

use dcm_types::ffi;

use super::{Record, Session, callback, read_in};
use crate::log::Value;
use crate::model::{Model, app_id};
use crate::scenario::EnumValue;

/// The answer of a weight callback for a call with no answer in the scenario.
pub(crate) const DEFAULT_WEIGHT: f64 = 1.0;

/// Return the log value of each pointer, in sequence.
fn pointer_values(session: &mut Session, pointers: &[*mut c_void]) -> Vec<Value> {
    pointers.iter().map(|&pointer| session.pointer(pointer)).collect()
}

/// Return the log value of a help point: its two values, or null.
///
/// # Safety
///
/// `values` must be null or point to two readable `f64` values.
unsafe fn help_point(values: *const f64) -> Value {
    // SAFETY: the caller guarantees that `values` is null or points to two readable values.
    unsafe { read_in::<2>(values) }
}

/// Return the weight of the field `name` for a call with the pointers `pointers`. Refer to [`weight_of`].
fn weight(session: &Session, name: &str, pointers: &[*mut c_void]) -> Result<f64, String> {
    weight_of(
        &session.model,
        name,
        pointers.iter().filter_map(|&pointer| app_id(pointer)),
    )
}

/// Return the weight of the field `name` for a call with the application ids `ids`: the integer answer of the first
/// id that has an answer for `name`, or [`DEFAULT_WEIGHT`]. The port runner uses the same rule. O(n) in the ids.
///
/// # Errors
///
/// If the answer is a name, or an integer that is not a C `int`.
pub(crate) fn weight_of(model: &Model, name: &str, ids: impl IntoIterator<Item = u32>) -> Result<f64, String> {
    let answer = ids
        .into_iter()
        .find_map(|id| model.answer(id, name).map(|answer| (id, answer)));
    match answer {
        None => Ok(DEFAULT_WEIGHT),
        Some((id, EnumValue::Int(value))) => i32::try_from(*value)
            .map(f64::from)
            .map_err(|_| format!("the answer {value} of {name} for app#{id} is not a C int")),
        Some((id, EnumValue::Name(text))) => Err(format!(
            "the answer {text:?} of {name} for app#{id} is a name. Give an integer weight"
        )),
    }
}

/// Return the arguments of a call with a `DCM_d_type`, some pointers, two help points, and two doubles.
///
/// # Safety
///
/// Each help point must be null or point to two readable `f64` values.
unsafe fn constraint_args(
    session: &mut Session,
    d_type: ffi::DCM_d_type,
    pointers: &[*mut c_void],
    points: [*const f64; 2],
    values: [f64; 2],
) -> Vec<Value> {
    let mut args = vec![Value::Int(d_type.0.into())];
    args.extend(pointer_values(session, pointers));
    // SAFETY: the caller guarantees the help points.
    args.extend(points.map(|point| unsafe { help_point(point) }));
    args.extend(values.map(|value| Value::F64(value.into())));
    args
}

/// The body of `automatic_class` and `deduced_class`: record the type, the number of geometries, the `n` g nodes,
/// and the `n` application pointers.
///
/// # Safety
///
/// `nodes` and `apps` must be null or point to `n` readable pointers each.
unsafe fn class(
    name: &'static str,
    d_type: ffi::DCM_d_type,
    n: c_int,
    nodes: *mut *mut c_void,
    apps: *mut *mut c_void,
) {
    callback(name, (), |session| {
        let count = usize::try_from(n).map_err(|_| format!("the library gave {n} geometries"))?;
        let read = |array: *mut *mut c_void| -> Result<&[*mut c_void], String> {
            match (array.is_null(), count) {
                (_, 0) => Ok(&[]),
                (true, _) => Err(format!("the library gave a null array of {count} pointers")),
                // SAFETY: the array is not null, and the caller guarantees `n` readable pointers.
                (false, _) => Ok(unsafe { std::slice::from_raw_parts(array, count) }),
            }
        };
        let (nodes, apps) = (read(nodes)?, read(apps)?);
        let mut args = vec![Value::Int(d_type.0.into()), Value::Int(n.into())];
        args.extend(pointer_values(session, nodes));
        args.extend(pointer_values(session, apps));
        Ok((Record::args(args), ()))
    });
}

/// `DCM_automatic_class`: record a class of geometries that the auto-constrain gives the same constraint type, for
/// example a set of parallel lines. `DCM2_autocon_output_equiv_class` (0x298ee0) makes the call with the g nodes and
/// their application pointers. Method 0x54a6b0, field 110, no default.
pub(super) unsafe extern "C" fn automatic_class(
    d_type: ffi::DCM_d_type,
    n: c_int,
    nodes: *mut *mut c_void,
    apps: *mut *mut c_void,
) {
    // SAFETY: the library gives two arrays of `n` pointers (0x298ee0 makes the second one with `n` entries).
    unsafe { class("automatic_class", d_type, n, nodes, apps) };
}

/// `DCM_deduced_class`: record a class of geometries that the deduce finds, as `automatic_class` does. Method
/// 0x54aae0, field 113, no default.
pub(super) unsafe extern "C" fn deduced_class(
    d_type: ffi::DCM_d_type,
    n: c_int,
    nodes: *mut *mut c_void,
    apps: *mut *mut c_void,
) {
    // SAFETY: the library gives two arrays of `n` pointers, as for `automatic_class`.
    unsafe { class("deduced_class", d_type, n, nodes, apps) };
}

/// `DCM_automatic_constraint`: record a constraint that the auto-constrain proposes on two geometries: the type, the
/// two g nodes, the two application pointers, the two help points, and two values. `DCM2_dimension::
/// output_auto_constraint` (0x380d40) makes the call. Method 0x54bdf0, field 111, no default.
pub(super) unsafe extern "C" fn automatic_constraint(
    d_type: ffi::DCM_d_type,
    p1: *mut c_void,
    p2: *mut c_void,
    p3: *mut c_void,
    p4: *mut c_void,
    point1: *mut f64,
    point2: *mut f64,
    value1: f64,
    value2: f64,
) {
    callback("automatic_constraint", (), |session| {
        // SAFETY: the method copies each help point that is not null into a local buffer of two values.
        let args = unsafe { constraint_args(session, d_type, &[p1, p2, p3, p4], [point1, point2], [value1, value2]) };
        Ok((Record::args(args), ()))
    });
}

/// `DCM_automatic_constraint3`: record a constraint that the auto-constrain proposes on three geometries, for example
/// a symmetric constraint: the type, the three g nodes, and the three application pointers. `DCM2_dimension::
/// output_auto_constraint` (0x387bf0) makes the call. Method 0x54a8a0, field 112, no default.
pub(super) unsafe extern "C" fn automatic_constraint3(
    d_type: ffi::DCM_d_type,
    p1: *mut c_void,
    p2: *mut c_void,
    p3: *mut c_void,
    p4: *mut c_void,
    p5: *mut c_void,
    p6: *mut c_void,
) {
    callback("automatic_constraint3", (), |session| {
        let mut args = vec![Value::Int(d_type.0.into())];
        args.extend(pointer_values(session, &[p1, p2, p3, p4, p5, p6]));
        Ok((Record::args(args), ()))
    });
}

/// `DCM_autocon_weight`: give the weight of a candidate constraint on two geometries. The arguments are those of
/// `automatic_constraint`. `DCM2_dimension::autocon_weight` (0x380c70) gives null help points and the values 0.0.
/// Method 0x54ba60, field 108, default 0x5410a0 (0.0).
pub(super) unsafe extern "C" fn autocon_weight(
    d_type: ffi::DCM_d_type,
    p1: *mut c_void,
    p2: *mut c_void,
    p3: *mut c_void,
    p4: *mut c_void,
    point1: *mut f64,
    point2: *mut f64,
    value1: f64,
    value2: f64,
) -> f64 {
    callback("autocon_weight", 0.0, |session| {
        let pointers = [p1, p2, p3, p4];
        let answer = weight(session, "autocon_weight", &pointers)?;
        // SAFETY: the method copies each help point that is not null into a local buffer of two values.
        let args = unsafe { constraint_args(session, d_type, &pointers, [point1, point2], [value1, value2]) };
        Ok((Record::args(args).result(Value::F64(answer.into())), answer))
    })
}

/// `DCM_autocon_weight3`: give the weight of a candidate constraint on three geometries. The arguments are those of
/// `automatic_constraint3`. `DCM2_dimension::autocon_weight` (0x387ab0) makes the call. Method 0x54a410, field 109,
/// default 0x5410b0 (0.0).
pub(super) unsafe extern "C" fn autocon_weight3(
    d_type: ffi::DCM_d_type,
    p1: *mut c_void,
    p2: *mut c_void,
    p3: *mut c_void,
    p4: *mut c_void,
    p5: *mut c_void,
    p6: *mut c_void,
) -> f64 {
    callback("autocon_weight3", 0.0, |session| {
        let pointers = [p1, p2, p3, p4, p5, p6];
        let answer = weight(session, "autocon_weight3", &pointers)?;
        let mut args = vec![Value::Int(d_type.0.into())];
        args.extend(pointer_values(session, &pointers));
        Ok((Record::args(args).result(Value::F64(answer.into())), answer))
    })
}

/// `DCM_automatic_dimension`: record a dimension that the auto-dimension proposes: the type, the value, four pointers,
/// two help points, and two values. `DCM2_dimension::output_auto_dimension` (0x380ba0) makes the call with two g
/// nodes (notes, section 22). Method 0x54c0f0, field 106, no default.
pub(super) unsafe extern "C" fn automatic_dimension(
    d_type: ffi::DCM_d_type,
    value: f64,
    p1: *mut c_void,
    p2: *mut c_void,
    p3: *mut c_void,
    p4: *mut c_void,
    point1: *mut f64,
    point2: *mut f64,
    value2: f64,
    value3: f64,
) {
    callback("automatic_dimension", (), |session| {
        // SAFETY: the method copies each help point that is not null into a local buffer of two values.
        let mut args =
            unsafe { constraint_args(session, d_type, &[p1, p2, p3, p4], [point1, point2], [value2, value3]) };
        args.insert(1, Value::F64(value.into()));
        Ok((Record::args(args), ()))
    });
}

/// `DCM_automatic_dir_dimension`: record a directed dimension that the auto-dimension proposes: the
/// `DCM_directed_type`, the value, four pointers, a direction, two pointers, two help points, and two values. Method
/// 0x54c420, field 107, no default.
pub(super) unsafe extern "C" fn automatic_dir_dimension(
    directed_type: ffi::DCM_directed_type,
    value: f64,
    p1: *mut c_void,
    p2: *mut c_void,
    p3: *mut c_void,
    p4: *mut c_void,
    direction: *mut f64,
    p5: *mut c_void,
    p6: *mut c_void,
    point1: *mut f64,
    point2: *mut f64,
    value2: f64,
    value3: f64,
) {
    callback("automatic_dir_dimension", (), |session| {
        let mut args = vec![Value::Int(directed_type.0.into()), Value::F64(value.into())];
        args.extend(pointer_values(session, &[p1, p2, p3, p4]));
        // SAFETY: the method copies each vector that is not null into a local buffer of two values (0x54c420).
        args.push(unsafe { help_point(direction) });
        args.extend(pointer_values(session, &[p5, p6]));
        // SAFETY: as above.
        args.extend([point1, point2].map(|point| unsafe { help_point(point) }));
        args.extend([value2, value3].map(|v| Value::F64(v.into())));
        Ok((Record::args(args), ()))
    });
}

/// `DCM_autodim_weight`: give the weight of a candidate dimension: the type, the value, two application pointers,
/// two help points, and two values. `DCM2_dimension::autodim_weight` (0x380af0) gives the application pointers of the
/// two geometries (the second one can be null), null help points, and the value 0.0. Method 0x549e00, field 104,
/// default 0x541080 (0.0).
pub(super) unsafe extern "C" fn autodim_weight(
    d_type: ffi::DCM_d_type,
    value: f64,
    p1: *mut c_void,
    p2: *mut c_void,
    point1: *mut f64,
    point2: *mut f64,
    value2: f64,
    value3: f64,
) -> f64 {
    callback("autodim_weight", 0.0, |session| {
        let pointers = [p1, p2];
        let answer = weight(session, "autodim_weight", &pointers)?;
        // SAFETY: the method reads two values from each help point that is not null (0x549e00, `vector2`).
        let mut args = unsafe { constraint_args(session, d_type, &pointers, [point1, point2], [value2, value3]) };
        args.insert(1, Value::F64(value.into()));
        Ok((Record::args(args).result(Value::F64(answer.into())), answer))
    })
}

/// `DCM_autodim_dir_weight`: give the weight of a candidate directed dimension: the `DCM_directed_type`, the value,
/// two pointers, a direction, a pointer, two help points, and two values. Method 0x54a0e0, field 105, default
/// 0x541090 (0.0).
pub(super) unsafe extern "C" fn autodim_dir_weight(
    directed_type: ffi::DCM_directed_type,
    value: f64,
    p1: *mut c_void,
    p2: *mut c_void,
    direction: *mut f64,
    p3: *mut c_void,
    point1: *mut f64,
    point2: *mut f64,
    value2: f64,
    value3: f64,
) -> f64 {
    callback("autodim_dir_weight", 0.0, |session| {
        let answer = weight(session, "autodim_dir_weight", &[p1, p2, p3])?;
        let mut args = vec![Value::Int(directed_type.0.into()), Value::F64(value.into())];
        args.extend(pointer_values(session, &[p1, p2]));
        // SAFETY: the method reads two values from each vector that is not null (0x54a0e0, `vector2`).
        args.push(unsafe { help_point(direction) });
        args.push(session.pointer(p3));
        // SAFETY: as above.
        args.extend([point1, point2].map(|point| unsafe { help_point(point) }));
        args.extend([value2, value3].map(|v| Value::F64(v.into())));
        Ok((Record::args(args).result(Value::F64(answer.into())), answer))
    })
}

/// `DCM_deduced_constraint`: record a constraint that the deduce finds on two or three geometries: the type, three g
/// nodes, three application pointers, two help points, and two values. `DCM2_deduce::output_deduced_constraint`
/// (0x34d970) makes the call when the constraint has no fourth geometry. Method 0x54acd0, field 114, no default.
pub(super) unsafe extern "C" fn deduced_constraint(
    d_type: ffi::DCM_d_type,
    p1: *mut c_void,
    p2: *mut c_void,
    p3: *mut c_void,
    p4: *mut c_void,
    p5: *mut c_void,
    p6: *mut c_void,
    point1: *mut f64,
    point2: *mut f64,
    value1: f64,
    value2: f64,
) {
    callback("deduced_constraint", (), |session| {
        let pointers = [p1, p2, p3, p4, p5, p6];
        // SAFETY: the method reads two values from each help point that is not null (0x54acd0, `vector2`).
        let args = unsafe { constraint_args(session, d_type, &pointers, [point1, point2], [value1, value2]) };
        Ok((Record::args(args), ()))
    });
}

/// `DCM_deduced_constraint4`: record a constraint that the deduce finds on four geometries: the type, four g nodes,
/// and four application pointers. `DCM2_deduce::output_deduced_constraint` (0x34d970) makes the call when the
/// constraint has a fourth geometry. Method 0x54af90, field 115, no default.
pub(super) unsafe extern "C" fn deduced_constraint4(
    d_type: ffi::DCM_d_type,
    p1: *mut c_void,
    p2: *mut c_void,
    p3: *mut c_void,
    p4: *mut c_void,
    p5: *mut c_void,
    p6: *mut c_void,
    p7: *mut c_void,
    p8: *mut c_void,
) {
    callback("deduced_constraint4", (), |session| {
        let mut args = vec![Value::Int(d_type.0.into())];
        args.extend(pointer_values(session, &[p1, p2, p3, p4, p5, p6, p7, p8]));
        Ok((Record::args(args), ()))
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frustum::ActiveSession;
    use crate::log::Entry;
    use crate::model::{Model, app_pointer};
    use crate::scenario::Scenario;

    /// Start a session with two points: the point 1 has the answer -1 for `autocon_weight`, and the point 2 has the
    /// answer 3 for `autodim_weight`.
    fn start() -> ActiveSession {
        let scenario = Scenario::from_json(
            r#"{ "name": "t", "geometry": [
                { "id": 1, "point": [0.0, 0.0], "answers": { "autocon_weight": -1, "autodim_dir_weight": "X" } },
                { "id": 2, "point": [1.0, 0.0], "answers": { "autodim_weight": 3 } } ], "steps": [] }"#,
        )
        .unwrap();
        ActiveSession::start(Session::new(Model::from_scenario(&scenario).unwrap())).unwrap()
    }

    /// A pointer that is not an application pointer, as a g node of the library.
    fn node(address: usize) -> *mut c_void {
        std::ptr::without_provenance_mut(address)
    }

    #[test]
    fn the_weights_give_the_answers_of_the_scenario_or_the_default() {
        let active = start();
        let (g1, g2, a1, a2) = (node(0x1000), node(0x2000), app_pointer(1), app_pointer(2));
        let (np, nd): (*mut c_void, *mut f64) = (std::ptr::null_mut(), std::ptr::null_mut());
        let d = ffi::DCM_d_type::DCM_COINCIDENT;
        let (distance, directed) = (ffi::DCM_d_type::DCM_DISTANCE, ffi::DCM_directed_type(1));
        // SAFETY: each help point is null, and each pointer is only read as a value.
        let weights = unsafe {
            [
                autocon_weight(d, g1, g2, a1, a2, nd, nd, 0.0, 0.0),
                autocon_weight(d, g2, g1, a2, a1, nd, nd, 0.0, 0.0),
                autocon_weight3(d, g1, g2, g1, a2, a2, a2),
                autodim_weight(distance, 5.0, a1, a2, nd, nd, 0.0, 0.0),
                autodim_weight(distance, 5.0, a1, np, nd, nd, 0.0, 0.0),
                autodim_dir_weight(directed, 5.0, a2, np, nd, np, nd, nd, 0.0, 0.0),
                autodim_dir_weight(directed, 5.0, a1, np, nd, np, nd, nd, 0.0, 0.0),
            ]
        };
        // The second call finds the answer -1 of the point 1 after the point 2, which has no autocon_weight answer.
        assert_eq!(
            weights,
            [-1.0, -1.0, DEFAULT_WEIGHT, 3.0, DEFAULT_WEIGHT, DEFAULT_WEIGHT, 0.0]
        );
        let session = active.finish().unwrap();
        let Entry::Callback { args, result, .. } = &session.entries[0] else {
            panic!("the first entry is not a callback: {:?}", session.entries[0]);
        };
        assert_eq!(
            args,
            &[
                Value::Int(6),
                Value::Ptr(0),
                Value::Ptr(1),
                Value::App(1),
                Value::App(2),
                Value::Null,
                Value::Null,
                Value::F64(0.0.into()),
                Value::F64(0.0.into())
            ]
        );
        assert_eq!(result, &Some(Value::F64((-1.0).into())));
        assert!(matches!(&session.entries[6], Entry::Error { context, text }
            if context == "autodim_dir_weight" && text.contains("is a name")));
    }

    #[test]
    fn the_outputs_record_the_arrays_and_the_help_points() {
        let active = start();
        let mut nodes = [node(0x1000), node(0x2000)];
        let mut apps = [app_pointer(1), app_pointer(2)];
        let mut point = [1.5, -2.5];
        let (np, nd): (*mut c_void, *mut f64) = (std::ptr::null_mut(), std::ptr::null_mut());
        let na: *mut *mut c_void = std::ptr::null_mut();
        let d = ffi::DCM_d_type::DCM_PARALLEL;
        let (g1, g2, a1, a2) = (nodes[0], nodes[1], apps[0], apps[1]);
        let p = point.as_mut_ptr();
        // SAFETY: the arrays hold two pointers, the help point holds two values, and each pointer is only read.
        unsafe {
            automatic_class(d, 2, nodes.as_mut_ptr(), apps.as_mut_ptr());
            deduced_class(d, 0, na, na);
            deduced_class(d, 2, na, apps.as_mut_ptr());
            automatic_constraint(d, g1, g2, a1, a2, p, nd, 0.5, 0.0);
            automatic_constraint3(d, g1, g2, g1, a1, a2, a1);
            automatic_dimension(d, 2.0, g1, g2, a1, a2, nd, nd, 0.0, 0.0);
            let dir = ffi::DCM_directed_type(1);
            automatic_dir_dimension(dir, 2.0, g1, g2, a1, a2, p, np, np, nd, nd, 0.0, 0.0);
            deduced_constraint(d, g1, g2, np, a1, a2, np, nd, nd, 0.0, 0.0);
            deduced_constraint4(d, g1, g2, g1, g2, a1, a2, a1, a2);
        }
        let session = active.finish().unwrap();
        let names: Vec<String> = session
            .entries
            .iter()
            .map(|entry| match entry {
                Entry::Callback { name, args, .. } => format!("{name} {}", args.len()),
                Entry::Error { context, .. } => format!("error {context}"),
                other => format!("{other:?}"),
            })
            .collect();
        assert_eq!(
            names,
            [
                "automatic_class 6",
                "deduced_class 2",
                "error deduced_class",
                "automatic_constraint 9",
                "automatic_constraint3 7",
                "automatic_dimension 10",
                "automatic_dir_dimension 13",
                "deduced_constraint 11",
                "deduced_constraint4 9"
            ]
        );
        let Entry::Callback { args, .. } = &session.entries[0] else {
            unreachable!("the first entry is a callback")
        };
        assert_eq!(
            args,
            &[
                Value::Int(4),
                Value::Int(2),
                Value::Ptr(0),
                Value::Ptr(1),
                Value::App(1),
                Value::App(2)
            ]
        );
        let Entry::Callback { args, .. } = &session.entries[3] else {
            unreachable!("the entry is a callback")
        };
        assert_eq!(args[5], Value::doubles(&[1.5, -2.5]));
        assert_eq!(args[6], Value::Null);
    }
}
