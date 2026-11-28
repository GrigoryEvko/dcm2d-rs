//! The callbacks of a parametric curve (fields 62 to 73 of `DCM_frustum_functions`): the answers of the curve
//! [`ParametricSpec`] of the scenario.
//!
//! The library has no default for 8 of these fields: `parametric_limits`, `parametric_period`,
//! `parametric_direction`, `parametric_evaluator`, `parametric_discon_data`, `parametric_extension_parameters`,
//! `parametric_extension_evaluator`, and `parametric_regenerate`. It has a default for the other 4
//! (`default_parametric_n_discons` 0x541170 gives 0, `default_p_node_discon_side` 0x5411c0 gives `DCM_PN_DEFAULT`,
//! `default_parametric_extension_data` 0x540f40 gives `DCM_PARA_EXT_NONE` and writes nothing, and
//! `default_parametric_undo_regenerate` 0x540f30 gives `DCM_FALSE`).
//!
//! Each callback is optional: a scenario lists the callbacks that it registers. The library reads a null output
//! pointer as "not requested", thus a callback writes only the outputs with a pointer, and the log gives null for the
//! others.

use std::ffi::{c_int, c_void};

use dcm_types::ffi;

use super::{Record, Session, app, callback, query, write_out};
use crate::log::Value;
use crate::parametric::{CurveValues, ParametricSpec};
use crate::scenario::Shape;

/// Return the id and the curve of the application pointer of a parametric curve.
fn curve<'a>(session: &'a Session, pointer: *mut c_void, name: &str) -> Result<(u32, &'a ParametricSpec), String> {
    let id = app(pointer)?;
    match session.model.shape(id)? {
        Shape::Parametric(curve) => Ok((id, curve)),
        other => Err(format!(
            "app#{id} is a {other:?}, and {name} applies only to a parametric curve"
        )),
    }
}

/// Write the point and the two derivatives into the output pointers that are not null, and return the log values of
/// the three outputs (null for a null pointer).
///
/// # Safety
///
/// Each pointer must be null or point to two writable `f64` values.
unsafe fn write_values(pointers: [*mut f64; 3], values: CurveValues) -> Result<Vec<Value>, String> {
    let mut out = Vec::with_capacity(3);
    for (pointer, vector) in pointers.into_iter().zip(values) {
        if pointer.is_null() {
            out.push(Value::Null);
        } else {
            // SAFETY: the pointer is not null, and the caller guarantees room for two values.
            unsafe { write_out(pointer, vector)? };
            out.push(Value::doubles(&vector));
        }
    }
    Ok(out)
}

/// `DCM_parametric_limits` (field 62, method 0x543d30): write the two limits of the parameter and give `DCM_TRUE`, or
/// give `DCM_FALSE` and write nothing for a curve with no limits.
pub(super) unsafe extern "C" fn parametric_limits(min: *mut f64, max: *mut f64, pointer: *mut c_void) -> c_int {
    callback("parametric_limits", 0, |session| {
        let (id, curve) = curve(session, pointer, "parametric_limits")?;
        let record = Record::args(vec![Value::App(id)]);
        let Some([low, high]) = curve.limits else {
            return Ok((record.result(Value::Int(0)), 0));
        };
        // SAFETY: the library gives room for one value at each pointer (the journal writes them with `contents`).
        unsafe {
            write_out(min, [low])?;
            write_out(max, [high])?;
        }
        Ok((
            record
                .out(vec![Value::F64(low.into()), Value::F64(high.into())])
                .result(Value::Int(1)),
            1,
        ))
    })
}

/// `DCM_parametric_period` (field 63, method 0x543f50): give the period of the parameter, or 0 for an open curve.
pub(super) unsafe extern "C" fn parametric_period(pointer: *mut c_void) -> f64 {
    callback("parametric_period", 0.0, |session| {
        let (id, curve) = curve(session, pointer, "parametric_period")?;
        Ok((
            Record::args(vec![Value::App(id)]).result(Value::F64(curve.period.into())),
            curve.period,
        ))
    })
}

/// `DCM_parametric_direction` (field 64, method 0x5442c0): write the direction of the x axis of the frame of the
/// curve.
pub(super) unsafe extern "C" fn parametric_direction(values: *mut f64, pointer: *mut c_void) {
    callback("parametric_direction", (), |session| {
        let (id, curve) = curve(session, pointer, "parametric_direction")?;
        let direction = curve.direction;
        // SAFETY: the library gives room for two values (the journal writes them with `vector2`).
        unsafe { write_out(values, direction)? };
        Ok((
            Record::args(vec![Value::App(id)]).out(vec![Value::doubles(&direction)]),
            (),
        ))
    });
}

/// `DCM_parametric_evaluator` (field 65, method 0x5440d0): write the point, the first derivative, and the second
/// derivative of the curve at the parameter `t`.
pub(super) unsafe extern "C" fn parametric_evaluator(
    point: *mut f64,
    first: *mut f64,
    second: *mut f64,
    pointer: *mut c_void,
    t: f64,
) {
    callback("parametric_evaluator", (), |session| {
        let (id, curve) = curve(session, pointer, "parametric_evaluator")?;
        let values = curve.evaluate(t);
        // SAFETY: the library gives room for two values at each pointer (the journal writes them with `vector2`).
        let out = unsafe { write_values([point, first, second], values)? };
        Ok((Record::args(vec![Value::App(id), Value::F64(t.into())]).out(out), ()))
    });
}

/// `DCM_parametric_n_discons` (field 66, method 0x544790): give the number of discontinuities of the curve.
pub(super) unsafe extern "C" fn parametric_n_discons(pointer: *mut c_void) -> c_int {
    callback("parametric_n_discons", 0, |session| {
        let (id, curve) = curve(session, pointer, "parametric_n_discons")?;
        let count = c_int::try_from(curve.discontinuities.len())
            .map_err(|_| "the curve has more discontinuities than a C int can count".to_owned())?;
        Ok((
            Record::args(vec![Value::App(id)]).result(Value::Int(count.into())),
            count,
        ))
    })
}

/// `DCM_parametric_discon_data` (field 67, method 0x544950): write the parameter of the discontinuity `n` and the
/// point and the two derivatives of the curve at it, on the side `side`.
///
/// The curve of the scenario has the same values on the two sides: a discontinuity of [`ParametricSpec`] is a
/// parameter that the application names, not a jump of the formula.
pub(super) unsafe extern "C" fn parametric_discon_data(
    t: *mut f64,
    point: *mut f64,
    first: *mut f64,
    second: *mut f64,
    pointer: *mut c_void,
    n: c_int,
    side: ffi::DCM_discontinuity_side,
) {
    callback("parametric_discon_data", (), |session| {
        let (id, curve) = curve(session, pointer, "parametric_discon_data")?;
        let parameter = curve.discontinuity(n)?;
        let mut values = vec![Value::Null];
        if !t.is_null() {
            // SAFETY: the library gives room for one value at `t` (the journal writes it with `contents`).
            unsafe { write_out(t, [parameter])? };
            values[0] = Value::F64(parameter.into());
        }
        // SAFETY: the library gives room for two values at each pointer that is not null (`vector2`).
        values.extend(unsafe { write_values([point, first, second], curve.evaluate(parameter))? });
        Ok((
            Record::args(vec![Value::App(id), Value::Int(n.into()), Value::Int(side.0.into())]).out(values),
            (),
        ))
    });
}

/// `DCM_p_node_discon_side` (field 68, method 0x544b90): give the side of a discontinuity for a p node. The answer
/// of the scenario, or the default of the library, `DCM_PN_DEFAULT` (`default_p_node_discon_side`, 0x5411c0).
pub(super) unsafe extern "C" fn p_node_discon_side(pointer: *mut c_void) -> ffi::DCM_pn_discon_side {
    ffi::DCM_pn_discon_side(query("p_node_discon_side", "DCM_pn_discon_side", 2, pointer))
}

/// `DCM_parametric_extension_data` (field 69, method 0x544d10): write the three types of the extension at the end
/// `end` and give `DCM_PARA_EXT_EXTENDED`, or give `DCM_PARA_EXT_NONE` and write nothing, as the default of the library
/// (`default_parametric_extension_data`, 0x540f40) does.
pub(super) unsafe extern "C" fn parametric_extension_data(
    ext_type: *mut ffi::DCM_para_ext_type,
    start_type: *mut ffi::DCM_para_ext_start_type,
    end_type: *mut ffi::DCM_para_ext_end_type,
    pointer: *mut c_void,
    end: ffi::DCM_para_ext_end,
) -> ffi::DCM_para_ext {
    let none = ffi::DCM_para_ext::DCM_PARA_EXT_NONE;
    callback("parametric_extension_data", none, |session| {
        let (id, curve) = curve(session, pointer, "parametric_extension_data")?;
        let record = Record::args(vec![Value::App(id), Value::Int(end.0.into())]);
        let Some(extension) = curve.extension(end.0) else {
            return Ok((record.result(Value::Int(none.0.into())), none));
        };
        let resolve =
            |value: &crate::scenario::EnumValue, name: &str| value.resolve_int(name).map_err(|e| e.to_string());
        let types = [
            resolve(&extension.ext_type, "DCM_para_ext_type")?,
            resolve(&extension.start_type, "DCM_para_ext_start_type")?,
            resolve(&extension.end_type, "DCM_para_ext_end_type")?,
        ];
        if ext_type.is_null() || start_type.is_null() || end_type.is_null() {
            return Err("the library gave a null output pointer".to_owned());
        }
        // SAFETY: the three pointers are not null, and each points to one writable C enum value.
        unsafe {
            *ext_type = ffi::DCM_para_ext_type(types[0]);
            *start_type = ffi::DCM_para_ext_start_type(types[1]);
            *end_type = ffi::DCM_para_ext_end_type(types[2]);
        }
        let extended = ffi::DCM_para_ext::DCM_PARA_EXT_EXTENDED;
        Ok((
            record
                .out(types.iter().map(|&value| Value::Int(value.into())).collect())
                .result(Value::Int(extended.0.into())),
            extended,
        ))
    })
}

/// `DCM_parametric_extension_parameters` (field 70, method 0x545040): write the two parameters of the extension at
/// the end `end`.
pub(super) unsafe extern "C" fn parametric_extension_parameters(
    first: *mut f64,
    second: *mut f64,
    pointer: *mut c_void,
    end: ffi::DCM_para_ext_end,
) {
    callback("parametric_extension_parameters", (), |session| {
        let (id, curve) = curve(session, pointer, "parametric_extension_parameters")?;
        let extension = curve
            .extension(end.0)
            .ok_or_else(|| format!("app#{id} has no extension at the end {}", end.0))?;
        let [a, b] = extension.parameters;
        // SAFETY: the library gives room for one value at each pointer (the journal writes them with `contents`).
        unsafe {
            write_out(first, [a])?;
            write_out(second, [b])?;
        }
        Ok((
            Record::args(vec![Value::App(id), Value::Int(end.0.into())])
                .out(vec![Value::F64(a.into()), Value::F64(b.into())]),
            (),
        ))
    });
}

/// `DCM_parametric_extension_evaluator` (field 71, method 0x545210): write the point and the two derivatives of the
/// extension at the end `end` at the parameter `t`. Refer to [`ParametricSpec::evaluate_extension`].
pub(super) unsafe extern "C" fn parametric_extension_evaluator(
    point: *mut f64,
    first: *mut f64,
    second: *mut f64,
    pointer: *mut c_void,
    t: f64,
    end: ffi::DCM_para_ext_end,
) {
    callback("parametric_extension_evaluator", (), |session| {
        let (id, curve) = curve(session, pointer, "parametric_extension_evaluator")?;
        let values = curve.evaluate_extension(end.0, t)?;
        // SAFETY: the library gives room for two values at each pointer (the journal writes them with `vector2`).
        let out = unsafe { write_values([point, first, second], values)? };
        Ok((
            Record::args(vec![Value::App(id), Value::F64(t.into()), Value::Int(end.0.into())]).out(out),
            (),
        ))
    });
}

/// `DCM_parametric_regenerate` (field 72, method 0x544440, from `DCM2_gm_apply_shape_change` 0x5c89d0): make the
/// curve again from the point that it follows (refer to [`crate::parametric::regenerate`]). The out value is the new
/// origin.
pub(super) unsafe extern "C" fn parametric_regenerate(pointer: *mut c_void) {
    callback("parametric_regenerate", (), |session| {
        let (id, _) = curve(session, pointer, "parametric_regenerate")?;
        crate::parametric::regenerate(&mut session.model, id)?;
        let (_, curve) = curve(session, pointer, "parametric_regenerate")?;
        Ok((
            Record::args(vec![Value::App(id)]).out(vec![Value::doubles(&curve.origin)]),
            (),
        ))
    });
}

/// `DCM_parametric_undo_regenerate` (field 73, method 0x5445a0, from `DCM2_gm_apply_shape_change` 0x5c89d0 with
/// `true`): give the origin of before the last regenerate and `DCM_TRUE`, or `DCM_FALSE` if no regenerate has no undo
/// (refer to [`crate::parametric::undo_regenerate`]). The default of the library (0x540f30) gives `DCM_FALSE`.
pub(super) unsafe extern "C" fn parametric_undo_regenerate(pointer: *mut c_void) -> c_int {
    callback("parametric_undo_regenerate", 0, |session| {
        let (id, _) = curve(session, pointer, "parametric_undo_regenerate")?;
        let undone = c_int::from(crate::parametric::undo_regenerate(&mut session.model, id)?);
        Ok((
            Record::args(vec![Value::App(id)]).result(Value::Int(undone.into())),
            undone,
        ))
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frustum::ActiveSession;
    use crate::log::Entry;
    use crate::model::{Model, app_pointer};

    #[test]
    fn the_callbacks_answer_from_the_curve_of_the_scenario() {
        let scenario = crate::scenario::Scenario::from_json(
            r#"{ "name": "t", "geometry": [ { "id": 1, "parametric": { "x": [0.0, 1.0], "y": [0.0, 0.0, 1.0],
                 "limits": [-1.0, 2.0], "discontinuities": [0.5], "extension_max": { "parameters": [2.0, 3.0] } } },
                 { "id": 2, "point": [0.0, 0.0] } ], "steps": [] }"#,
        )
        .unwrap();
        let active = ActiveSession::start(Session::new(Model::from_scenario(&scenario).unwrap())).unwrap();
        let p = app_pointer(1);
        let (mut low, mut high, mut t) = (0.0, 0.0, 0.0);
        let mut values = [[9.0; 2]; 3];
        let [a, b, c] = values.each_mut().map(|v| v.as_mut_ptr());
        let (mut kind, mut start, mut end) = (
            ffi::DCM_para_ext_type(9),
            ffi::DCM_para_ext_start_type(9),
            ffi::DCM_para_ext_end_type(9),
        );
        let max = ffi::DCM_para_ext_end::DCM_PARA_EXT_END_MAX;
        // SAFETY: each output has room for the values that the callback writes.
        let (limits, discons, extended, undo) = unsafe {
            parametric_evaluator(a, std::ptr::null_mut(), c, p, 2.0);
            parametric_discon_data(&raw mut t, a, b, c, p, 1, ffi::DCM_discontinuity_side::DCM_DS_UPPER);
            parametric_regenerate(p);
            (
                parametric_limits(&raw mut low, &raw mut high, p),
                parametric_n_discons(p),
                parametric_extension_data(&raw mut kind, &raw mut start, &raw mut end, p, max),
                parametric_undo_regenerate(p),
            )
        };
        // The regenerate of a curve that follows no point keeps the origin, and the undo of it gives `DCM_TRUE`.
        assert_eq!((limits, low, high, discons, t, undo), (1, -1.0, 2.0, 1, 0.5, 1));
        assert_eq!(values, [[0.5, 0.25], [1.0, 1.0], [0.0, 2.0]]);
        assert_eq!(
            (extended, kind.0, start.0, end.0),
            (ffi::DCM_para_ext::DCM_PARA_EXT_EXTENDED, 1, 0, 0)
        );
        // SAFETY: a point is not a parametric curve, thus the callback writes nothing.
        let period = unsafe { parametric_period(app_pointer(2)) };
        assert_eq!(period, 0.0);
        let session = active.finish().unwrap();
        assert!(matches!(&session.entries[0], Entry::Callback { name, out, .. }
            if name == "parametric_evaluator" && out[1] == Value::Null));
        assert!(matches!(&session.entries[2], Entry::Callback { name, .. } if name == "parametric_regenerate"));
        assert!(matches!(&session.entries[7], Entry::Error { context, .. } if context == "parametric_period"));
    }
}
