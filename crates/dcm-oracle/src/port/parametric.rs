//! The callbacks of a parametric curve and of an offset curve on the port runner: the answers and the log entries of
//! `frustum/parametric.rs` and `frustum/offset.rs`, from the same functions of [`crate::parametric`].
//!
//! An unregistered field gives the default of the library for the 4 fields with a default, and zero values for the
//! other fields, as the other callbacks of [`PortApp`] do.

use dcm_frustum::app::{AppPtr, CurveValues, Offsets, Parametrics};
use dcm_types::ffi;

use super::{PortApp, PortState, app};
use crate::log::Value;
use crate::parametric::ParametricSpec;
use crate::scenario::Shape;

/// Return the id and the curve of the application pointer of a parametric curve.
fn curve<'a>(state: &'a PortState, g: AppPtr, name: &str) -> Result<(u32, &'a ParametricSpec), String> {
    let id = app(g)?;
    match state.model.shape(id)? {
        Shape::Parametric(curve) => Ok((id, curve)),
        other => Err(format!(
            "app#{id} is a {other:?}, and {name} applies only to a parametric curve"
        )),
    }
}

/// Return the values of `values` that `requested` gives, and the log values of the three outputs (null for an output
/// that is not requested).
fn requested_values(requested: [bool; 3], values: CurveValues) -> (CurveValues, Vec<Value>) {
    let mut written = [[0.0; 2]; 3];
    let mut out = Vec::with_capacity(3);
    for ((wanted, vector), slot) in requested.into_iter().zip(values).zip(&mut written) {
        if wanted {
            *slot = vector;
            out.push(Value::doubles(&vector));
        } else {
            out.push(Value::Null);
        }
    }
    (written, out)
}

impl Parametrics for PortApp {
    fn parametric_limits(&self, g: AppPtr) -> Option<[f64; 2]> {
        self.callback(
            "parametric_limits",
            || None,
            None,
            |state| {
                let (id, curve) = curve(state, g, "parametric_limits")?;
                let args = vec![Value::App(id)];
                Ok(match curve.limits {
                    Some([low, high]) => (
                        (
                            args,
                            vec![Value::F64(low.into()), Value::F64(high.into())],
                            Some(Value::Int(1)),
                        ),
                        Some([low, high]),
                    ),
                    None => ((args, Vec::new(), Some(Value::Int(0))), None),
                })
            },
        )
    }

    fn parametric_period(&self, g: AppPtr) -> f64 {
        self.callback(
            "parametric_period",
            || 0.0,
            0.0,
            |state| {
                let (id, curve) = curve(state, g, "parametric_period")?;
                let period = curve.period;
                Ok((
                    (vec![Value::App(id)], Vec::new(), Some(Value::F64(period.into()))),
                    period,
                ))
            },
        )
    }

    fn parametric_direction(&self, g: AppPtr) -> [f64; 2] {
        self.callback(
            "parametric_direction",
            || [0.0; 2],
            [0.0; 2],
            |state| {
                let (id, curve) = curve(state, g, "parametric_direction")?;
                let direction = curve.direction;
                Ok((
                    (vec![Value::App(id)], vec![Value::doubles(&direction)], None),
                    direction,
                ))
            },
        )
    }

    fn parametric_evaluator(&self, g: AppPtr, t: f64, requested: [bool; 3]) -> CurveValues {
        self.callback(
            "parametric_evaluator",
            || [[0.0; 2]; 3],
            [[0.0; 2]; 3],
            |state| {
                let (id, curve) = curve(state, g, "parametric_evaluator")?;
                let (values, out) = requested_values(requested, curve.evaluate(t));
                Ok(((vec![Value::App(id), Value::F64(t.into())], out, None), values))
            },
        )
    }

    fn parametric_n_discons(&self, g: AppPtr) -> i32 {
        self.callback(
            "parametric_n_discons",
            || 0,
            0,
            |state| {
                let (id, curve) = curve(state, g, "parametric_n_discons")?;
                let count = i32::try_from(curve.discontinuities.len())
                    .map_err(|_| "the curve has more discontinuities than a C int can count".to_owned())?;
                Ok((
                    (vec![Value::App(id)], Vec::new(), Some(Value::Int(count.into()))),
                    count,
                ))
            },
        )
    }

    fn parametric_discon_data(
        &self,
        g: AppPtr,
        n: i32,
        side: ffi::DCM_discontinuity_side,
        requested: [bool; 4],
    ) -> (f64, CurveValues) {
        self.callback(
            "parametric_discon_data",
            || (0.0, [[0.0; 2]; 3]),
            (0.0, [[0.0; 2]; 3]),
            |state| {
                let (id, curve) = curve(state, g, "parametric_discon_data")?;
                let parameter = curve.discontinuity(n)?;
                let wanted = [requested[1], requested[2], requested[3]];
                let (values, out) = requested_values(wanted, curve.evaluate(parameter));
                let (t, first) = if requested[0] {
                    (parameter, Value::F64(parameter.into()))
                } else {
                    (0.0, Value::Null)
                };
                let mut all = vec![first];
                all.extend(out);
                let args = vec![Value::App(id), Value::Int(n.into()), Value::Int(side.0.into())];
                Ok(((args, all, None), (t, values)))
            },
        )
    }

    fn p_node_discon_side(&self, p: AppPtr) -> ffi::DCM_pn_discon_side {
        ffi::DCM_pn_discon_side(self.query("p_node_discon_side", "DCM_pn_discon_side", 2, p))
    }

    fn parametric_extension_data(
        &self,
        g: AppPtr,
        end: ffi::DCM_para_ext_end,
    ) -> (
        ffi::DCM_para_ext,
        ffi::DCM_para_ext_type,
        ffi::DCM_para_ext_start_type,
        ffi::DCM_para_ext_end_type,
    ) {
        let none = (
            ffi::DCM_para_ext::DCM_PARA_EXT_NONE,
            ffi::DCM_para_ext_type(0),
            ffi::DCM_para_ext_start_type(0),
            ffi::DCM_para_ext_end_type(0),
        );
        self.callback(
            "parametric_extension_data",
            || none,
            none,
            |state| {
                let (id, curve) = curve(state, g, "parametric_extension_data")?;
                let args = vec![Value::App(id), Value::Int(end.0.into())];
                let Some(extension) = curve.extension(end.0) else {
                    return Ok(((args, Vec::new(), Some(Value::Int(none.0.0.into()))), none));
                };
                let resolve =
                    |value: &crate::scenario::EnumValue, name: &str| value.resolve_int(name).map_err(|e| e.to_string());
                let types = [
                    resolve(&extension.ext_type, "DCM_para_ext_type")?,
                    resolve(&extension.start_type, "DCM_para_ext_start_type")?,
                    resolve(&extension.end_type, "DCM_para_ext_end_type")?,
                ];
                let extended = ffi::DCM_para_ext::DCM_PARA_EXT_EXTENDED;
                let out = types.iter().map(|&value| Value::Int(value.into())).collect();
                Ok((
                    (args, out, Some(Value::Int(extended.0.into()))),
                    (
                        extended,
                        ffi::DCM_para_ext_type(types[0]),
                        ffi::DCM_para_ext_start_type(types[1]),
                        ffi::DCM_para_ext_end_type(types[2]),
                    ),
                ))
            },
        )
    }

    fn parametric_extension_parameters(&self, g: AppPtr, end: ffi::DCM_para_ext_end) -> [f64; 2] {
        self.callback(
            "parametric_extension_parameters",
            || [0.0; 2],
            [0.0; 2],
            |state| {
                let (id, curve) = curve(state, g, "parametric_extension_parameters")?;
                let extension = curve
                    .extension(end.0)
                    .ok_or_else(|| format!("app#{id} has no extension at the end {}", end.0))?;
                let [a, b] = extension.parameters;
                let args = vec![Value::App(id), Value::Int(end.0.into())];
                Ok(((args, vec![Value::F64(a.into()), Value::F64(b.into())], None), [a, b]))
            },
        )
    }

    fn parametric_extension_evaluator(
        &self,
        g: AppPtr,
        t: f64,
        end: ffi::DCM_para_ext_end,
        requested: [bool; 3],
    ) -> CurveValues {
        self.callback(
            "parametric_extension_evaluator",
            || [[0.0; 2]; 3],
            [[0.0; 2]; 3],
            |state| {
                let (id, curve) = curve(state, g, "parametric_extension_evaluator")?;
                let (values, out) = requested_values(requested, curve.evaluate_extension(end.0, t)?);
                let args = vec![Value::App(id), Value::F64(t.into()), Value::Int(end.0.into())];
                Ok(((args, out, None), values))
            },
        )
    }

    fn parametric_regenerate(&self, g: AppPtr) {
        self.callback(
            "parametric_regenerate",
            || (),
            (),
            |state| {
                let (id, _) = curve(state, g, "parametric_regenerate")?;
                crate::parametric::regenerate(&mut state.model, id)?;
                let (_, curve) = curve(state, g, "parametric_regenerate")?;
                Ok(((vec![Value::App(id)], vec![Value::doubles(&curve.origin)], None), ()))
            },
        );
    }

    fn parametric_undo_regenerate(&self, g: AppPtr) -> bool {
        self.callback(
            "parametric_undo_regenerate",
            || false,
            false,
            |state| {
                let (id, _) = curve(state, g, "parametric_undo_regenerate")?;
                let undone = crate::parametric::undo_regenerate(&mut state.model, id)?;
                Ok((
                    (vec![Value::App(id)], Vec::new(), Some(Value::Int(undone.into()))),
                    undone,
                ))
            },
        )
    }
}

impl Offsets for PortApp {
    fn offset_orientation(&self, offset: AppPtr, parent: AppPtr) -> ffi::DCM_offset_side {
        let none = ffi::DCM_offset_side(0);
        self.callback(
            "offset_orientation",
            || none,
            none,
            |state| {
                let pointers = [offset.as_raw().cast_const(), parent.as_raw().cast_const()];
                let (_, spec) = crate::parametric::offset_of(&state.model, pointers, "offset_orientation")?;
                let side = spec
                    .side
                    .resolve_int("DCM_offset_side")
                    .map_err(|error| error.to_string())?;
                let args = vec![state.pointer(offset), state.pointer(parent)];
                Ok((
                    (args, Vec::new(), Some(Value::Int(side.into()))),
                    ffi::DCM_offset_side(side),
                ))
            },
        )
    }

    fn offset_distance(&self, offset: AppPtr, parent: AppPtr) -> f64 {
        self.callback(
            "offset_distance",
            || 0.0,
            0.0,
            |state| {
                let pointers = [offset.as_raw().cast_const(), parent.as_raw().cast_const()];
                let (_, spec) = crate::parametric::offset_of(&state.model, pointers, "offset_distance")?;
                let distance = spec.distance;
                let args = vec![state.pointer(offset), state.pointer(parent)];
                Ok(((args, Vec::new(), Some(Value::F64(distance.into()))), distance))
            },
        )
    }

    fn update_offset_data(&self, offset: AppPtr, parent: AppPtr, side: ffi::DCM_offset_side, distance: f64, n: i32) {
        self.callback(
            "update_offset_data",
            || (),
            (),
            |state| {
                let pointers = [offset.as_raw().cast_const(), parent.as_raw().cast_const()];
                let (id, _) = crate::parametric::offset_of(&state.model, pointers, "update_offset_data")?;
                if let Shape::Offset(spec) = state.model.shape_mut(id)? {
                    spec.side = crate::scenario::EnumValue::Int(side.0.into());
                    spec.distance = distance;
                }
                let mut args = vec![state.pointer(offset), state.pointer(parent)];
                args.extend([
                    Value::Int(side.0.into()),
                    Value::F64(distance.into()),
                    Value::Int(n.into()),
                ]);
                Ok(((args, Vec::new(), None), ()))
            },
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_requested_output_has_its_values_and_a_different_output_is_null() {
        let values = [[1.0, 2.0], [3.0, 4.0], [5.0, 6.0]];
        let (written, out) = requested_values([true, false, true], values);
        assert_eq!(written, [[1.0, 2.0], [0.0, 0.0], [5.0, 6.0]]);
        assert_eq!(
            out,
            [Value::doubles(&[1.0, 2.0]), Value::Null, Value::doubles(&[5.0, 6.0])]
        );
    }

    /// The 15 callbacks of this module.
    const NAMES: [&str; 15] = [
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
        "offset_orientation",
        "offset_distance",
        "update_offset_data",
    ];

    /// The model of the test: a curve 1 that follows the point 2, an ellipse 4, and an offset 3 of the ellipse.
    fn model() -> crate::model::Model {
        let scenario = crate::scenario::Scenario::from_json(
            r#"{ "name": "t", "geometry": [
                 { "id": 1, "parametric": { "x": [0.0, 1.0], "y": [0.0, 0.0, 0.5], "limits": [-1.0, 1.0],
                   "discontinuities": [0.25], "follow": 2, "extension_max": { "parameters": [1.0, 3.0] } } },
                 { "id": 2, "point": [3.0, 4.0] },
                 { "id": 4, "ellipse": { "center": [0.0, 0.0], "direction": [1.0, 0.0], "major_radius": 3.0,
                   "minor_radius": 2.0 } },
                 { "id": 3, "offset": { "parent": 4, "distance": 0.5 } } ], "steps": [] }"#,
        )
        .unwrap();
        crate::model::Model::from_scenario(&scenario).unwrap()
    }

    #[test]
    fn the_port_runner_records_the_entries_of_the_frustum_of_the_original() {
        use crate::frustum::{ActiveSession, Session};
        use crate::model::app_pointer;
        let names: Vec<String> = NAMES.iter().map(|&name| name.to_owned()).collect();
        let (table, _) = crate::frustum::table(crate::scenario::Profile::Oracle, &names).unwrap();
        let active = ActiveSession::start(Session::new(model())).unwrap();
        let (g, offset, parent) = (app_pointer(1), app_pointer(3), app_pointer(4));
        let max = ffi::DCM_para_ext_end::DCM_PARA_EXT_END_MAX;
        let side = ffi::DCM_discontinuity_side::DCM_DS_UPPER;
        let null = std::ptr::null_mut();
        let (mut a, mut b, mut c) = ([0.0; 2], [0.0; 2], [0.0; 2]);
        let (mut t, mut low, mut high) = (0.0, 0.0, 0.0);
        let (mut kind, mut start, mut stop) = (
            ffi::DCM_para_ext_type(0),
            ffi::DCM_para_ext_start_type(0),
            ffi::DCM_para_ext_end_type(0),
        );
        // SAFETY: each field holds the callback of the oracle, and each output is null or has room for its values.
        unsafe {
            table.parametric_limits.unwrap()(&raw mut low, &raw mut high, g);
            table.parametric_period.unwrap()(g);
            table.parametric_direction.unwrap()(a.as_mut_ptr(), g);
            table.parametric_evaluator.unwrap()(a.as_mut_ptr(), null, c.as_mut_ptr(), g, 0.5);
            table.parametric_n_discons.unwrap()(g);
            table.parametric_discon_data.unwrap()(null, a.as_mut_ptr(), b.as_mut_ptr(), c.as_mut_ptr(), g, 1, side);
            table.p_node_discon_side.unwrap()(g);
            table.parametric_extension_data.unwrap()(&raw mut kind, &raw mut start, &raw mut stop, g, max);
            table.parametric_extension_parameters.unwrap()(&raw mut low, &raw mut high, g, max);
            table.parametric_extension_evaluator.unwrap()(a.as_mut_ptr(), b.as_mut_ptr(), null, g, 2.0, max);
            table.parametric_regenerate.unwrap()(g);
            table.parametric_undo_regenerate.unwrap()(g);
            table.offset_orientation.unwrap()(offset, parent);
            table.offset_distance.unwrap()(offset, parent);
            table.update_offset_data.unwrap()(offset, parent, ffi::DCM_offset_side(1), 0.75, 2);
            table.parametric_discon_data.unwrap()(&raw mut t, null, null, null, g, 1, side);
        }
        let original = active.finish().unwrap().entries;
        let port = PortApp::new(model(), &names);
        let p = |id| AppPtr::from_raw(app_pointer(id));
        let (g, offset, parent) = (p(1), p(3), p(4));
        port.parametric_limits(g);
        port.parametric_period(g);
        port.parametric_direction(g);
        port.parametric_evaluator(g, 0.5, [true, false, true]);
        port.parametric_n_discons(g);
        port.parametric_discon_data(g, 1, side, [false, true, true, true]);
        port.p_node_discon_side(g);
        port.parametric_extension_data(g, max);
        port.parametric_extension_parameters(g, max);
        port.parametric_extension_evaluator(g, 2.0, max, [true, true, false]);
        port.parametric_regenerate(g);
        port.parametric_undo_regenerate(g);
        port.offset_orientation(offset, parent);
        port.offset_distance(offset, parent);
        port.update_offset_data(offset, parent, ffi::DCM_offset_side(1), 0.75, 2);
        port.parametric_discon_data(g, 1, side, [true, false, false, false]);
        let entries = port.state.borrow_mut().take_entries();
        assert_eq!(original.len(), 16);
        assert!(
            !original
                .iter()
                .any(|entry| matches!(entry, crate::log::Entry::Error { .. }))
        );
        assert_eq!(entries, original);
    }
}
