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
}
