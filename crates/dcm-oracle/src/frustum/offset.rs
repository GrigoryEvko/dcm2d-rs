//! The callbacks of an offset curve (fields 87 to 89 of `DCM_frustum_functions`): the answers of the offset
//! [`OffsetSpec`] of the scenario. The library has no default for these fields. Each callback is optional: a scenario
//! lists the callbacks that it registers.

use std::ffi::{c_int, c_void};

use dcm_types::ffi;

use super::{Record, Session, callback};
use crate::log::Value;
use crate::parametric::{OffsetSpec, offset_of};
use crate::scenario::Shape;

/// Return the `DCM_offset_side` of an offset curve.
fn side_of(offset: &OffsetSpec) -> Result<c_int, String> {
    offset
        .side
        .resolve_int("DCM_offset_side")
        .map_err(|error| error.to_string())
}

/// Return the log values of the two application pointers of an offset callback.
fn pointer_values(session: &mut Session, first: *mut c_void, second: *mut c_void) -> Vec<Value> {
    vec![session.pointer(first), session.pointer(second)]
}

/// `DCM_offset_orientation` (field 87, method 0x545430): give the side of the offset curve.
pub(super) unsafe extern "C" fn offset_orientation(first: *mut c_void, second: *mut c_void) -> ffi::DCM_offset_side {
    callback("offset_orientation", ffi::DCM_offset_side(0), |session| {
        let (_, offset) = offset_of(&session.model, [first, second], "offset_orientation")?;
        let side = side_of(offset)?;
        let args = pointer_values(session, first, second);
        Ok((
            Record::args(args).result(Value::Int(side.into())),
            ffi::DCM_offset_side(side),
        ))
    })
}

/// `DCM_offset_distance` (field 88, method 0x5455d0): give the distance of the offset curve from its curve.
pub(super) unsafe extern "C" fn offset_distance(first: *mut c_void, second: *mut c_void) -> f64 {
    callback("offset_distance", 0.0, |session| {
        let (_, offset) = offset_of(&session.model, [first, second], "offset_distance")?;
        let distance = offset.distance;
        let args = pointer_values(session, first, second);
        Ok((Record::args(args).result(Value::F64(distance.into())), distance))
    })
}

/// `DCM_update_offset_data` (field 89, method 0x545770): write the new side and the new distance into the offset
/// curve of the model.
pub(super) unsafe extern "C" fn update_offset_data(
    first: *mut c_void,
    second: *mut c_void,
    side: ffi::DCM_offset_side,
    distance: f64,
    n: c_int,
) {
    callback("update_offset_data", (), |session| {
        let (id, _) = offset_of(&session.model, [first, second], "update_offset_data")?;
        if let Shape::Offset(offset) = session.model.shape_mut(id)? {
            offset.side = crate::scenario::EnumValue::Int(side.0.into());
            offset.distance = distance;
        }
        let mut args = pointer_values(session, first, second);
        args.extend([
            Value::Int(side.0.into()),
            Value::F64(distance.into()),
            Value::Int(n.into()),
        ]);
        Ok((Record::args(args), ()))
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frustum::ActiveSession;
    use crate::log::Entry;
    use crate::model::{Model, app_pointer};

    #[test]
    fn the_callbacks_answer_from_the_offset_and_write_the_new_data() {
        let scenario = crate::scenario::Scenario::from_json(
            r#"{ "name": "t", "geometry": [ { "id": 1, "ellipse": { "center": [0.0, 0.0], "direction": [1.0, 0.0],
                 "major_radius": 3.0, "minor_radius": 2.0 } },
                 { "id": 2, "offset": { "parent": 1, "distance": 0.5, "side": "DCM_OFFSET_OUTSIDE" } } ], "steps": [] }"#,
        )
        .unwrap();
        let active = ActiveSession::start(Session::new(Model::from_scenario(&scenario).unwrap())).unwrap();
        let (curve, offset) = (app_pointer(1), app_pointer(2));
        let outside = ffi::DCM_offset_side::DCM_OFFSET_OUTSIDE;
        // SAFETY: the callbacks only read the pointer values.
        let (side, distance) = unsafe {
            let side = offset_orientation(curve, offset);
            update_offset_data(offset, curve, ffi::DCM_offset_side::DCM_OFFSET_INSIDE, 0.75, 1);
            (side, offset_distance(offset, curve))
        };
        assert_eq!((side, distance), (outside, 0.75));
        // SAFETY: as above. The two pointers are not offset curves, thus the callback gives an error entry.
        let none = unsafe { offset_distance(curve, curve) };
        assert_eq!(none, 0.0);
        let session = active.finish().unwrap();
        assert!(matches!(&session.entries[3], Entry::Error { context, .. } if context == "offset_distance"));
    }
}
