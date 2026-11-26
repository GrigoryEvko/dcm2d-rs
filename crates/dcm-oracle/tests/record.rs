//! Record the callbacks of the original library for one small model (task O.1).

use dcm_oracle::{Entry, Runner, Scenario, Value, acquire};

/// A fixed point, a free point, and one distance between them.
const TWO_POINTS: &str = r#"{
  "name": "two_points",
  "description": "A fixed point at the origin, a free point at (3, 4), and a distance of 10 between them",
  "geometry": [
    { "id": 1, "point": [0.0, 0.0] },
    { "id": 2, "point": [3.0, 4.0] }
  ],
  "dimensions": [
    { "id": 3, "type": "DCM_DISTANCE", "value": 10.0, "geometry": [1, 2] }
  ],
  "steps": [
    { "op": "add_all" },
    { "op": "fix", "id": 1 },
    { "op": "re_evaluate" },
    { "op": "snapshot" }
  ]
}"#;

/// `DCM_re_evaluate` moves the free point with one `transform`, and sends the status callbacks.
#[test]
fn re_evaluate_records_the_transform_and_the_statuses() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let scenario = Scenario::from_json(TWO_POINTS).expect("read the scenario");
    let log = Runner::original(&oracle).run(&scenario).expect("run the scenario");
    let text = log.to_string();
    assert_eq!(log.errors().count(), 0, "{text}");

    let transforms: Vec<&Entry> = log.callbacks_named("transform").collect();
    assert_eq!(transforms.len(), 1, "only the free point moves:\n{text}");
    let Entry::Callback { args, .. } = transforms[0] else {
        unreachable!("callbacks_named gives only callbacks")
    };
    assert_eq!(args[1], Value::App(2), "{text}");

    // The free point moves along the line from the fixed point, to the distance 10.
    let moved = log.entries.iter().find_map(|entry| match entry {
        Entry::Geometry { id: 2, values } => Some([values[0].value(), values[1].value()]),
        _ => None,
    });
    let [x, y] = moved.expect("the snapshot has the free point");
    assert!((x - 6.0).abs() < 1e-9 && (y - 8.0).abs() < 1e-9, "{text}");

    assert!(log.callbacks_named("g_status").count() > 0, "{text}");
    assert!(log.callbacks_named("d_status").count() > 0, "{text}");
}

/// Each maths import of the original comes from the file that the binding selects.
#[test]
fn the_maths_providers_are_known() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let providers = oracle.maths_providers();
    assert!(providers.iter().any(|(name, _)| name == "atan2"), "{providers:?}");
    let expected = oracle.paths().maths.provider();
    assert!(providers.iter().all(|(_, file)| file == expected), "{providers:?}");
}
