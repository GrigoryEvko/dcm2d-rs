//! Compare the step `other_system` on the port with the original (task C.1kq).
//!
//! The step makes a second system with `DCM_dimension_system`, `DCM_dimension_system2`, or `DCM_dimension_system4`,
//! calls `DCM_is_evaluated` of it, and deletes it. The first system has nodes and a solve before the step and after
//! it. Thus the test also shows that the second system does not change the first. The comparison with the original
//! runs only when the original is available.

use dcm_oracle::port::{PortRunner, without_registration};
use dcm_oracle::{Entry, Runner, Scenario, Value, acquire, first_difference};

/// A small session: two points with a distance, a solve, the three forms of the step, a change of the first system,
/// and a second solve.
const SESSION: &str = r#"{
  "name": "other_system_forms",
  "description": "The three forms of the step other_system between two solves of the first system",
  "callbacks": [],
  "geometry": [
    {"id": 1, "point": [-0.1, 0.25]},
    {"id": 2, "point": [3.75, -0.05]},
    {"id": 3, "circle": {"center": [1.0, 1.0], "radius": 0.5}}
  ],
  "dimensions": [
    {"id": 4, "type": "DCM_DISTANCE", "value": 3.96, "geometry": [1, 2]},
    {"id": 5, "type": "DCM_COINCIDENT", "value": 0.0, "geometry": [2, 3]}
  ],
  "steps": [
    {"op": "add", "id": 1},
    {"op": "add", "id": 2},
    {"op": "add", "id": 4},
    {"op": "fix", "id": 1},
    {"op": "re_evaluate", "flag": 1},
    {"op": "other_system", "form": 0},
    {"op": "add", "id": 3},
    {"op": "add", "id": 5},
    {"op": "other_system", "form": 2},
    {"op": "evaluate"},
    {"op": "other_system", "form": 4},
    {"op": "erase_all"},
    {"op": "add", "id": 1},
    {"op": "re_evaluate", "flag": 1}
  ]
}"#;

/// Return the session as a scenario.
fn session() -> Scenario {
    Scenario::from_json(SESSION).expect("read the session")
}

/// The port gives the entries of the C runner for each form: the constructor gives a system, `DCM_is_evaluated` of
/// the empty system gives 2 (`DCM_EVALUATED_NONE`), and the delete makes no callback.
#[test]
fn the_port_gives_the_entries_of_each_form() {
    let run = PortRunner.run(&session()).expect("run the session on the port");
    assert!(run.stop.is_none(), "the port stopped: {:?}", run.stop);
    let names: Vec<(&str, Option<&Value>)> = run
        .log
        .entries
        .iter()
        .filter_map(|entry| match entry {
            Entry::Return { name, result, .. } => Some((name.as_str(), result.as_ref())),
            _ => None,
        })
        .collect();
    for constructor in ["DCM_dimension_system", "DCM_dimension_system2", "DCM_dimension_system4"] {
        let index = names
            .iter()
            .position(|&(name, _)| name == constructor)
            .unwrap_or_else(|| panic!("the log has no return of {constructor}"));
        assert_eq!(names[index].1, Some(&Value::Int(1)), "{constructor}");
        assert_eq!(names[index + 1], ("DCM_is_evaluated", Some(&Value::Int(2))));
        assert_eq!(names[index + 2], ("DCM_delete_dimension_system", None));
    }
}

/// The log of the port is the log of the original.
#[test]
fn the_step_agrees_with_the_original() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let scenario = session();
    let original = without_registration(&Runner::original(&oracle).run(&scenario).expect("run on the original"));
    let port = PortRunner.run(&scenario).expect("run on the port");
    assert!(port.stop.is_none(), "the port stopped: {:?}", port.stop);
    if let Some(difference) = first_difference(&original, &port.log) {
        panic!("the port is different from the original\n{difference}");
    }
}
