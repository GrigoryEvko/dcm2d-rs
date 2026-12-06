//! Play the inequality switches of task C.1kw on the original and on the port, and compare the logs and the journals.
//!
//! - Option 10420 (`BLOCK_OLD_INEQUALITIES`): its permit function asks each partition for an inequality e node
//!   (`has_currently_any_inequalities`, 0x636320).
//! - `DCM2_set_linear_inequalities_analytical_resolving` (the manager globals byte +252) changes no result with no
//!   inequality e node.
//! - `DCM2_toggle_simplex_for_inequalities` (the byte +388) sets +372 of each subdiagram: a subdiagram with a minimum
//!   then goes to the passes of `compute` (0x762f50), not to `minimise`, and `update_inequalities` (0x75a240) keeps m.
//!
//! If the original is missing, the test stops with no error.

use std::path::Path;

use dcm_oracle::journal::normal_form;
use dcm_oracle::port::{PortRunner, without_registration};
use dcm_oracle::{Paths, Runner, Scenario, acquire, first_difference};

/// The mangled name of `DCM2_toggle_simplex_for_inequalities(void *)`.
const TOGGLE_SIMPLEX: &str = "_Z36DCM2_toggle_simplex_for_inequalitiesPv";

/// The mangled name of `DCM2_set_linear_inequalities_analytical_resolving(void *, int)`.
const ANALYTICAL: &str = "_Z49DCM2_set_linear_inequalities_analytical_resolvingPvi";

/// A variable on a distance and a linear equation: option 10420 off and on, the byte +252 off, and a solve after
/// each change.
const EQUATION_SCENARIO: &str = r#"{
  "name": "c1kw_option_10420",
  "callbacks": ["variable_start_value", "variable_new_value", "equation_type", "equation_constant_value",
    "equation_coefficient_value"],
  "geometry": [{"id": 1, "point": [0.0, 0.0]}, {"id": 2, "point": [3.0, 4.0]}],
  "dimensions": [{"id": 3, "type": "DCM_DISTANCE", "value": 5.0, "geometry": [1, 2]}],
  "variables": [{"id": 4, "dimension": 3, "value": 5.0}],
  "equations": [
    {"id": 5, "constant": -7.0, "terms": [{"id": 6, "node": 4, "coefficient": 1.0}]},
    {"id": 7, "type": "DCM_INEQUALITY", "constant": 0.0, "terms": []},
    {"id": 8, "type": "DCM_RIGID_LINEAR_INEQUALITY", "constant": 0.0, "terms": []}
  ],
  "steps": [
    {"op": "set_option2", "key": 10420, "value": 0},
    {"op": "add", "id": 8},
    {"op": "add", "id": 1},
    {"op": "add", "id": 2},
    {"op": "add", "id": 3},
    {"op": "fix", "id": 1},
    {"op": "add", "id": 4},
    {"op": "add", "id": 5},
    {"op": "add", "id": 6},
    {"op": "re_evaluate"},
    {"op": "set_option2", "key": 10420, "value": 1},
    {"op": "set_option2", "key": 10420, "value": 1},
    {"op": "add", "id": 7},
    {"op": "backdoor", "function": "_Z49DCM2_set_linear_inequalities_analytical_resolvingPvi", "args": [{"int": 0}]},
    {"op": "set_value", "id": 3, "value": 6.0},
    {"op": "re_evaluate"},
    {"op": "set_option2", "key": 10420, "value": 0},
    {"op": "re_evaluate"},
    {"op": "status", "id": 5}
  ]
}"#;

/// Read the scenario file `name` of the directory `scenarios`, and put the steps `first` before its steps. The name
/// of the result is `new_name`.
fn with_first_steps(name: &str, new_name: &str, first: &[serde_json::Value]) -> String {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("scenarios")
        .join(format!("{name}.json"));
    let text = std::fs::read_to_string(&path).unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()));
    let mut value: serde_json::Value = serde_json::from_str(&text).expect("a scenario file is JSON");
    value["name"] = serde_json::Value::String(new_name.to_owned());
    let steps = value["steps"].as_array_mut().expect("a scenario has steps");
    for (index, step) in first.iter().enumerate() {
        steps.insert(index, step.clone());
    }
    value.to_string()
}

/// The scenarios of the test: the equation model, and `c8_rectangle` (two drags with `DCM_MINIMUM_MOVE_SOLVE`, thus
/// subdiagrams with a minimum) with the simplex byte and the byte +252.
fn scenarios() -> Vec<Scenario> {
    let backdoor = |function: &str, args: serde_json::Value| serde_json::json!({"op": "backdoor", "function": function, "args": args});
    let simplex = with_first_steps(
        "c8_rectangle",
        "c1kw_c8_rectangle_simplex",
        &[
            serde_json::json!({"op": "journal", "options": 1}),
            backdoor(TOGGLE_SIMPLEX, serde_json::json!([])),
            backdoor(ANALYTICAL, serde_json::json!([{"int": 0}])),
        ],
    );
    [EQUATION_SCENARIO, simplex.as_str()]
        .into_iter()
        .map(|text| Scenario::from_json(text).expect("a correct scenario"))
        .collect()
}

/// The inequality switches of the port give the log and the journal of the original.
#[test]
fn the_inequality_switches_agree_with_the_original() {
    let paths = Paths::from_environment().expect("read the paths of the original");
    if let Some(missing) = paths.first_missing() {
        eprintln!("the test stops with no error, because {} is missing", missing.display());
        return;
    }
    let oracle = acquire().expect("open the original").expect("the original is there");
    for scenario in scenarios() {
        let name = &scenario.name;
        let port = PortRunner.run(&scenario).expect("run the scenario on the port");
        assert!(port.stop.is_none(), "{name}: the port stops: {:?}", port.stop);
        let (log, journals) = Runner::original(&oracle)
            .run_journals(&scenario)
            .expect("run the scenario on the original");
        assert_eq!(log.errors().count(), 0, "{name}: the log of the original has errors");
        if let Some(difference) = first_difference(&without_registration(&log), &port.log) {
            panic!("{name}: the port is different from the original:\n{difference}");
        }
        let theirs: Vec<String> = journals.iter().map(|text| normal_form(text)).collect();
        let ours: Vec<String> = port.journals.iter().map(|text| normal_form(text)).collect();
        assert_eq!(theirs.len(), ours.len(), "{name}: the number of journals");
        for (index, (theirs, ours)) in theirs.iter().zip(&ours).enumerate() {
            let line = theirs.lines().zip(ours.lines()).position(|(a, b)| a != b);
            assert!(
                line.is_none() && theirs.lines().count() == ours.lines().count(),
                "{name}: the journal {index} is different at the line {line:?}:\n{:?}\n{:?}",
                line.and_then(|n| theirs.lines().nth(n)),
                line.and_then(|n| ours.lines().nth(n))
            );
        }
    }
}
