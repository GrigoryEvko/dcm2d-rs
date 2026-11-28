//! Play the scenario files on the original library, and compare the logs (task O.2).
//!
//! Each scenario has a variant that also registers the query callbacks of `QUERY_CALLBACKS` with the default
//! answers of the library. Its name has the suffix `_with_queries`.
//!
//! The directory `records` holds the log of each scenario and variant on the original, with the maths functions
//! of `libm.so.6`. The directory `records/libimf` holds the logs with `libimf.so`. A comparison with these records
//! shows that the original gives the same log in each process, also with different addresses. To write the records
//! of the selected maths library again, set `DCM_ORACLE_BLESS=1`.

use std::path::{Path, PathBuf};

use dcm_oracle::frustum::QUERY_CALLBACKS;
use dcm_oracle::{Entry, F64, Log, MathsBinding, Oracle, Runner, Scenario, Value, acquire, first_difference};

/// The environment variable that tells the test to write the records.
const BLESS_VARIABLE: &str = "DCM_ORACLE_BLESS";

/// The environment variable that selects the scenarios of the test by the start of their names, for example
/// `x1_walks`. Thus `DCM_ORACLE_BLESS=1` with this variable writes only the records of these scenarios.
const BLESS_ONLY_VARIABLE: &str = "DCM_ORACLE_ONLY";

/// The directory of the scenario files.
fn scenario_directory() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("scenarios")
}

/// The record file of a scenario for a maths library: `records` for `libm.so.6`, `records/libimf` for `libimf.so`.
fn record_path(maths: MathsBinding, name: &str) -> PathBuf {
    let directory = Path::new(env!("CARGO_MANIFEST_DIR")).join("records");
    let directory = match maths {
        MathsBinding::Libm => directory,
        MathsBinding::Libimf => directory.join("libimf"),
    };
    directory.join(format!("{name}.json"))
}

/// Compare the records of the two maths libraries, and write each difference to the standard error stream.
///
/// The test gives an error only if a record is missing. A difference is a fact about the original, not an error of this
/// project. The report of round 2 lists the differences.
#[test]
fn the_maths_libraries_give_these_differences() {
    for scenario in scenarios_and_variants() {
        let read = |maths| {
            let path = record_path(maths, &scenario.name);
            let text = std::fs::read_to_string(&path)
                .unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()));
            Log::from_json(&text).expect("read the record")
        };
        let (libm, libimf) = (read(MathsBinding::Libm), read(MathsBinding::Libimf));
        match first_difference(&libm, &libimf) {
            Some(difference) => eprintln!("{}: libm and libimf: {difference}", scenario.name),
            None => eprintln!("{}: libm and libimf give the same log", scenario.name),
        }
    }
}

/// Read all scenario files, sorted by file name.
fn scenarios() -> Vec<Scenario> {
    let mut paths: Vec<PathBuf> = std::fs::read_dir(scenario_directory())
        .expect("read the scenario directory")
        .map(|entry| entry.expect("read a directory entry").path())
        .filter(|path| path.extension().is_some_and(|extension| extension == "json"))
        .collect();
    paths.sort();
    paths
        .iter()
        .map(|path| Scenario::read(path).expect("read a scenario"))
        .collect()
}

/// The suffix of the name of the variant that registers the query callbacks.
const QUERIES_SUFFIX: &str = "_with_queries";

/// Return each scenario file and its variant with the query callbacks of [`QUERY_CALLBACKS`].
fn scenarios_and_variants() -> Vec<Scenario> {
    scenarios()
        .into_iter()
        .flat_map(|scenario| {
            let variant = scenario.with_callbacks(QUERIES_SUFFIX, &QUERY_CALLBACKS);
            [scenario, variant]
        })
        .collect()
}

/// Return the log without the callbacks of [`QUERY_CALLBACKS`] and with an empty list of registered callbacks.
fn without_queries(log: &Log) -> Log {
    let mut log = log.clone();
    log.entries
        .retain(|entry| !matches!(entry, Entry::Callback { name, .. } if QUERY_CALLBACKS.contains(&name.as_str())));
    log.callbacks.clear();
    log
}

/// Play a scenario on the original, and make sure that the log has no error.
fn play(oracle: &Oracle, scenario: &Scenario) -> Log {
    let log = Runner::original(oracle).run(scenario).expect("run the scenario");
    assert_eq!(
        log.errors().count(),
        0,
        "the log of {} has errors:\n{log}",
        scenario.name
    );
    log
}

/// The directory `scenarios` holds three scenarios or more.
#[test]
fn there_are_three_scenarios_or_more() {
    assert!(scenarios().len() >= 3);
}

/// The query callbacks with the default answers of the library do not change the log: the variant without its query
/// callbacks is equal to the scenario.
#[test]
fn query_callbacks_do_not_change_the_log() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    for scenario in scenarios() {
        let base = without_queries(&play(&oracle, &scenario));
        let variant = scenario.with_callbacks(QUERIES_SUFFIX, &QUERY_CALLBACKS);
        let with_queries = play(&oracle, &variant);
        assert!(
            QUERY_CALLBACKS
                .iter()
                .any(|name| with_queries.callbacks_named(name).count() > 0),
            "the variant of {} calls no query callback",
            scenario.name
        );
        if let Some(difference) = first_difference(&base, &without_queries(&with_queries)) {
            panic!("the query callbacks change the log of {}: {difference}", scenario.name);
        }
    }
}

/// The scenarios that measure and move nothing. In each of them, a variable distance (`DCM_add_vd`) measures the
/// distance between two fixed points. The solve gives the value of the variable, and no geometry moves. COMSOL 6.4 makes
/// such a temporary dimension system in `CGDistance::measureDimension` (task X.7).
const MEASURE_ONLY: &[&str] = &["x2_comsol_measure", "j7_comsol_variable_journal"];

/// The scenarios that move nothing and change statuses only. In each of them, COMSOL 6.4 gives a start that satisfies
/// all the dimensions: a Fillet or a Chamfer builds its result in a temporary dimension system, and a sketch can stay
/// under-defined with a satisfied start (task X.8). Thus the solve gives new statuses, and no geometry moves. The
/// solves of the generated model of `g1_zero_triangle_class_test` (task T.3, part a) also give no `transform` callback
/// in the original.
const STATUS_ONLY: &[&str] = &[
    "x2_comsol_fillet_sys1",
    "x2_comsol_fillet_sys5",
    "x2_comsol_model2_sys1",
    "g1_zero_triangle_class_test",
];

/// The start of the names of the status functions, for example `DCM_status_g`.
const STATUS_FUNCTION: &str = "DCM_status_";

/// Return `true` if a call of a status function after the first `DCM_re_evaluate` gives a different result from the
/// last call of the same function with the same arguments before that `DCM_re_evaluate`. O(n·k) for n entries and k
/// different status calls before the first solve.
fn the_solve_changes_a_status(log: &Log) -> bool {
    let mut before: Vec<(&str, &[Value], &Option<Value>)> = Vec::new();
    let mut solved = false;
    let mut call: Option<(&str, &[Value])> = None;
    for entry in &log.entries {
        match entry {
            Entry::Call { name, .. } if name == "DCM_re_evaluate" => solved = true,
            Entry::Call { name, args } if name.starts_with(STATUS_FUNCTION) => call = Some((name, args)),
            Entry::Return { name, result, .. } => {
                let Some((called, args)) = call else { continue };
                if called != name {
                    continue;
                }
                call = None;
                let same_call =
                    |&(other, other_args, _): &(&str, &[Value], &Option<Value>)| other == called && other_args == args;
                if !solved {
                    before.retain(|item| !same_call(item));
                    before.push((called, args, result));
                } else if before.iter().any(|item| same_call(item) && item.2 != result) {
                    return true;
                }
            }
            _ => {}
        }
    }
    false
}

/// Make sure that the solve of the scenario or variant `name` has an effect in its log on the original. A scenario of
/// [`MEASURE_ONLY`] (and its variant) must have no `transform` callback and a `DCM_value` with a finite result that is
/// not 0.0. A scenario of [`STATUS_ONLY`] must have no `transform` callback, and its solve must change a status (refer
/// to [`the_solve_changes_a_status`]). Each other scenario must have a `transform` callback. The error is the message
/// of the failure. O(n·k) in the entries (refer to [`the_solve_changes_a_status`]).
fn the_solve_has_an_effect(name: &str, log: &Log) -> Result<(), String> {
    let base = name.strip_suffix(QUERIES_SUFFIX).unwrap_or(name);
    let moves = log.callbacks_named("transform").count() > 0;
    let measure_only = MEASURE_ONLY.contains(&base);
    let status_only = STATUS_ONLY.contains(&base);
    if !measure_only && !status_only {
        return if moves {
            Ok(())
        } else {
            Err(format!("{name} moves nothing"))
        };
    }
    let list = if measure_only { "MEASURE_ONLY" } else { "STATUS_ONLY" };
    if moves {
        return Err(format!("{name} is in {list}, but it moves a geometry"));
    }
    if status_only {
        return if the_solve_changes_a_status(log) {
            Ok(())
        } else {
            Err(format!(
                "{name} is in STATUS_ONLY, but no {STATUS_FUNCTION}* call after the first DCM_re_evaluate gives a \
                 different result from the same call before it"
            ))
        };
    }
    let measures = log.entries.iter().any(|entry| {
        matches!(entry, Entry::Return { name, result: Some(Value::F64(F64(bits))), .. }
            if name == "DCM_value" && f64::from_bits(*bits).is_finite() && f64::from_bits(*bits) != 0.0)
    });
    if measures {
        Ok(())
    } else {
        Err(format!(
            "{name} is in MEASURE_ONLY, but no DCM_value gives a finite value that is not 0.0"
        ))
    }
}

/// A scenario must move a geometry, and a scenario of [`MEASURE_ONLY`] must measure a value and move nothing.
#[test]
fn a_measure_only_scenario_measures_and_moves_nothing() {
    let transform = Entry::Callback {
        name: "transform".to_owned(),
        args: Vec::new(),
        out: Vec::new(),
        result: None,
    };
    let value = |result: f64| Entry::Return {
        name: "DCM_value".to_owned(),
        out: Vec::new(),
        result: Some(Value::F64(F64(result.to_bits()))),
    };
    let log = |entries: Vec<Entry>| Log {
        scenario: "test".to_owned(),
        library: "test".to_owned(),
        callbacks: Vec::new(),
        entries,
    };
    assert!(the_solve_has_an_effect("two_points", &log(vec![transform.clone()])).is_ok());
    assert!(the_solve_has_an_effect("two_points", &log(vec![value(1.5)])).is_err());
    assert!(the_solve_has_an_effect("x2_comsol_measure", &log(vec![value(1.5)])).is_ok());
    assert!(the_solve_has_an_effect("x2_comsol_measure_with_queries", &log(vec![value(1.5)])).is_ok());
    assert!(the_solve_has_an_effect("x2_comsol_measure", &log(vec![value(1.5), transform])).is_err());
    assert!(the_solve_has_an_effect("x2_comsol_measure", &log(vec![value(0.0)])).is_err());
    assert!(the_solve_has_an_effect("x2_comsol_measure", &log(vec![value(f64::NAN)])).is_err());
    assert!(the_solve_has_an_effect("x2_comsol_measure", &log(Vec::new())).is_err());
}

/// A status changes only if a status call after the first solve gives a different result from the same call before it.
#[test]
fn a_status_only_scenario_changes_a_status() {
    // Each item is a call of DCM_status_g (the node and the result), or `None` for a call of DCM_re_evaluate.
    let log = |items: &[Option<(u32, i64)>]| Log {
        scenario: "test".to_owned(),
        library: "test".to_owned(),
        callbacks: Vec::new(),
        entries: items
            .iter()
            .flat_map(|item| match *item {
                None => vec![Entry::Call {
                    name: "DCM_re_evaluate".to_owned(),
                    args: Vec::new(),
                }],
                Some((node, result)) => vec![
                    Entry::Call {
                        name: "DCM_status_g".to_owned(),
                        args: vec![Value::Ptr(node)],
                    },
                    Entry::Return {
                        name: "DCM_status_g".to_owned(),
                        out: Vec::new(),
                        result: Some(Value::Int(result)),
                    },
                ],
            })
            .collect(),
    };
    let changes = |items: &[Option<(u32, i64)>]| the_solve_changes_a_status(&log(items));
    assert!(changes(&[Some((1, 0)), None, Some((1, 5))]));
    assert!(changes(&[Some((1, 5)), Some((1, 0)), None, Some((1, 5))]));
    assert!(!changes(&[Some((1, 0)), None, Some((1, 0))]));
    assert!(!changes(&[Some((1, 0)), Some((1, 5)), None, Some((1, 5))]));
    assert!(!changes(&[Some((1, 0)), None, Some((2, 5))]));
    assert!(!changes(&[Some((1, 0)), Some((1, 5))]));
    assert!(!changes(&[None, Some((1, 5))]));
    assert!(!changes(&[]));
    let changed = log(&[Some((1, 0)), None, Some((1, 5))]);
    let mut moved = changed.clone();
    moved.entries.push(Entry::Callback {
        name: "transform".to_owned(),
        args: Vec::new(),
        out: Vec::new(),
        result: None,
    });
    let unchanged = log(&[Some((1, 0)), None, Some((1, 0))]);
    let name = STATUS_ONLY[0];
    assert!(the_solve_has_an_effect(name, &changed).is_ok());
    assert!(the_solve_has_an_effect(&format!("{name}{QUERIES_SUFFIX}"), &changed).is_ok());
    assert!(the_solve_has_an_effect(name, &moved).is_err());
    assert!(the_solve_has_an_effect(name, &unchanged).is_err());
    assert!(the_solve_has_an_effect("two_points", &changed).is_err());
    assert!(the_solve_has_an_effect("x2_comsol_measure", &changed).is_err());
}

/// Each scenario and each variant give the same log on two new systems in one process, and the JSON form of the log
/// gives the same log.
#[test]
fn each_scenario_gives_the_same_log_two_times() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    for scenario in scenarios_and_variants() {
        let first = play(&oracle, &scenario);
        if let Err(message) = the_solve_has_an_effect(&scenario.name, &first) {
            panic!("{message}:\n{first}");
        }
        let second = play(&oracle, &scenario);
        if let Some(difference) = first_difference(&first, &second) {
            panic!("two runs of {} give different logs: {difference}", scenario.name);
        }
        let back = Log::from_json(&first.to_json().expect("write the log")).expect("read the log");
        assert_eq!(back, first);
    }
}

/// The comparison finds a changed `double` and a missing entry at the correct index.
#[test]
fn the_comparison_reports_the_changed_entry() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let scenario = Scenario::read(&scenario_directory().join("two_points.json")).expect("read the scenario");
    let log = play(&oracle, &scenario);
    let index = log
        .entries
        .iter()
        .position(|entry| matches!(entry, Entry::Callback { name, .. } if name == "transform"))
        .expect("the log has a transform");

    let mut changed = log.clone();
    let Entry::Callback { args, .. } = &mut changed.entries[index] else {
        unreachable!("the entry is a callback")
    };
    let Value::Doubles(matrix) = &mut args[0] else {
        panic!("the first argument of transform is not the matrix: {:?}", args[0]);
    };
    matrix[2] = F64(matrix[2].0 + 1);
    let difference = first_difference(&log, &changed).expect("the logs are different");
    assert_eq!(difference.index, index, "{difference}");
    assert!(difference.detail.starts_with("args[0][2]"), "{difference}");
    assert!(difference.detail.ends_with(", 1 ULP"), "{difference}");

    let mut shorter = log.clone();
    shorter.entries.remove(index);
    let difference = first_difference(&log, &shorter).expect("the logs are different");
    assert_eq!(difference.index, index, "{difference}");
}

/// The log of each scenario and each variant agrees with its record of the selected maths library, which a
/// different process wrote.
#[test]
fn the_logs_agree_with_the_records() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let bless = std::env::var_os(BLESS_VARIABLE).is_some();
    let only = std::env::var(BLESS_ONLY_VARIABLE).ok();
    let maths = oracle.paths().maths;
    for scenario in scenarios_and_variants() {
        if only
            .as_ref()
            .is_some_and(|prefix| !scenario.name.starts_with(prefix.as_str()))
        {
            continue;
        }
        let log = play(&oracle, &scenario);
        let path = record_path(maths, &scenario.name);
        if bless {
            std::fs::create_dir_all(path.parent().expect("the record path has a directory"))
                .expect("make the directory");
            std::fs::write(&path, log.to_json().expect("write the log") + "\n").expect("write the record");
            continue;
        }
        let text = std::fs::read_to_string(&path).unwrap_or_else(|error| {
            panic!(
                "cannot read {}: {error}. Set {BLESS_VARIABLE}=1 to write it",
                path.display()
            )
        });
        let record = Log::from_json(&text).expect("read the record");
        if let Some(difference) = first_difference(&record, &log) {
            panic!(
                "the log of {} is different from {}: {difference}",
                scenario.name,
                path.display()
            );
        }
        assert_eq!(
            record.callbacks, log.callbacks,
            "the registered callbacks of {} are different",
            scenario.name
        );
    }
}
