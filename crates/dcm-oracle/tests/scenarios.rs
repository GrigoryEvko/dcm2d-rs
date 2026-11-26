//! Play the scenario files on the original library, and compare the logs (task O.2).
//!
//! The directory `records` holds the log of each scenario on the original, with the maths functions of
//! `libm.so.6`. A comparison with these records shows that the original gives the same log in each
//! process, also with different addresses. To write the records again, set `DCM_ORACLE_BLESS=1`.

use std::path::{Path, PathBuf};

use dcm_oracle::{Entry, F64, Log, MathsBinding, Oracle, Runner, Scenario, Value, acquire, first_difference};

/// The environment variable that tells the test to write the records.
const BLESS_VARIABLE: &str = "DCM_ORACLE_BLESS";

/// The directory of the scenario files.
fn scenario_directory() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("scenarios")
}

/// The record file of a scenario.
fn record_path(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("records")
        .join(format!("{name}.json"))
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

/// Each scenario gives the same log on two new systems in one process, and its JSON form gives the same log.
#[test]
fn each_scenario_gives_the_same_log_two_times() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    for scenario in scenarios() {
        let first = play(&oracle, &scenario);
        assert!(
            first.callbacks_named("transform").count() > 0,
            "{} moves nothing:\n{first}",
            scenario.name
        );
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

/// The log of each scenario agrees with its record, which a different process wrote.
#[test]
fn the_logs_agree_with_the_records() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let bless = std::env::var_os(BLESS_VARIABLE).is_some();
    if oracle.paths().maths != MathsBinding::Libm {
        eprintln!("the records use the maths functions of libm.so.6, thus the test does not compare them");
        return;
    }
    for scenario in scenarios() {
        let log = play(&oracle, &scenario);
        let path = record_path(&scenario.name);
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
