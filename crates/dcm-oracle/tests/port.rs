//! Play each recorded scenario on the Rust port up to its first step that the port cannot do, and compare that part
//! of the log with the record of the original.
//!
//! The record comes from `records` (the original with `libm.so.6`). The comparison removes the registration call
//! of the original (refer to `dcm_oracle::port::without_registration`), and it uses only as many entries of the
//! record as the log of the port has. These tests do not load the original.
//!
//! An ignored test shows a difference between the port and the original. Its reason gives the entry and the path.
//! Run these tests with `cargo test -p dcm-oracle --test port -- --ignored --nocapture`.
//!
//! The number of compared entries must not be less than the floor of the scenario variant in `dcm_oracle::floors`.
//! To write that table again, set `DCM_ORACLE_FLOORS=1` (refer to the test `write_the_floors`).

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use dcm_oracle::floors;
use dcm_oracle::frustum::QUERY_CALLBACKS;
use dcm_oracle::port::{PortRunner, without_registration};
use dcm_oracle::{Entry, F64, Log, Scenario, Value, first_difference};

/// The suffix of the name of the variant that registers the query callbacks.
const QUERIES_SUFFIX: &str = "_with_queries";

/// Read a scenario file, or its variant with the query callbacks if `queries` is set.
fn scenario(file: &str, queries: bool) -> Scenario {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("scenarios")
        .join(format!("{file}.json"));
    let scenario = Scenario::read(&path).unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()));
    if queries {
        scenario.with_callbacks(QUERIES_SUFFIX, &QUERY_CALLBACKS)
    } else {
        scenario
    }
}

/// Return the record of a scenario on the original with `libm.so.6`.
fn record(name: &str) -> Log {
    let path: PathBuf = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("records")
        .join(format!("{name}.json"));
    let text = std::fs::read_to_string(&path).unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()));
    Log::from_json(&text).expect("read the record")
}

/// The number of entries of the system creation: the call and its return.
const CREATION: usize = 2;

/// The known differences between the port and the original, in one list for this test and `tests/capi.rs`.
use dcm_oracle::known::KNOWN_DIFFERENCES;

/// The result of the comparison of one scenario variant.
struct Compared {
    /// The name of the scenario variant
    name: String,
    /// The number of compared entries that agree: the length of the log of the port, or the index of the known
    /// difference if the variant has one. The entries after a known difference do not agree, thus they do not count
    /// for the floor. An unfinished run of identical entries at the end of the log does not count either (refer to
    /// [`unfinished_run`]).
    count: usize,
    /// The length of the log of the port, with an unfinished run at its end, or `None` if the variant has a known
    /// difference (the entries after it are not checked). Refer to `dcm_oracle::floors::REACH`.
    length: Option<usize>,
    /// Where the port stopped, in words
    stop: String,
}

/// Compare a scenario variant (refer to [`compare`]), and panic if the number of compared entries is less than the
/// floor of the variant in `dcm_oracle::floors`, or if the log of the port is shorter than the reach of the variant.
fn check(file: &str, queries: bool) {
    let compared = compare(file, queries);
    if let Err(message) = floors::check(
        &compared.name,
        floors::floor(&compared.name),
        compared.count,
        &compared.stop,
    ) {
        panic!("{message}");
    }
    if let Some(length) = compared.length
        && let Err(message) = floors::check_reach(&compared.name, floors::reach(&compared.name), length, &compared.stop)
    {
        panic!("{message}");
    }
}

/// Play a scenario on the port, compare the log with the record, and panic with the first difference. Return the
/// number of compared entries and the stop.
///
/// The stop can occur in a step: then the log of the port ends with the entries of that step before the stop, and the
/// comparison includes them. The test also panics if the port does no library call after the creation of the system,
/// or if the registered callbacks are different.
fn compare(file: &str, queries: bool) -> Compared {
    let scenario = scenario(file, queries);
    let run = PortRunner.run(&scenario).expect("run the scenario on the port");
    let mut expected = without_registration(&record(&scenario.name));
    assert_eq!(
        expected.callbacks, run.log.callbacks,
        "the registered callbacks of {} are different",
        scenario.name
    );
    let stop = run.stop.as_ref().map_or_else(
        || "the port did all steps".to_owned(),
        |stop| format!("the port stopped at step {} ({}): {}", stop.index, stop.op, stop.cause),
    );
    let tail = unfinished_run(&run.log.entries, &expected.entries, run.stop.is_some());
    let unchecked = if tail == 0 {
        String::new()
    } else {
        format!(" The last {tail} entries are an unfinished run of identical entries, thus they do not count.")
    };
    eprintln!(
        "{}: {} entries compared.{unchecked} {stop}",
        scenario.name,
        run.log.entries.len()
    );
    assert!(
        run.log.entries.len() > CREATION,
        "{}: the port did no call. {stop}",
        scenario.name
    );
    expected.entries.truncate(run.log.entries.len());
    let difference = first_difference(&expected, &run.log);
    let known = KNOWN_DIFFERENCES.iter().find(|(name, ..)| *name == scenario.name);
    let mut count = run.log.entries.len() - tail;
    let mut length = Some(run.log.entries.len());
    match (difference, known) {
        (None, None) => {}
        (Some(difference), Some(&(_, index, task))) if difference.index == index => {
            eprintln!(
                "{}: the known difference at entry {index} remains ({task})",
                scenario.name
            );
            count = count.min(index);
            length = None;
        }
        (Some(difference), _) => panic!(
            "{}: the port is different from the original. {stop}\n{difference}",
            scenario.name
        ),
        (None, Some(&(_, index, task))) => panic!(
            "{}: the known difference at entry {index} ({task}) is gone: remove it from dcm_oracle::known",
            scenario.name
        ),
    }
    Compared {
        name: scenario.name,
        count,
        length,
        stop,
    }
}

/// The number of entries at the end of the log of the port that are an unfinished run of identical entries.
///
/// The run is unfinished if the port stopped and the record goes on with the same entry as the last entry of the
/// port. Each entry of such a run agrees with the record, but the comparison cannot know if the port gives the same
/// number of them. For example, in the tenth solve of `x2_comsol_model1` the record has 339 identical `abort_dcm`
/// entries. A port that stopped after 284 of them agreed, but it did one pass of the prune rules less than the
/// original. Thus the entries of an unfinished run do not count for the floor. The result is 0 if the port did all
/// steps, or if the next entry of the record is a different entry. O(k) for k entries in the run.
fn unfinished_run(port: &[Entry], record: &[Entry], stopped: bool) -> usize {
    let Some(last) = port.last() else {
        return 0;
    };
    if !stopped || record.get(port.len()) != Some(last) {
        return 0;
    }
    port.iter().rev().take_while(|entry| *entry == last).count()
}

/// A run that goes on in the record does not count. A run that ends where the port stopped, or a log of a port that did
/// all steps, counts in full.
#[test]
fn an_unfinished_run_of_identical_entries_does_not_count() {
    let entry = |name: &str| Entry::Callback {
        name: name.to_owned(),
        args: Vec::new(),
        out: Vec::new(),
        result: None,
    };
    let port = [entry("transform"), entry("abort_dcm"), entry("abort_dcm")];
    let longer = [
        entry("transform"),
        entry("abort_dcm"),
        entry("abort_dcm"),
        entry("abort_dcm"),
        entry("transform"),
    ];
    let ended = [
        entry("transform"),
        entry("abort_dcm"),
        entry("abort_dcm"),
        entry("transform"),
    ];
    assert_eq!(unfinished_run(&port, &longer, true), 2);
    assert_eq!(unfinished_run(&port, &longer, false), 0);
    assert_eq!(unfinished_run(&port, &ended, true), 0);
    assert_eq!(unfinished_run(&port, &port, true), 0);
    assert_eq!(unfinished_run(&[], &longer, true), 0);
}

/// Make one test for a scenario and one for its variant with the query callbacks, and the list `TESTED` of the
/// scenario names.
macro_rules! port_tests {
    ($($file:ident),* $(,)?) => {
        /// The scenario names that have a test, in the order of the macro call.
        const TESTED: &[&str] = &[$(stringify!($file)),*];
        mod plain {
            $(
                /// The scenario file on the port agrees with its record, up to the first step that the port cannot do.
                #[test]
                fn $file() {
                    super::check(stringify!($file), false);
                }
            )*
        }
        mod with_queries {
            $(
                /// The variant with the query callbacks on the port agrees with its record, up to the first step that
                /// the port cannot do.
                #[test]
                fn $file() {
                    super::check(stringify!($file), true);
                }
            )*
        }
    };
}

dcm_oracle::for_each_scenario!(port_tests);

/// The comparison of the port finds a changed `double` in a callback of the port log, at the correct index.
#[test]
fn the_comparison_finds_a_changed_value_of_the_port() {
    let scenario = scenario("two_points", false);
    let run = PortRunner.run(&scenario).expect("run the scenario on the port");
    let mut expected = without_registration(&record(&scenario.name));
    expected.entries.truncate(run.log.entries.len());
    assert!(first_difference(&expected, &run.log).is_none());
    let index = run
        .log
        .entries
        .iter()
        .position(|entry| matches!(entry, Entry::Callback { name, .. } if name == "point_point"))
        .expect("the port reads a point");
    let mut changed = run.log.clone();
    let Entry::Callback { out, .. } = &mut changed.entries[index] else {
        unreachable!("the entry is a callback")
    };
    let Value::Doubles(point) = &mut out[0] else {
        panic!("the output of point_point is not two values: {:?}", out[0]);
    };
    point[1] = F64(point[1].0 + 1);
    let difference = first_difference(&expected, &changed).expect("the logs are different");
    assert_eq!(difference.index, index, "{difference}");
}

/// Return a copy of a log with no `line_point` and no `line_direction` callback.
fn without_line_reads(log: &Log) -> Log {
    let mut log = log.clone();
    log.entries.retain(
        |entry| !matches!(entry, Entry::Callback { name, .. } if name == "line_point" || name == "line_direction"),
    );
    log
}

/// The scenarios with a part child differ from the original only in the line reads. The known differences of these
/// scenarios are the value reads of the part child in the solve (refer to `dcm_oracle::known`). With no line read in
/// the two logs, the full logs agree: the output, the results, the refresh of `evaluate`, the erase, the merge, and
/// the delete.
#[test]
fn the_scenarios_with_a_part_child_differ_only_in_the_line_reads() {
    for file in [
        "k3b_shared_fixed_line",
        "k3c_join_shared_line",
        "k3c_erase_shared_group",
        "k3c_between_fixed_line",
        "r5b_comsol_statuses_mode",
    ] {
        for queries in [false, true] {
            let scenario = scenario(file, queries);
            let run = PortRunner.run(&scenario).expect("run the scenario on the port");
            assert!(run.stop.is_none(), "{}: the port stopped", scenario.name);
            let expected = without_line_reads(&without_registration(&record(&scenario.name)));
            let actual = without_line_reads(&run.log);
            if let Some(difference) = first_difference(&expected, &actual) {
                panic!("{}: {difference}", scenario.name);
            }
            assert_eq!(
                expected.entries.len(),
                actual.entries.len(),
                "{}: the logs have different lengths",
                scenario.name
            );
        }
    }
}

/// Return a copy of a log with no `abort_dcm` callback.
fn without_aborts(log: &Log) -> Log {
    let mut log = log.clone();
    log.entries
        .retain(|entry| !matches!(entry, Entry::Callback { name, .. } if name == "abort_dcm"));
    log
}

/// With no `abort_dcm` callback in the two logs, the full logs of `x2_comsol_measure` agree: the reads of the solve,
/// the statuses, the bits of `DCM_value`, the four `DCM_erase_g` with the `erased_node` of the variable, and the delete.
/// Task N.3 part x gave the port the 4 `abort_dcm` callbacks of the two local subdiagrams of the solve (refer to
/// `dcm_oracle::known`), thus the full logs with the callbacks also agree.
#[test]
fn the_measure_differs_only_in_the_abort_callbacks() {
    for queries in [false, true] {
        let scenario = scenario("x2_comsol_measure", queries);
        let run = PortRunner.run(&scenario).expect("run the scenario on the port");
        assert!(
            run.stop.is_none(),
            "{}: the port stopped: {:?}",
            scenario.name,
            run.stop.as_ref().map(|stop| &stop.cause)
        );
        let expected = without_aborts(&without_registration(&record(&scenario.name)));
        let actual = without_aborts(&run.log);
        assert_eq!(
            expected.entries.len(),
            actual.entries.len(),
            "{}: the logs with no abort_dcm have different lengths",
            scenario.name
        );
        assert!(
            actual
                .entries
                .iter()
                .any(|entry| matches!(entry, Entry::Return { name, .. } if name == "DCM_value")),
            "{}: the port gives no DCM_value",
            scenario.name
        );
        if let Some(difference) = first_difference(&expected, &actual) {
            panic!("{}: {difference}", scenario.name);
        }
    }
}

/// Each scenario file has a test above.
#[test]
fn each_scenario_file_has_a_test() {
    let mut files: Vec<String> = std::fs::read_dir(Path::new(env!("CARGO_MANIFEST_DIR")).join("scenarios"))
        .expect("read the scenario directory")
        .map(|entry| entry.expect("read a directory entry").path())
        .filter(|path| path.extension().is_some_and(|extension| extension == "json"))
        .filter_map(|path| path.file_stem().map(|stem| stem.to_string_lossy().into_owned()))
        .collect();
    files.sort();
    let mut tested = TESTED.to_vec();
    tested.sort_unstable();
    assert_eq!(files, tested, "add each new scenario file to dcm_oracle::scenario_list");
}

/// The environment variable that tells the test `write_the_floors` to write the table of `dcm_oracle::floors` again.
const FLOORS_VARIABLE: &str = "DCM_ORACLE_FLOORS";

/// With `DCM_ORACLE_FLOORS=1`, write the table of `dcm_oracle::floors` again from the counts of this run. Without the
/// variable, the test does nothing.
///
/// The test compares each scenario variant again, with no floor. A variant with a difference from its record gives no
/// count, thus its row does not change. Each other row gets the maximum of its previous floor and its count. The test
/// prints each row that it changed, the number of rows, and the sum of the floors. Run it with
/// `DCM_ORACLE_FLOORS=1 cargo test -p dcm-oracle --test port write_the_floors -- --nocapture`. O(v log v) for v
/// scenario variants, plus the comparisons.
///
/// With `DCM_ORACLE_FLOORS=exact`, each row with a count gets its count exactly, and a floor can decrease (refer to
/// `dcm_oracle::floors::reset`). Use it only when the rule that counts the entries changes.
#[test]
fn write_the_floors() {
    let Some(mode) = std::env::var_os(FLOORS_VARIABLE) else {
        return;
    };
    let exact = mode == "exact";
    let mut counts = BTreeMap::new();
    let mut lengths = BTreeMap::new();
    for &file in TESTED {
        for queries in [false, true] {
            match std::panic::catch_unwind(|| compare(file, queries)) {
                Ok(compared) => {
                    if let Some(length) = compared.length {
                        lengths.insert(compared.name.clone(), length);
                    }
                    counts.insert(compared.name, compared.count);
                }
                Err(_) => eprintln!(
                    "{file}{}: the comparison failed, thus its row does not change",
                    if queries { QUERIES_SUFFIX } else { "" }
                ),
            }
        }
    }
    let update = |previous, values| {
        if exact {
            floors::reset(previous, values)
        } else {
            floors::merge(previous, values)
        }
    };
    let (rows, changes) = update(floors::FLOORS, &counts);
    let (reach_rows, reach_changes) = update(floors::REACH, &lengths);
    for (what, list) in [("floor", &changes), ("reach", &reach_changes)] {
        for change in list {
            let verb = if change.new > change.previous {
                "increased"
            } else {
                "decreased"
            };
            eprintln!(
                "{}: the {what} {verb} from {} to {}",
                change.scenario, change.previous, change.new
            );
        }
    }
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("src").join("floors.rs");
    let source =
        std::fs::read_to_string(&path).unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()));
    let text = floors::replace_table(&source, &rows)
        .and_then(|text| floors::replace_reach_table(&text, &reach_rows))
        .unwrap_or_else(|error| panic!("cannot write the tables in {}: {error}", path.display()));
    std::fs::write(&path, text).unwrap_or_else(|error| panic!("cannot write {}: {error}", path.display()));
    eprintln!(
        "{}: rows {}, changed rows {}, the sum of the floors {}; reach rows {}, changed reach rows {}",
        path.display(),
        rows.len(),
        changes.len(),
        rows.values().sum::<usize>(),
        reach_rows.len(),
        reach_changes.len()
    );
}
