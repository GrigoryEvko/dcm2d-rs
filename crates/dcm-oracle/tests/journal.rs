//! Play the scenarios with a `journal` step on the original, and compare the normal form of each journal with its
//! record (task B.7, part a).
//!
//! The directory `records/journals` holds the normal form of each journal of the original with the maths functions of
//! `libm.so.6`, and `records/libimf/journals` holds them with `libimf.so`. The file of the journal step k of a
//! scenario is `<scenario>.<k>.jou`. To write the records of the selected maths library again, set
//! `DCM_ORACLE_BLESS=1`. `DCM_ORACLE_ONLY` selects the scenarios by the start of their names.
//!
//! The port plays each scenario on three paths: the core (`PortRunner`), the C functions of `libdcm_capi.so`, and the
//! C++ methods of the drop-in `libdcu2d.so`. The two libraries play in a child process, as in `tests/capi.rs` and
//! `tests/cpp.rs`: this test program with the ignored test `child_process` and the variable `DCM_JOURNAL_CHILD`.

use std::path::{Path, PathBuf};
use std::process::Command;

use dcm_oracle::frustum::QUERY_CALLBACKS;
use dcm_oracle::journal::normal_form;
use dcm_oracle::known::known_journal_difference;
use dcm_oracle::port::PortRunner;
use dcm_oracle::scenario::Step;
use dcm_oracle::{DcmApi, Library, MathsBinding, Runner, Scenario, acquire};

/// The variable that tells the test `child_process` what to play: `path:file`, with the path `capi` or `cpp`.
const CHILD_VARIABLE: &str = "DCM_JOURNAL_CHILD";

/// The text before each journal on the standard output of the child process.
const BEGIN: &str = "<<dcm-journal>>";

/// The text after each journal on the standard output of the child process.
const END: &str = "<</dcm-journal>>";

/// Play the scenario file `file` through the library of `path` (`capi` or `cpp`) in this process, and give the normal
/// form of each journal.
fn play_library(path: &str, file: &str, queries: bool) -> Vec<String> {
    let scenario = read_scenario(file, queries);
    let name = if path == "capi" {
        "libdcm_capi.so"
    } else {
        "libdcu2d.so"
    };
    let program = std::env::current_exe().expect("find the path of the test program");
    let library_path = program.parent().expect("the test program is in a directory").join(name);
    let library =
        Library::open(&library_path).unwrap_or_else(|error| panic!("cannot open {}: {error}", library_path.display()));
    let api = if path == "capi" {
        DcmApi::load(&library)
    } else {
        DcmApi::load_cpp(&library)
    }
    .unwrap_or_else(|error| panic!("cannot load the functions of {name}: {error}"));
    let (log, journals) = Runner::with_library(&api, name, &library)
        .run_journals(&scenario)
        .unwrap_or_else(|error| panic!("cannot play {}: {error}", scenario.name));
    assert_eq!(log.errors().count(), 0, "the log of {} has errors", scenario.name);
    // The process ends with the library open. A close of the library is not necessary, and it runs no Rust code.
    std::mem::forget(library);
    journals.iter().map(|journal| normal_form(journal)).collect()
}

/// The work of the child process: play one scenario through one library, and write the normal form of each journal
/// between [`BEGIN`] and [`END`]. Without the variable [`CHILD_VARIABLE`], the test does nothing.
#[test]
#[ignore = "the test of the two libraries starts this test in a child process"]
fn child_process() {
    let Ok(request) = std::env::var(CHILD_VARIABLE) else {
        return;
    };
    let parts: Vec<&str> = request.split(':').collect();
    let &[path, file, queries] = parts.as_slice() else {
        panic!("{CHILD_VARIABLE} must be path:file:queries, not {request}");
    };
    for journal in play_library(path, file, queries == "1") {
        println!("{BEGIN}{journal}{END}");
    }
}

/// Play a scenario file through the library of `path` in a child process, and give the normal form of each journal.
fn run_child(path: &str, file: &str, queries: bool) -> Vec<String> {
    let program = std::env::current_exe().expect("find the test program");
    let output = Command::new(program)
        .args([
            "child_process",
            "--exact",
            "--ignored",
            "--nocapture",
            "--test-threads=1",
            "--quiet",
        ])
        .env(CHILD_VARIABLE, format!("{path}:{file}:{}", u8::from(queries)))
        .output()
        .expect("start the child process");
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        output.status.success(),
        "the child process of {path} and {file} ended with {}: {}",
        output.status,
        String::from_utf8_lossy(&output.stderr)
            .lines()
            .rev()
            .take(8)
            .collect::<Vec<_>>()
            .join(" | ")
    );
    stdout
        .split(BEGIN)
        .skip(1)
        .filter_map(|part| part.split_once(END).map(|(journal, _)| journal.to_owned()))
        .collect()
}

/// The normal form of each journal of the C functions and of the C++ methods of the port agrees with the record of
/// the original. The test of the core path gives the stops of the scenarios of [`OPEN`], thus this test does not play
/// them.
#[test]
fn the_journals_of_the_two_libraries_agree_with_the_records() {
    for (file, queries, scenario) in journal_scenarios() {
        let name = scenario.name.as_str();
        if open_row(&scenario).is_some() {
            continue;
        }
        for path in ["capi", "cpp"] {
            let journals = run_child(path, &file, queries);
            assert_eq!(
                journals.len(),
                extensions(&scenario).len(),
                "the journals of {name} on {path}"
            );
            for (k, journal) in journals.iter().enumerate() {
                if let Err(difference) = compare_journal(name, k, &read_record(&scenario, k), journal) {
                    panic!("the journal {k} of {name} on {path} differs at {difference}");
                }
            }
        }
    }
}

/// The environment variable that tells the test to write the records.
const BLESS_VARIABLE: &str = "DCM_ORACLE_BLESS";

/// The environment variable that selects the scenarios by the start of their names.
const ONLY_VARIABLE: &str = "DCM_ORACLE_ONLY";

/// The suffix of the name of the variant that registers the query callbacks.
const QUERIES_SUFFIX: &str = "_with_queries";

/// Read the scenario file `file`, or its variant with the query callbacks of `QUERY_CALLBACKS` if `queries` is set.
fn read_scenario(file: &str, queries: bool) -> Scenario {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("scenarios")
        .join(format!("{file}.json"));
    let scenario = Scenario::read(&path).expect("read the scenario");
    if queries {
        scenario.with_callbacks(QUERIES_SUFFIX, &QUERY_CALLBACKS)
    } else {
        scenario
    }
}

/// Return each scenario file with a `journal` step and its variant with the query callbacks, sorted by file name: the
/// file name, the variant flag, and the scenario.
fn journal_scenarios() -> Vec<(String, bool, Scenario)> {
    let directory = Path::new(env!("CARGO_MANIFEST_DIR")).join("scenarios");
    let mut paths: Vec<PathBuf> = std::fs::read_dir(directory)
        .expect("read the scenario directory")
        .map(|entry| entry.expect("read a directory entry").path())
        .filter(|path| path.extension().is_some_and(|extension| extension == "json"))
        .collect();
    paths.sort();
    paths
        .iter()
        .map(|path| Scenario::read(path).expect("read a scenario"))
        .filter(|scenario| !extensions(scenario).is_empty())
        .flat_map(|scenario| {
            let file = scenario.name.clone();
            [false, true].map(|queries| (file.clone(), queries, read_scenario(&file, queries)))
        })
        .collect()
}

/// Return the extension of the file of each step that makes a file, in the sequence of the steps: `jou` for a
/// `journal` step and `xmt` for a `debug_xmit` step. O(n) in the steps.
fn extensions(scenario: &Scenario) -> Vec<&'static str> {
    scenario
        .steps
        .iter()
        .filter_map(|step| match step {
            Step::Journal { .. } => Some("jou"),
            Step::DebugXmit { .. } => Some("xmt"),
            _ => None,
        })
        .collect()
}

/// Return the record file of the file `k` of a scenario, for a maths library.
fn record_path(maths: MathsBinding, scenario: &Scenario, k: usize) -> PathBuf {
    let directory = Path::new(env!("CARGO_MANIFEST_DIR")).join("records");
    let directory = match maths {
        MathsBinding::Libm => directory,
        MathsBinding::Libimf => directory.join("libimf"),
    };
    let extension = extensions(scenario)[k];
    directory
        .join("journals")
        .join(format!("{}.{k}.{extension}", scenario.name))
}

/// Compare the normal form of a journal with its record, and give the first difference.
fn difference(record: &str, normal: &str) -> Option<String> {
    let first = record
        .lines()
        .zip(normal.lines())
        .enumerate()
        .find(|(_, (a, b))| a != b)
        .map(|(line, (a, b))| {
            // A line of a frustum table has 3000 characters: the start of the difference is sufficient.
            let start = a
                .bytes()
                .zip(b.bytes())
                .take_while(|(x, y)| x == y)
                .count()
                .saturating_sub(40);
            let part = |text: &str| text.get(start..).unwrap_or("").chars().take(160).collect::<String>();
            let next: Vec<String> = normal.lines().skip(line + 1).take(3).map(part).collect();
            format!(
                "line {} (from byte {start}):\n  record: {}\n  port:   {}\n  then:   {next:?}",
                line + 1,
                part(a),
                part(b)
            )
        });
    first.or_else(|| {
        let (a, b) = (record.lines().count(), normal.lines().count());
        (a != b).then(|| format!("the record has {a} lines, and the journal has {b} lines"))
    })
}

/// Return the line (from 1) of the first different line of two texts, or the line after the shorter text if one text
/// has more lines. `None` if the texts have the same lines. O(n) in the lines.
fn first_line(record: &str, normal: &str) -> Option<usize> {
    let (a, b): (Vec<&str>, Vec<&str>) = (record.lines().collect(), normal.lines().collect());
    a.iter()
        .zip(&b)
        .position(|(x, y)| x != y)
        .or_else(|| (a.len() != b.len()).then_some(a.len().min(b.len())))
        .map(|index| index + 1)
}

/// Return a normal form with no line numbers: the first token of each line goes if it has only digits. O(n) in the
/// text.
fn without_numbers(text: &str) -> String {
    text.lines()
        .map(|line| {
            let body = line.trim_start();
            let indent = &line[..line.len() - body.len()];
            match body.split_once(' ') {
                Some((number, rest)) if !number.is_empty() && number.bytes().all(|byte| byte.is_ascii_digit()) => {
                    format!("{indent}{rest}\n")
                }
                _ => format!("{line}\n"),
            }
        })
        .collect()
}

/// Return the line number at the start of a line of a normal form: the first token, if it has only digits. O(n) in the
/// line.
fn line_number(line: &str) -> Option<i64> {
    let token = line.trim_start().split(' ').next()?;
    (!token.is_empty() && token.bytes().all(|byte| byte.is_ascii_digit()))
        .then(|| token.parse().ok())
        .flatten()
}

/// Compare the normal form of the journal `k` of the scenario variant `name` with its record. A variant with a row of
/// `dcm_oracle::known::KNOWN_JOURNAL_DIFFERENCES` must have its first different line at the line of the row. From that
/// line, each line number of the record must be the line number of the port plus the offset of the row, except the
/// second line of an entry whose first line is before the known line, and the two normal forms with no line numbers
/// must agree in full. Thus the test fails if a known difference moves, changes, or
/// goes away, or if a different line occurs. O(n) in the lines.
///
/// # Errors
///
/// The text of the first difference.
fn compare_journal(name: &str, k: usize, record: &str, normal: &str) -> Result<(), String> {
    compare_journal_with(name, k, known_journal_difference(name, k), record, normal)
}

/// The comparison of [`compare_journal`] with the row `known` (the line, the offset, and the task) in place of the row
/// of `dcm_oracle::known::KNOWN_JOURNAL_DIFFERENCES`. O(n) in the lines.
///
/// # Errors
///
/// The text of the first difference.
fn compare_journal_with(
    name: &str,
    k: usize,
    known: Option<(usize, i32, &str)>,
    record: &str,
    normal: &str,
) -> Result<(), String> {
    match (difference(record, normal), known) {
        (None, None) => Ok(()),
        (Some(text), None) => Err(text),
        (None, Some((line, _, task))) => Err(format!(
            "the known difference at line {line} ({task}) is gone: remove it from dcm_oracle::known"
        )),
        (Some(text), Some((line, offset, task))) => {
            if first_line(record, normal) != Some(line) {
                return Err(format!("the known difference at line {line} ({task}) moved: {text}"));
            }
            if let Some(text) = difference(&without_numbers(record), &without_numbers(normal)) {
                return Err(format!("the forms with no line numbers differ: {text}"));
            }
            // The second line of an entry that started before the known line keeps its number.
            let earlier: std::collections::HashSet<i64> =
                record.lines().take(line - 1).filter_map(line_number).collect();
            let pairs = record.lines().zip(normal.lines()).enumerate().skip(line - 1);
            for (index, (a, b)) in pairs {
                let agrees = match (line_number(a), line_number(b)) {
                    (Some(x), Some(y)) if earlier.contains(&x) => x == y,
                    (Some(x), Some(y)) => x - y == i64::from(offset),
                    (x, y) => x == y,
                };
                if !agrees {
                    return Err(format!(
                        "line {}: the line numbers do not have the offset {offset} of the known difference ({task})\n  \
                         record: {a}\n  port:   {b}",
                        index + 1
                    ));
                }
            }
            eprintln!("{name}: the known difference of the journal {k} at line {line} remains ({task})");
            Ok(())
        }
    }
}

/// The comparison with a known difference accepts only line numbers with the offset of the row from the known line.
#[test]
fn a_known_journal_difference_accepts_only_other_line_numbers() {
    let record = "1 %P0 -> DCM_add_g ( %0x10 )\n    2 DCM_g_identify ( %0x10 )\n    5 DCM_erased_node ( %0x10 )\n";
    let numbers = "1 %P0 -> DCM_add_g ( %0x10 )\n    2 DCM_g_identify ( %0x10 )\n    3 DCM_erased_node ( %0x10 )\n";
    let one = "1 %P0 -> DCM_add_g ( %0x10 )\n    2 DCM_g_identify ( %0x10 )\n    4 DCM_erased_node ( %0x10 )\n";
    let text = "1 %P0 -> DCM_add_g ( %0x10 )\n    2 DCM_g_identify ( %0x10 )\n    3 DCM_point_point ( %0x10 )\n";
    assert_eq!(without_numbers(record), without_numbers(numbers));
    assert_ne!(without_numbers(record), without_numbers(text));
    assert_eq!(line_number("    52 DCM_point_point ( %OUT )"), Some(52));
    assert_eq!(line_number("    # No function registered - using default."), None);
    assert_eq!(first_line(record, numbers), Some(3));
    assert_eq!(first_line(record, record), None);
    assert_eq!(first_line(record, &record[..30]), Some(2));
    let known = "j7_comsol_variable_journal";
    // A row with the offset 2 of the texts of this test.
    let line = 128;
    let row = Some((line, 2, "a task"));
    let shift = |text: &str| format!("{}{text}", "# a line\n".repeat(line - 3));
    assert!(compare_journal_with(known, 0, row, &shift(record), &shift(numbers)).is_ok());
    assert!(
        compare_journal_with(known, 0, row, &shift(record), &shift(one)).is_err(),
        "the offset is 1, not 2"
    );
    assert!(compare_journal_with(known, 0, row, &shift(record), &shift(text)).is_err());
    assert!(
        compare_journal_with(known, 0, row, record, numbers).is_err(),
        "the line moved"
    );
    assert!(
        compare_journal_with(known, 0, row, record, record).is_err(),
        "the difference is gone"
    );
    assert!(compare_journal("j1_b4_journal", 0, record, numbers).is_err());
    assert!(compare_journal(known, 0, record, record).is_ok(), "the list has no row");
}

/// Read the record of the file `k` of a scenario with the maths of `libm.so.6`.
fn read_record(scenario: &Scenario, k: usize) -> String {
    let path = record_path(MathsBinding::Libm, scenario, k);
    std::fs::read_to_string(&path).unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()))
}

/// The scenarios whose transmit files have no full port: the scenario name (with the suffix of its variant), and a part
/// of the named panic of the stop of the port. The port must stop with this cause, and each file before the stop must
/// agree with its record. When the port does all steps of a scenario, remove its row.
///
/// The two variants of `j6_xmit_lines_circles` do all steps: the default of `tangent_alignment` takes its line number
/// with no guess (task C.1jx). The two variants of `j5_xmit_points` do all steps: the dimension blocks of
/// `xmit_dnodes` have a port (task C.1kb). Thus no scenario is open.
const OPEN: [(&str, &str); 0] = [];

/// Return the row of [`OPEN`] of a scenario, if it has one.
fn open_row(scenario: &Scenario) -> Option<&'static (&'static str, &'static str)> {
    OPEN.iter().find(|(name, _)| scenario.name == *name)
}

/// The port (the core path, `PortRunner`) does all steps of each journal scenario, and the normal form of each of its
/// journals agrees with the record of the original. A scenario of [`OPEN`] stops with its named panic, and its files
/// before the stop agree with the records.
#[test]
fn the_journals_of_the_port_agree_with_the_records() {
    for (_, _, scenario) in journal_scenarios() {
        let run = PortRunner.run(&scenario).expect("run the scenario on the port");
        let files = match (&run.stop, open_row(&scenario)) {
            (None, None) => run.journals.len(),
            (Some(stop), Some((_, cause))) if stop.cause.contains(cause) => {
                let before = Scenario {
                    steps: scenario.steps[..stop.index].to_vec(),
                    ..scenario.clone()
                };
                extensions(&before).len()
            }
            (None, Some((name, _))) => panic!("the port does all steps of {name}: remove its row of OPEN"),
            (Some(stop), _) => panic!(
                "{}: the port stopped at step {} ({}): {}",
                scenario.name, stop.index, stop.op, stop.cause
            ),
        };
        for (k, journal) in run.journals.iter().take(files).enumerate() {
            let normal = normal_form(journal);
            if let Err(difference) = compare_journal(&scenario.name, k, &read_record(&scenario, k), &normal) {
                let raw: Vec<String> = dcm_oracle::journal::join_wrapped(journal);
                let line: usize = difference
                    .split([' ', ':'])
                    .nth(1)
                    .and_then(|n| n.parse().ok())
                    .unwrap_or(1);
                let raw = raw.get(line).map_or("", |text| text.as_str());
                let raw: String = raw.chars().take(200).collect();
                panic!(
                    "the journal {k} of {} on the port differs at {difference}\n  raw:    {raw}",
                    scenario.name
                );
            }
        }
    }
}

/// An API call with no port of its journal lines, in an open journal, gives a stop at its step: the panic of the
/// journal guard does not end the test thread.
#[test]
fn a_call_with_no_port_of_its_lines_in_an_open_journal_is_a_stop() {
    let scenario = Scenario::from_json(
        r#"{
            "name": "a_guard_in_an_open_journal",
            "description": "A journal step, then a call with no port of its journal lines.",
            "geometry": [{ "id": 1, "point": [0.0, 0.0] }],
            "steps": [{ "op": "journal", "options": 1 }, { "op": "add_all" }, { "op": "is_evaluated" }]
        }"#,
    )
    .expect("read the scenario");
    let run = PortRunner.run(&scenario).expect("run the scenario on the port");
    let stop = run.stop.expect("the port stops at the call");
    assert_eq!((stop.index, stop.op), (2, "is_evaluated"));
    assert!(
        stop.cause.contains("DCM_is_evaluated") && stop.cause.contains("have no port"),
        "the cause gives the named panic of the guard: {}",
        stop.cause
    );
}

/// Return the number of callbacks in the log of a run.
fn callbacks(run: &dcm_oracle::port::PortRun) -> usize {
    run.log
        .entries
        .iter()
        .filter(|entry| matches!(entry, dcm_oracle::Entry::Callback { .. }))
        .count()
}

/// Measure the time of the COMSOL scenario with the most callbacks on the core path (`PortRunner`), with no journal:
/// thus the cost of the journal work of each callback. The port can stop at a step of the scenario, but each run stops
/// at the same step. Run it in release mode with
/// `cargo test --release -p dcm-oracle --test journal -- --ignored --nocapture the_time`. O(n) in the scenarios.
#[test]
#[ignore = "a measurement of the time, not a test of a result"]
fn the_time_of_a_long_scenario_with_no_journal() {
    const RUNS: u32 = 30;
    let directory = Path::new(env!("CARGO_MANIFEST_DIR")).join("scenarios");
    let mut files: Vec<String> = std::fs::read_dir(directory)
        .expect("read the scenario directory")
        .filter_map(|entry| {
            let name = entry.expect("read a directory entry").file_name();
            let name = name.to_str()?.strip_suffix(".json")?.to_owned();
            name.starts_with("x2_comsol_").then_some(name)
        })
        .collect();
    files.sort();
    // A stop of the port is a panic: the text of the hook goes away, thus it does not add to the time.
    let hook = std::panic::take_hook();
    std::panic::set_hook(Box::new(|_| {}));
    let (count, scenario) = files
        .iter()
        .map(|file| read_scenario(file, false))
        .map(|scenario| {
            let run = PortRunner.run(&scenario).expect("run the scenario on the port");
            (callbacks(&run), scenario)
        })
        .max_by_key(|(count, _)| *count)
        .expect("the directory has COMSOL scenarios");
    let mut best = f64::INFINITY;
    for _ in 0..RUNS {
        let start = std::time::Instant::now();
        let run = PortRunner.run(&scenario).expect("run the scenario on the port");
        best = best.min(start.elapsed().as_secs_f64());
        assert_eq!(callbacks(&run), count, "each run has the same callbacks");
    }
    std::panic::set_hook(hook);
    println!(
        "{} on the core path: the best of {RUNS} runs is {:.3} ms, with {count} callbacks ({:.1} ns for each callback)",
        scenario.name,
        best * 1e3,
        best * 1e9 / f64::from(u32::try_from(count).expect("a small count"))
    );
}

/// The normal form of each journal of the original agrees with its record, which a different process wrote.
#[test]
fn the_journals_of_the_original_agree_with_the_records() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let bless = std::env::var_os(BLESS_VARIABLE).is_some();
    let only = std::env::var(ONLY_VARIABLE).ok();
    let maths = oracle.paths().maths;
    for (_, _, scenario) in journal_scenarios() {
        if only
            .as_ref()
            .is_some_and(|prefix| !scenario.name.starts_with(prefix.as_str()))
        {
            continue;
        }
        let (log, journals) = Runner::original(&oracle)
            .run_journals(&scenario)
            .expect("run the scenario");
        assert_eq!(
            log.errors().count(),
            0,
            "the log of {} has errors:\n{log}",
            scenario.name
        );
        for (k, journal) in journals.iter().enumerate() {
            let normal = normal_form(journal);
            let path = record_path(maths, &scenario, k);
            if bless {
                std::fs::create_dir_all(path.parent().expect("the record path has a directory"))
                    .expect("make the directory");
                std::fs::write(&path, &normal).expect("write the record");
                continue;
            }
            let record = std::fs::read_to_string(&path).unwrap_or_else(|error| {
                panic!(
                    "cannot read {}: {error}. Set {BLESS_VARIABLE}=1 to write it",
                    path.display()
                )
            });
            if let Some((line, (a, b))) = record
                .lines()
                .zip(normal.lines())
                .enumerate()
                .find(|(_, (a, b))| a != b)
            {
                panic!(
                    "the journal {k} of {} differs at line {}:\n{a}\n{b}",
                    scenario.name,
                    line + 1
                );
            }
            assert_eq!(
                record.lines().count(),
                normal.lines().count(),
                "the journal {k} of {}",
                scenario.name
            );
        }
    }
}

/// Two small models for the variable and equation writers of the debug transmit file (task C.1jx): free variables
/// with a linear equation, and the variable of a radius in a linear equation with a free variable.
const EQUATION_MODELS: [&str; 2] = [
    r#"{"name":"xmit_free_variables","description":"Free variables in a linear equation.","callbacks":["variable_start_value","variable_new_value",
    "equation_type","equation_constant_value","equation_coefficient_value"],"geometry":[{"id":1,"point":[0.5,0.25]},
    {"id":2,"point":[1.5,-0.75]}],"dimensions":[],"variables":[{"id":7,"value":0.3},{"id":10,"value":-1.25}],
    "equations":[{"id":8,"type":"DCM_LINEAR_EQUATION","constant":-0.71,"terms":[{"id":9,"node":7,"coefficient":1.0},
    {"id":11,"node":10,"coefficient":2.5}]}],"steps":[{"op":"add","id":1},{"op":"add","id":2},{"op":"add","id":7},
    {"op":"add","id":10},{"op":"add","id":8},{"op":"add","id":9},{"op":"add","id":11},{"op":"evaluate"},
    {"op":"debug_xmit","n":0,"flush":1}]}"#,
    r#"{"name":"xmit_radius_variable","description":"A radius variable in a linear equation.","callbacks":["variable_start_value",
    "variable_new_value","equation_type","equation_constant_value","equation_coefficient_value"],"geometry":[{"id":1,
    "circle":{"center":[0.5,0.25],"radius":1.25}}],"dimensions":[{"id":6,"type":"DCM_RADIUS","value":1.25,
    "geometry":[1]}],"variables":[{"id":7,"dimension":6,"value":1.25},{"id":10,"value":-0.5}],"equations":[{"id":8,
    "type":"DCM_LINEAR_EQUATION","constant":-2.0,"terms":[{"id":9,"node":7,"coefficient":1.0},{"id":11,"node":10,
    "coefficient":-1.0}]}],"steps":[{"op":"add","id":1},{"op":"add","id":6},{"op":"add","id":7},{"op":"add","id":10},
    {"op":"add","id":8},{"op":"add","id":9},{"op":"add","id":11},{"op":"evaluate"},{"op":"debug_xmit","n":0,
    "flush":1}]}"#,
];

/// Three small models for the g node and d node writers of the debug transmit file (task C.1kb): a linear pattern
/// with a PATTERNED d node, a pattern value, and a distance between two points; a circle with a radius and a
/// distance to a point (a help point of the circle); and an ellipse with a distance to a point and a line.
const NODE_MODELS: [&str; 3] = [
    r#"{"name":"xmit_linear_pattern","description":"A linear pattern of a line and a distance.","callbacks":
    ["pattern_multiplier","pattern_value_update"],"geometry":[{"id":1,"point":[2.25,0.0]},{"id":2,"line":{"point":
    [2.25,0.0],"direction":[0.15,-2.55]}},{"id":4,"point":[2.4,-2.55]},{"id":8,"point":[2.5,-3.4]}],"patterns":[{"id":7,
    "type":"pattern","geometry":[2]}],"dimensions":[{"id":3,"type":"DCM_COINCIDENT","value":0.0,"geometry":[1,2]},
    {"id":5,"type":"DCM_COINCIDENT","value":0.0,"geometry":[4,2]},{"id":6,"type":"DCM_DISTANCE","value":2.5,
    "geometry":[1,4]},{"id":9,"type":"DCM_PATTERNED","value":0.0,"geometry":[4,8,7],"multipliers":[3]},{"id":10,
    "type":"DCM_PATTERN_VALUE","value":0.3,"geometry":[7]}],"steps":[{"op":"add","id":1},{"op":"add","id":2},
    {"op":"add","id":3},{"op":"add","id":4},{"op":"add","id":5},{"op":"add","id":6},{"op":"add","id":7},{"op":"add",
    "id":8},{"op":"add","id":9},{"op":"add","id":10},{"op":"evaluate"},{"op":"debug_xmit","n":0,"flush":1}]}"#,
    r#"{"name":"xmit_circle_help_point","description":"A distance between a point and a circle.","callbacks":[],
    "geometry":[{"id":1,"circle":{"center":[0.5,0.25],"radius":1.25}},{"id":2,"point":[3.0,1.0]},{"id":4,"line":
    {"point":[-2.0,0.0],"direction":[0.0,1.0]}}],"dimensions":[{"id":3,"type":"DCM_DISTANCE","value":1.5,"geometry":
    [2,1]},{"id":5,"type":"DCM_RADIUS","value":1.25,"geometry":[1]},{"id":6,"type":"DCM_DISTANCE","value":1.0,
    "geometry":[4,1]}],"steps":[{"op":"add","id":1},{"op":"add","id":2},{"op":"add","id":4},{"op":"add","id":3},
    {"op":"add","id":5},{"op":"add","id":6},{"op":"evaluate"},{"op":"debug_xmit","n":0,"flush":1}]}"#,
    r#"{"name":"xmit_ellipse","description":"An ellipse and an angle between two lines.","callbacks":["ellipse_center",
    "ellipse_direction","ellipse_major_radius","ellipse_minor_radius"],"geometry":[{"id":1,"ellipse":{"center":
    [3.85,0.2],"direction":[0.684984599297387,-0.7285575466120697],"major_radius":0.85,"minor_radius":0.4}},{"id":2,
    "line":{"point":[0.0,0.0],"direction":[1.0,0.0]}},{"id":3,"line":{"point":[0.0,1.0],"direction":[1.0,1.0]}}],
    "dimensions":[{"id":4,"type":"DCM_ANGLE","value":0.5,"geometry":[2,3]}],"steps":[{"op":"add","id":1},{"op":"add",
    "id":2},{"op":"add","id":3},{"op":"add","id":4},{"op":"evaluate"},{"op":"debug_xmit","n":0,"flush":1}]}"#,
];

/// The port writes the debug transmit files of [`NODE_MODELS`] as the original: the `CLASS LINEAR_PATTERN` and
/// `CLASS PATTERN_NODE` blocks of `xmit_gnodes` (0x348be0), the `CLASS PATTERN_CONSTRAINT` of `write_constraint`
/// (0x33bde0), the near points, the box of the model, and the lines of a dimension of `xmit_dnodes` (0x33dda0) and
/// `write_dimension` (0x33d2c0), the help point of a circle (`xmit_help_point`, 0x33a550), and the ellipse
/// (`write_ellipse`, 0x344ef0). The logs also agree.
#[test]
fn the_pattern_dimension_and_ellipse_writers_agree_with_the_original() {
    compare_transmit_models(&NODE_MODELS);
}

/// Three small models for the curve writers of the debug transmit file (task C.1kd): an interpolating spline through
/// three points with two distances and a Bezier spline of four control g nodes; a flexible Bezier conic of three
/// control vectors with a distance between two points; and a point on an interpolating spline and a point on an
/// ellipse with help parameters.
const CURVE_MODELS: [&str; 3] = [
    r#"{"name":"xmit_splines","description":"An interpolating spline and a spline of control g nodes.","callbacks":[],
    "geometry":[{"id":1,"point":[0.0,0.0]},{"id":2,"point":[1.0,1.5]},{"id":3,"point":[3.0,0.5]},{"id":4,"spline":
    {"rigidity":"DCM_BS_RIGIDITY_FLEXIBLE","dependence":"DCM_BS_DEPENDENCE_INTERP","parameterisation":
    "DCM_BS_PARAMETERISATION_CHORD_LENGTH","degree":2,"interpolation":[{"node":1,"vector":[0.0,0.0],"parameter":0.0,
    "type":"DCM_BS_ITYPE_G_COI","duration":"DCM_BS_IDURATION_ALWAYS"},{"node":2,"vector":[0.0,0.0],"parameter":0.5,
    "type":"DCM_BS_ITYPE_G_COI","duration":"DCM_BS_IDURATION_ALWAYS"},{"node":3,"vector":[0.0,0.0],"parameter":1.0,
    "type":"DCM_BS_ITYPE_G_COI","duration":"DCM_BS_IDURATION_ALWAYS"}]}},{"id":11,"point":[0.0,-2.0]},{"id":12,
    "point":[1.0,-1.0]},{"id":13,"point":[2.0,-1.0]},{"id":14,"point":[3.0,-2.0]},{"id":15,"spline":{"rigidity":
    "DCM_BS_RIGIDITY_FLEXIBLE","degree":3,"knots":[0.0,0.0,0.0,0.0,1.0,1.0,1.0,1.0],"control_nodes":[11,12,13,14]}}],
    "dimensions":[{"id":20,"type":"DCM_DISTANCE","value":2.0,"geometry":[1,3]},{"id":21,"type":"DCM_DISTANCE",
    "value":3.0,"geometry":[11,14]}],"steps":[{"op":"add","id":1},{"op":"add","id":2},{"op":"add","id":3},{"op":"add",
    "id":4},{"op":"add","id":11},{"op":"add","id":12},{"op":"add","id":13},{"op":"add","id":14},{"op":"add","id":15},
    {"op":"add","id":20},{"op":"add","id":21},{"op":"evaluate"},{"op":"debug_xmit","n":0,"flush":1}]}"#,
    r#"{"name":"xmit_conic","description":"A Bezier conic and two points.","callbacks":["conic_update",
    "conic_changed"],"geometry":[{"id":1,"point":[0.0,0.0]},{"id":2,"point":[3.0,4.0]},{"id":10,"conic":{"rigidity":
    "DCM_CONIC_RIGIDITY_FLEXIBLE","rho":0.5,"control_points":[[0.0,0.0],[1.0,1.0],[2.0,0.0]]}}],"dimensions":[{"id":3,
    "type":"DCM_DISTANCE","value":10.0,"geometry":[1,2]}],"steps":[{"op":"add","id":1},{"op":"fix","id":1},{"op":"add",
    "id":2},{"op":"add","id":3},{"op":"add","id":10},{"op":"evaluate"},{"op":"debug_xmit","n":0,"flush":1}]}"#,
    r#"{"name":"xmit_help_parameters","description":"A point on a spline and a point on an ellipse.","callbacks":[
    "dimension_parameter","dimension_parameter_update","ellipse_dimension_parameter","ellipse_center",
    "ellipse_direction","ellipse_major_radius","ellipse_minor_radius"],"geometry":[{"id":1,"point":[0.0,0.0]},{"id":2,
    "point":[1.0,1.5]},{"id":3,"point":[3.0,0.5]},{"id":4,"spline":{"rigidity":"DCM_BS_RIGIDITY_FLEXIBLE",
    "dependence":"DCM_BS_DEPENDENCE_INTERP","parameterisation":"DCM_BS_PARAMETERISATION_CHORD_LENGTH","degree":2,
    "interpolation":[{"node":1,"vector":[0.0,0.0],"parameter":0.0,"type":"DCM_BS_ITYPE_G_COI","duration":
    "DCM_BS_IDURATION_ALWAYS"},{"node":2,"vector":[0.0,0.0],"parameter":0.5,"type":"DCM_BS_ITYPE_G_COI","duration":
    "DCM_BS_IDURATION_ALWAYS"},{"node":3,"vector":[0.0,0.0],"parameter":1.0,"type":"DCM_BS_ITYPE_G_COI","duration":
    "DCM_BS_IDURATION_ALWAYS"}]}},{"id":5,"point":[2.0,1.2]},{"id":7,"ellipse":{"center":[6.0,0.0],"direction":[1.0,
    0.0],"major_radius":2.0,"minor_radius":1.0}},{"id":8,"point":[8.2,0.3]}],"dimensions":[{"id":10,"type":
    "DCM_COINCIDENT","geometry":[5,4],"help_parameters":{"4":0.6}},{"id":11,"type":"DCM_COINCIDENT","geometry":[8,7],
    "help_parameters":{"7":0.1}},{"id":12,"type":"DCM_DISTANCE","value":2.0,"geometry":[1,3]}],"steps":[{"op":"add",
    "id":1},{"op":"add","id":2},{"op":"add","id":3},{"op":"add","id":4},{"op":"add","id":5},{"op":"add","id":7},{"op":
    "add","id":8},{"op":"add","id":10},{"op":"add","id":11},{"op":"add","id":12},{"op":"evaluate"},{"op":"debug_xmit",
    "n":0,"flush":1}]}"#,
];

/// Three small models for the EQUAL_DISTANCE and ARC_LENGTH lines of `write_constraint` and for the non-linear
/// equations (task C.1kd): an equal distance between two pairs of points with a distance, an arc length on a fixed
/// circle between two points, and a non-linear equation of a circle and a variable.
const CONSTRAINT_MODELS: [&str; 3] = [
    r#"{"name":"xmit_non_linear","description":"A non-linear equation of a circle and a variable.","callbacks":[
    "variable_start_value","variable_new_value","equation_type","equation_constant_value","equation_coefficient_value",
    "equation_residual","equation_derivative_value"],"geometry":[{"id":1,"circle":{"center":[0.0,0.0],"radius":1.0}},
    {"id":3,"point":[2.0,0.0]},{"id":14,"point":[5.0,0.0]}],"dimensions":[{"id":15,"type":"DCM_DISTANCE","value":3.0,
    "geometry":[3,14]}],"variables":[{"id":2,"value":0.5}],"equations":[{"id":4,"type":"DCM_NON_LINEAR_EQUATION",
    "constant":3.0,"terms":[{"id":5,"node":1,"coefficient":0.0},{"id":6,"node":2,"coefficient":-2.0}]}],"steps":[{"op":
    "add","id":1},{"op":"add","id":3},{"op":"add","id":14},{"op":"add","id":15},{"op":"fix","id":3},{"op":"add","id":2},
    {"op":"add","id":4},{"op":"add","id":5},{"op":"add","id":6},{"op":"re_evaluate"},{"op":"debug_xmit","n":0,
    "flush":1}]}"#,
    r#"{"name":"xmit_equal_distance","description":"An equal distance between two pairs of points.","callbacks":[],
    "geometry":[{"id":1,"point":[0.0,0.0]},{"id":2,"point":[1.0,0.5]},{"id":3,"point":[3.0,0.0]},{"id":4,"point":
    [3.5,2.0]}],"dimensions":[{"id":11,"type":"DCM_EQUAL_DISTANCE","geometry":[1,2,3,4]},{"id":12,"type":
    "DCM_DISTANCE","value":1.5,"geometry":[1,2]}],"steps":[{"op":"add","id":1},{"op":"add","id":2},{"op":"add","id":3},
    {"op":"add","id":4},{"op":"add","id":11},{"op":"add","id":12},{"op":"evaluate"},{"op":"debug_xmit","n":0,
    "flush":1}]}"#,
    r#"{"name":"xmit_arc_length","description":"An arc length on a circle between two points.","callbacks":[
    "winding_angle_start_value","winding_angle_new_value"],"geometry":[{"id":1,"circle":{"center":[0.0,0.0],"radius":
    1.0}},{"id":2,"point":[1.0,0.0]},{"id":3,"point":[0.0,1.0]}],"dimensions":[{"id":10,"type":"DCM_COINCIDENT",
    "geometry":[2,1]},{"id":11,"type":"DCM_COINCIDENT","geometry":[3,1]},{"id":12,"type":"DCM_ARC_LENGTH","value":1.0,
    "geometry":[2,3,1]}],"steps":[{"op":"add_all"},{"op":"fix","id":1},{"op":"fix","id":2},{"op":"re_evaluate"},{"op":
    "debug_xmit","n":0,"flush":1}]}"#,
];

/// The port writes the debug transmit files of [`CONSTRAINT_MODELS`] as the original: the `CLASS
/// EQUAL_DIST_CONSTRAINT` with the tags of g3 and g4 and the four half spaces, and the `CLASS ARC_LENGTH_DIMENSION`
/// with the tag of the circle and the winding angle (`write_constraint`, 0x33bde0), and the `CLASS TEXT` and
/// `CLASS NL_EQUATION` blocks (`write_non_linear_equation`, 0x343760).
#[test]
fn the_equal_distance_and_arc_length_writers_agree_with_the_original() {
    compare_transmit_models(&CONSTRAINT_MODELS);
}

/// Three small models for the parametric and offset writers (task C.1kd): a fixed parametric parabola with two points
/// at distances (one with a help parameter) and three sample intervals, an offset of a fixed ellipse, and a point on
/// an offset of a fixed ellipse with a help parameter.
const PARAMETRIC_MODELS: [&str; 3] = [
    r#"{"name":"xmit_offset_help","description":"A point on an offset of a fixed ellipse.","callbacks":[
    "ellipse_center","ellipse_direction","ellipse_major_radius","ellipse_minor_radius","offset_orientation",
    "offset_distance","update_offset_data","dimension_parameter","dimension_parameter_update",
    "ellipse_dimension_parameter"],"geometry":[{"id":1,"ellipse":{"center":[0.0,0.0],"direction":[1.0,0.0],
    "major_radius":3.0,"minor_radius":2.0}},{"id":2,"offset":{"parent":1,"distance":0.5,"side":"DCM_OFFSET_INSIDE"}},
    {"id":3,"point":[2.0,0.3]},{"id":4,"point":[0.0,0.0]}],"dimensions":[{"id":10,"type":"DCM_COINCIDENT","geometry":
    [3,2],"help_parameters":{"2":0.0}},{"id":11,"type":"DCM_DISTANCE","value":2.0,"geometry":[4,3]}],"steps":[{"op":
    "add","id":3},{"op":"add","id":4},{"op":"add","id":1},{"op":"fix","id":1},{"op":"fix","id":4},{"op":"add","id":2},
    {"op":"add","id":10},{"op":"add","id":11},{"op":"re_evaluate"},{"op":"debug_xmit","n":0,"flush":1}]}"#,
    r#"{"name":"xmit_parametric_help","description":"A parametric curve and two points.","callbacks":[
    "parametric_limits","parametric_period","parametric_direction","parametric_evaluator","parametric_n_discons",
    "parametric_discon_data","p_node_discon_side","parametric_extension_data","parametric_extension_parameters",
    "parametric_extension_evaluator","parametric_regenerate","parametric_undo_regenerate","dimension_parameter",
    "dimension_parameter_update"],"geometry":[{"id":1,"parametric":{"origin":[0.0,0.0],"x":[0.0,1.0],"y":[0.0,0.0,
    0.5],"limits":[-2.0,2.0]}},{"id":2,"point":[1.0,2.0]},{"id":3,"point":[-1.0,2.0]}],"dimensions":[{"id":10,"type":
    "DCM_DISTANCE","value":1.0,"geometry":[2,1],"help_parameters":{"1":1.2}},{"id":11,"type":"DCM_DISTANCE","value":
    0.5,"geometry":[3,1]}],"steps":[{"op":"add","id":2},{"op":"add","id":1},{"op":"fix","id":1},{"op":"add","id":3},
    {"op":"add","id":10},{"op":"add","id":11},{"op":"re_evaluate"},{"op":"debug_xmit","n":3,"flush":1}]}"#,
    r#"{"name":"xmit_offset_ellipse","description":"An offset of a fixed ellipse and two points.","callbacks":[
    "ellipse_center","ellipse_direction","ellipse_major_radius","ellipse_minor_radius","offset_orientation",
    "offset_distance","update_offset_data","dimension_parameter","dimension_parameter_update"],"geometry":[{"id":1,
    "ellipse":{"center":[0.0,0.0],"direction":[1.0,0.0],"major_radius":3.0,"minor_radius":2.0}},{"id":2,"offset":{
    "parent":1,"distance":0.5,"side":"DCM_OFFSET_INSIDE"}},{"id":3,"point":[2.0,0.3]},{"id":4,"point":[0.0,0.0]}],
    "dimensions":[{"id":11,"type":"DCM_DISTANCE","value":2.0,"geometry":[4,3]}],"steps":[{"op":"add","id":3},{"op":
    "add","id":4},{"op":"add","id":1},{"op":"fix","id":1},{"op":"fix","id":4},{"op":"add","id":2},{"op":"add","id":11},
    {"op":"re_evaluate"},{"op":"debug_xmit","n":0,"flush":1}]}"#,
];

/// The port writes the debug transmit files of [`PARAMETRIC_MODELS`] as the original: the `CLASS DEBUG_PAR_GEOM` with
/// the limits, the direction, the help parameters, and the sample points, the `CLASS DEBUG_PARAMETRIC`
/// (`write_parametric`, 0x345070), the frustum reads of a parametric end of a d node, and the `CLASS OFFSET_G_ELL` and
/// `CLASS OFFSET_P_ELL` blocks (`write_parametric_offset`, 0x345340).
#[test]
fn the_parametric_and_offset_writers_agree_with_the_original() {
    compare_transmit_models(&PARAMETRIC_MODELS);
}

/// The port writes the debug transmit files of [`CURVE_MODELS`] as the original: the `CLASS SPLINE_GEOMETRY` with the
/// interpolation lists and the condition classes, the `CLASS BOUNDED_SPLINE` with the control vertices
/// (`write_spline`, 0x345f00), the `CLASS CONIC_GEOMETRY` and `CLASS CONIC` (`write_conic`, 0x347f80), and the help
/// parameters on a spline and on an ellipse (`xmit_help_point`, 0x33a550, with `FPARAMETER` and `FPARAMETRIC TAG`,
/// and the frustum reads of the ellipse). The handles after the interpolating spline also agree: each
/// `DCM2_ic_node` takes a handle.
#[test]
fn the_spline_and_conic_writers_agree_with_the_original() {
    compare_transmit_models(&CURVE_MODELS);
}

/// The port writes the debug transmit files of [`EQUATION_MODELS`] as the original: the `CLASS VARIABLE` blocks
/// (`write_variable`, 0x342b10), the `CLASS EXPRESSION` of a radius variable (`write_expression`, 0x33bbc0), and the
/// `CLASS EQUATION` with its terms (`write_linear_equation`, 0x3423d0, and `get_expression`, 0x342060). The log
/// also agrees, thus the callbacks of the writer come in the sequence of the original.
#[test]
fn the_variable_and_equation_writers_agree_with_the_original() {
    compare_transmit_models(&EQUATION_MODELS);
}

/// Three small models for the writers of task C.1kh: two points with an EQUAL_RELATIVE_TRANSFORM each to one relative
/// transform node, a PATTERNED_2D between a fixed point and a free point, and two points on a fixed ellipse with two
/// p nodes and an EQUAL_PARAMETER of the p nodes, and a bi-scalable set of three points.
const TRANSFORM_MODELS: [&str; 4] = [
    r#"{"name":"xmit_bi_scalable_set","description":"A bi-scalable set of three points.","callbacks":["scaling_centre",
    "scale_direction"],"geometry":[{"id":47,"point":[96.5,3.0]},{"id":48,"point":[99.5,3.0]},{"id":49,"point":[96.5,
    5.0]},{"id":50,"set":{"type":"DCM_BI_SCALABLE_SET"}}],"dimensions":[{"id":51,"type":"DCM_DISTANCE","value":6.0,
    "geometry":[47,48]},{"id":52,"type":"DCM_DISTANCE","value":3.0,"geometry":[47,49]}],"steps":[{"op":"add","id":47},
    {"op":"add","id":48},{"op":"add","id":49},{"op":"add","id":50},{"op":"call","function":"DCM_move_to_set","args":[{
    "node":47},{"node":50}]},{"op":"call","function":"DCM_move_to_set","args":[{"node":48},{"node":50}]},{"op":"call",
    "function":"DCM_move_to_set","args":[{"node":49},{"node":50}]},{"op":"add","id":51},{"op":"add","id":52},{"op":
    "re_evaluate","flag":1},{"op":"debug_xmit","n":0,"flush":1}]}"#,
    r#"{"name":"xmit_relative_transform","description":"Two pairs of points with a relative transform.","callbacks":[
    "relative_transform_transform"],"geometry":[{"id":15,"point":[99.0,21.0]},{"id":16,"point":[100.0,23.0]},{"id":17,
    "point":[102.0,21.0]},{"id":18,"point":[103.0,23.0]}],"patterns":[{"id":14,"type":"relative_transform","matrix":[
    [1.0,0.0,0.5],[0.0,1.0,1.5],[0.0,0.0,1.0]]}],"dimensions":[{"id":21,"type":"DCM_EQUAL_RELATIVE_TRANSFORM","value":
    0.0,"geometry":[15,16,14]},{"id":22,"type":"DCM_EQUAL_RELATIVE_TRANSFORM","value":0.0,"geometry":[17,18,14]}],
    "steps":[{"op":"add","id":15},{"op":"add","id":16},{"op":"add","id":17},{"op":"add","id":18},{"op":"fix","id":15},
    {"op":"fix","id":16},{"op":"fix","id":17},{"op":"add","id":14},{"op":"add","id":21},{"op":"add","id":22},{"op":
    "re_evaluate","flag":1},{"op":"debug_xmit","n":10,"flush":1}]}"#,
    r#"{"name":"xmit_pattern_2d","description":"A 2D pattern of a fixed point.","callbacks":["pattern_2d_multipliers",
    "pattern_2d_value_update"],"geometry":[{"id":8,"line":{"point":[106.0,2.0],"direction":[1.0,0.0]}},{"id":9,"line":{
    "point":[106.0,2.0],"direction":[0.0,1.0]}},{"id":10,"point":[106.0,2.0]},{"id":11,"point":[108.25,3.75]}],
    "patterns":[{"id":7,"type":"pattern_2d","geometry":[8,9]}],"dimensions":[{"id":12,"type":"DCM_PATTERNED_2D","value":
    0.0,"geometry":[10,11,7],"multipliers":[1,2]},{"id":13,"type":"DCM_PATTERN_2D_VALUE_1","value":2.0,"geometry":[7]},
    {"id":14,"type":"DCM_PATTERN_2D_VALUE_2","value":1.0,"geometry":[7]}],"steps":[{"op":"add","id":8},{"op":"add","id":
    9},{"op":"add","id":10},{"op":"add","id":11},{"op":"fix","id":8},{"op":"fix","id":9},{"op":"fix","id":10},{"op":
    "add","id":7},{"op":"add","id":12},{"op":"add","id":13},{"op":"add","id":14},{"op":"re_evaluate","flag":1},{"op":
    "debug_xmit","n":0,"flush":1}]}"#,
    r#"{"name":"xmit_equal_parameter","description":"Two points on a fixed ellipse with equal parameters.","callbacks":[
    "ellipse_center","ellipse_direction","ellipse_major_radius","ellipse_minor_radius","dimension_parameter",
    "dimension_parameter_update","ellipse_dimension_parameter"],"geometry":[{"id":1,"ellipse":{"center":[0.0,0.0],
    "direction":[1.0,0.0],"major_radius":3.0,"minor_radius":2.0}},{"id":2,"point":[2.0,1.5]},{"id":3,"point":[-1.0,
    1.9]}],"dimensions":[{"id":10,"type":"DCM_COINCIDENT","value":0.0,"geometry":[2,1],"help_parameters":{"1":0.5}},{
    "id":11,"type":"DCM_COINCIDENT","value":0.0,"geometry":[3,1],"help_parameters":{"1":2.0}},{"id":12,"type":
    "DCM_EQUAL_PARAMETER","value":0.0,"geometry":[20,21]}],"parameters":[{"id":20,"dimension":10,"geometry":1},{"id":21,
    "dimension":11,"geometry":1}],"steps":[{"op":"add","id":1},{"op":"fix","id":1},{"op":"add","id":2},{"op":"add",
    "id":3},{"op":"add","id":10},{"op":"add","id":11},{"op":"add","id":20},{"op":"add","id":21},{"op":"add","id":12},
    {"op":"re_evaluate","flag":1},{"op":"debug_xmit","n":0,"flush":1}]}"#,
];

/// The port writes the debug transmit files of [`TRANSFORM_MODELS`] as the original: the `CLASS
/// RELATIVE_TRANSFORM_GEOMETRY` and `CLASS RELATIVE_TRANSFORM` (`write_relative_transform_node`, 0x341b10), the
/// `CLASS EQUAL_RELATIVE_TRANSFORM` and `CLASS PATT2D_CONSTRAINT` blocks of `write_constraint` (0x33bde0), and the p
/// nodes of the help points of `xmit_dnodes` (0x33dda0) with the `CLASS EQUAL_PARA_CONSTRAINT` after the other d
/// nodes, and the `CLASS BI_SCALABLE_SET` with its scale direction and member tags (`write_bi_scalable_set`,
/// 0x341600) after the member lists of `set_all_list_ints` (0x2b2430).
#[test]
fn the_relative_transform_pattern_2d_and_p_node_writers_agree_with_the_original() {
    compare_transmit_models(&TRANSFORM_MODELS);
}

/// A small model for the copy writer of task C.1kk: a Bezier spline of four fixed control g nodes and its copy with
/// a translation.
const COPY_MODELS: [&str; 1] = [
    r#"{"name":"xmit_copy_spline","description":"A spline of four fixed control g nodes and its copy.","callbacks":[
    "copy_transform","update_copy_transform"],"geometry":[{"id":11,"point":[0.0,-2.0]},{"id":12,"point":[1.0,-1.0]},
    {"id":13,"point":[2.0,-1.0]},{"id":14,"point":[3.0,-2.0]},{"id":15,"spline":{"rigidity":
    "DCM_BS_RIGIDITY_FLEXIBLE","degree":3,"knots":[0.0,0.0,0.0,0.0,1.0,1.0,1.0,1.0],"control_nodes":[11,12,13,14]}}],
    "patterns":[{"id":20,"type":"copy","geometry":[15],"matrix":[[1,0,2],[0,1,0.5],[0,0,1]]}],"steps":[{"op":"add",
    "id":11},{"op":"add","id":12},{"op":"add","id":13},{"op":"add","id":14},{"op":"fix","id":11},{"op":"fix","id":12},
    {"op":"fix","id":13},{"op":"fix","id":14},{"op":"add","id":15},{"op":"add","id":20},{"op":"debug_xmit","n":0,
    "flush":1}]}"#,
];

/// The port writes the debug transmit file of [`COPY_MODELS`] as the original: the separator of the copy node in
/// `xmit_gnodes` (0x348be0), and the `CLASS COPY_PARAMETRIC_GEOMETRY` and `CLASS COPY_PARAMETRIC` blocks of
/// `write_copy_parametric` (0x3457b0) after the blocks of the spline.
#[test]
fn the_copy_writer_agrees_with_the_original() {
    compare_transmit_models(&COPY_MODELS);
}

/// Small models for the transmit sections of the journal (task C.1kk): `DCM_JOU_OPT_XMIT` with
/// `DCM_JOU_OPT_XMIT_INC` around an evaluate and a re-evaluate of points, a line, and a circle; and
/// `DCM_JOU_OPT_XMIT_START` on a solved model with a pattern and an ellipse.
const JOURNAL_XMIT_MODELS: [&str; 2] = [
    r#"{"name":"jou_xmit_basic","description":"Points, a line, and a circle in a journal with transmit sections.",
    "callbacks":[],"geometry":[{"id":1,"point":[0.0,0.0]},{"id":2,"point":[3.0,1.0]},{"id":3,"line":{"point":[0.0,2.0],
    "direction":[1.0,0.2]}},{"id":4,"circle":{"center":[5.0,5.0],"radius":1.5}}],"dimensions":[{"id":10,"type":
    "DCM_DISTANCE","value":4.0,"geometry":[1,2]},{"id":11,"type":"DCM_DISTANCE","value":1.0,"geometry":[2,3]},{"id":12,
    "type":"DCM_DISTANCE","value":0.5,"geometry":[3,4]},{"id":13,"type":"DCM_RADIUS","value":2.0,"geometry":[4]}],
    "steps":[{"op":"add","id":1},{"op":"fix","id":1},{"op":"add","id":2},{"op":"add","id":3},{"op":"add","id":4},{"op":
    "add","id":10},{"op":"journal","options":7},{"op":"add","id":11},{"op":"add","id":12},{"op":"add","id":13},{"op":
    "evaluate"},{"op":"re_evaluate"},{"op":"journal","options":0}]}"#,
    r#"{"name":"jou_xmit_start","description":"A pattern and an ellipse in a journal with a start section.",
    "callbacks":["ellipse_center","ellipse_direction","ellipse_major_radius","ellipse_minor_radius",
    "pattern_multiplier","pattern_value_update"],"geometry":[{"id":1,"point":[0.0,0.0]},{"id":2,"point":[1.0,0.5]},
    {"id":3,"line":{"point":[0.0,0.0],"direction":[1.0,0.0]}},{"id":5,"ellipse":{"center":[6.0,0.0],"direction":[1.0,
    0.0],"major_radius":2.0,"minor_radius":1.0}}],"patterns":[{"id":4,"type":"pattern","geometry":[3]}],"dimensions":[
    {"id":10,"type":"DCM_PATTERNED","value":0.0,"geometry":[1,2,4],"multipliers":[1]},{"id":11,"type":
    "DCM_PATTERN_VALUE","value":1.5,"geometry":[4]}],"steps":[{"op":"add","id":1},{"op":"add","id":2},{"op":"add",
    "id":3},{"op":"fix","id":1},{"op":"fix","id":3},{"op":"add","id":4},{"op":"add","id":5},{"op":"add","id":10},{"op":
    "add","id":11},{"op":"re_evaluate"},{"op":"journal","options":9},{"op":"journal","options":0}]}"#,
];

/// The port writes the journals of [`JOURNAL_XMIT_MODELS`] as the original: the comments and the sections
/// `#XMIT START name_n` thru `#XMIT END` of `xmit_into_journal` (0x699790) and `D3U_journal_file::write_xmit`
/// (0xb6bb60), with the writer of the debug transmit file with no query (the values of the library in the present
/// state of each partition).
#[test]
fn the_transmit_sections_of_the_journal_agree_with_the_original() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    for text in JOURNAL_XMIT_MODELS {
        let scenario = Scenario::from_json(text).expect("read the model");
        let (log, original) = Runner::original(&oracle)
            .run_journals(&scenario)
            .expect("run the model on the original");
        let run = PortRunner.run(&scenario).expect("run the model on the port");
        assert!(
            run.stop.is_none(),
            "{}: the port stopped: {:?}",
            scenario.name,
            run.stop
        );
        assert_eq!(
            original.len(),
            run.journals.len(),
            "{}: the journal files",
            scenario.name
        );
        assert!(
            original[0].contains("#XMIT START"),
            "{}: the journal has a section",
            scenario.name
        );
        for (k, (port, original)) in run.journals.iter().zip(&original).enumerate() {
            if let Some(first) = difference(&normal_form(original), &normal_form(port)) {
                panic!("the journal {k} of {}: {first}", scenario.name);
            }
        }
        let log = dcm_oracle::port::without_registration(&log);
        if let Some(difference) = dcm_oracle::first_difference(&log, &run.log) {
            panic!("the logs of {} differ: {difference:?}", scenario.name);
        }
    }
}

/// Small models for the journal lines of task C.1kn: `DCM_deduce_constraints0` thru `DCM_deduce_constraints2` with the
/// callback `DCM_deduced_constraint`, `DCM_model_satisfied`, `DCM_satisfied_d`, `DCM_measured_value`, and
/// `DCM_enquire_winding_angle` of a distance (the call writes no angle, thus the journal shows the value that the
/// runner wrote before the call).
const QUERY_MODELS: [&str; 2] = [
    r#"{"name":"jou_deduce","description":"Two lines and points, with the deduce calls in a journal.",
    "callbacks":["deduced_class","deduced_constraint","deduced_constraint4"],"geometry":[{"id":1,"line":{"point":[0.0,
    0.0],"direction":[1.0,0.0]}},{"id":2,"line":{"point":[0.0,1.0],"direction":[0.0,1.0]}},{"id":3,"point":[0.0,0.0]},
    {"id":4,"point":[2.0,0.0]}],"steps":[{"op":"add","id":1},{"op":"add","id":2},{"op":"add","id":3},{"op":"add",
    "id":4},{"op":"evaluate"},{"op":"journal","options":1},{"op":"call","function":"DCM_deduce_constraints0","args":[
    {"f64":0.01},{"f64":0.01},{"enum":"DCM_PERPENDICULAR"}]},{"op":"call","function":"DCM_deduce_constraints1","args":[
    {"f64":0.1},{"f64":0.1},{"enum":"DCM_COINCIDENT"},{"node":3}]},{"op":"call","function":"DCM_deduce_constraints2",
    "args":[{"f64":0.001},{"f64":0.001},{"enum":"DCM_PARALLEL"},{"node":1},{"node":2}]},{"op":"journal","options":0}]}"#,
    r#"{"name":"jou_satisfied","description":"A distance of two points, with the queries in a journal.",
    "callbacks":[],"geometry":[{"id":1,"point":[0.0,0.0]},{"id":2,"point":[3.0,4.0]}],"dimensions":[{"id":10,"type":
    "DCM_DISTANCE","value":5.0,"geometry":[1,2]}],"steps":[{"op":"add","id":1},{"op":"fix","id":1},{"op":"add","id":2},
    {"op":"add","id":10},{"op":"evaluate"},{"op":"journal","options":1},{"op":"satisfied","linear":1e-5,"size":100.0,
    "all":true},{"op":"satisfied","id":10,"linear":1e-5,"size":100.0},{"op":"measured_value","id":10},{"op":
    "measured_value","id":10,"winding":true},{"op":"journal","options":0}]}"#,
];

/// The port writes the journals of [`QUERY_MODELS`] as the original.
#[test]
fn the_deduce_and_query_lines_agree_with_the_original() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    for text in QUERY_MODELS {
        let scenario = Scenario::from_json(text).expect("read the model");
        let (log, original) = Runner::original(&oracle)
            .run_journals(&scenario)
            .expect("run the model on the original");
        let run = PortRunner.run(&scenario).expect("run the model on the port");
        assert!(
            run.stop.is_none(),
            "{}: the port stopped: {:?}",
            scenario.name,
            run.stop
        );
        assert_eq!(
            original.len(),
            run.journals.len(),
            "{}: the journal files",
            scenario.name
        );
        for (k, (port, original)) in run.journals.iter().zip(&original).enumerate() {
            if let Some(first) = difference(&normal_form(original), &normal_form(port)) {
                panic!("the journal {k} of {}: {first}", scenario.name);
            }
        }
        let log = dcm_oracle::port::without_registration(&log);
        if let Some(difference) = dcm_oracle::first_difference(&log, &run.log) {
            panic!("the logs of {} differ: {difference:?}", scenario.name);
        }
    }
}

/// Play each model of `models` on the original and on the port, and compare the normal forms of the one transmit
/// file and the logs. O(n) in the models.
fn compare_transmit_models(models: &[&str]) {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    for &text in models {
        let scenario = Scenario::from_json(text).expect("read the model");
        let (log, original) = Runner::original(&oracle)
            .run_journals(&scenario)
            .expect("run the model on the original");
        let run = PortRunner.run(&scenario).expect("run the model on the port");
        assert!(
            run.stop.is_none(),
            "{}: the port stopped: {:?}",
            scenario.name,
            run.stop
        );
        assert_eq!(original.len(), 1, "{}: one transmit file", scenario.name);
        assert_eq!(
            run.journals.len(),
            1,
            "{}: one transmit file of the port",
            scenario.name
        );
        assert_eq!(
            normal_form(&run.journals[0]),
            normal_form(&original[0]),
            "the transmit file of {}",
            scenario.name
        );
        let log = dcm_oracle::port::without_registration(&log);
        if let Some(difference) = dcm_oracle::first_difference(&log, &run.log) {
            panic!("the logs of {} differ: {difference:?}", scenario.name);
        }
    }
}
