//! Play each recorded scenario through the C functions of `libdcm_capi.so`, and compare the log with the record of
//! the original and with the log of the port.
//!
//! The C library stops the process at a stub (refer to the crate documentation of `dcm-capi`). Thus each run of the
//! C library is a child process: this test program with the ignored test `child_process` and the variable
//! `DCM_CAPI_CHILD`. The child writes the log as JSON to the standard output.
//!
//! The stop rule: the parent plays the scenario on the port first (`PortRunner`, as `tests/port.rs` does).
//!
//! - If the port does all steps, the child plays all steps and the delete.
//! - If the port panics in step k, the child plays the steps up to step k. The C library catches the panic, and the
//!   system of the child becomes failed. Thus the C log has the entries of step k before the panic, as the log of the
//!   port has.
//! - If the port stops before step k, the child plays only the steps before step k, because step k can call a stub.
//!
//! When the port stops, the comparison uses only the entries of the port log, plus the two registration entries. The
//! entries after them are the return of the failed step and the delete, which the port does not have.
//!
//! Each test makes two comparisons:
//!
//! - The log of the C library with the record of the original, with the registration entries. The known differences
//!   use the index of this comparison, which is 2 more than the index of `tests/port.rs`.
//! - The log of the C library without the registration entries with the log of the port, entry by entry. The two
//!   logs must be equal and have the same length.
//!
//! These tests do not load the original. The variable `DCM_CAPI_LIBRARY` gives a different path of the C library.
//! Run them with `cargo test -p dcm-oracle --test capi -- --nocapture`.
//!
//! The number of compared entries must not be less than the floor of the scenario variant in `dcm_oracle::floors`
//! plus the registration entries.

use std::path::{Path, PathBuf};
use std::process::Command;

use dcm_oracle::floors;
use dcm_oracle::frustum::QUERY_CALLBACKS;
use dcm_oracle::port::{PortRunner, without_registration};
use dcm_oracle::{DcmApi, Entry, Library, Log, Runner, Scenario, first_difference};

/// The suffix of the name of the variant that registers the query callbacks.
const QUERIES_SUFFIX: &str = "_with_queries";

/// The variable that tells the test `child_process` what to play: `file:queries:steps`.
const CHILD_VARIABLE: &str = "DCM_CAPI_CHILD";

/// The variable that gives the path of the C library. The default is `libdcm_capi.so` in the directory of this test
/// program, where Cargo writes the dev-dependency `dcm-capi`.
const LIBRARY_VARIABLE: &str = "DCM_CAPI_LIBRARY";

/// The text before the log on the standard output of the child process.
const BEGIN: &str = "<<dcm-capi-log>>";

/// The text after the log on the standard output of the child process.
const END: &str = "<</dcm-capi-log>>";

/// The number of registration entries in a log of the C library, and the known differences of the core path with
/// their index in the log of the C library.
use dcm_oracle::known::{REGISTRATION_ENTRIES, capi_index, known_difference};

/// The start of the cause of a stop of the port in a step, from `PortRunner`.
const PANICKED: &str = "the port panicked";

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

/// Return the path of the C library.
fn library_path() -> PathBuf {
    if let Some(path) = std::env::var_os(LIBRARY_VARIABLE) {
        return path.into();
    }
    let program = std::env::current_exe().expect("find the path of the test program");
    program
        .parent()
        .expect("the test program is in a directory")
        .join("libdcm_capi.so")
}

/// The file name of the request that calls a function of the C library with a null system, not a scenario.
const STOP_REQUEST: &str = "null-system";

/// The function that the request [`STOP_REQUEST`] calls: `DCM_autodimension2(ds, options)`.
const STOP_FUNCTION: &std::ffi::CStr = c"DCM_autodimension2";

/// Call [`STOP_FUNCTION`] of the C library with null arguments. The library reads the null system first and stops
/// the process, as for a stub. Refer to the stops in the documentation of `dcm-capi`.
fn call_with_null_system() -> ! {
    use std::ffi::{c_int, c_void};
    let path = library_path();
    let library =
        Library::open(&path).unwrap_or_else(|error| panic!("cannot open the C library {}: {error}", path.display()));
    let address = library
        .symbol(STOP_FUNCTION)
        .expect("the C library exports the function");
    // SAFETY: the symbol is a C function with a system and a pointer to the options. The function reads the null
    // system first and stops the process.
    let function = unsafe {
        std::mem::transmute::<*mut c_void, unsafe extern "C" fn(*mut c_void, *mut c_void) -> c_int>(address.as_ptr())
    };
    // SAFETY: refer to the transmute. The function does not return.
    unsafe { function(std::ptr::null_mut(), std::ptr::null_mut()) };
    panic!("{} returned with a null system", STOP_FUNCTION.to_string_lossy())
}

/// The work of the child process: play the first steps of one scenario through the C library, and write the log as
/// JSON between [`BEGIN`] and [`END`]. Without the variable [`CHILD_VARIABLE`], the test does nothing. The file name
/// [`STOP_REQUEST`] calls a function of the C library with a null system.
#[test]
#[ignore = "a test of the scenarios starts this test in a child process"]
fn child_process() {
    let Ok(request) = std::env::var(CHILD_VARIABLE) else {
        return;
    };
    let parts: Vec<&str> = request.split(':').collect();
    let &[file, queries, steps] = parts.as_slice() else {
        panic!("{CHILD_VARIABLE} must be file:queries:steps, not {request}");
    };
    if file == STOP_REQUEST {
        call_with_null_system();
    }
    let mut scenario = scenario(file, queries == "1");
    let steps: usize = steps
        .parse()
        .unwrap_or_else(|error| panic!("the step count {steps} is not a number: {error}"));
    scenario.steps.truncate(steps);
    let path = library_path();
    let library =
        Library::open(&path).unwrap_or_else(|error| panic!("cannot open the C library {}: {error}", path.display()));
    let api = DcmApi::load(&library).unwrap_or_else(|error| panic!("cannot load the C functions: {error}"));
    // A step `call` of a stub stops the run before the call, because the stub stops the process.
    let log = Runner::with_library(&api, "libdcm_capi.so (dcm-capi)", &library)
        .stop_at_stubs()
        .run(&scenario)
        .unwrap_or_else(|error| panic!("cannot play {}: {error}", scenario.name));
    println!("{BEGIN}{}{END}", log.to_json().expect("write the log as JSON"));
    // The process ends with the library open. A close of the library is not necessary, and it runs no Rust code.
    std::mem::forget(library);
}

/// Play the first `steps` steps of a scenario through the C library in a child process, and return the log or the
/// cause of a failure.
fn run_child(file: &str, queries: bool, steps: usize) -> Result<Log, String> {
    let program = std::env::current_exe().map_err(|error| format!("cannot find the test program: {error}"))?;
    let output = Command::new(program)
        .args([
            "child_process",
            "--exact",
            "--ignored",
            "--nocapture",
            "--test-threads=1",
            "--quiet",
        ])
        .env(CHILD_VARIABLE, format!("{file}:{}:{steps}", u8::from(queries)))
        .output()
        .map_err(|error| format!("cannot start the child process: {error}"))?;
    let stdout = String::from_utf8_lossy(&output.stdout);
    let json = stdout
        .split_once(BEGIN)
        .and_then(|(_, rest)| rest.split_once(END))
        .map(|(json, _)| json);
    match json {
        Some(json) if output.status.success() => {
            Log::from_json(json).map_err(|error| format!("cannot read the log of the child process: {error}"))
        }
        _ => {
            let stderr = String::from_utf8_lossy(&output.stderr);
            let lines: Vec<&str> = stderr.lines().collect();
            let tail = lines[lines.len().saturating_sub(12)..].join("\n");
            Err(format!(
                "the child process ended with {}. The end of its standard error stream:\n{tail}",
                output.status
            ))
        }
    }
}

/// Play a scenario through the C library and compare the log with the record and with the log of the port. Panic with
/// the first difference.
fn check(file: &str, queries: bool) {
    let scenario = scenario(file, queries);
    let port = PortRunner.run(&scenario).expect("run the scenario on the port");
    let stop = port.stop.as_ref().map_or_else(
        || "the port did all steps".to_owned(),
        |stop| format!("the port stopped at step {} ({}): {}", stop.index, stop.op, stop.cause),
    );
    let steps = port.stop.as_ref().map_or(scenario.steps.len(), |stop| {
        let end = if stop.cause.starts_with(PANICKED) {
            stop.index + 1
        } else {
            stop.index
        };
        end.min(scenario.steps.len())
    });
    let mut c_log = run_child(file, queries, steps)
        .unwrap_or_else(|cause| panic!("{}: the C library stopped the process. {stop}.\n{cause}", scenario.name));
    if let Some(stop) = &port.stop {
        let cut = (port.log.entries.len() + REGISTRATION_ENTRIES).min(c_log.entries.len());
        // After a panic, the failed system gives its failure values and makes no callback, also in the delete.
        let callback = c_log.entries[cut..]
            .iter()
            .find(|entry| matches!(entry, Entry::Callback { .. }));
        assert!(
            !stop.cause.starts_with(PANICKED) || callback.is_none(),
            "{}: the failed system made a callback after the panic: {callback:?}",
            scenario.name
        );
        c_log.entries.truncate(cut);
    }

    let mut expected = record(&scenario.name);
    assert_eq!(
        expected.callbacks, c_log.callbacks,
        "the registered callbacks of {} are different",
        scenario.name
    );
    expected.entries.truncate(c_log.entries.len());
    let difference = first_difference(&expected, &c_log);
    // The C path has the same known differences as the core path, after the registration entries.
    let known = known_difference(&scenario.name).map(|(index, task)| (capi_index(index), task));
    match (difference, known) {
        (None, None) => {}
        (Some(difference), Some((index, task))) if difference.index == index => {
            eprintln!(
                "{}: the known difference at entry {index} remains ({task})",
                scenario.name
            );
        }
        (Some(difference), _) => panic!(
            "{}: the C library is different from the original. {stop}\n{difference}",
            scenario.name
        ),
        (None, Some((index, task))) => panic!(
            "{}: the known difference at entry {index} ({task}) is gone: remove it from dcm_oracle::known",
            scenario.name
        ),
    }

    // The comparison covers the length too: a log of the C library that is shorter or longer is a difference.
    if let Some(difference) = first_difference(&port.log, &without_registration(&c_log)) {
        panic!(
            "{}: the C library is different from the port. {stop}\n{difference}",
            scenario.name
        );
    }
    eprintln!(
        "{}: {} entries compared through the C library. {stop}",
        scenario.name,
        c_log.entries.len()
    );
    assert_floor(&scenario.name, c_log.entries.len(), &stop);
}

/// Panic if the number of entries compared through the C library is less than the floor of the scenario variant. This
/// floor is the floor of `dcm_oracle::floors` plus the registration entries.
fn assert_floor(scenario: &str, count: usize, stop: &str) {
    if let Err(message) = floors::check(scenario, floors::library_floor(scenario), count, stop) {
        panic!("{message}");
    }
}

/// Make one test for a scenario and one for its variant with the query callbacks, and the list `TESTED` of the
/// scenario names.
macro_rules! capi_tests {
    ($($file:ident),* $(,)?) => {
        /// The scenario names that have a test, in the order of the macro call.
        const TESTED: &[&str] = &[$(stringify!($file)),*];
        mod plain {
            $(
                /// The scenario file through the C library agrees with its record and with the port.
                #[test]
                fn $file() {
                    super::check(stringify!($file), false);
                }
            )*
        }
        mod with_queries {
            $(
                /// The variant with the query callbacks through the C library agrees with its record and with the
                /// port.
                #[test]
                fn $file() {
                    super::check(stringify!($file), true);
                }
            )*
        }
    };
}

dcm_oracle::for_each_scenario!(capi_tests);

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

/// The runner of the C library plays the steps `call` of the auto-dimension functions, which were the last stubs:
/// the log has their calls and no error entry, and the runner deletes the system at the end.
#[test]
fn the_runner_plays_the_calls_of_the_auto_dimension() {
    let log = run_child("cb_autodim", false, usize::MAX).expect("the runner plays the scenario");
    assert!(log.errors().next().is_none(), "the log has an error entry:\n{log}");
    for function in ["DCM_add_autodimension_mask", "DCM_autodimension"] {
        assert!(
            log.entries
                .iter()
                .any(|entry| matches!(entry, Entry::Call { name, .. } if name == function)),
            "the log has no call of {function}:\n{log}"
        );
    }
    assert!(
        matches!(log.entries.last(), Some(Entry::Return { name, .. }) if name == "DCM_delete_dimension_system"),
        "the runner deletes the system at the end:\n{log}"
    );
}

/// A stop of the C library (here a null system) stops the child process, and the parent gets the cause from the
/// standard error stream.
#[test]
fn a_stop_of_the_library_stops_only_the_child_process() {
    let cause = run_child(STOP_REQUEST, false, 0).expect_err("the null system stops the child process");
    assert!(
        cause.contains("DCM_autodimension2") && cause.contains("the dimension system is null"),
        "{cause}"
    );
}
