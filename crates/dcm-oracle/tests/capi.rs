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

use std::path::{Path, PathBuf};
use std::process::Command;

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

/// The number of registration entries in a log of the C library: the call `DCM_register_frustum_functions` and its
/// return. The log of the port does not have them.
const REGISTRATION_ENTRIES: usize = 2;

/// The start of the cause of a stop of the port in a step, from `PortRunner`.
const PANICKED: &str = "the port panicked";

/// The known differences between the C library and the original: the scenario name (with the suffix of the variant),
/// the index of the first different entry in the log of the C library, and the task that removes the difference. The
/// test fails if the difference moves or goes away, thus each fix also changes this list. This list has the rows of
/// the list of `tests/port.rs`. An index of that list is 2 less than the index here.
const KNOWN_DIFFERENCES: &[(&str, usize, &str)] = &[
    ("k6_square", 371, "K.6c: one abort test less in resolve_more"),
    (
        "k6_square_with_queries",
        387,
        "K.6c: one abort test less in resolve_more",
    ),
];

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

/// The work of the child process: play the first steps of one scenario through the C library, and write the log as
/// JSON between [`BEGIN`] and [`END`]. Without the variable [`CHILD_VARIABLE`], the test does nothing.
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
    let mut scenario = scenario(file, queries == "1");
    let steps: usize = steps
        .parse()
        .unwrap_or_else(|error| panic!("the step count {steps} is not a number: {error}"));
    scenario.steps.truncate(steps);
    let path = library_path();
    let library =
        Library::open(&path).unwrap_or_else(|error| panic!("cannot open the C library {}: {error}", path.display()));
    let api = DcmApi::load(&library).unwrap_or_else(|error| panic!("cannot load the C functions: {error}"));
    let log = Runner::with_library(&api, "libdcm_capi.so (dcm-capi)", &library)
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
    let known = KNOWN_DIFFERENCES.iter().find(|(name, ..)| *name == scenario.name);
    match (difference, known) {
        (None, None) => {}
        (Some(difference), Some(&(_, index, task))) if difference.index == index => {
            eprintln!(
                "{}: the known difference at entry {index} remains ({task})",
                scenario.name
            );
        }
        (Some(difference), _) => panic!(
            "{}: the C library is different from the original. {stop}\n{difference}",
            scenario.name
        ),
        (None, Some(&(_, index, task))) => panic!(
            "{}: the known difference at entry {index} ({task}) is gone: remove it from KNOWN_DIFFERENCES",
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

capi_tests!(
    comsol_drag,
    g7_two_points_directed_mode,
    g7_two_points_statuses_mode,
    g7_two_points_worst_partial,
    g7_triangle_no_abort,
    k2_not_consistent,
    k2_not_consistent_pre_jiggle,
    k2_not_consistent_single,
    k3b_centre_order,
    k3b_fixed_order,
    k3b_point_at_fixed_centre,
    k3b_point_on_fixed_circle,
    k3b_radius_partitions,
    k3b_shared_fixed_line,
    k3b_tangent_circles,
    k5_comsol_drag_no_abort,
    k5_drag_line,
    k5_drag_line_comsol,
    k5_drag_point,
    k5_drag_point_comsol,
    k5_undo_initial,
    k5_undo_previous,
    k5_undo_then_solve,
    k6_chain_four,
    k6_components_and_free,
    k6_point_line_distance,
    k6_point_line_distance_chain_only,
    k6_point_on_line,
    k6_r5_chain,
    k6_r5_star,
    k6_square,
    k6_triangle,
    k6_two_points,
    k7_lines_and_circle_abort,
    lines_and_circle,
    n3_angle_lines_numerical,
    n3_angle_lines_numerical_free,
    o4_angle_lines,
    o4_circle_circle_distance,
    o4_concentric_radius,
    o4_not_consistent,
    o4_point_line_distance,
    o4_rectangle,
    o4_tangent_circles,
    o4_twelve_geometries,
    r5_chain,
    r5_chain_swapped,
    r5_circle_radius_tangent,
    r5_line_angle_distance,
    r5_point_two_distances,
    r5_star,
    r5_star_swapped,
    r5b_circle_radius,
    r5b_comsol_statuses_mode,
    r5b_concentric_free_radius,
    r5b_free_circle,
    r5b_free_partners,
    r5b_line_angle,
    r5b_point_defined,
    r5b_point_on_line,
    r5b_status_repeat,
    r5c_components_and_free,
    r5c_merge_after_solve,
    r5c_release_fixed,
    r5c_shared_fixed,
    r5c_size_limit,
    two_points,
);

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
    assert_eq!(files, tested, "add each new scenario file to capi_tests");
}

/// A stub of the C library stops the child process, and the parent gets the cause from the standard error stream.
#[test]
fn a_stub_stops_only_the_child_process() {
    // `lines_and_circle` erases a node at step 17, and `DCM_erase_g`, `DCM_erase_d`, and `DCM_erase_r` are stubs.
    let all = scenario("lines_and_circle", false).steps.len();
    let cause = run_child("lines_and_circle", false, all).expect_err("the stub of the erase stops the child process");
    assert!(cause.contains("has no implementation yet"), "{cause}");
}
