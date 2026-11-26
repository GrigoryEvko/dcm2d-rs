//! Play each recorded scenario on the Rust port up to its first step that the port cannot do, and compare that part
//! of the log with the record of the original.
//!
//! The record comes from `records` (the original with `libm.so.6`). The comparison removes the registration call
//! of the original (refer to `dcm_oracle::port::without_registration`), and it uses only as many entries of the
//! record as the log of the port has. These tests do not load the original.
//!
//! An ignored test shows a difference between the port and the original. Its reason gives the entry and the path.
//! Run these tests with `cargo test -p dcm-oracle --test port -- --ignored --nocapture`.

use std::path::{Path, PathBuf};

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

/// The known differences between the port and the original: the scenario name (with the suffix of the variant), the
/// index of the first different entry, and the task that removes the difference. The test fails if the difference
/// moves or goes away, thus each fix also changes this list.
const KNOWN_DIFFERENCES: &[(&str, usize, &str)] = &[
    (
        "r5c_shared_fixed",
        32,
        "the resolve order of a star (DCM2_pre_resolve_general, task L.3 part b)",
    ),
    (
        "r5c_shared_fixed_with_queries",
        40,
        "the resolve order of a star (DCM2_pre_resolve_general, task L.3 part b)",
    ),
    (
        "r5_star",
        32,
        "the resolve order of a star (DCM2_pre_resolve_general, task L.3 part b)",
    ),
    (
        "r5_star_with_queries",
        40,
        "the resolve order of a star (DCM2_pre_resolve_general, task L.3 part b)",
    ),
    (
        "r5_star_swapped",
        32,
        "the resolve order of a star (DCM2_pre_resolve_general, task L.3 part b)",
    ),
    (
        "r5_star_swapped_with_queries",
        40,
        "the resolve order of a star (DCM2_pre_resolve_general, task L.3 part b)",
    ),
    (
        "r5b_status_repeat",
        34,
        "the node that resolves last moves: the original moves the line (probably DCM2_pre_resolve_general, task L.3 part b)",
    ),
    (
        "r5b_status_repeat_with_queries",
        42,
        "the node that resolves last moves: the original moves the line (probably DCM2_pre_resolve_general, task L.3 part b)",
    ),
    (
        "k3b_point_on_fixed_circle",
        44,
        "the resolve order of two level-1 points, as in a star (probably DCM2_pre_resolve_general, task L.3 part b), and the distance to a circle with the circle root 0 (set_circle_root, 0x407160, task G.7)",
    ),
    (
        "k3b_point_on_fixed_circle_with_queries",
        52,
        "the resolve order of two level-1 points, as in a star (probably DCM2_pre_resolve_general, task L.3 part b), and the distance to a circle with the circle root 0 (set_circle_root, 0x407160, task G.7)",
    ),
    (
        "k3b_point_at_fixed_centre",
        44,
        "the resolve order of two level-1 points, as in a star (probably DCM2_pre_resolve_general, task L.3 part b), and the distance to a circle with the circle root 0 (set_circle_root, 0x407160, task G.7)",
    ),
    (
        "k3b_point_at_fixed_centre_with_queries",
        52,
        "the resolve order of two level-1 points, as in a star (probably DCM2_pre_resolve_general, task L.3 part b), and the distance to a circle with the circle root 0 (set_circle_root, 0x407160, task G.7)",
    ),
    (
        "k3b_tangent_circles",
        47,
        "the resolve order of two level-1 points, as in a star (probably DCM2_pre_resolve_general, task L.3 part b), and the distance to a circle with the circle root 0 (set_circle_root, 0x407160, task G.7)",
    ),
    (
        "k3b_tangent_circles_with_queries",
        55,
        "the resolve order of two level-1 points, as in a star (probably DCM2_pre_resolve_general, task L.3 part b), and the distance to a circle with the circle root 0 (set_circle_root, 0x407160, task G.7)",
    ),
    (
        "r5b_point_defined",
        45,
        "the list order after a first solve: the original reads the line first in the second solve (to find, task K.3 part b or L.3 part b)",
    ),
    (
        "r5b_point_defined_with_queries",
        53,
        "the list order after a first solve: the original reads the line first in the second solve (to find, task K.3 part b or L.3 part b)",
    ),
    (
        "r5b_line_angle",
        39,
        "the erased_node callbacks of DCM_delete_dimension_system (task S.5)",
    ),
    (
        "r5b_line_angle_with_queries",
        42,
        "the erased_node callbacks of DCM_delete_dimension_system (task S.5)",
    ),
    (
        "k3b_fixed_order",
        105,
        "the erased_node callbacks of DCM_delete_dimension_system (task S.5)",
    ),
    (
        "k3b_fixed_order_with_queries",
        111,
        "the erased_node callbacks of DCM_delete_dimension_system (task S.5)",
    ),
    (
        "r5_circle_radius_tangent",
        31,
        "the circle root of a TANGENT is 0: DCM2_d_node::set_circle_root (0x407160) of activate is not ported (task G.7)",
    ),
    (
        "r5_circle_radius_tangent_with_queries",
        35,
        "the circle root of a TANGENT is 0: DCM2_d_node::set_circle_root (0x407160) of activate is not ported (task G.7)",
    ),
    (
        "lines_and_circle",
        67,
        "the circle moves first in the original (probably the circle root of the TANGENT, set_circle_root, task G.7)",
    ),
    (
        "lines_and_circle_with_queries",
        81,
        "the circle moves first in the original (probably the circle root of the TANGENT, set_circle_root, task G.7)",
    ),
    (
        "r5b_circle_radius",
        52,
        "the erased_node callbacks of DCM_delete_dimension_system (task S.5)",
    ),
    (
        "r5b_circle_radius_with_queries",
        61,
        "the erased_node callbacks of DCM_delete_dimension_system (task S.5)",
    ),
    (
        "r5b_free_circle",
        44,
        "the erased_node callbacks of DCM_delete_dimension_system (task S.5)",
    ),
    (
        "r5b_free_circle_with_queries",
        50,
        "the erased_node callbacks of DCM_delete_dimension_system (task S.5)",
    ),
    (
        "r5b_point_on_line",
        59,
        "the erased_node callbacks of DCM_delete_dimension_system (task S.5)",
    ),
    (
        "r5b_point_on_line_with_queries",
        65,
        "the erased_node callbacks of DCM_delete_dimension_system (task S.5)",
    ),
];

/// Play a scenario on the port, compare the log with the record, and panic with the first difference.
///
/// The stop can occur in a step: then the log of the port ends with the entries of that step before the stop, and the
/// comparison includes them. The test also panics if the port does no library call after the creation of the system,
/// or if the registered callbacks are different.
fn check(file: &str, queries: bool) {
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
    eprintln!("{}: {} entries compared. {stop}", scenario.name, run.log.entries.len());
    assert!(
        run.log.entries.len() > CREATION,
        "{}: the port did no call. {stop}",
        scenario.name
    );
    expected.entries.truncate(run.log.entries.len());
    let difference = first_difference(&expected, &run.log);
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
            "{}: the port is different from the original. {stop}\n{difference}",
            scenario.name
        ),
        (None, Some(&(_, index, task))) => panic!(
            "{}: the known difference at entry {index} ({task}) is gone: remove it from KNOWN_DIFFERENCES",
            scenario.name
        ),
    }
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

port_tests!(
    comsol_drag,
    k3b_centre_order,
    k3b_fixed_order,
    k3b_point_at_fixed_centre,
    k3b_point_on_fixed_circle,
    k3b_radius_partitions,
    k3b_shared_fixed_line,
    k3b_tangent_circles,
    lines_and_circle,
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
    assert_eq!(files, tested, "add each new scenario file to port_tests");
}
