//! Play each scenario variant on the original and on the port, and compare the state of the nodes of each partition
//! after each step (task X.6). Refer to `dcm_oracle::state` for the fields and the lists.
//!
//! The callback log does not show each internal difference. This test reads the state after the public calls of each
//! step return, on the two libraries, and gives the first difference of each field kind. If the port stops at a step,
//! the test compares the steps that the port completed. The differences must be the rows of
//! `dcm_oracle::known_state` for the variant. Thus the test fails if a difference is new, moves, or goes away.
//!
//! Run with `cargo test -p dcm-oracle --test state -- --nocapture` to see the differences and the step of each one.

use std::collections::{BTreeMap, BTreeSet, HashSet};
use std::path::Path;

use dcm_oracle::frustum::QUERY_CALLBACKS;
use dcm_oracle::known_state::{KNOWN_STATE, known_states};
use dcm_oracle::lists::NO_ID;
use dcm_oracle::port::{PortRunner, op_name};
use dcm_oracle::state::{
    FirstDifferences, LISTS, NodeState, PatternState, StateReader, SystemState, compare, port_state,
};
use dcm_oracle::{Hook, Runner, Scenario, acquire, first_difference};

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

/// Read the state of the system of a hook of the original. O(n) in the nodes.
fn read(reader: &StateReader, hook: &Hook) -> SystemState {
    let added: HashSet<usize> = hook
        .nodes()
        .filter(|(_, node)| !node.is_null())
        .map(|(_, node)| node.addr())
        .collect();
    // SAFETY: the runner calls the hook after the public calls of a step return, and the system is active.
    unsafe { reader.read(hook.ds().cast(), |node| added.contains(&node.addr())) }
}

/// Play a scenario on the original, and return the state after each step. `None` if the original is not available.
/// The access to the original stops before the function returns, thus the port of a different test can run.
fn original_states(scenario: &Scenario) -> Option<Vec<SystemState>> {
    let oracle = acquire().expect("open the original library")?;
    let reader = StateReader::load(&oracle).expect("find the getter of the creation number in the original");
    let mut states = Vec::with_capacity(scenario.steps.len());
    Runner::original(&oracle)
        .run_with_steps(scenario, |_, hook| states.push(read(&reader, hook)), |_| ())
        .expect("run the scenario on the original");
    Some(states)
}

/// The result of the comparison of one scenario variant.
struct Compared {
    /// The name of the scenario variant
    name: String,
    /// The first difference of each field kind
    first: FirstDifferences,
    /// Where the port stopped, in words
    stop: String,
}

/// Play a scenario variant on the two libraries, and compare the states after each step that the port completes.
/// `None` if the original is not available. O(s·n) for s steps and n nodes.
fn compare_variant(file: &str, queries: bool) -> Option<Compared> {
    let scenario = scenario(file, queries);
    let original = original_states(&scenario)?;
    let mut first = FirstDifferences::new();
    let mut completed = 0;
    let (run, ()) = PortRunner
        .run_with_steps(
            &scenario,
            |index, system| {
                compare(index, &original[index], &port_state(system), &mut first);
                completed = index + 1;
            },
            |_| (),
        )
        .map(|(run, answer)| (run, answer.unwrap_or(())))
        .expect("run the scenario on the port");
    let stop = run.stop.as_ref().map_or_else(
        || format!("the port did all {completed} steps"),
        |stop| {
            format!(
                "the port completed {completed} steps and stopped at step {} ({}): {}",
                stop.index, stop.op, stop.cause
            )
        },
    );
    for difference in first.values() {
        eprintln!(
            "{}: {difference} (step {})",
            scenario.name,
            op_name(&scenario.steps[difference.location.step])
        );
    }
    Some(Compared {
        name: scenario.name,
        first,
        stop,
    })
}

/// Compare a scenario variant, and panic if its differences are not the rows of `dcm_oracle::known_state`. The panic
/// gives each new difference as a row to add, and each row that the test did not find.
fn check(file: &str, queries: bool) {
    let Some(compared) = compare_variant(file, queries) else {
        return;
    };
    let actual: BTreeSet<String> = compared.first.values().map(ToString::to_string).collect();
    let known: BTreeMap<&str, &str> = known_states(&compared.name).collect();
    let new: Vec<&String> = actual
        .iter()
        .filter(|text| !known.contains_key(text.as_str()))
        .collect();
    let gone: Vec<(&&str, &&str)> = known.iter().filter(|(text, _)| !actual.contains(**text)).collect();
    if new.is_empty() && gone.is_empty() {
        eprintln!(
            "{}: {} known state differences. {}",
            compared.name,
            known.len(),
            compared.stop
        );
        return;
    }
    let mut message = format!(
        "{}: the state differences are not the rows of dcm_oracle::known_state. {}\n",
        compared.name, compared.stop
    );
    for text in new {
        let base = compared.name.strip_suffix(QUERIES_SUFFIX).unwrap_or(&compared.name);
        message.push_str(&format!("new: ({base:?}, {text:?}, NOT_MEASURED),\n"));
    }
    for (text, cause) in gone {
        message.push_str(&format!("gone or moved: {text} ({cause})\n"));
    }
    panic!("{message}");
}

/// Make one test for a scenario and one for its variant with the query callbacks.
macro_rules! state_tests {
    ($($file:ident),* $(,)?) => {
        /// The scenario variant names that have a test.
        const VARIANTS: &[&str] = &[$(stringify!($file)),*];
        mod plain {
            $(
                /// The states of the scenario on the two libraries agree after each step, except the known state
                /// differences.
                #[test]
                fn $file() {
                    super::check(stringify!($file), false);
                }
            )*
        }
        mod with_queries {
            $(
                /// The states of the variant with the query callbacks agree after each step, except the known state
                /// differences.
                #[test]
                fn $file() {
                    super::check(stringify!($file), true);
                }
            )*
        }
    };
}

dcm_oracle::for_each_scenario!(state_tests);

/// Each row of `dcm_oracle::known_state` names a scenario variant that has a test. Without this test, the row of a
/// removed scenario stays in the list.
#[test]
fn each_known_row_names_a_scenario_variant() {
    for (name, text, _) in KNOWN_STATE {
        let base = name.strip_suffix(QUERIES_SUFFIX).unwrap_or(name);
        assert!(
            VARIANTS.contains(&base),
            "the row {text:?} names no scenario variant: {name}"
        );
    }
}

/// The reader of the original gives the fields that a `gdb` probe measured in `x2_comsol_model3` at the return of the
/// first `DCM_re_evaluate` (the step 57): the counters, the resolved list, and the two PARALLEL d nodes of the system
/// dimension list. The cn 15 is the PARALLEL of `split_angular` (0x902220), and the cn 13 is the PARALLEL of
/// `preprocess_pp_aligned`.
#[test]
fn the_reader_gives_the_measured_fields_of_x2_comsol_model3() {
    let Some(states) = original_states(&scenario("x2_comsol_model3", false)) else {
        return;
    };
    let state = &states[57];
    assert_eq!(state.counters, [10, 15]);
    assert_eq!(state.partitions.len(), 2);
    let list = |name: &str| {
        let index = LISTS.iter().position(|l| l.name == name).expect("a list of LISTS");
        &state.partitions[0][index]
    };
    let resolved: Vec<(i32, i32, bool)> = list("resolved")
        .iter()
        .map(|g| (g.kind, g.creation_number, g.application))
        .collect();
    assert_eq!(
        resolved,
        [
            (1, 9, false),
            (1, 10, true),
            (0, 7, true),
            (0, 1, true),
            (1, 2, true),
            (0, 3, true),
            (0, 4, true),
            (1, 5, true),
            (0, 6, true),
            (1, 8, true)
        ]
    );
    let child = &list("resolved")[1];
    assert_eq!(
        (child.id, child.s_status, child.status, child.underdefined),
        (NO_ID, [13, 13, 11], 0, Some(16))
    );
    let parallel = |creation_number: i32, data_flags: u32| NodeState {
        id: NO_ID,
        kind: 4,
        creation_number,
        application: false,
        s_status: [11; 3],
        status: 11,
        underdefined: None,
        data_flags: Some(data_flags),
        roots: Some([1, 1]),
        classes: None,
        data_roots: Some([0, 0]),
        data_values: Some([0; 2]),
        help: [None, None],
        pattern: None,
    };
    assert_eq!(
        *list("system_dimensions"),
        [parallel(15, 0x2200_0000), parallel(13, 0x2200_00d0)]
    );
    let radii = list("radii");
    assert_eq!((radii.len(), radii[0].kind, radii[0].s_status), (1, 34, [15; 3]));
    assert_eq!(list("dimensions").len(), 11);
}

/// The reader gives the classes (+144, +148, +152) of the split child of `split_angular` (0x902220) in
/// `x2_comsol_mirror` after the first `DCM_re_evaluate` (the step 93). Measured with `gdb`: the constructor of the child
/// (0x35f1b6) writes the identity class 11 (the counter +2508 of the partition after its increment) and the parallel
/// class 1 of its parent, and no other write of +144 occurs before the erase of the child.
#[test]
fn the_reader_gives_the_measured_classes_of_x2_comsol_mirror() {
    let Some(states) = original_states(&scenario("x2_comsol_mirror", false)) else {
        return;
    };
    let resolved = LISTS
        .iter()
        .position(|l| l.name == "resolved")
        .expect("the resolved list");
    let child = &states[93].partitions[1][resolved][1];
    assert_eq!((child.id, child.classes, child.roots), (NO_ID, Some([11, 1, 0]), None));
    // Measured with `gdb` at the return of the same call: the d node 8 (the value π/2, no help object) at the position
    // 1 of the dimension list, and the COINCIDENT 23 at the position 1 of the system dimension list.
    let list = |name: &str| LISTS.iter().position(|l| l.name == name).expect("a list of LISTS");
    let angle = &states[93].partitions[1][list("dimensions")][1];
    assert_eq!(
        (angle.creation_number, angle.data_values, angle.help),
        (8, Some([0x3ff9_21fb_5444_2d18, 0]), [None, None])
    );
    let coincident = &states[93].partitions[1][list("system_dimensions")][1];
    assert_eq!(
        (
            coincident.creation_number,
            coincident.kind,
            coincident.roots,
            coincident.data_roots
        ),
        (23, 6, Some([1, 1]), Some([1, 1]))
    );
}

/// The reads after each step change no entry of the logs: on each library, the log with the reads agrees with the log
/// without them.
#[test]
fn the_reads_do_not_change_the_logs() {
    let scenario = scenario("x2_comsol_model3", false);
    let mut port_steps = 0;
    let (with_reads, _) = PortRunner
        .run_with_steps(
            &scenario,
            |_, system| port_steps += usize::from(!port_state(system).partitions.is_empty()),
            |_| (),
        )
        .expect("run the scenario on the port");
    let (without_reads, _) = PortRunner
        .run_with(&scenario, |_| ())
        .expect("run the scenario on the port");
    assert!(port_steps > 57, "the port read {port_steps} states");
    assert_eq!(with_reads.log, without_reads.log);
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let reader = StateReader::load(&oracle).expect("find the getter of the creation number in the original");
    let mut steps = Vec::new();
    let (log, ()) = Runner::original(&oracle)
        .run_with_steps(
            &scenario,
            |index, hook| {
                let _ = read(&reader, hook);
                steps.push(index);
            },
            |_| (),
        )
        .expect("run the scenario on the original");
    assert_eq!(steps, (0..scenario.steps.len()).collect::<Vec<_>>());
    let plain = Runner::original(&oracle)
        .run(&scenario)
        .expect("run the scenario on the original");
    if let Some(difference) = first_difference(&plain, &log) {
        panic!("the reads change the log of the original: {difference}");
    }
    assert_eq!(plain.entries.len(), log.entries.len());
}

/// The reader gives no application pointer and the creation number 0 for a star node. Its geometry is a
/// `DCM2_geometry_base` of 0x20 bytes, and slot 20 of that class gives null. Measured with `gdb` in
/// `b4_midpoint_points` after the first `DCM_re_evaluate` (the step 2): the `DCM2_midpt_star` has the type 15.
#[test]
fn the_reader_gives_no_application_pointer_for_a_star_node() {
    let Some(states) = original_states(&scenario("b4_midpoint_points", false)) else {
        return;
    };
    let index = LISTS
        .iter()
        .position(|l| l.name == "resolved")
        .expect("the resolved list");
    let stars: Vec<&NodeState> = states[2].partitions[0][index].iter().filter(|g| g.kind == 15).collect();
    assert_eq!(stars.len(), 1);
    assert_eq!(
        (stars[0].id, stars[0].application, stars[0].creation_number),
        (NO_ID, false, 0)
    );
}

/// The reader gives the stars of a pattern node. Measured with `gdb` in `p4_linear_pattern` at the return of the first
/// `DCM_re_evaluate` (the step 14): the linear pattern node (the type 16) is at the position 2 of the resolved list, and
/// its full bond list (+168) has the active count 1, the count 2, the PARALLEL c4 at the head, and then the star d node
/// c7 of the type 42. Thus the star d node is not in the active bonds.
#[test]
fn the_reader_gives_the_measured_stars_of_a_pattern_node() {
    let Some(states) = original_states(&scenario("p4_linear_pattern", false)) else {
        return;
    };
    let resolved = LISTS
        .iter()
        .position(|l| l.name == "resolved")
        .expect("the resolved list");
    let pattern = &states[14].partitions[0][resolved][2];
    assert_eq!(
        (pattern.kind, pattern.pattern),
        (
            16,
            Some(PatternState {
                directed: false,
                bond_counts: [1, 2],
                stars: [0, 1],
            })
        )
    );
    let others = states[14].partitions[0][resolved]
        .iter()
        .filter(|g| g.pattern.is_some())
        .count();
    assert_eq!(others, 1, "only a pattern node has the stars");
}

/// In `two_points`, the two libraries have the same state after each step. The last state has the two points and the
/// distance in one partition.
#[test]
fn the_states_of_two_points_agree() {
    let scenario = scenario("two_points", false);
    let mut port = Vec::new();
    PortRunner
        .run_with_steps(&scenario, |_, system| port.push(port_state(system)), |_| ())
        .expect("run the scenario on the port");
    assert_eq!(port.len(), scenario.steps.len());
    let last = port.last().expect("the scenario has steps");
    let ids: BTreeSet<u32> = last.partitions.iter().flatten().flatten().map(|node| node.id).collect();
    assert_eq!(ids, BTreeSet::from([1, 2, 3]));
    let Some(original) = original_states(&scenario) else {
        return;
    };
    let mut first = FirstDifferences::new();
    for (index, (a, b)) in original.iter().zip(&port).enumerate() {
        compare(index, a, b, &mut first);
    }
    assert!(first.is_empty(), "{first:?}");
}
