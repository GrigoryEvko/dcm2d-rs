//! Count the abort tests of option 10040 (`DCM_OP_ABORT_ON`) in each internal step of the first solve, on the
//! original and on the port (task K.7).
//!
//! `DCM2_user_abort` (0x55b210) calls the callback `abort_dcm` only when the option is on. Thus the number of
//! `abort_dcm` callbacks of a step is the number of abort tests of that step. Each probe plays the steps of a scenario
//! before its first `re_evaluate`. Then a hook does the steps of the first solve of a new partition one at a time:
//! `partition()`, `prepare(6)`, `prepare_for_resolve`, and `resolve_more(true)`. The probe does not do the compute,
//! because the port test (`tests/port.rs`) compares the full callback sequence of `re_evaluate`. After the last
//! step, the probe calls `PartitionSteps::prepare_for_delete` (refer to the module text of `tests/lists.rs`).
//!
//! Run with `cargo test -p dcm-oracle --test abort -- --nocapture` to see the counts. The probe of the original
//! writes a line before each step of each partition. Thus a `gdb` run with a breakpoint on
//! `dcm_oracle::frustum::abort_dcm` and `bt 4` gives the function of each abort test in each partition.

use std::cell::Cell;
use std::ffi::c_void;
use std::path::Path;
use std::rc::Rc;

use dcm_core::model::arena::Id;
use dcm_core::system::Partition;
use dcm_oracle::frustum::observe_callbacks;
use dcm_oracle::lists::{PartitionSteps, original_partitions};
use dcm_oracle::port::{PortRunner, without_registration};
use dcm_oracle::scenario::Step as ScenarioStep;
use dcm_oracle::{Oracle, Runner, Scenario, acquire, first_difference};

/// The name of the abort callback.
const ABORT_DCM: &str = "abort_dcm";

/// Read a scenario file.
fn scenario(file: &str) -> Scenario {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("scenarios")
        .join(format!("{file}.json"));
    Scenario::read(&path).unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()))
}

/// Return a copy of a scenario with only the steps before its first `re_evaluate`.
///
/// # Panics
///
/// If the scenario has no `re_evaluate`.
fn before_first_solve(scenario: &Scenario) -> Scenario {
    let index = scenario
        .steps
        .iter()
        .position(|step| matches!(step, ScenarioStep::ReEvaluate { .. }))
        .unwrap_or_else(|| panic!("{} has no re_evaluate", scenario.name));
    let mut s = scenario.clone();
    s.steps.truncate(index);
    s
}

/// The internal steps of the first solve that a probe does, in this sequence.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Step {
    /// `partition()` of the manager
    Partition,
    /// `prepare(6, &last, false)` on each partition of the stack
    Prepare,
    /// `prepare_for_resolve(0, null, false, false)` on each partition of the stack
    PrepareForResolve,
    /// `resolve_more(true)` on each partition of the stack
    ResolveMore,
}

/// The steps of a probe.
const STEPS: [Step; 4] = [
    Step::Partition,
    Step::Prepare,
    Step::PrepareForResolve,
    Step::ResolveMore,
];

/// Return the stack order of a partition list: from the tail to the head (`stack_partitions`, notes 110.3).
fn stack<T: Copy>(list: &[T]) -> Vec<T> {
    list.iter().rev().copied().collect()
}

/// Return the number of abort tests of the original in each step of [`STEPS`].
fn original_counts(oracle: &Oracle, functions: &PartitionSteps, before: &Scenario) -> Vec<usize> {
    let (_, counts) = Runner::original(oracle)
        .run_with(before, |hook| {
            let ds = hook.ds().cast::<c_void>();
            let count = Rc::new(Cell::new(0_usize));
            let sink = Rc::clone(&count);
            let guard = observe_callbacks(move |name| {
                if name == ABORT_DCM {
                    sink.set(sink.get() + 1);
                }
            });
            let mut counts = Vec::new();
            for step in STEPS {
                let start = count.get();
                // SAFETY: the system and its run are active during the hook.
                unsafe {
                    if step == Step::Partition {
                        functions.partition(ds);
                    } else {
                        for (index, p) in stack(&original_partitions(ds)).into_iter().enumerate() {
                            eprintln!("probe {} {step:?} P{index}", before.name);
                            match step {
                                Step::Prepare => assert!(functions.prepare(p, 6, false)),
                                Step::PrepareForResolve => assert!(functions.prepare_for_resolve(p)),
                                Step::ResolveMore => assert!(functions.resolve_more(p, true)),
                                Step::Partition => unreachable!("the partition step is above"),
                            }
                        }
                    }
                }
                counts.push(count.get() - start);
            }
            drop(guard);
            // SAFETY: the system and its run are active during the hook.
            unsafe { functions.prepare_for_delete(ds) };
            counts
        })
        .expect("run the scenario on the original");
    counts
}

/// Return the number of abort tests of the port in each step of [`STEPS`].
fn port_counts(before: &Scenario) -> Vec<usize> {
    let (run, counts) = PortRunner
        .run_with(before, |system| {
            let mut counts = Vec::new();
            for step in STEPS {
                let start = system.app.callback_count(ABORT_DCM);
                if step == Step::Partition {
                    system.partition();
                } else {
                    let partitions: Vec<Id<Partition>> = stack(&system.partition_list);
                    for p in partitions {
                        match step {
                            Step::Prepare => assert!(system.prepare(p, 6, false)),
                            Step::PrepareForResolve => assert!(system.prepare_for_resolve(p, &[])),
                            Step::ResolveMore => assert!(system.resolve_more(p, true)),
                            Step::Partition => unreachable!("the partition step is above"),
                        }
                    }
                }
                counts.push(system.app.callback_count(ABORT_DCM) - start);
            }
            counts
        })
        .expect("run the scenario on the port");
    counts.unwrap_or_else(|| panic!("the port stopped: {:?}", run.stop))
}

/// The scenarios of the probe: each has option 10040 on. The ten COMSOL models, `k7_lines_and_circle_abort` with
/// only option 10040 and a partition with lines and a circle, and `b4e_comsol_shared_end` with 5 d nodes in
/// `system_dimension_list` (the tests of `self_symmetry_triangles`).
const CASES: &[&str] = &[
    "b4e_comsol_shared_end",
    "comsol_drag",
    "k6_components_and_free",
    "k6_point_line_distance",
    "k6_point_on_line",
    "k6_r5_chain",
    "k6_r5_star",
    "k6_chain_four",
    "k6_square",
    "k6_triangle",
    "k6_two_points",
    "k7_lines_and_circle_abort",
];

/// The abort tests of each internal step of the first solve are the same on the two libraries.
#[test]
fn the_abort_tests_of_each_step_of_the_first_solve() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let functions = PartitionSteps::load(&oracle).expect("find the partition steps of the original");
    let mut different = Vec::new();
    for &file in CASES {
        let before = before_first_solve(&scenario(file));
        let original = original_counts(&oracle, &functions, &before);
        let port = std::panic::catch_unwind(|| port_counts(&before)).unwrap_or_default();
        for (index, (step, a)) in STEPS.iter().zip(&original).enumerate() {
            eprintln!("{file} {step:?}: original {a}, port {:?}", port.get(index));
        }
        if original != port {
            different.push(file);
        }
    }
    assert!(different.is_empty(), "the abort tests are different in {different:?}");
}

/// A weighted standard drag (`DCM_WEIGHTED_STANDARD_SOLVE`, the partition mode 3) of one point of a chain of two
/// distances, with the abort tests on. In the mode 3, `set_depths` (0x63a110) does an abort test before the depth of
/// each listed node (api seed 3949).
const WEIGHTED_DRAG: &str = r#"{"name":"abort_weighted_drag","description":"A weighted standard drag of a point.",
"callbacks":["abort_dcm"],"geometry":[{"id":1,"point":[0.0,0.0]},{"id":2,"point":[1.0,0.0]},{"id":3,"point":[1.0,1.0]}],
"dimensions":[{"id":10,"type":"DCM_DISTANCE","value":1.0,"geometry":[1,2]},{"id":11,"type":"DCM_DISTANCE","value":1.0,
"geometry":[2,3]}],"steps":[{"op":"set_option","option":"DCM_OP_ABORT_ON"},{"op":"add_all"},{"op":"fix","id":1},
{"op":"evaluate"},{"op":"call","function":"DCM_old_transform_and_evaluate3","args":[{"nodes":[3]},{"matrices":[[[1.0,
0.0,0.1],[0.0,1.0,0.2],[0.0,0.0,1.0]]]},{"doubles":[0.0]},{"enums":["DCM_DT_TRANSLATION"]},{"enum":
"DCM_DRAG_POSSIBLE"},{"enum":"DCM_WEIGHTED_STANDARD_SOLVE"}]}]}"#;

/// The port gives the callbacks of the original, with each abort test, in the drag of [`WEIGHTED_DRAG`].
#[test]
fn the_weighted_drag_gives_the_abort_tests_of_the_original() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let scenario = Scenario::from_json(WEIGHTED_DRAG).expect("read the scenario");
    let original = without_registration(
        &Runner::original(&oracle)
            .run(&scenario)
            .expect("run the scenario on the original"),
    );
    let port = PortRunner.run(&scenario).expect("run the scenario on the port");
    assert!(port.stop.is_none(), "the port stopped: {:?}", port.stop);
    if let Some(difference) = first_difference(&original, &port.log) {
        panic!("the drag is different from the original\n{difference}");
    }
}
