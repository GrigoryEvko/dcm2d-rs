//! Compare the parallel solve of the partitions on the port with the original (task B.8).
//!
//! With option 10400 (`FMULTITHREAD_PARTS_MODE`) = 1, the library calls `run_multiple_tasks` of the application in
//! `evaluate` and `re_evaluate`, and the application runs each task with `DCM_run_single_task` during the callback.
//! The variants of the scenario `cb_tasks` give the order of the tasks, the abort test of each `DCM_run_single_task`
//! (option 10040 with the callback `abort_dcm`), and the size rule of an other value of option 10400. The comparison
//! with the original runs only when the original is available.

use std::path::Path;

use dcm_oracle::port::{PortRunner, without_registration};
use dcm_oracle::scenario::{Step, TaskOrder};
use dcm_oracle::{Entry, Runner, Scenario, acquire, first_difference};

/// Read the scenario file `cb_tasks`.
fn cb_tasks() -> Scenario {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("scenarios")
        .join("cb_tasks.json");
    Scenario::read(&path).unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()))
}

/// One variant of `cb_tasks`.
struct Variant {
    /// The suffix of the name
    name: &'static str,
    /// The task order of the application
    order: TaskOrder,
    /// The `set_option2` steps (key and value) after the first step, which sets option 10400 to 1
    options: &'static [(i32, i32)],
    /// The callbacks to register in addition
    callbacks: &'static [&'static str],
}

/// The variants of `cb_tasks`.
const VARIANTS: [Variant; 5] = [
    Variant {
        name: "forward",
        order: TaskOrder::Forward,
        options: &[],
        callbacks: &[],
    },
    Variant {
        name: "reverse",
        order: TaskOrder::Reverse,
        options: &[],
        callbacks: &[],
    },
    Variant {
        name: "abort_tests",
        order: TaskOrder::Forward,
        options: &[(10040, 1)],
        callbacks: &["abort_dcm"],
    },
    Variant {
        name: "reverse_abort_tests",
        order: TaskOrder::Reverse,
        options: &[(10040, 1)],
        callbacks: &["abort_dcm"],
    },
    Variant {
        name: "size_rule",
        order: TaskOrder::Forward,
        options: &[(10400, 2)],
        callbacks: &[],
    },
];

/// Return the scenarios of [`VARIANTS`].
fn variants() -> Vec<Scenario> {
    VARIANTS
        .iter()
        .map(|variant| {
            let mut scenario = cb_tasks();
            assert!(
                matches!(scenario.steps.first(), Some(Step::SetOption2 { key: 10400, value: 1 })),
                "the first step of cb_tasks sets option 10400 to 1"
            );
            scenario.name = format!("cb_tasks_{}", variant.name);
            scenario.task_order = variant.order;
            scenario
                .callbacks
                .extend(variant.callbacks.iter().map(|&name| name.to_owned()));
            let options = variant
                .options
                .iter()
                .map(|&(key, value)| Step::SetOption2 { key, value });
            scenario.steps.splice(1..1, options);
            scenario
        })
        .collect()
}

/// The number of `DCM_run_single_task` calls in the entries.
fn task_calls(entries: &[Entry]) -> usize {
    entries
        .iter()
        .filter(|entry| matches!(entry, Entry::Call { name, .. } if name == "DCM_run_single_task"))
        .count()
}

/// The port runs each variant to its end, and the application runs at least one task in each variant except the size
/// rule (the two partitions of the scenario are too small for a parallel run).
#[test]
fn the_port_runs_the_tasks_of_the_application() {
    for scenario in variants() {
        let run = PortRunner.run(&scenario).expect("run the variant on the port");
        assert!(
            run.stop.is_none(),
            "{}: the port stopped: {:?}",
            scenario.name,
            run.stop
        );
        let calls = task_calls(&run.log.entries);
        if scenario.name.ends_with("size_rule") {
            assert_eq!(calls, 0, "{}", scenario.name);
        } else {
            assert!(calls > 0, "{}: no DCM_run_single_task", scenario.name);
        }
    }
}

/// The log of the port is the log of the original for each variant.
#[test]
fn the_tasks_agree_with_the_original() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let runner = Runner::original(&oracle);
    for scenario in variants() {
        let original = without_registration(&runner.run(&scenario).expect("run the variant on the original"));
        let port = PortRunner.run(&scenario).expect("run the variant on the port");
        assert!(
            port.stop.is_none(),
            "{}: the port stopped: {:?}",
            scenario.name,
            port.stop
        );
        assert_eq!(
            task_calls(&original.entries),
            task_calls(&port.log.entries),
            "{}",
            scenario.name
        );
        if let Some(difference) = first_difference(&original, &port.log) {
            panic!(
                "{}: the port is different from the original\n{difference}",
                scenario.name
            );
        }
    }
}
