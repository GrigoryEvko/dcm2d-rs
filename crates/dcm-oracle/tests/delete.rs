//! Compare the `erased_node` callbacks of `DCM_delete_dimension_system` on the port with the original (task S.6).
//!
//! Each scenario file plays two times on the two libraries, with two cuts of its steps:
//!
//! - The prefix of `add`, `add_all`, `fix`, `set_option`, and `set_option2` steps: all nodes stay in the main
//!   partition.
//! - The steps up to and including the first solve (`evaluate` or `re_evaluate`): the nodes are in the lists of the
//!   partitions of the solve. Thus the delete merges the partitions and resets them.
//!
//! The comparison uses only the entries from the call `DCM_delete_dimension_system`, because a difference before the
//! delete belongs to a different task. A cut that the port cannot play to its end is not compared. The test runs only
//! when the original is available.

use std::path::Path;

use dcm_oracle::port::{PortRunner, without_registration};
use dcm_oracle::scenario::Step;
use dcm_oracle::{Entry, Log, Runner, Scenario, acquire, first_difference};

/// The name of the delete call in a log.
const DELETE: &str = "DCM_delete_dimension_system";

/// The cuts whose delete is different because the lists of the port are different after the solve: the scenario
/// name, the number of steps, and the cause. The probe of `tests/lists.rs` reads the lists of the two libraries. The
/// test fails if such a difference goes away.
const LIST_DIFFERENCES: &[(&str, usize, &str)] = &[(
    "k3b_centre_order",
    5,
    "the pre-resolve stage of the original makes a between-fixed d node of the fixed point 1 at the centre of the fixed circle 3 (task L.3 part b): the resolved list of the original is [2, 1, 4, 3], and the port has [2, 1, 3, 4]",
)];

/// Return a copy of a log with only the entries from the delete call to the end.
fn delete_part(log: &Log) -> Log {
    let start = log
        .entries
        .iter()
        .rposition(|entry| matches!(entry, Entry::Call { name, .. } if name == DELETE))
        .unwrap_or(log.entries.len());
    let mut part = log.clone();
    part.entries.drain(..start);
    part
}

/// Return the scenario names of the directory `scenarios`, sorted. O(n log n) in the files.
fn scenario_names() -> Vec<String> {
    let mut names: Vec<String> = std::fs::read_dir(Path::new(env!("CARGO_MANIFEST_DIR")).join("scenarios"))
        .expect("read the scenario directory")
        .map(|entry| entry.expect("read a directory entry").path())
        .filter(|path| path.extension().is_some_and(|extension| extension == "json"))
        .filter_map(|path| path.file_stem().map(|stem| stem.to_string_lossy().into_owned()))
        .collect();
    names.sort();
    names
}

/// Return the number of steps of the two cuts: the prefix with no solve, and the steps through the first solve.
fn cuts(steps: &[Step]) -> [usize; 2] {
    let prefix = steps
        .iter()
        .take_while(|step| {
            matches!(
                step,
                Step::Add { .. } | Step::AddAll | Step::Fix { .. } | Step::SetOption { .. } | Step::SetOption2 { .. }
            )
        })
        .count();
    let solve = steps
        .iter()
        .position(|step| matches!(step, Step::Evaluate | Step::ReEvaluate { .. }))
        .map_or(prefix, |index| index + 1);
    [prefix, solve]
}

/// The delete of the port sends the `erased_node` callbacks of the original, in the same order, for each cut of each
/// scenario file that the port plays to its end.
#[test]
fn the_delete_agrees_with_the_original() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let runner = Runner::original(&oracle);
    let mut compared = 0;
    for name in scenario_names() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("scenarios")
            .join(format!("{name}.json"));
        let full = Scenario::read(&path).expect("read the scenario");
        for cut in cuts(&full.steps) {
            let mut scenario = full.clone();
            scenario.steps.truncate(cut);
            let port = PortRunner.run(&scenario).expect("run the scenario on the port");
            if let Some(stop) = &port.stop {
                eprintln!(
                    "{name}, {cut} steps: not compared, the port stopped at step {}",
                    stop.index
                );
                continue;
            }
            let original = without_registration(&runner.run(&scenario).expect("run the scenario on the original"));
            let (expected, actual) = (delete_part(&original), delete_part(&port.log));
            let start = port.log.entries.len() - actual.entries.len();
            if let Some(before) = first_difference(&original, &port.log).filter(|d| d.index < start) {
                eprintln!(
                    "{name}, {cut} steps: not compared, the logs are different before the delete, at entry {}",
                    before.index
                );
                continue;
            }
            let known = LIST_DIFFERENCES
                .iter()
                .find(|&&(known, steps, _)| known == name && steps == cut);
            match (first_difference(&expected, &actual), known) {
                (None, None) => eprintln!("{name}, {cut} steps: {} delete entries agree", actual.entries.len()),
                (Some(difference), Some((.., cause))) => {
                    eprintln!(
                        "{name}, {cut} steps: the known list difference remains at entry {} ({cause})",
                        difference.index
                    );
                }
                (Some(difference), None) => {
                    panic!("{name}, {cut} steps: the delete is different from the original\n{difference}")
                }
                (None, Some((.., cause))) => {
                    panic!(
                        "{name}, {cut} steps: the list difference ({cause}) is gone: remove it from LIST_DIFFERENCES"
                    )
                }
            }
            compared += 1;
        }
    }
    assert!(compared > 0, "the test compared no cut");
}
