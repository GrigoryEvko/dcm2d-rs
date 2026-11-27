//! Play the scenarios with a `journal` step on the original, and compare the normal form of each journal with its
//! record (task B.7, part a).
//!
//! The directory `records/journals` holds the normal form of each journal of the original with the maths functions of
//! `libm.so.6`, and `records/libimf/journals` holds them with `libimf.so`. The file of the journal step k of a
//! scenario is `<scenario>.<k>.jou`. To write the records of the selected maths library again, set
//! `DCM_ORACLE_BLESS=1`. `DCM_ORACLE_ONLY` selects the scenarios by the start of their names.

use std::path::{Path, PathBuf};

use dcm_oracle::journal::normal_form;
use dcm_oracle::port::PortRunner;
use dcm_oracle::scenario::Step;
use dcm_oracle::{MathsBinding, Runner, Scenario, acquire};

/// The environment variable that tells the test to write the records.
const BLESS_VARIABLE: &str = "DCM_ORACLE_BLESS";

/// The environment variable that selects the scenarios by the start of their names.
const ONLY_VARIABLE: &str = "DCM_ORACLE_ONLY";

/// Return each scenario file with a `journal` step, sorted by file name.
fn journal_scenarios() -> Vec<Scenario> {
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
        .filter(|scenario| scenario.steps.iter().any(|step| matches!(step, Step::Journal { .. })))
        .collect()
}

/// Return the record file of the journal step `k` of a scenario, for a maths library.
fn record_path(maths: MathsBinding, name: &str, k: usize) -> PathBuf {
    let directory = Path::new(env!("CARGO_MANIFEST_DIR")).join("records");
    let directory = match maths {
        MathsBinding::Libm => directory,
        MathsBinding::Libimf => directory.join("libimf"),
    };
    directory.join("journals").join(format!("{name}.{k}.jou"))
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

/// Read the record of the journal step `k` of a scenario with the maths of `libm.so.6`.
fn read_record(name: &str, k: usize) -> String {
    let path = record_path(MathsBinding::Libm, name, k);
    std::fs::read_to_string(&path).unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()))
}

/// The port (the core path, `PortRunner`) does all steps of each journal scenario, and the normal form of each of its
/// journals agrees with the record of the original.
#[test]
fn the_journals_of_the_port_agree_with_the_records() {
    for scenario in journal_scenarios() {
        let run = PortRunner.run(&scenario).expect("run the scenario on the port");
        if let Some(stop) = &run.stop {
            panic!(
                "{}: the port stopped at step {} ({}): {}",
                scenario.name, stop.index, stop.op, stop.cause
            );
        }
        for (k, journal) in run.journals.iter().enumerate() {
            if let Some(difference) = difference(&read_record(&scenario.name, k), &normal_form(journal)) {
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

/// The normal form of each journal of the original agrees with its record, which a different process wrote.
#[test]
fn the_journals_of_the_original_agree_with_the_records() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let bless = std::env::var_os(BLESS_VARIABLE).is_some();
    let only = std::env::var(ONLY_VARIABLE).ok();
    let maths = oracle.paths().maths;
    for scenario in journal_scenarios() {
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
            let path = record_path(maths, &scenario.name, k);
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
