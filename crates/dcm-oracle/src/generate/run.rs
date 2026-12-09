//! The differential run of one model on the original and on the port, the class of the result, and the summary of
//! many runs (task T.2).
//!
//! [`run_scenario`] plays a scenario on the original with [`Runner::original`], then on the port with [`PortRunner`],
//! and gives an [`Outcome`]. The comparison has the rules of `tests/port.rs`: the registration call of the original is
//! not in the comparison, the record is cut to the length of the log of a port that stopped, and an unfinished run of
//! identical entries at the end of such a log does not count as agreement (refer to [`unfinished_run`]). A run of the
//! port that agrees in all entries must also give the journal files and the debug transmit files of the original, byte
//! for byte in their normal forms (refer to [`with_files`]).
//!
//! The original can crash or hang. Thus the driver `examples/fuzz.rs` runs each model in a child process, and this
//! module has no time limit. A [`Summary`] collects the outcomes, ranks the stops of the port by their normalised
//! cause, and writes the tables and one example scenario for each cause.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::Path;
use std::sync::{Mutex, PoisonError};
use std::time::Instant;

use serde::{Deserialize, Serialize};

use super::host::Host;
use super::{GeneratorProfile, Rng, generate_with, knobs};

/// The model of a job of the driver: the profile of the generator and the behaviour of the host.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct Variant {
    /// The profile of the generator
    #[serde(default)]
    pub profile: GeneratorProfile,
    /// The behaviour of the host
    #[serde(default)]
    pub host: Host,
}

impl Variant {
    /// Return the scenario of a seed: the model of the profile with the behaviour of the host. O(n³) in the
    /// geometries.
    #[must_use]
    pub fn scenario(self, seed: u64, size: usize) -> Scenario {
        self.host.apply(&generate_with(self.profile, seed, size))
    }
}
use crate::log::{Entry, Log, Value};
use crate::port::{PortRun, PortRunner, without_registration};
use crate::scenario::EnumValue;
use crate::{Error, Runner, Scenario, acquire, first_difference};

/// The class of the result of one model.
#[derive(Clone, PartialEq, Eq, Debug, Serialize, Deserialize)]
#[serde(tag = "class", rename_all = "snake_case")]
pub enum Class {
    /// All entries agree to the end
    Agree {
        /// The number of entries of the log
        entries: usize,
    },
    /// The port stopped at a step, and the entries before the stop agree
    PortStop {
        /// The cause of the stop
        cause: String,
        /// The normalised cause (refer to [`normalise`]), with the location of the panic
        key: String,
        /// The index of the step, or the number of steps for the delete of the system
        step: usize,
        /// The name of the step
        op: String,
        /// The number of entries that agree before the stop
        agreed: usize,
    },
    /// An entry of the port is different from the entry of the original
    Difference {
        /// The index of the entry
        index: usize,
        /// The kind and the name of the entry of the original
        key: String,
        /// Where the two entries are different
        detail: String,
        /// The entry of the original
        expected: String,
        /// The entry of the port
        actual: String,
    },
    /// The original crashed, hung, or gave an error
    OriginalFailed {
        /// What occurred
        reason: String,
    },
    /// The child process reached the time limit after the run of the original
    PortHang {
        /// The time limit in seconds
        seconds: u64,
    },
    /// The child process stopped in the port with no outcome, for example at a stack overflow, or the port runner
    /// gave an error
    PortFailed {
        /// What occurred
        reason: String,
    },
    /// The log of the original has an error entry of a step: the generator made a step that the runner cannot do. An
    /// error entry of a callback (for example `line_direction` of a circle) is a behaviour of the library, thus it
    /// stays in the comparison
    GeneratorError {
        /// The first error entry
        reason: String,
    },
    /// The model is in the list of proven undefined behaviour of the original ([`crate::known::ORIGINAL_UB`]), and
    /// the port gave all entries or a difference. The log of the original depends on memory that its object does not
    /// own, thus the comparison has no meaning. A stop of the port stays a stop, because the port has work before it
    OriginalUb {
        /// The function of the original and its address
        function: String,
        /// The proof of the row
        reason: String,
        /// The class that the comparison gave: `agree` or `difference`
        compared: String,
    },
}

impl Class {
    /// Return the name of the class, as the JSON gives it.
    #[must_use]
    pub const fn name(&self) -> &'static str {
        match self {
            Self::Agree { .. } => "agree",
            Self::PortStop { .. } => "port_stop",
            Self::Difference { .. } => "difference",
            Self::OriginalFailed { .. } => "original_failed",
            Self::PortHang { .. } => "port_hang",
            Self::PortFailed { .. } => "port_failed",
            Self::GeneratorError { .. } => "generator_error",
            Self::OriginalUb { .. } => "original_ub",
        }
    }

    /// Return the class of a model of `profile` and `seed` after the list of proven undefined behaviour of the
    /// original ([`crate::known::original_ub`]): [`Self::OriginalUb`] for a listed model whose comparison gave
    /// [`Self::Agree`] or [`Self::Difference`], else the class itself. O(n) in the length of the list.
    #[must_use]
    pub fn with_original_ub(self, profile: GeneratorProfile, seed: u64) -> Self {
        let Some(row) = crate::known::original_ub(profile, seed) else {
            return self;
        };
        match self {
            Self::Agree { .. } | Self::Difference { .. } => Self::OriginalUb {
                function: format!("{} ({:#x})", row.function, row.address),
                reason: row.reason.to_owned(),
                compared: self.name().to_owned(),
            },
            other => other,
        }
    }
}

/// The outcome of one model.
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
pub struct Outcome {
    /// The name of the scenario
    pub name: String,
    /// The seed of the generator, or 0 for a scenario file
    pub seed: u64,
    /// The size argument of the generator, or 0 for a scenario file
    pub size: usize,
    /// The profile of the generator. The default is [`GeneratorProfile::Comsol`]
    #[serde(default)]
    pub profile: GeneratorProfile,
    /// The behaviour of the host. The default is [`Host::Base`]
    #[serde(default)]
    pub host: Host,
    /// The style of the model (`Under`, `Well`, or `Over`), or `file`
    pub style: String,
    /// The number of geometries
    pub geometries: usize,
    /// The number of dimensions
    pub dimensions: usize,
    /// The number of steps
    pub steps: usize,
    /// The time of the run of the original and of the port, in milliseconds
    pub millis: [u64; 2],
    /// The statuses of the d nodes and the r nodes after the first solve in the log of the original: the number of
    /// statuses from `D_OVER_DEFINED` (3) to `D_NOT_SOLVED` (9), and the number of all statuses
    pub statuses: [usize; 2],
    /// The number of entries of the log of the original without the registration of the callbacks: the entries that
    /// the port must give. 0 for an outcome with no log of the original, and for a result file that has no such field
    #[serde(default)]
    pub original_entries: usize,
    /// The names of the dimension types of the scenario, each one time, in alphabetical sequence
    #[serde(default)]
    pub types: Vec<String>,
    /// The class of the result
    #[serde(flatten)]
    pub class: Class,
}

/// Return the names of the dimension types of a scenario, each one time, in alphabetical sequence. O(n log n) in the
/// dimensions.
fn types(scenario: &Scenario) -> Vec<String> {
    let mut names: Vec<String> = scenario
        .dimensions
        .iter()
        .map(|d| match &d.d_type {
            EnumValue::Name(name) => name.clone(),
            EnumValue::Int(value) => value.to_string(),
        })
        .collect();
    names.sort();
    names.dedup();
    names
}

impl Outcome {
    /// Return an outcome of a COMSOL model with no run, for a class that the driver gives.
    #[must_use]
    pub fn without_run(seed: u64, size: usize, class: Class) -> Self {
        Self::without_run_with(Variant::default(), seed, size, class)
    }

    /// Return an outcome of a model of a variant with no run, for a class that the driver gives.
    #[must_use]
    pub fn without_run_with(variant: Variant, seed: u64, size: usize, class: Class) -> Self {
        let scenario = variant.scenario(seed, size);
        let mut outcome = Self::for_scenario(&scenario, class);
        outcome.seed = seed;
        outcome.size = size;
        outcome.profile = variant.profile;
        outcome.host = variant.host;
        outcome.style = style_of(seed, size).to_owned();
        outcome
    }

    /// Return an outcome of a scenario with the counts of the scenario, no seed, no times, and no statuses.
    #[must_use]
    pub fn for_scenario(scenario: &Scenario, class: Class) -> Self {
        Self {
            name: scenario.name.clone(),
            seed: 0,
            size: 0,
            profile: GeneratorProfile::Comsol,
            host: Host::Base,
            style: "file".to_owned(),
            geometries: scenario.geometry.len(),
            dimensions: scenario.dimensions.len(),
            steps: scenario.steps.len(),
            millis: [0, 0],
            statuses: [0, 0],
            original_entries: 0,
            types: types(scenario),
            class,
        }
    }

    /// Return the number of entries of the log of the original that the port gave without a difference, before its
    /// first difference or its stop: all of them for an agreement, the index of the first difference, or the entries
    /// that agree before a stop. `None` for the other classes, and for an outcome with no count of the entries of the
    /// original. The comparison is the comparison of [`classify`]: a share of these entries is a measure of progress,
    /// not a relaxed class. O(1).
    #[must_use]
    pub const fn agreed_entries(&self) -> Option<usize> {
        if self.original_entries == 0 {
            return None;
        }
        match self.class {
            Class::Agree { .. } => Some(self.original_entries),
            Class::Difference { index, .. } => Some(index),
            Class::PortStop { agreed, .. } => Some(agreed),
            Class::OriginalFailed { .. }
            | Class::PortHang { .. }
            | Class::PortFailed { .. }
            | Class::GeneratorError { .. }
            | Class::OriginalUb { .. } => None,
        }
    }
}

/// Return the class of a child process of the driver that gave no outcome. `exit` is the exit status of a child that
/// stopped, or `None` for a child that reached the time limit of `seconds`. `original_done` tells if the child wrote
/// the mark after the run of the original, and `stderr` is the end of its standard error stream.
#[must_use]
pub fn child_class(exit: Option<&str>, original_done: bool, seconds: u64, stderr: &str) -> Class {
    let tail = stderr.trim().replace('\n', " | ");
    match (exit, original_done) {
        (None, true) => Class::PortHang { seconds },
        (None, false) => Class::OriginalFailed {
            reason: format!("the original did not stop in {seconds} s"),
        },
        (Some(status), true) => Class::PortFailed {
            reason: format!("the child stopped in the port with {status}: {tail}"),
        },
        (Some(status), false) => Class::OriginalFailed {
            reason: format!("the child stopped before the end of the original with {status}: {tail}"),
        },
    }
}

/// Return the style of the generated model of a seed: `Under`, `Well`, or `Over`. The two profiles of the generator
/// make the knobs of a seed with the same function, thus the style is the same in the two profiles.
#[must_use]
pub fn style_of(seed: u64, size: usize) -> &'static str {
    match knobs(&mut Rng::new(seed), size, false).style {
        super::Style::Under => "Under",
        super::Style::Well => "Well",
        super::Style::Over => "Over",
    }
}

/// The location of the last panic, which the hook of [`install_panic_hook`] writes.
static PANIC_AT: Mutex<Option<String>> = Mutex::new(None);

/// Replace the panic hook of the process with a hook that writes no text and keeps the file and line of the last
/// panic. The cause of a stop of the port is only the panic message, thus [`run_scenario`] adds the location to the
/// key of a stop. Call this function one time in a child process of the driver, not in a test.
pub fn install_panic_hook() {
    std::panic::set_hook(Box::new(|info| {
        let location = info
            .location()
            .map(|location| format!("{}:{}", location.file(), location.line()));
        *PANIC_AT.lock().unwrap_or_else(PoisonError::into_inner) = location;
    }));
}

/// Return and clear the location of the last panic.
fn take_panic_location() -> Option<String> {
    PANIC_AT.lock().unwrap_or_else(PoisonError::into_inner).take()
}

/// Return the number of milliseconds since `start`.
fn millis(start: Instant) -> u64 {
    u64::try_from(start.elapsed().as_millis()).unwrap_or(u64::MAX)
}

/// Play the generated COMSOL model of a seed on the original and on the port, and give the outcome. `on_original`
/// runs after the run of the original, before the run of the port. O(n) in the entries of the logs, plus the runs.
///
/// # Errors
///
/// If the original library is not available.
pub fn run_seed(seed: u64, size: usize, on_original: impl FnOnce()) -> Result<Outcome, Error> {
    run_seed_with(Variant::default(), seed, size, on_original)
}

/// Play the generated model of a seed in a variant on the original and on the port, and give the outcome.
/// `on_original` runs after the run of the original, before the run of the port. O(n) in the entries of the logs,
/// plus the runs.
///
/// # Errors
///
/// If the original library is not available.
pub fn run_seed_with(variant: Variant, seed: u64, size: usize, on_original: impl FnOnce()) -> Result<Outcome, Error> {
    let scenario = variant.scenario(seed, size);
    let mut outcome = run_scenario(&scenario, on_original)?;
    outcome.class = outcome.class.with_original_ub(variant.profile, seed);
    outcome.seed = seed;
    outcome.size = size;
    outcome.profile = variant.profile;
    outcome.host = variant.host;
    outcome.style = style_of(seed, size).to_owned();
    Ok(outcome)
}

/// Play a scenario on the original and on the port, and give the outcome. `on_original` runs after the run of the
/// original, before the run of the port. O(n) in the entries of the logs, plus the runs.
///
/// # Errors
///
/// If the original library is not available.
pub fn run_scenario(scenario: &Scenario, on_original: impl FnOnce()) -> Result<Outcome, Error> {
    let start = Instant::now();
    let oracle = acquire()?.ok_or_else(|| Error::new("the original library is not available"))?;
    let original = Runner::original(&oracle).run_journals(scenario);
    drop(oracle);
    let original_millis = millis(start);
    on_original();
    match original {
        Ok((log, files)) => Ok(check_port(scenario, &log, Some(&files), original_millis)),
        Err(error) => Ok(Outcome::for_scenario(
            scenario,
            Class::OriginalFailed {
                reason: error.to_string(),
            },
        )),
    }
}

/// Play a scenario on the port, and class the result against a log of the original that a different run recorded.
/// `files` gives the journal files and the debug transmit files of the run of the original, or `None` if the record
/// has no files (refer to [`with_files`]). `original_millis` is the time of the run of the original. The outcome has
/// no seed. O(n) in the entries of the logs and in the bytes of the files, plus the run.
#[must_use]
pub fn check_port(scenario: &Scenario, original: &Log, files: Option<&[String]>, original_millis: u64) -> Outcome {
    let start = Instant::now();
    take_panic_location();
    let port = PortRunner.run(scenario);
    let panic_at = take_panic_location();
    let port_millis = millis(start);
    let class = match port {
        Err(error) => Class::PortFailed {
            reason: format!("the port runner gave an error: {error}"),
        },
        Ok(_) if step_error(original).is_some() => Class::GeneratorError {
            reason: step_error(original).unwrap_or_default(),
        },
        Ok(port) => with_files(classify(original, &port, panic_at.as_deref()), files, &port.journals),
    };
    let mut outcome = Outcome::for_scenario(scenario, class);
    outcome.millis = [original_millis, port_millis];
    outcome.statuses = statuses(original);
    outcome.original_entries = without_registration(original).entries.len();
    outcome
}

/// One recorded test case: a generated scenario and the log of the original for it. A case lets a machine with no
/// original library check the port: [`Case::check`] plays the scenario on the port and classes the result against the
/// recorded log, with the rules of [`run_scenario`].
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
pub struct Case {
    /// The profile of the generator and the behaviour of the host
    #[serde(flatten)]
    pub variant: Variant,
    /// The seed of the generator
    pub seed: u64,
    /// The size argument of the generator
    pub size: usize,
    /// The time of the run of the original, in milliseconds
    pub millis: u64,
    /// The scenario. The case keeps it, thus a later change of the generator does not change the case
    pub scenario: Scenario,
    /// The log of the original
    pub log: Log,
    /// The text of each journal file and each debug transmit file of the run of the original, in the sequence of the
    /// steps that make them. `None` for a case of a record that did not keep the files: then the check does not
    /// compare the files
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub files: Option<Vec<String>>,
}

impl Case {
    /// Generate the scenario of a seed in a variant, and record the log and the files of the original for it. O(n) in
    /// the entries of the log, plus the run.
    ///
    /// # Errors
    ///
    /// If the original library is not available, or if the run of the original gives an error.
    pub fn record(variant: Variant, seed: u64, size: usize) -> Result<Self, Error> {
        Self::record_scenario(variant, seed, size, variant.scenario(seed, size))
    }

    /// Record the log and the files of the original for the scenario of this case again. The case keeps its scenario,
    /// thus a change of the generator after the first record has no effect. O(n) in the entries of the log, plus the
    /// run.
    ///
    /// # Errors
    ///
    /// As [`Self::record`].
    pub fn record_again(&self) -> Result<Self, Error> {
        Self::record_scenario(self.variant, self.seed, self.size, self.scenario.clone())
    }

    /// Record the log and the files of the original for `scenario`.
    fn record_scenario(variant: Variant, seed: u64, size: usize, scenario: Scenario) -> Result<Self, Error> {
        let start = Instant::now();
        let oracle = acquire()?.ok_or_else(|| Error::new("the original library is not available"))?;
        let (log, files) = Runner::original(&oracle).run_journals(&scenario)?;
        Ok(Self {
            variant,
            seed,
            size,
            millis: millis(start),
            scenario,
            log,
            files: Some(files),
        })
    }

    /// Return an outcome of the case for a class, with the seed, the variant, and the counts of the case, and no
    /// times.
    #[must_use]
    pub fn outcome(&self, class: Class) -> Outcome {
        let mut outcome = Outcome::for_scenario(&self.scenario, class);
        outcome.seed = self.seed;
        outcome.size = self.size;
        outcome.profile = self.variant.profile;
        outcome.host = self.variant.host;
        outcome.style = style_of(self.seed, self.size).to_owned();
        outcome
    }

    /// Play the scenario on the port, and give the outcome against the recorded log. O(n) in the entries of the logs,
    /// plus the run.
    #[must_use]
    pub fn check(&self) -> Outcome {
        let checked = check_port(&self.scenario, &self.log, self.files.as_deref(), self.millis);
        let mut outcome = self.outcome(checked.class.with_original_ub(self.variant.profile, self.seed));
        outcome.millis = checked.millis;
        outcome.statuses = checked.statuses;
        outcome
    }
}

/// The end of the text of an error entry of a step that the runner does not do (`not_done` of `runner.rs`).
const STEP_NOT_DONE: &str = "The runner does not do the step";

/// Return the text of the first error entry of a step in a log, or `None`. O(n) in the entries.
fn step_error(log: &Log) -> Option<String> {
    log.errors()
        .find(|entry| matches!(entry, Entry::Error { text, .. } if text.ends_with(STEP_NOT_DONE)))
        .map(ToString::to_string)
}

/// Return the statuses of the d nodes and the r nodes after the first solve in a log: the number of statuses from
/// `D_OVER_DEFINED` (3) to `D_NOT_SOLVED` (9), and the number of all statuses. O(n) in the entries.
fn statuses(log: &Log) -> [usize; 2] {
    let mut solved = false;
    let mut counts = [0, 0];
    for entry in &log.entries {
        let Entry::Return { name, result, .. } = entry else {
            continue;
        };
        match (name.as_str(), result) {
            ("DCM_re_evaluate" | "DCM_evaluate", _) => solved = true,
            ("DCM_status_d" | "DCM_status_r", Some(Value::Int(status))) if solved => {
                counts[1] += 1;
                if (3..=9).contains(status) {
                    counts[0] += 1;
                }
            }
            _ => {}
        }
    }
    counts
}

/// Return the kind and the name of an entry, the key of a difference.
fn entry_key(entry: Option<&Entry>) -> String {
    match entry {
        None => "(no entry)".to_owned(),
        Some(Entry::Call { name, .. }) => format!("call {name}"),
        Some(Entry::Return { name, .. }) => format!("return {name}"),
        Some(Entry::Callback { name, .. }) => format!("callback {name}"),
        Some(Entry::Edit { .. }) => "edit".to_owned(),
        Some(Entry::Geometry { .. }) => "geometry".to_owned(),
        Some(Entry::Error { context, .. }) => format!("error {context}"),
    }
}

/// Return the text of an entry, or `(no entry)`.
fn show(entry: Option<&Entry>) -> String {
    entry.map_or_else(|| "(no entry)".to_owned(), ToString::to_string)
}

/// Class the run of the port against the log of the original. The comparison has the rules of `tests/port.rs`. A
/// difference before the stop of the port takes precedence over the stop. `panic_at` is the location of the panic of
/// the stop. O(n) in the entries.
#[must_use]
pub fn classify(original: &Log, port: &PortRun, panic_at: Option<&str>) -> Class {
    let expected = without_registration(original);
    if expected.callbacks != port.log.callbacks {
        return Class::Difference {
            index: 0,
            key: "the registered callbacks".to_owned(),
            detail: "the registered callbacks are different".to_owned(),
            expected: expected.callbacks.join(" "),
            actual: port.log.callbacks.join(" "),
        };
    }
    let mut cut = expected.clone();
    if port.stop.is_some() {
        cut.entries.truncate(port.log.entries.len());
    }
    if let Some(difference) = first_difference(&cut, &port.log) {
        return Class::Difference {
            index: difference.index,
            key: entry_key(difference.expected.as_ref().or(difference.actual.as_ref())),
            detail: difference.detail,
            expected: show(difference.expected.as_ref()),
            actual: show(difference.actual.as_ref()),
        };
    }
    let Some(stop) = &port.stop else {
        return Class::Agree {
            entries: port.log.entries.len(),
        };
    };
    let tail = unfinished_run(&port.log.entries, &expected.entries, true);
    let mut key = normalise(&stop.cause);
    if let Some(at) = panic_at.filter(|_| stop.cause.starts_with("the port panicked")) {
        let _ = write!(key, " @ {}", at.trim_start_matches("crates/"));
    }
    Class::PortStop {
        cause: stop.cause.clone(),
        key,
        step: stop.index,
        op: stop.op.to_owned(),
        agreed: port.log.entries.len() - tail,
    }
}

/// Return the name of a line of a file in the normal form, for the key of a difference: the first word of a line of a
/// transmit file, the entry name of a journal line, or the line of a comment. O(n) in the bytes of the line.
fn file_line_name(kind: &str, line: &str) -> String {
    let words: Vec<&str> = line.split_whitespace().collect();
    let name = match (kind, words.as_slice()) {
        (_, []) => "(empty line)",
        (_, [first, ..]) if first.starts_with('#') => "#",
        ("transmit", [first, ..]) => first,
        (_, [_, _, arrow, name, ..]) if *arrow == "->" => name,
        (_, [_, name, ..]) => name,
        (_, [only]) => only,
    };
    name.to_owned()
}

/// Return the class of a run after the comparison of its files: `class` if it is not [`Class::Agree`] or if the
/// record has no files, else a [`Class::Difference`] at the first line of the files of the port that is different
/// from the files `files` of the original in the normal form of [`crate::journal::file_normal_form`]. The comparison
/// is byte for byte in that form. The index of the difference is the number of entries of the log, because all
/// entries agree. O(n) in the bytes of the files.
#[must_use]
pub fn with_files(class: Class, files: Option<&[String]>, port_files: &[String]) -> Class {
    let (&Class::Agree { entries }, Some(files)) = (&class, files) else {
        return class;
    };
    let Some(difference) = crate::journal::first_file_difference(files, port_files) else {
        return class;
    };
    let key = if difference.line == 0 {
        "the number of the files".to_owned()
    } else {
        format!(
            "the {} file, line {}",
            difference.kind,
            file_line_name(difference.kind, &difference.expected)
        )
    };
    Class::Difference {
        index: entries,
        key,
        detail: format!(
            "the line {} of the file {} ({}) is different",
            difference.line, difference.file, difference.kind
        ),
        expected: difference.expected,
        actual: difference.actual,
    }
}

/// The number of entries at the end of the log of the port that are an unfinished run of identical entries: the same
/// rule as `unfinished_run` of `tests/port.rs`. The run is unfinished if the port stopped and the record goes on with
/// the same entry as the last entry of the port. O(k) for k entries in the run.
#[must_use]
pub fn unfinished_run(port: &[Entry], record: &[Entry], stopped: bool) -> usize {
    let Some(last) = port.last() else {
        return 0;
    };
    if !stopped || record.get(port.len()) != Some(last) {
        return 0;
    }
    port.iter().rev().take_while(|entry| *entry == last).count()
}

/// The words before a number that the normalised cause keeps: the number identifies a code path, not a node or a
/// value.
const KEPT_NUMBERS: [&str; 25] = [
    "slot", "slots", "type", "types", "task", "rule", "part", "section", "case", "branch", "form", "version", "code",
    "codes", "bit", "bits", "line", "lines", "state", "states", "kind", "mode", "flag", "flags", "status",
];

/// Return the normalised cause of a stop: the cause with each node id (`Id(3v0)`) and each number replaced by `#`. The
/// cause keeps each address (`0x5e6ac0`), each task name (`B.5`), each offset (`+312`), each number after a word of
/// `KEPT_NUMBERS`, and each number after "and", "or", "thru", or "to" that follows a kept number. O(n) in the
/// characters.
#[must_use]
pub fn normalise(cause: &str) -> String {
    let chars: Vec<char> = cause.chars().collect();
    let mut out = String::with_capacity(cause.len());
    let mut i = 0;
    // `true` if the cause kept the last number. Then a number after "and", "or", "thru", or "to" is kept too.
    let mut kept = false;
    while i < chars.len() {
        let c = chars[i];
        let previous = i.checked_sub(1).map(|k| chars[k]);
        let in_word = previous.is_some_and(|p| p.is_alphanumeric() || p == '_');
        if !in_word && c == '0' && chars.get(i + 1) == Some(&'x') {
            let end = (i + 2..chars.len())
                .find(|&k| !chars[k].is_ascii_hexdigit())
                .unwrap_or(chars.len());
            out.extend(&chars[i..end]);
            i = end;
        } else if c == 'I' && !in_word && chars[i..].starts_with(&['I', 'd', '(']) {
            let close = (i..chars.len()).find(|&k| chars[k] == ')').unwrap_or(chars.len() - 1);
            out.push_str("Id(#)");
            i = close + 1;
        } else if c.is_ascii_digit() && !in_word && !task_name(&chars, i) {
            let mut end = i;
            while end < chars.len() && chars[end].is_ascii_digit() {
                end += 1;
            }
            if end + 1 < chars.len() && chars[end] == '.' && chars[end + 1].is_ascii_digit() {
                end += 1;
                while end < chars.len() && chars[end].is_ascii_digit() {
                    end += 1;
                }
            }
            if end < chars.len() && matches!(chars[end], 'e' | 'E') {
                let digits = if matches!(chars.get(end + 1), Some('-' | '+')) {
                    end + 2
                } else {
                    end + 1
                };
                if chars.get(digits).is_some_and(char::is_ascii_digit) {
                    end = digits;
                    while end < chars.len() && chars[end].is_ascii_digit() {
                        end += 1;
                    }
                }
            }
            let word = out
                .trim_end()
                .rsplit(|w: char| !w.is_alphanumeric())
                .next()
                .unwrap_or("");
            kept = KEPT_NUMBERS.contains(&word)
                || out.ends_with('+')
                || (kept && matches!(word, "and" | "or" | "thru" | "to"));
            if kept {
                out.extend(&chars[i..end]);
            } else {
                out.push('#');
            }
            i = end;
        } else {
            out.push(c);
            i += 1;
        }
    }
    out
}

/// Return `true` if the digit at `i` is part of a task name, for example `B.5` or `K.3`: an uppercase letter and a
/// period before it.
fn task_name(chars: &[char], i: usize) -> bool {
    i >= 2 && chars[i - 1] == '.' && chars[i - 2].is_ascii_uppercase() && (i < 3 || !chars[i - 3].is_alphanumeric())
}

/// The smallest model of a group: the model with the fewest geometries, then the fewest steps.
#[derive(Clone, PartialEq, Eq, Debug, Serialize, Deserialize)]
pub struct Example {
    /// The name of the scenario
    pub name: String,
    /// The seed
    pub seed: u64,
    /// The size argument
    pub size: usize,
    /// The profile of the generator
    #[serde(default)]
    pub profile: GeneratorProfile,
    /// The behaviour of the host
    #[serde(default)]
    pub host: Host,
    /// The number of geometries
    pub geometries: usize,
    /// The number of steps
    pub steps: usize,
}

/// The outcomes with the same key.
#[derive(Clone, PartialEq, Eq, Debug, Serialize, Deserialize)]
pub struct Group {
    /// The key: the normalised cause of a stop, the entry of a difference, or the class and the reason of a failure
    pub key: String,
    /// The number of outcomes
    pub count: usize,
    /// The first seed with this key
    pub first_seed: u64,
    /// The smallest model with this key
    pub smallest: Example,
    /// The full cause, detail, or reason of the first outcome
    pub sample: String,
    /// The number of outcomes for each step name of a stop, or for each entry of the port of a difference
    pub ops: BTreeMap<String, usize>,
    /// The number of outcomes for each behaviour of the host
    #[serde(default)]
    pub hosts: BTreeMap<String, usize>,
}

/// The summary of the outcomes of a run of the driver.
#[derive(Clone, PartialEq, Debug, Default, Serialize, Deserialize)]
pub struct Summary {
    /// The number of outcomes
    pub models: usize,
    /// The number of outcomes of each class
    pub classes: BTreeMap<String, usize>,
    /// The stops of the port, by normalised cause
    pub stops: BTreeMap<String, Group>,
    /// The differences, by the kind and the name of the entry of the original
    pub differences: BTreeMap<String, Group>,
    /// The other classes, by class and reason
    pub failures: BTreeMap<String, Group>,
    /// For each style: the number of statuses from `D_OVER_DEFINED` to `D_NOT_SOLVED`, and of all statuses, in the
    /// logs of the original
    pub statuses: BTreeMap<String, [usize; 2]>,
    /// The number of models with each dimension type. The counts of the stops depend on this mix, which is the mix of
    /// the generator and not a measured mix of COMSOL
    pub types: BTreeMap<String, usize>,
    /// The sum and the maximum of the times of the original and of the port, in milliseconds
    pub millis: [[u64; 2]; 2],
    /// The number of outcomes of each class, for each behaviour of the host
    #[serde(default)]
    pub hosts: BTreeMap<String, BTreeMap<String, usize>>,
    /// Over the outcomes with a count of the entries of the original ([`Outcome::agreed_entries`]): the sum of the
    /// entries that the port gave before its first difference or its stop, and the sum of the entries of the original.
    /// Their quotient is the share of the log of the original that the port gives
    #[serde(default)]
    pub progress: [usize; 2],
}

/// Add an outcome to the group of `key` in `groups`. O(log n) in the groups.
fn add_to(groups: &mut BTreeMap<String, Group>, key: &str, op: &str, sample: &str, outcome: &Outcome) {
    let example = Example {
        name: outcome.name.clone(),
        seed: outcome.seed,
        size: outcome.size,
        profile: outcome.profile,
        host: outcome.host,
        geometries: outcome.geometries,
        steps: outcome.steps,
    };
    let group = groups.entry(key.to_owned()).or_insert_with(|| Group {
        key: key.to_owned(),
        count: 0,
        first_seed: outcome.seed,
        smallest: example.clone(),
        sample: sample.to_owned(),
        ops: BTreeMap::new(),
        hosts: BTreeMap::new(),
    });
    *group.hosts.entry(outcome.host.name().to_owned()).or_default() += 1;
    group.count += 1;
    group.first_seed = group.first_seed.min(outcome.seed);
    if (example.geometries, example.steps) < (group.smallest.geometries, group.smallest.steps) {
        group.smallest = example;
    }
    *group.ops.entry(op.to_owned()).or_default() += 1;
}

/// Return the groups in the sequence of their counts, the largest first. O(n log n) in the groups.
#[must_use]
pub fn ranked(groups: &BTreeMap<String, Group>) -> Vec<&Group> {
    let mut list: Vec<&Group> = groups.values().collect();
    list.sort_by(|a, b| b.count.cmp(&a.count).then_with(|| a.key.cmp(&b.key)));
    list
}

/// Return a text with no tab and no line break, for a cell of a TSV table.
fn cell(text: &str) -> String {
    text.replace(['\t', '\n', '\r'], " ")
}

impl Summary {
    /// Add an outcome. O(log n) in the groups.
    pub fn add(&mut self, outcome: &Outcome) {
        self.models += 1;
        *self.classes.entry(outcome.class.name().to_owned()).or_default() += 1;
        *self
            .hosts
            .entry(outcome.host.name().to_owned())
            .or_default()
            .entry(outcome.class.name().to_owned())
            .or_default() += 1;
        let statuses = self.statuses.entry(outcome.style.clone()).or_default();
        statuses[0] += outcome.statuses[0];
        statuses[1] += outcome.statuses[1];
        for name in &outcome.types {
            *self.types.entry(name.clone()).or_default() += 1;
        }
        for side in 0..2 {
            self.millis[0][side] += outcome.millis[side];
            self.millis[1][side] = self.millis[1][side].max(outcome.millis[side]);
        }
        if let Some(agreed) = outcome.agreed_entries() {
            self.progress[0] += agreed;
            self.progress[1] += outcome.original_entries;
        }
        match &outcome.class {
            Class::Agree { .. } => {}
            Class::PortStop { cause, key, op, .. } => add_to(&mut self.stops, key, op, cause, outcome),
            Class::Difference {
                key, detail, actual, ..
            } => {
                let port = actual.split('(').next().unwrap_or("").trim();
                add_to(&mut self.differences, key, port, detail, outcome);
            }
            Class::OriginalFailed { reason } | Class::PortFailed { reason } | Class::GeneratorError { reason } => {
                let key = format!("{} {}", outcome.class.name(), normalise(reason));
                add_to(&mut self.failures, &key, outcome.class.name(), reason, outcome);
            }
            Class::PortHang { seconds } => {
                let reason = format!("the port did not stop in {seconds} s");
                add_to(&mut self.failures, "port_hang", "port_hang", &reason, outcome);
            }
            Class::OriginalUb {
                function,
                reason,
                compared,
            } => {
                let key = format!("original_ub {function}");
                add_to(&mut self.failures, &key, compared, reason, outcome);
            }
        }
    }

    /// Return the summary as TSV text in sections: the classes, the progress ([`Self::progress`]), the classes of each
    /// behaviour of the host, the stops, the differences, the failures, the statuses of the original for each style,
    /// the share of the models with each dimension type, and the times. Each section starts with a line `# name` and a
    /// header line. The column `example` gives the file of the example scenario in the directory `examples`, and the
    /// last column `hosts` gives the count of a group for each behaviour. O(n log n) in the groups.
    #[must_use]
    pub fn table(&self) -> String {
        let mut text = String::new();
        let models = self.models.max(1);
        let _ = writeln!(text, "# classes\nclass\tcount\tshare");
        for (class, count) in &self.classes {
            let _ = writeln!(text, "{class}\t{count}\t{:.3}", *count as f64 / models as f64);
        }
        let _ = writeln!(
            text,
            "\n# progress\nagreed_entries\toriginal_entries\tshare\n{}\t{}\t{:.4}",
            self.progress[0],
            self.progress[1],
            self.progress[0] as f64 / self.progress[1].max(1) as f64
        );
        let _ = writeln!(text, "\n# classes by host\nhost\tclass\tcount\tshare");
        for (host, classes) in &self.hosts {
            let total = classes.values().sum::<usize>().max(1);
            for (class, count) in classes {
                let _ = writeln!(text, "{host}\t{class}\t{count}\t{:.3}", *count as f64 / total as f64);
            }
        }
        for (title, prefix, groups) in [
            ("stops", "stop", &self.stops),
            ("differences", "difference", &self.differences),
            ("failures", "failure", &self.failures),
        ] {
            let _ = writeln!(
                text,
                "\n# {title}\nrank\tcount\tkey\tfirst_seed\tseed\tsize\tgeometries\tsteps\tops\texample\tsample\thosts"
            );
            for (rank, group) in ranked(groups).into_iter().enumerate() {
                let join = |map: &BTreeMap<String, usize>| {
                    map.iter()
                        .map(|(name, n)| format!("{name}:{n}"))
                        .collect::<Vec<String>>()
                        .join(",")
                };
                let example = &group.smallest;
                let _ = writeln!(
                    text,
                    "{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{prefix}_{:03}.json\t{}\t{}",
                    rank + 1,
                    group.count,
                    cell(&group.key),
                    group.first_seed,
                    example.seed,
                    example.size,
                    example.geometries,
                    example.steps,
                    join(&group.ops),
                    rank + 1,
                    cell(&group.sample),
                    join(&group.hosts)
                );
            }
        }
        let _ = writeln!(text, "\n# statuses of the original\nstyle\tbad\tall\tshare");
        for (style, [bad, all]) in &self.statuses {
            let _ = writeln!(text, "{style}\t{bad}\t{all}\t{:.3}", *bad as f64 / (*all).max(1) as f64);
        }
        let _ = writeln!(text, "\n# dimension types of the models\ntype\tmodels\tshare");
        for (name, count) in &self.types {
            let _ = writeln!(text, "{name}\t{count}\t{:.3}", *count as f64 / models as f64);
        }
        let _ = writeln!(
            text,
            "\n# times in ms\nside\tsum\tmean\tmax\noriginal\t{}\t{:.1}\t{}\nport\t{}\t{:.1}\t{}",
            self.millis[0][0],
            self.millis[0][0] as f64 / models as f64,
            self.millis[1][0],
            self.millis[0][1],
            self.millis[0][1] as f64 / models as f64,
            self.millis[1][1]
        );
        text
    }

    /// Write `summary.tsv` (refer to [`Summary::table`]), `summary.json`, and the example scenario of the smallest
    /// model of each group into the directory `examples` of `dir`. An example of a scenario file has no seed, thus it
    /// gets no file. O(n) in the groups, plus the generation of the examples.
    ///
    /// # Errors
    ///
    /// If a file cannot be written.
    pub fn write(&self, dir: &Path) -> std::io::Result<()> {
        let examples = dir.join("examples");
        std::fs::create_dir_all(&examples)?;
        std::fs::write(dir.join("summary.tsv"), self.table())?;
        let json = serde_json::to_string_pretty(self).map_err(std::io::Error::other)?;
        std::fs::write(dir.join("summary.json"), json)?;
        for (prefix, groups) in [
            ("stop", &self.stops),
            ("difference", &self.differences),
            ("failure", &self.failures),
        ] {
            for (rank, group) in ranked(groups).into_iter().enumerate() {
                let example = &group.smallest;
                if example.size == 0 {
                    continue;
                }
                let variant = Variant {
                    profile: example.profile,
                    host: example.host,
                };
                let scenario = variant.scenario(example.seed, example.size);
                let text = serde_json::to_string_pretty(&scenario).map_err(std::io::Error::other)?;
                std::fs::write(examples.join(format!("{prefix}_{:03}.json", rank + 1)), text)?;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::generate::generate;
    use crate::port::Stop;

    /// Return a callback entry with no values.
    fn callback(name: &str) -> Entry {
        Entry::Callback {
            name: name.to_owned(),
            args: Vec::new(),
            out: Vec::new(),
            result: None,
        }
    }

    /// Return a log of entries.
    fn log(entries: Vec<Entry>) -> Log {
        Log {
            scenario: "t".to_owned(),
            library: "t".to_owned(),
            callbacks: Vec::new(),
            entries,
        }
    }

    /// Return a run of the port with a log and a stop.
    fn port(entries: Vec<Entry>, stop: Option<&str>) -> PortRun {
        PortRun {
            log: log(entries),
            stop: stop.map(|cause| Stop {
                index: 3,
                op: "re_evaluate",
                cause: cause.to_owned(),
            }),
            journals: Vec::new(),
        }
    }

    #[test]
    fn the_normalised_cause_keeps_the_addresses_and_removes_the_nodes_and_the_values() {
        assert_eq!(
            normalise("the port panicked: prepare_for_resolve (0x94c230) of the d node Id(12v0), which is not type 30"),
            "the port panicked: prepare_for_resolve (0x94c230) of the d node Id(#), which is not type 30"
        );
        assert_eq!(
            normalise("zero_triangle (0xa261c0) reads 2 nodes at 1.5e-3 and -0.25: task K.3, part t"),
            "zero_triangle (0xa261c0) reads # nodes at # and -#: task K.3, part t"
        );
        assert_eq!(
            normalise("slot 169 of g2 and pattern_2d"),
            "slot 169 of g2 and pattern_2d"
        );
    }

    #[test]
    fn an_unfinished_run_of_identical_entries_does_not_count() {
        let short = [callback("transform"), callback("abort_dcm"), callback("abort_dcm")];
        let long = [
            callback("transform"),
            callback("abort_dcm"),
            callback("abort_dcm"),
            callback("abort_dcm"),
        ];
        assert_eq!(unfinished_run(&short, &long, true), 2);
        assert_eq!(unfinished_run(&short, &long, false), 0);
        assert_eq!(unfinished_run(&short, &short, true), 0);
        assert_eq!(unfinished_run(&[], &long, true), 0);
    }

    #[test]
    fn the_classes_follow_the_rules_of_the_port_test() {
        let original = log(vec![
            callback("a"),
            callback("abort_dcm"),
            callback("abort_dcm"),
            callback("b"),
        ]);
        let all = port(original.entries.clone(), None);
        assert_eq!(classify(&original, &all, None), Class::Agree { entries: 4 });
        let stopped = port(
            vec![callback("a"), callback("abort_dcm")],
            Some("the port panicked: f (0x10) at 3"),
        );
        let Class::PortStop { key, agreed, step, .. } = classify(&original, &stopped, Some("crates/x.rs:7")) else {
            panic!("not a stop");
        };
        assert_eq!(
            (key.as_str(), agreed, step),
            ("the port panicked: f (0x10) at # @ x.rs:7", 1, 3)
        );
        let different = port(vec![callback("a"), callback("c")], Some("cause"));
        let Class::Difference { index, key, .. } = classify(&original, &different, None) else {
            panic!("not a difference");
        };
        assert_eq!((index, key.as_str()), (1, "callback abort_dcm"));
        let short = port(vec![callback("a")], None);
        assert!(matches!(
            classify(&original, &short, None),
            Class::Difference { index: 1, .. }
        ));
    }

    #[test]
    fn a_listed_original_ub_model_gets_its_own_class() {
        let difference = Class::Difference {
            index: 3604,
            key: "return DCM_enquire_transform_from_initial2".to_owned(),
            detail: "result: expected 288, actual 0".to_owned(),
            expected: String::new(),
            actual: String::new(),
        };
        let ub = difference.clone().with_original_ub(GeneratorProfile::Wide, 7804);
        let Class::OriginalUb { function, compared, .. } = &ub else {
            panic!("not original_ub: {ub:?}");
        };
        assert_eq!(
            (function.as_str(), compared.as_str(), ub.name()),
            ("DCM2_geometry::inverted (0x6637f0)", "difference", "original_ub")
        );
        let agree = Class::Agree { entries: 9 }.with_original_ub(GeneratorProfile::Wide, 7804);
        assert!(matches!(&agree, Class::OriginalUb { compared, .. } if compared == "agree"));
        // Only the listed pair: the same seed in a different profile, and a different seed, keep their class.
        assert_eq!(
            difference.clone().with_original_ub(GeneratorProfile::Cad, 7804),
            difference
        );
        assert_eq!(
            difference.clone().with_original_ub(GeneratorProfile::Wide, 7805),
            difference
        );
        let stop = Class::PortStop {
            cause: "c".to_owned(),
            key: "c".to_owned(),
            step: 1,
            op: "re_evaluate".to_owned(),
            agreed: 5,
        };
        assert_eq!(stop.clone().with_original_ub(GeneratorProfile::Wide, 7804), stop);
        let mut outcome = Outcome::for_scenario(&generate(1, 4), ub);
        outcome.original_entries = 4000;
        assert_eq!(outcome.agreed_entries(), None);
        let mut summary = Summary::default();
        summary.add(&outcome);
        assert_eq!(summary.classes["original_ub"], 1);
        assert_eq!(
            summary.failures["original_ub DCM2_geometry::inverted (0x6637f0)"].ops["difference"],
            1
        );
    }

    #[test]
    fn an_agreement_must_also_give_the_files_of_the_original() {
        let agree = Class::Agree { entries: 7 };
        let header = "# DCM debug transmit file. Copyright 2025 Siemens. \n";
        let original = [format!("{header}DCM_LABEL  %0x7000 \nFVALUE 0 0 \n")];
        let same = [format!("{header}DCM_LABEL  %0x9000 \nFVALUE 0 0 \n")];
        let other = [format!("{header}DCM_LABEL  %0x9000 \nFVALUE 0 1 \n")];
        assert_eq!(with_files(agree.clone(), Some(&original), &same), agree);
        assert_eq!(with_files(agree.clone(), None, &other), agree, "a record with no files");
        let Class::Difference {
            index, key, expected, ..
        } = with_files(agree, Some(&original), &other)
        else {
            panic!("a difference")
        };
        assert_eq!((index, key.as_str()), (7, "the transmit file, line FVALUE"));
        assert_eq!(expected, "FVALUE 0 0 ");
        let journal = ["0 %0x10 -> DCM_add_g ( %0xdc00010 ) : %0x20 (0.1)\n".to_owned()];
        let Class::Difference { key, .. } = with_files(Class::Agree { entries: 1 }, Some(&journal), &[]) else {
            panic!("a difference")
        };
        assert_eq!(key, "the number of the files");
        let stop = Class::PortStop {
            cause: String::new(),
            key: String::new(),
            step: 0,
            op: String::new(),
            agreed: 0,
        };
        assert_eq!(
            with_files(stop.clone(), Some(&journal), &[]),
            stop,
            "a stop stays a stop"
        );
        assert_eq!(
            file_line_name("journal", "3 %P0 -> DCM_add_g ( %0xdc00010 )"),
            "DCM_add_g"
        );
        assert_eq!(
            file_line_name("journal", "    4 DCM_point_point ( %OUT )"),
            "DCM_point_point"
        );
    }

    #[test]
    fn the_statuses_count_after_the_first_solve() {
        let ret = |name: &str, status: i64| Entry::Return {
            name: name.to_owned(),
            out: Vec::new(),
            result: Some(Value::Int(status)),
        };
        let entries = vec![
            ret("DCM_status_d", 0),
            ret("DCM_re_evaluate", 0),
            ret("DCM_status_d", 11),
            ret("DCM_status_r", 3),
            ret("DCM_status_g", 3),
        ];
        assert_eq!(statuses(&log(entries)), [1, 2]);
    }

    #[test]
    fn only_an_error_of_a_step_is_an_error_of_the_generator() {
        let error = |context: &str, text: &str| Entry::Error {
            context: context.to_owned(),
            text: text.to_owned(),
        };
        let callback = log(vec![error(
            "line_direction",
            "app#2 is a Circle, and line_direction does not apply",
        )]);
        assert_eq!(step_error(&callback), None);
        let step = log(vec![
            callback.entries[0].clone(),
            error(
                "status",
                "the node 7 is not in the system. The runner does not do the step",
            ),
        ]);
        assert!(step_error(&step).is_some_and(|text| text.contains("node 7")));
    }

    #[test]
    fn the_progress_counts_the_entries_before_the_first_difference_or_stop() {
        let with = |class: Class, entries: usize| {
            let mut outcome = Outcome::without_run(1, 12, class);
            outcome.original_entries = entries;
            outcome
        };
        let stop = Class::PortStop {
            cause: "c".to_owned(),
            key: "c".to_owned(),
            step: 1,
            op: "re_evaluate".to_owned(),
            agreed: 4,
        };
        let difference = Class::Difference {
            index: 6,
            key: "k".to_owned(),
            detail: String::new(),
            expected: String::new(),
            actual: String::new(),
        };
        let outcomes = [
            with(Class::Agree { entries: 10 }, 10),
            with(stop, 20),
            with(difference, 30),
            with(Class::PortHang { seconds: 1 }, 40),
            with(Class::Agree { entries: 5 }, 0),
        ];
        let agreed: Vec<Option<usize>> = outcomes.iter().map(Outcome::agreed_entries).collect();
        assert_eq!(agreed, [Some(10), Some(4), Some(6), None, None]);
        let mut summary = Summary::default();
        for outcome in &outcomes {
            summary.add(outcome);
        }
        assert_eq!(summary.progress, [20, 60]);
        assert!(
            summary
                .table()
                .contains("\n# progress\nagreed_entries\toriginal_entries\tshare\n20\t60\t0.3333\n")
        );
    }

    #[test]
    fn the_summary_ranks_the_causes_and_keeps_the_smallest_model() {
        let mut summary = Summary::default();
        let stop = |key: &str| Class::PortStop {
            cause: format!("{key} 1"),
            key: key.to_owned(),
            step: 1,
            op: "re_evaluate".to_owned(),
            agreed: 9,
        };
        for (seed, class) in [
            (5, stop("a")),
            (2, stop("b")),
            (9, stop("b")),
            (4, Class::Agree { entries: 3 }),
            (6, Class::PortHang { seconds: 9 }),
        ] {
            summary.add(&Outcome::without_run(seed, 12, class));
        }
        let ranks = ranked(&summary.stops);
        assert_eq!(
            (ranks[0].key.as_str(), ranks[0].count, ranks[0].first_seed),
            ("b", 2, 2)
        );
        let smallest = [generate(2, 12), generate(9, 12)]
            .into_iter()
            .map(|s| (s.geometry.len(), s.steps.len()))
            .min()
            .unwrap();
        assert_eq!((ranks[0].smallest.geometries, ranks[0].smallest.steps), smallest);
        assert_eq!(summary.classes["port_stop"], 3);
        assert_eq!(summary.failures["port_hang"].count, 1);
        let with_distance = [5, 2, 9, 4, 6]
            .into_iter()
            .filter(|seed| types(&generate(*seed, 12)).iter().any(|t| t == "DCM_DISTANCE"))
            .count();
        assert_eq!(summary.types.get("DCM_DISTANCE").copied().unwrap_or(0), with_distance);
        let table = summary.table();
        assert!(table.contains("# dimension types of the models"), "{table}");
        assert!(table.contains("1\t2\tb\t2\t"), "{table}");
        assert!(table.contains("stop_002.json"), "{table}");
        assert!(table.contains("port_hang"), "{table}");
        assert!(
            table.contains("# classes by host\nhost\tclass\tcount\tshare\nbase\tagree\t1\t0.200\n"),
            "{table}"
        );
        assert_eq!(summary.hosts["base"].values().sum::<usize>(), 5);
        assert_eq!(ranks[0].hosts["base"], 2);
        let variant = Variant {
            profile: GeneratorProfile::Cad,
            host: Host::InversionOn,
        };
        let outcome = Outcome::without_run_with(variant, 7, 12, Class::PortHang { seconds: 1 });
        assert_eq!((outcome.profile, outcome.host), (variant.profile, variant.host));
        assert!(outcome.name.starts_with("cad_7_12") && outcome.name.ends_with("_inversion_on"));
        summary.add(&outcome);
        assert_eq!(summary.hosts["inversion_on"]["port_hang"], 1);
        let back: Outcome = serde_json::from_str(&serde_json::to_string(&outcome).unwrap()).unwrap();
        assert_eq!(back, outcome);
    }

    #[test]
    fn a_child_with_no_outcome_gets_its_class_from_the_mark_and_the_exit() {
        assert_eq!(child_class(None, true, 9, ""), Class::PortHang { seconds: 9 });
        let Class::OriginalFailed { reason } = child_class(None, false, 9, "") else {
            panic!("not a failure of the original");
        };
        assert!(reason.contains("did not stop in 9 s"), "{reason}");
        let Class::PortFailed { reason } = child_class(Some("signal: 6"), true, 9, "stack\noverflow") else {
            panic!("not a failure of the port");
        };
        assert!(reason.ends_with("signal: 6: stack | overflow"), "{reason}");
        assert!(matches!(
            child_class(Some("exit status: 1"), false, 9, ""),
            Class::OriginalFailed { .. }
        ));
    }

    /// The driver core on three seeds: each run gives an outcome, and the summary gives its files.
    #[test]
    fn a_small_run_gives_a_summary() {
        let dir = std::env::temp_dir().join(format!("dcm-oracle-generate-{}", std::process::id()));
        let mut summary = Summary::default();
        let variants = [
            Variant::default(),
            Variant {
                profile: GeneratorProfile::Cad,
                host: Host::Base,
            },
            Variant {
                profile: GeneratorProfile::Cad,
                host: Host::ZeroRadiusOn,
            },
        ];
        for (seed, variant) in [0, 1, 2].into_iter().zip(variants) {
            let mut marked = false;
            match run_seed_with(variant, seed, 6, || marked = true) {
                Ok(outcome) => {
                    assert!(marked, "the run of the original gave the mark");
                    assert_eq!(
                        (outcome.seed, outcome.size, outcome.profile, outcome.host),
                        (seed, 6, variant.profile, variant.host)
                    );
                    assert!(!matches!(outcome.class, Class::GeneratorError { .. }), "{outcome:?}");
                    summary.add(&outcome);
                }
                Err(error) => {
                    eprintln!("the test stops with no error: {error}");
                    return;
                }
            }
        }
        let written = summary.write(&dir);
        let table = std::fs::read_to_string(dir.join("summary.tsv"));
        let examples: Vec<String> = std::fs::read_dir(dir.join("examples"))
            .into_iter()
            .flatten()
            .flatten()
            .filter_map(|entry| std::fs::read_to_string(entry.path()).ok())
            .collect();
        let _ = std::fs::remove_dir_all(&dir);
        written.expect("write the summary");
        assert_eq!(summary.models, 3);
        assert_eq!(summary.classes.values().sum::<usize>(), 3);
        for group in summary.stops.values().chain(summary.differences.values()) {
            let start = match group.smallest.profile {
                GeneratorProfile::Comsol => "gen",
                GeneratorProfile::Cad => "cad",
                GeneratorProfile::Wide => "wide",
                GeneratorProfile::Api => "api",
                GeneratorProfile::Stubs => "stubs",
                GeneratorProfile::Ineq => "ineq",
                GeneratorProfile::Feat => "feat",
                GeneratorProfile::Pgm => "pgm",
                GeneratorProfile::Matrix => "matrix",
            };
            let prefix = format!("\"name\": \"{start}_{}_", group.smallest.seed);
            assert!(
                examples.iter().any(|text| text.contains(&prefix)),
                "no example of {prefix}"
            );
        }
        assert!(table.expect("read the summary").starts_with("# classes"));
        let groups = summary.stops.len() + summary.differences.len() + summary.failures.len();
        assert_eq!(examples.len(), groups);
    }
}
