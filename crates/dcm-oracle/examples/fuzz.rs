//! The differential driver of the model generator (task T.2): play generated models on the original and on the port,
//! class each result, and rank the places where the port stops.
//!
//! Usage:
//!
//! ```text
//! fuzz [--seeds A..B] [--size N] [--profile P] [--hosts H,...] [--jobs J] [--out DIR] [--timeout SECONDS] [--results]
//! fuzz --files SCENARIO.json... [--jobs J] [--out DIR] [--timeout SECONDS] [--results]
//! fuzz --exact [--seeds A..B] [--size N] [--profile P] [--jobs J] [--timeout SECONDS]
//! fuzz --print SEED [--size N] [--profile P] [--host H]
//! fuzz --write [--seeds A..B] [--size N] [--profile P] [--out DIR]
//! fuzz --print-exact SEED [--size N] [--profile P]
//! fuzz --record [--seeds A..B] [--size N] [--profile P] [--hosts H,...] [--jobs J] [--out DIR] [--timeout SECONDS]
//! fuzz --record --check CASES.jsonl [--jobs J] [--out DIR] [--timeout SECONDS]
//! fuzz --check CASES.jsonl [--jobs J] [--out DIR] [--timeout SECONDS] [--results]
//! fuzz --cpp [--seeds A..B] [--size N] [--profile P] [--jobs J] [--out DIR] [--timeout SECONDS]
//! ```
//!
//! `--cpp` plays each generated model on the original two times: through the C functions, and through the C++ methods
//! of `dimension_system` (`DcmApi::load_cpp` with `Runner::cpp_calls`). It writes `cpp.jsonl` into the output directory,
//! one line for each model with the first difference of the two logs, and prints the number of models that agree.
//!
//! `--record` plays each generated model on the original only, and writes `cases.jsonl` into the output directory: one
//! [`Case`] on each line, with the scenario, the log of the original, and the text of its journal files and debug
//! transmit files. The lines come in the sequence in which the children stop. A model on which the original fails gives
//! no line. With `--check CASES.jsonl` (or `-`), the record mode records the scenario of each case of the file again,
//! thus a file of cases with no files gets them, and the scenarios do not change.
//!
//! `--check` plays the cases of a file (or of the standard input stream for `-`) on the port only, and classes each
//! result against the recorded log, with the same rules and the same outputs as the differential mode. Thus a machine
//! with no original library can measure the port. A case with recorded files also compares the files of the port with
//! them. A case of an earlier record has no files, and the check of its files does not occur.
//!
//! `--print` writes the generated scenario of one seed as JSON, and `--print-exact` its exact variant. `--write`
//! writes the generated scenario of each seed (with the base behaviour of the host) into the output directory, as the
//! file `NAME.json` with the name of the scenario. Thus a tool that reads scenario files (for example
//! `cargo xtask coverage`) can play them.
//!
//! `--profile` selects the profile of the generator: `comsol` (the default), `cad`, `wide`, `api`, `stubs`, `ineq`,
//! `feat`, or `pgm` (refer to `dcm_oracle::generate::GeneratorProfile`).
//!
//! `--hosts` gives the behaviours of the host as a list with commas, or `all` (refer to
//! `dcm_oracle::generate::host::Host`). The driver plays each model with each behaviour that changes a scenario of
//! the profile, and the summary gives the classes of each behaviour. The default is `base`.
//!
//! The defaults are the seeds `0..100`, the size 30, 16 jobs, the directory `/tmp/dcmgen`, and 60 seconds. The driver
//! starts itself for each model as a child process with `--one SEED --size N --profile P --host H` (or
//! `--file PATH`), with the time limit.
//! The child plays the model on the original and on the port, writes `original done` after the run of the original, and
//! writes `outcome JSON` at the end. The original can crash or hang, thus a child that stops with no outcome or reaches
//! the time limit gives the class `original_failed` before the mark, and `port_failed` or `port_hang` after it.
//!
//! The driver writes `summary.tsv`, `summary.json`, and the scenario of the smallest model of each cause into `examples`
//! (refer to `dcm_oracle::generate::run::Summary::write`). With `--results`, it also writes `results.jsonl`: one
//! outcome on each line, approximately 600 bytes for each model.
//!
//! `--files` plays scenario files, for example `scenarios/*.json`, to check the driver on known results: a scenario that
//! the port tests pass must not give the class `difference`.
//!
//! `--exact` checks the conventions of the generator on the original only: it plays the exact variant of each model
//! (`dcm_oracle::generate::generate_exact_with`), with a snapshot before the first solve and after each solve. All
//! constraints and dimensions of such a model are satisfied, thus a geometry that moves in a solve shows a convention
//! of a dimension type that the generator gives incorrectly. The driver writes, for each dimension type, the number of
//! models and the number of models with a move.

use std::collections::BTreeMap;
use std::fs::File;
use std::io::{BufRead, BufReader, BufWriter, Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, ExitCode, ExitStatus, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use dcm_oracle::generate::host::Host;
use dcm_oracle::generate::run::{
    Case, Class, Outcome, Summary, Variant, child_class, install_panic_hook, ranked, run_scenario, run_seed_with,
};
use dcm_oracle::generate::{GeneratorProfile, generate, generate_exact_with};
use dcm_oracle::log::Entry;
use dcm_oracle::scenario::{EnumValue, Step};
use dcm_oracle::{DcmApi, Runner, Scenario, acquire, first_difference};

/// The mark that a child writes after the run of the original.
const ORIGINAL_DONE: &str = "original done";

/// The prefix of the line of the outcome of a child.
const OUTCOME: &str = "outcome ";

/// The prefix of the line of the result of a child in the exact mode.
const EXACT: &str = "exact ";

/// The prefix of the line of a recorded case of a child in the record mode.
const RECORD: &str = "record ";

/// The prefix of the line of the result of a child in the C++ mode.
const CPP: &str = "cpp ";

/// The number of characters of the standard error stream of a child that an outcome keeps.
const STDERR_TAIL: usize = 600;

/// The arguments of the driver.
#[derive(Debug)]
struct Arguments {
    /// The first seed and the end of the seeds, not included
    seeds: (u64, u64),
    /// The size of the models
    size: usize,
    /// The profile of the generator
    profile: GeneratorProfile,
    /// The behaviours of the host
    hosts: Vec<Host>,
    /// The number of child processes at the same time
    jobs: usize,
    /// The output directory
    out: PathBuf,
    /// The time limit of a child
    timeout: Duration,
    /// The scenario files of `--files`
    files: Vec<PathBuf>,
    /// The exact mode
    exact: bool,
    /// Write `results.jsonl`
    results: bool,
    /// The record mode
    record: bool,
    /// The file of cases of the check mode, or `-` for the standard input stream
    check: Option<PathBuf>,
    /// The C++ mode: the C path and the C++ path of the original
    cpp: bool,
    /// The write mode: write the scenarios of the seeds into the output directory
    write: bool,
}

/// Return the value after an option, or an error.
fn value<'a>(arguments: &'a [String], index: usize, option: &str) -> Result<&'a str, String> {
    arguments
        .get(index + 1)
        .map(String::as_str)
        .ok_or_else(|| format!("the option {option} needs a value"))
}

/// Return a number from a text, or an error that names the option.
fn number<T: std::str::FromStr>(text: &str, option: &str) -> Result<T, String> {
    text.parse()
        .map_err(|_| format!("the value {text:?} of {option} is not a correct number"))
}

/// Return the profile of the generator of a name, or an error that gives the names.
fn profile(text: &str) -> Result<GeneratorProfile, String> {
    GeneratorProfile::parse(text).ok_or_else(|| {
        let names: Vec<&str> = GeneratorProfile::ALL.iter().map(|p| p.name()).collect();
        format!("the profile {text:?} is not known. Use one of: {}", names.join(", "))
    })
}

/// Return the behaviour of the host of a name, or an error that gives the names.
fn host(text: &str) -> Result<Host, String> {
    Host::parse(text).ok_or_else(|| {
        let names: Vec<&str> = Host::ALL.iter().map(|h| h.name()).collect();
        format!("the host {text:?} is not known. Use one of: {}", names.join(", "))
    })
}

/// Return the value after the option `option` in the arguments of a child, or `None`. O(n) in the arguments.
fn option_value<'a>(arguments: &'a [String], option: &str) -> Option<&'a str> {
    arguments
        .iter()
        .position(|a| a == option)
        .and_then(|i| arguments.get(i + 1))
        .map(String::as_str)
}

/// Read the arguments of the parent process. O(n) in the arguments.
fn parse(arguments: &[String]) -> Result<Arguments, String> {
    let mut parsed = Arguments {
        seeds: (0, 100),
        size: 30,
        profile: GeneratorProfile::Comsol,
        hosts: vec![Host::Base],
        jobs: 16,
        out: PathBuf::from("/tmp/dcmgen"),
        timeout: Duration::from_secs(60),
        files: Vec::new(),
        exact: false,
        results: false,
        record: false,
        check: None,
        cpp: false,
        write: false,
    };
    let mut index = 0;
    while index < arguments.len() {
        let option = arguments[index].as_str();
        match option {
            "--seeds" => {
                let text = value(arguments, index, option)?;
                let (a, b) = text
                    .split_once("..")
                    .ok_or_else(|| format!("give the seeds as A..B, not {text:?}"))?;
                parsed.seeds = (number(a, option)?, number(b, option)?);
                index += 1;
            }
            "--size" => {
                parsed.size = number(value(arguments, index, option)?, option)?;
                index += 1;
            }
            "--profile" => {
                parsed.profile = profile(value(arguments, index, option)?)?;
                index += 1;
            }
            "--hosts" => {
                let text = value(arguments, index, option)?;
                parsed.hosts = if text == "all" {
                    Host::ALL.to_vec()
                } else {
                    text.split(',').map(host).collect::<Result<_, _>>()?
                };
                index += 1;
            }
            "--jobs" => {
                parsed.jobs = number::<usize>(value(arguments, index, option)?, option)?.max(1);
                index += 1;
            }
            "--out" => {
                parsed.out = PathBuf::from(value(arguments, index, option)?);
                index += 1;
            }
            "--timeout" => {
                parsed.timeout = Duration::from_secs(number(value(arguments, index, option)?, option)?);
                index += 1;
            }
            "--exact" => parsed.exact = true,
            "--results" => parsed.results = true,
            "--record" => parsed.record = true,
            "--cpp" => parsed.cpp = true,
            "--write" => parsed.write = true,
            "--check" => {
                parsed.check = Some(PathBuf::from(value(arguments, index, option)?));
                index += 1;
            }
            "--files" => {
                while let Some(path) = arguments.get(index + 1).filter(|a| !a.starts_with("--")) {
                    parsed.files.push(PathBuf::from(path));
                    index += 1;
                }
            }
            other => return Err(format!("the option {other:?} is not known")),
        }
        index += 1;
    }
    Ok(parsed)
}

/// One model for a child process.
#[derive(Clone, Debug)]
enum Job {
    /// A generated model with a behaviour of the host
    Seed(u64, Host),
    /// A scenario file
    File(PathBuf),
    /// A recorded case: one line of a file of cases
    Case(String),
}

/// A child process that runs.
struct Running {
    /// The model
    job: Job,
    /// The process
    child: Child,
    /// The start time
    start: Instant,
    /// Set when the child wrote [`ORIGINAL_DONE`]
    original_done: Arc<AtomicBool>,
    /// The result line of the child, without its prefix
    result: Arc<Mutex<Option<String>>>,
    /// The reader of the standard output stream
    stdout: JoinHandle<()>,
    /// The reader of the standard error stream, which gives the last characters
    stderr: JoinHandle<String>,
}

/// Start a child process for a job.
fn spawn(job: Job, arguments: &Arguments) -> std::io::Result<Running> {
    let mut command = Command::new(std::env::current_exe()?);
    match &job {
        Job::Seed(seed, host) => {
            let mode = match (arguments.exact, arguments.record, arguments.cpp) {
                (true, ..) => "--exact-one",
                (false, true, _) => "--record-one",
                (false, false, true) => "--cpp-one",
                (false, false, false) => "--one",
            };
            command.args([mode, &seed.to_string(), "--size", &arguments.size.to_string()]);
            command.args(["--profile", arguments.profile.name(), "--host", host.name()]);
        }
        Job::File(path) => {
            command.arg("--file").arg(path);
        }
        Job::Case(_) if arguments.record => {
            command.arg("--record-again-one");
        }
        Job::Case(_) => {
            command.arg("--check-one");
        }
    }
    let input = if matches!(job, Job::Case(_)) {
        Stdio::piped()
    } else {
        Stdio::null()
    };
    let mut child = command
        .stdin(input)
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()?;
    if let (Job::Case(text), Some(mut stdin)) = (&job, child.stdin.take()) {
        // The child reads all of its input before it writes. A child that stops before it reads all of the input
        // closes the pipe, and its exit status gives the class.
        let _ = stdin.write_all(text.as_bytes());
    }
    let original_done = Arc::new(AtomicBool::new(false));
    let result = Arc::new(Mutex::new(None));
    let stdout = child
        .stdout
        .take()
        .ok_or_else(|| std::io::Error::other("the child has no standard output stream"))?;
    let stderr = child
        .stderr
        .take()
        .ok_or_else(|| std::io::Error::other("the child has no standard error stream"))?;
    let (done, line_result) = (Arc::clone(&original_done), Arc::clone(&result));
    let stdout = std::thread::spawn(move || {
        for line in BufReader::new(stdout).lines().map_while(Result::ok) {
            if line == ORIGINAL_DONE {
                done.store(true, Ordering::SeqCst);
            } else if let Some(text) = [OUTCOME, EXACT, RECORD, CPP]
                .iter()
                .find_map(|prefix| line.strip_prefix(prefix))
            {
                *line_result.lock().unwrap_or_else(PoisonError::into_inner) = Some(text.to_owned());
            }
        }
    });
    let stderr = std::thread::spawn(move || {
        let mut text = String::new();
        let _ = BufReader::new(stderr).read_to_string(&mut text);
        let skip = text.chars().count().saturating_sub(STDERR_TAIL);
        text.chars().skip(skip).collect()
    });
    Ok(Running {
        job,
        child,
        start: Instant::now(),
        original_done,
        result,
        stdout,
        stderr,
    })
}

/// Return the outcome of a job with a class that the driver gives.
fn driver_outcome(job: &Job, arguments: &Arguments, class: Class) -> Outcome {
    match job {
        Job::Seed(seed, host) => {
            let variant = Variant {
                profile: arguments.profile,
                host: *host,
            };
            Outcome::without_run_with(variant, *seed, arguments.size, class)
        }
        Job::File(path) => match Scenario::read(path) {
            Ok(scenario) => Outcome::for_scenario(&scenario, class),
            Err(_) => Outcome::for_scenario(&generate(0, 3), class),
        },
        Job::Case(text) => match serde_json::from_str::<Case>(text) {
            Ok(case) => case.outcome(class),
            Err(_) => Outcome::for_scenario(&generate(0, 3), class),
        },
    }
}

/// Wait for the readers of a child that stopped, and give its result: the result line, or the class of a child with no
/// result. `status` is `None` if the child reached the time limit.
fn finish(running: Running, status: Option<ExitStatus>, arguments: &Arguments) -> Result<String, Box<Outcome>> {
    let _ = running.stdout.join();
    let stderr = running.stderr.join().unwrap_or_default();
    if let Some(text) = running.result.lock().unwrap_or_else(PoisonError::into_inner).take() {
        return Ok(text);
    }
    let done = running.original_done.load(Ordering::SeqCst);
    let exit = status.map(|status| status.to_string());
    let class = child_class(exit.as_deref(), done, arguments.timeout.as_secs(), &stderr);
    Err(Box::new(driver_outcome(&running.job, arguments, class)))
}

/// Run the jobs in child processes, `arguments.jobs` at the same time, and call `done` with the result of each job.
/// O(n) in the jobs, plus the runs.
fn run_jobs(
    jobs: impl IntoIterator<Item = Job>,
    arguments: &Arguments,
    mut done: impl FnMut(&Job, Result<String, Box<Outcome>>),
) -> std::io::Result<()> {
    let mut pending = jobs.into_iter();
    let mut running: Vec<Running> = Vec::new();
    loop {
        while running.len() < arguments.jobs {
            let Some(job) = pending.next() else { break };
            running.push(spawn(job, arguments)?);
        }
        if running.is_empty() {
            return Ok(());
        }
        let mut index = 0;
        while index < running.len() {
            let status = running[index].child.try_wait()?;
            if let Some(status) = status {
                let item = running.swap_remove(index);
                let job = item.job.clone();
                done(&job, finish(item, Some(status), arguments));
            } else if running[index].start.elapsed() > arguments.timeout {
                let mut item = running.swap_remove(index);
                let _ = item.child.kill();
                let _ = item.child.wait();
                let job = item.job.clone();
                done(&job, finish(item, None, arguments));
            } else {
                index += 1;
            }
        }
        std::thread::sleep(Duration::from_millis(5));
    }
}

/// Return the jobs of the seeds: each seed with each behaviour of the host that changes a scenario of the profile, or
/// with the base behaviour only. O(s·h) for s seeds and h behaviours.
fn seed_jobs(arguments: &Arguments) -> Vec<Job> {
    let application = arguments.profile.application();
    let hosts: Vec<Host> = arguments
        .hosts
        .iter()
        .copied()
        .filter(|host| host.applies_to(application))
        .collect();
    (arguments.seeds.0..arguments.seeds.1)
        .flat_map(|seed| hosts.iter().map(move |host| Job::Seed(seed, *host)))
        .collect()
}

/// The parent process of the differential mode and of the check mode: run the jobs, write the results, and print the
/// summary. `total` is the number of jobs, or `None` if it is not known before the end.
fn differential(
    arguments: &Arguments,
    jobs: impl IntoIterator<Item = Job>,
    total: Option<usize>,
) -> Result<(), String> {
    std::fs::create_dir_all(&arguments.out).map_err(|e| format!("cannot make {}: {e}", arguments.out.display()))?;
    let path = arguments.out.join("results.jsonl");
    let mut results = if arguments.results {
        Some(std::fs::File::create(&path).map_err(|e| format!("cannot make {}: {e}", path.display()))?)
    } else {
        None
    };
    let mut summary = Summary::default();
    let start = Instant::now();
    let mut problem = None;
    let every = total.map_or(500, |total| (total / 20).max(100));
    run_jobs(jobs, arguments, |job, result| {
        let outcome = result.and_then(|text| {
            serde_json::from_str::<Outcome>(&text).map_err(|error| {
                let reason = format!("the outcome of the child is not correct JSON: {error}");
                Box::new(driver_outcome(job, arguments, Class::PortFailed { reason }))
            })
        });
        let outcome = outcome.unwrap_or_else(|outcome| *outcome);
        summary.add(&outcome);
        if let Some(file) = results.as_mut() {
            let written = serde_json::to_string(&outcome)
                .map_err(|error| format!("cannot write an outcome as JSON: {error}"))
                .and_then(|line| {
                    writeln!(file, "{line}").map_err(|error| format!("cannot write {}: {error}", path.display()))
                });
            if let Err(error) = written {
                problem.get_or_insert(error);
            }
        }
        if summary.models % every == 0 || Some(summary.models) == total {
            let of = total.map_or_else(String::new, |total| format!(" of {total}"));
            eprintln!(
                "{}{of} models in {:.0} s: {:?}",
                summary.models,
                start.elapsed().as_secs_f64(),
                summary.classes
            );
        }
    })
    .map_err(|error| format!("cannot run a child process: {error}"))?;
    if let Some(problem) = problem {
        return Err(problem);
    }
    summary
        .write(&arguments.out)
        .map_err(|error| format!("cannot write the summary into {}: {error}", arguments.out.display()))?;
    println!("{} models in {:.0} s", summary.models, start.elapsed().as_secs_f64());
    println!("classes: {:?}", summary.classes);
    if summary.hosts.len() > 1 {
        for (name, classes) in &summary.hosts {
            println!("  host {name}: {classes:?}");
        }
    }
    for (title, groups, top) in [
        ("stops", &summary.stops, 20),
        ("differences", &summary.differences, 10),
        ("failures", &summary.failures, 10),
    ] {
        println!("{title}: {} keys", groups.len());
        for group in ranked(groups).into_iter().take(top) {
            println!(
                "  {:5}  {}  (seed {}, size {}, {} geometries)",
                group.count, group.key, group.smallest.seed, group.smallest.size, group.smallest.geometries
            );
        }
    }
    println!("the summary is in {}", arguments.out.join("summary.tsv").display());
    Ok(())
}

/// The parent process of the record mode: play each generated model on the original in a child process, and write each
/// recorded case into `cases.jsonl` of the output directory. With `--check CASES`, the jobs are the cases of the file,
/// and each child records the scenario of its case again (refer to `Case::record_again`). O(n) in the models, plus the
/// runs.
fn record(arguments: &Arguments) -> Result<(), String> {
    let Some(cases) = &arguments.check else {
        let jobs = seed_jobs(arguments);
        let total = jobs.len();
        return record_jobs(arguments, jobs, Some(total));
    };
    let reader = case_reader(cases)?;
    let mut error = None;
    let jobs = reader
        .lines()
        .map_while(|line| line.map_err(|e| error = Some(e)).ok())
        .filter(|line| !line.trim().is_empty())
        .map(Job::Case);
    record_jobs(arguments, jobs, None)?;
    match error {
        Some(error) => Err(format!("cannot read the cases {}: {error}", cases.display())),
        None => Ok(()),
    }
}

/// Return a reader of the cases of a file, or of the standard input stream for `-`.
fn case_reader(path: &Path) -> Result<Box<dyn BufRead>, String> {
    if path == Path::new("-") {
        return Ok(Box::new(std::io::stdin().lock()));
    }
    let file = File::open(path).map_err(|e| format!("cannot open the cases {}: {e}", path.display()))?;
    Ok(Box::new(BufReader::new(file)))
}

/// Run the record jobs, and write each recorded case into `cases.jsonl` of the output directory. `total` is the number
/// of jobs, or `None` if it is not known before the end. O(n) in the models, plus the runs.
fn record_jobs(arguments: &Arguments, jobs: impl IntoIterator<Item = Job>, total: Option<usize>) -> Result<(), String> {
    std::fs::create_dir_all(&arguments.out).map_err(|e| format!("cannot make {}: {e}", arguments.out.display()))?;
    let path = arguments.out.join("cases.jsonl");
    let file = File::create(&path).map_err(|e| format!("cannot make {}: {e}", path.display()))?;
    let mut writer = BufWriter::new(file);
    let every = total.map_or(500, |total| (total / 20).max(100));
    let start = Instant::now();
    let (mut recorded, mut failed, mut problem) = (0_usize, Vec::new(), None);
    run_jobs(jobs, arguments, |_, result| {
        match result {
            Ok(text) => match writeln!(writer, "{text}") {
                Ok(()) => recorded += 1,
                Err(error) => {
                    problem.get_or_insert(format!("cannot write {}: {error}", path.display()));
                }
            },
            Err(outcome) => failed.push(*outcome),
        }
        let done = recorded + failed.len();
        if done % every == 0 || Some(done) == total {
            let of = total.map_or_else(String::new, |total| format!(" of {total}"));
            eprintln!("{done}{of} models in {:.0} s", start.elapsed().as_secs_f64());
        }
    })
    .map_err(|error| format!("cannot run a child process: {error}"))?;
    if let Some(problem) = problem {
        return Err(problem);
    }
    writer
        .flush()
        .map_err(|error| format!("cannot write {}: {error}", path.display()))?;
    println!("{recorded} cases in {}", path.display());
    println!("{} models failed on the original, and have no case", failed.len());
    for outcome in &failed {
        println!(
            "  seed {} (host {}): {:?}",
            outcome.seed,
            outcome.host.name(),
            outcome.class
        );
    }
    Ok(())
}

/// The parent process of the check mode: read the cases of a file, or of the standard input stream for `-`, one line
/// at a time, and play them with [`differential`]. The cases are not all in memory at the same time. O(n) in the
/// cases, plus the runs.
fn check(arguments: &Arguments, path: &Path) -> Result<(), String> {
    let reader = case_reader(path)?;
    let mut error = None;
    let jobs = reader
        .lines()
        .map_while(|line| line.map_err(|e| error = Some(e)).ok())
        .filter(|line| !line.trim().is_empty())
        .map(Job::Case);
    differential(arguments, jobs, None)?;
    match error {
        Some(error) => Err(format!("cannot read the cases {}: {error}", path.display())),
        None => Ok(()),
    }
}

/// The child of the check mode: read one case from the standard input stream, play it on the port, and write the mark
/// and the outcome. The child writes the mark first, because it does not run the original. Thus a crash or a hang gives
/// the class `port_failed` or `port_hang`.
fn check_child() -> Result<(), String> {
    install_panic_hook();
    let mut text = String::new();
    std::io::stdin()
        .read_to_string(&mut text)
        .map_err(|error| format!("cannot read the case: {error}"))?;
    let case: Case = serde_json::from_str(&text).map_err(|error| format!("the case is not correct JSON: {error}"))?;
    drop(text);
    println!("{ORIGINAL_DONE}");
    let _ = std::io::stdout().flush();
    let outcome = serde_json::to_string(&case.check()).map_err(|error| error.to_string())?;
    println!("{OUTCOME}{outcome}");
    Ok(())
}

/// The child of the record mode with `--check`: read one case from the standard input stream, record its scenario on
/// the original again, and write the new case.
fn record_again_child() -> Result<(), String> {
    let mut text = String::new();
    std::io::stdin()
        .read_to_string(&mut text)
        .map_err(|error| format!("cannot read the case: {error}"))?;
    let case: Case = serde_json::from_str(&text).map_err(|error| format!("the case is not correct JSON: {error}"))?;
    drop(text);
    let again = case.record_again().map_err(|error| error.to_string())?;
    let line = serde_json::to_string(&again).map_err(|error| error.to_string())?;
    println!("{RECORD}{line}");
    Ok(())
}

/// Return the type names of the dimensions of a scenario.
fn types(scenario: &Scenario) -> Vec<String> {
    let mut names: Vec<String> = scenario
        .dimensions
        .iter()
        .filter_map(|d| match &d.d_type {
            EnumValue::Name(name) => Some(name.clone()),
            EnumValue::Int(_) => None,
        })
        .collect();
    names.sort();
    names.dedup();
    names
}

/// The child of the exact mode: play the exact model of a seed on the original with a snapshot before the first solve
/// and after each solve, and return the line `MOVE ID TYPES`: the largest change of a geometry value between two
/// snapshots, the id of that geometry, and the dimension types of the model. An add does not move a geometry, thus
/// each change is a move of a solve. O(n) in the entries.
fn exact_child(profile: GeneratorProfile, seed: u64, size: usize) -> Result<String, String> {
    let exact = generate_exact_with(profile, seed, size);
    let solve = |step: &Step| matches!(step, Step::ReEvaluate { .. } | Step::Evaluate);
    let Some(first) = exact.steps.iter().position(solve) else {
        return Err("the model has no solve".to_owned());
    };
    let mut scenario = exact.clone();
    scenario.steps = Vec::with_capacity(2 * exact.steps.len());
    for (index, step) in exact.steps.into_iter().enumerate() {
        if index == first {
            scenario.steps.push(Step::Snapshot);
        }
        let solves = solve(&step);
        scenario.steps.push(step);
        if solves {
            scenario.steps.push(Step::Snapshot);
        }
    }
    let oracle = acquire()
        .map_err(|e| e.to_string())?
        .ok_or("the original library is not available")?;
    let log = Runner::original(&oracle).run(&scenario).map_err(|e| e.to_string())?;
    let mut frames: Vec<BTreeMap<u32, Vec<f64>>> = Vec::new();
    let mut in_frame = false;
    for entry in &log.entries {
        if let Entry::Geometry { id, values } = entry {
            if !in_frame {
                frames.push(BTreeMap::new());
                in_frame = true;
            }
            if let Some(frame) = frames.last_mut() {
                frame.insert(*id, values.iter().map(|v| v.value()).collect());
            }
        } else {
            in_frame = false;
        }
    }
    if frames.len() < 2 {
        return Err(format!("the log has {} snapshots, not 2 or more", frames.len()));
    }
    let (most, moved) = frames
        .windows(2)
        .flat_map(|pair| {
            let (before, after) = (&pair[0], &pair[1]);
            before
                .iter()
                .filter_map(|(id, a)| after.get(id).map(|b| (id, a, b)))
                .flat_map(|(id, a, b)| a.iter().zip(b).map(move |(x, y)| ((x - y).abs(), *id)))
        })
        .fold((0.0_f64, 0), |best, item| if item.0 > best.0 { item } else { best });
    Ok(format!("{most:e} {moved} {}", types(&scenario).join(" ")))
}

/// The parent process of the exact mode: run the jobs, and print for each dimension type the number of models and the
/// number of models with a move of more than 1e-9.
fn exact(arguments: &Arguments) -> Result<(), String> {
    let jobs = (arguments.seeds.0..arguments.seeds.1).map(|seed| Job::Seed(seed, Host::Base));
    let mut table: BTreeMap<String, [usize; 2]> = BTreeMap::new();
    let mut moved = Vec::new();
    let mut failed = 0;
    run_jobs(jobs, arguments, |job, result| {
        let Ok(text) = result else {
            failed += 1;
            return;
        };
        let mut words = text.split(' ');
        let most: f64 = words.next().and_then(|w| w.parse().ok()).unwrap_or(f64::NAN);
        let geometry = words.next().unwrap_or("").to_owned();
        let moves = most.is_nan() || most > 1e-9;
        for word in words {
            let row = table.entry(word.to_owned()).or_default();
            row[0] += 1;
            row[1] += usize::from(moves);
        }
        if moves && let Job::Seed(seed, _) = job {
            moved.push((*seed, most, geometry));
        }
    })
    .map_err(|error| format!("cannot run a child process: {error}"))?;
    println!("type\tmodels\tmoved");
    for (name, [models, with_move]) in &table {
        println!("{name}\t{models}\t{with_move}");
    }
    moved.sort_by_key(|(seed, ..)| *seed);
    println!("{} models moved, {failed} failed", moved.len());
    for (seed, most, geometry) in moved.iter().take(20) {
        println!("  seed {seed}: the geometry {geometry} moves by {most:e}");
    }
    Ok(())
}

/// Play the model of a seed on the original through the C++ methods of `dimension_system` (`DcmApi::load_cpp` and
/// `Runner::cpp_calls`), and return the log as JSON.
fn cpp_log(variant: Variant, seed: u64, size: usize) -> Result<String, String> {
    let scenario = variant.scenario(seed, size);
    let oracle = acquire()
        .map_err(|e| e.to_string())?
        .ok_or("the original library is not available")?;
    let library = oracle.library();
    let api = DcmApi::load_cpp(library).map_err(|e| e.to_string())?;
    let log = Runner::with_library(&api, oracle.label(), library)
        .cpp_calls(library)
        .run(&scenario)
        .map_err(|e| e.to_string())?;
    log.to_json().map_err(|e| e.to_string())
}

/// The child of the C++ mode: play the model of a seed on the original through the C functions, then through the C++
/// methods of `dimension_system` in a second process ([`cpp_log`]), and return the line of the result as JSON: the
/// seed, the number of entries, and the first difference of the two logs, if any. The two runs are in two processes,
/// because some outputs of the original (for example `DCM_last_evaluation_type_p`) depend on an earlier system of the
/// same process.
fn cpp_child(variant: Variant, seed: u64, size: usize) -> Result<String, String> {
    let scenario = variant.scenario(seed, size);
    let oracle = acquire()
        .map_err(|e| e.to_string())?
        .ok_or("the original library is not available")?;
    let c_log = Runner::original(&oracle).run(&scenario).map_err(|e| e.to_string())?;
    println!("{ORIGINAL_DONE}");
    let _ = std::io::stdout().flush();
    let output = Command::new(std::env::current_exe().map_err(|e| e.to_string())?)
        .args(["--cpp-log", &seed.to_string(), "--size", &size.to_string()])
        .args(["--profile", variant.profile.name(), "--host", variant.host.name()])
        .stdin(Stdio::null())
        .stderr(Stdio::null())
        .output()
        .map_err(|e| format!("cannot run the process of the C++ path: {e}"))?;
    if !output.status.success() {
        return Err(format!("the process of the C++ path stopped with {}", output.status));
    }
    let text = String::from_utf8_lossy(&output.stdout);
    // Some backdoors of the original write text to the standard output stream after the log (for example
    // `DCM2_timer::output`), thus the log is the first JSON value of the output.
    let cpp_log = serde_json::Deserializer::from_str(&text)
        .into_iter::<dcm_oracle::Log>()
        .next()
        .ok_or("the process of the C++ path wrote no log")?
        .map_err(|e| e.to_string())?;
    let difference = first_difference(&c_log, &cpp_log).map(|difference| {
        serde_json::json!({
            "index": difference.index,
            "detail": difference.detail,
            "expected": difference.expected.map(|entry| entry.to_string()),
            "actual": difference.actual.map(|entry| entry.to_string()),
        })
    });
    let line = serde_json::json!({
        "seed": seed,
        "entries": c_log.entries.len(),
        "agree": difference.is_none(),
        "difference": difference,
    });
    Ok(line.to_string())
}

/// The parent process of the C++ mode: play each model of the seeds through the C path and the C++ path of the
/// original in a child process, write `cpp.jsonl` into the output directory, and print the number of models that agree,
/// that are different, and that failed. O(n) in the models, plus the runs.
fn cpp(arguments: &Arguments) -> Result<(), String> {
    std::fs::create_dir_all(&arguments.out).map_err(|e| format!("cannot make {}: {e}", arguments.out.display()))?;
    let path = arguments.out.join("cpp.jsonl");
    let file = File::create(&path).map_err(|e| format!("cannot make {}: {e}", path.display()))?;
    let mut writer = BufWriter::new(file);
    let (mut agree, mut different, mut failed, mut problem) = (0_usize, Vec::new(), Vec::new(), None);
    run_jobs(seed_jobs(arguments), arguments, |job, result| match result {
        Ok(text) => {
            if text.contains("\"agree\":true") {
                agree += 1;
            } else if let Job::Seed(seed, _) = job {
                different.push(*seed);
            }
            if let Err(error) = writeln!(writer, "{text}") {
                problem.get_or_insert(format!("cannot write {}: {error}", path.display()));
            }
        }
        Err(outcome) => failed.push((outcome.seed, outcome.class)),
    })
    .map_err(|error| format!("cannot run a child process: {error}"))?;
    if let Some(problem) = problem {
        return Err(problem);
    }
    writer
        .flush()
        .map_err(|error| format!("cannot write {}: {error}", path.display()))?;
    println!(
        "C path and C++ path of the original: {agree} agree, {} different, {} failed",
        different.len(),
        failed.len()
    );
    different.sort_unstable();
    for seed in different.iter().take(20) {
        println!("  different: seed {seed}");
    }
    for (seed, class) in failed.iter().take(20) {
        println!("  failed: seed {seed}: {class:?}");
    }
    println!("the results are in {}", path.display());
    Ok(())
}

/// The write mode: write the generated scenario of each seed (with the base behaviour of the host) into the output
/// directory as `NAME.json`. O(n) in the seeds, plus the generation.
fn write_scenarios(arguments: &Arguments) -> Result<(), String> {
    std::fs::create_dir_all(&arguments.out).map_err(|e| format!("cannot make {}: {e}", arguments.out.display()))?;
    let variant = Variant {
        profile: arguments.profile,
        host: Host::Base,
    };
    for seed in arguments.seeds.0..arguments.seeds.1 {
        let scenario = variant.scenario(seed, arguments.size);
        let text = serde_json::to_string_pretty(&scenario).map_err(|error| error.to_string())?;
        let path = arguments.out.join(format!("{}.json", scenario.name));
        std::fs::write(&path, text + "\n").map_err(|e| format!("cannot write {}: {e}", path.display()))?;
    }
    println!(
        "{} scenarios in {}",
        arguments.seeds.1.saturating_sub(arguments.seeds.0),
        arguments.out.display()
    );
    Ok(())
}

/// The child of the differential mode: play one model and write the mark and the outcome.
fn child(variant: Variant, seed: Option<u64>, size: usize, file: Option<&Path>) -> Result<(), String> {
    install_panic_hook();
    let mark = || {
        println!("{ORIGINAL_DONE}");
        let _ = std::io::stdout().flush();
    };
    let outcome = match (seed, file) {
        (Some(seed), _) => run_seed_with(variant, seed, size, mark),
        (None, Some(path)) => {
            let scenario = Scenario::read(path).map_err(|e| e.to_string())?;
            run_scenario(&scenario, mark)
        }
        (None, None) => return Err("the child has no model".to_owned()),
    }
    .map_err(|error| error.to_string())?;
    let text = serde_json::to_string(&outcome).map_err(|error| error.to_string())?;
    println!("{OUTCOME}{text}");
    Ok(())
}

/// Read the arguments, and run the parent or a child.
fn main() -> ExitCode {
    let arguments: Vec<String> = std::env::args().skip(1).collect();
    let result = match arguments.first().map(String::as_str) {
        Some(
            mode @ ("--one" | "--exact-one" | "--record-one" | "--cpp-one" | "--cpp-log" | "--print" | "--print-exact"),
        ) => {
            let seed = arguments.get(1).and_then(|s| s.parse().ok());
            let size = option_value(&arguments, "--size")
                .and_then(|s| s.parse().ok())
                .unwrap_or(30);
            let chosen = option_value(&arguments, "--profile").map_or(Ok(GeneratorProfile::Comsol), profile);
            let behaviour = option_value(&arguments, "--host").map_or(Ok(Host::Base), host);
            let chosen = chosen.and_then(|profile| behaviour.map(|host| Variant { profile, host }));
            match (mode, seed, chosen) {
                (_, _, Err(error)) => Err(error),
                (_, None, _) => Err(format!("give the seed after {mode}")),
                ("--one", Some(seed), Ok(chosen)) => child(chosen, Some(seed), size, None),
                ("--print", Some(seed), Ok(chosen)) => serde_json::to_string_pretty(&chosen.scenario(seed, size))
                    .map(|text| println!("{text}"))
                    .map_err(|error| error.to_string()),
                ("--record-one", Some(seed), Ok(chosen)) => Case::record(chosen, seed, size)
                    .map_err(|error| error.to_string())
                    .and_then(|case| serde_json::to_string(&case).map_err(|error| error.to_string()))
                    .map(|text| println!("{RECORD}{text}")),
                ("--cpp-one", Some(seed), Ok(chosen)) => {
                    cpp_child(chosen, seed, size).map(|line| println!("{CPP}{line}"))
                }
                ("--cpp-log", Some(seed), Ok(chosen)) => cpp_log(chosen, seed, size).map(|text| println!("{text}")),
                ("--print-exact", Some(seed), Ok(chosen)) => {
                    serde_json::to_string_pretty(&generate_exact_with(chosen.profile, seed, size))
                        .map(|text| println!("{text}"))
                        .map_err(|error| error.to_string())
                }
                (_, Some(seed), Ok(chosen)) => {
                    exact_child(chosen.profile, seed, size).map(|line| println!("{EXACT}{line}"))
                }
            }
        }
        Some("--check-one") => check_child(),
        Some("--record-again-one") => record_again_child(),
        Some("--file") => match arguments.get(1) {
            Some(path) => child(Variant::default(), None, 0, Some(Path::new(path))),
            None => Err("give the path after --file".to_owned()),
        },
        _ => parse(&arguments).and_then(|parsed| {
            if parsed.write {
                write_scenarios(&parsed)
            } else if parsed.exact {
                exact(&parsed)
            } else if parsed.cpp {
                cpp(&parsed)
            } else if parsed.record {
                record(&parsed)
            } else if let Some(path) = &parsed.check {
                check(&parsed, path)
            } else if parsed.files.is_empty() {
                let jobs = seed_jobs(&parsed);
                let total = jobs.len();
                differential(&parsed, jobs, Some(total))
            } else {
                let jobs: Vec<Job> = parsed.files.iter().cloned().map(Job::File).collect();
                let total = jobs.len();
                differential(&parsed, jobs, Some(total))
            }
        }),
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("fuzz: {error}");
            ExitCode::FAILURE
        }
    }
}
