//! The coverage of the original: which code of `libdcu2d.so` a set of scenarios executes.
//!
//! Usage: `cargo xtask coverage --out DIR [--jobs N] [--queries] [--records DIR] [--baseline PATH] [--timeout SECONDS]
//! [--keep-runs] [--library PATH] [--features PATH] SCENARIO...`
//!
//! - `SCENARIO`: a scenario file, a directory (all of its `*.json` files), or a pattern with `*` and `?` in the file
//!   name, for example `'/tmp/dcmgen/run/examples/*.json'`
//! - `--out DIR`: the output directory. It must be outside the repository, for example `/tmp/dcmcov/NAME`
//! - `--jobs N`: the number of parallel runs. The preset value is 8
//! - `--queries`: also run each scenario with the query callbacks (`play --queries`), as one more run
//! - `--records DIR`: with `--queries`, do the query run only if `DIR/NAME_with_queries.json` exists
//! - `--baseline PATH`: the `addresses.tsv` of an earlier report, or its directory. The report then gives the new
//!   instructions against it
//! - `--timeout SECONDS`: the time limit of one run. The preset value is 3600
//! - `--keep-runs`: keep the run files after the report
//! - `--library PATH`: the original library. The preset value is `$DCM_ORACLE_LIB`, or the path of the oracle
//! - `--features PATH`: the features file of IDA. The merge map must be `dcu2d_merge_map.json` in the same directory
//!
//! The command builds the example `play` of `dcm-oracle` in release, and runs each scenario under callgrind, without
//! `DEBUGINFOD_URLS`. It keeps only the self costs of `libdcu2d.so`, in `DIR/runs/TAG.tsv`, and removes each raw
//! callgrind file after the reduction. A later call with the same directory uses each `runs/TAG.tsv` again, thus a
//! stopped call can continue. Remove the directory to start again. Then the command joins the costs with the
//! functions of the original and the address mentions of the port, and writes the report. Refer to [`report`].
//!
//! After the report, the command removes the run files (unless `--keep-runs`) and the error output of each run with
//! the exit code 0. The error output `runs/TAG.err` of a different run stays.

mod callgrind;
mod mentions;
mod original;
mod report;

use report::{Baseline, Report, Run};
use std::collections::HashSet;
use std::fmt::Write;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::{env, fs};

/// The usage text of the command.
pub const USAGE: &str = "cargo xtask coverage --out DIR [--jobs N] [--queries] [--records DIR] [--baseline PATH] \
                         [--timeout SECONDS] [--keep-runs] [--library PATH] [--features PATH] SCENARIO...";
/// The features file of IDA if the call does not give one.
const DEFAULT_FEATURES: &str = "/home/grigory/ai_research/reversing/dcu2d/linux-78.3.0/json/dcu2d_features.json";
/// The original library if the call and the environment do not give one. It is the preset value of `dcm-oracle`.
const DEFAULT_LIBRARY: &str = "/home/grigory/ai_research/reversing/dcu2d/linux-78.3.0/input/libdcu2d.so";
/// The environment variable of `dcm-oracle` that gives the original library.
const LIBRARY_VARIABLE: &str = "DCM_ORACLE_LIB";
/// The suffix of the tag of a query run, the same as the suffix of its record.
const QUERY_SUFFIX: &str = "_with_queries";

/// The options of the command.
#[derive(Debug, PartialEq, Eq)]
pub struct Options {
    /// The scenario arguments: files, directories, or patterns
    pub scenarios: Vec<String>,
    /// The output directory
    pub out: PathBuf,
    /// The number of parallel runs
    pub jobs: usize,
    /// True to also do a query run of each scenario
    pub queries: bool,
    /// The directory of the records that permit a query run
    pub records: Option<PathBuf>,
    /// The baseline report
    pub baseline: Option<PathBuf>,
    /// The time limit of one run, in seconds
    pub timeout: u64,
    /// True to keep the run files after the report
    pub keep_runs: bool,
    /// The original library
    pub library: PathBuf,
    /// The features file of IDA
    pub features: PathBuf,
}

/// Parse the arguments after `coverage`. `library` is the preset value of `--library`.
///
/// # Errors
///
/// If an option is not known, has no value, or has a value that is not valid, or `--out` or the scenarios are missing.
pub fn parse(arguments: &[&str], library: PathBuf) -> Result<Options, String> {
    let mut options = Options {
        scenarios: Vec::new(),
        out: PathBuf::new(),
        jobs: 8,
        queries: false,
        records: None,
        baseline: None,
        timeout: 3600,
        keep_runs: false,
        library,
        features: PathBuf::from(DEFAULT_FEATURES),
    };
    let mut out = None;
    let mut rest = arguments.iter();
    while let Some(&argument) = rest.next() {
        let mut value = || {
            rest.next()
                .copied()
                .ok_or_else(|| format!("the option {argument} needs a value. {USAGE}"))
        };
        match argument {
            "--out" => out = Some(PathBuf::from(value()?)),
            "--jobs" => options.jobs = value()?.parse().map_err(|e| format!("--jobs: {e}"))?,
            "--queries" => options.queries = true,
            "--records" => options.records = Some(PathBuf::from(value()?)),
            "--baseline" => options.baseline = Some(PathBuf::from(value()?)),
            "--timeout" => options.timeout = value()?.parse().map_err(|e| format!("--timeout: {e}"))?,
            "--keep-runs" => options.keep_runs = true,
            "--library" => options.library = PathBuf::from(value()?),
            "--features" => options.features = PathBuf::from(value()?),
            other if other.starts_with("--") => return Err(format!("the option {other} is not known. {USAGE}")),
            scenario => options.scenarios.push(scenario.to_owned()),
        }
    }
    options.out = out.ok_or_else(|| format!("the option --out is necessary. {USAGE}"))?;
    if options.scenarios.is_empty() {
        return Err(format!("give one or more scenarios. {USAGE}"));
    }
    if options.jobs == 0 {
        return Err("--jobs must be 1 or more".to_owned());
    }
    Ok(options)
}

/// Return true if `name` matches `pattern`, with `*` for any text and `?` for one character.
///
/// The complexity is O(len(name) * len(pattern)).
pub fn wildcard(pattern: &str, name: &str) -> bool {
    let pattern: Vec<char> = pattern.chars().collect();
    let name: Vec<char> = name.chars().collect();
    let mut matches = vec![false; name.len() + 1];
    matches[0] = true;
    for &p in &pattern {
        let mut next = vec![false; name.len() + 1];
        if p == '*' {
            let mut any = false;
            for i in 0..=name.len() {
                any |= matches[i];
                next[i] = any;
            }
        } else {
            for i in 0..name.len() {
                next[i + 1] = matches[i] && (p == '?' || p == name[i]);
            }
        }
        matches = next;
    }
    matches[name.len()]
}

/// Return the files of a directory whose names match `pattern`, in sorted sequence. O(entries).
fn matching_files(dir: &Path, pattern: &str) -> Result<Vec<PathBuf>, String> {
    let entries = fs::read_dir(dir).map_err(|e| format!("cannot read the directory {}: {e}", dir.display()))?;
    let mut files: Vec<PathBuf> = entries
        .filter_map(Result::ok)
        .map(|entry| entry.path())
        .filter(|path| path.is_file())
        .filter(|path| {
            path.file_name()
                .and_then(|n| n.to_str())
                .is_some_and(|n| wildcard(pattern, n))
        })
        .collect();
    files.sort();
    Ok(files)
}

/// Return the scenario files of the arguments, without duplicates, in the sequence of the arguments.
///
/// A directory gives its `*.json` files. A pattern can have `*` and `?` only in the file name. O(files).
///
/// # Errors
///
/// If a file does not exist, a directory cannot be read, a pattern has a wildcard in a directory name, or an argument
/// gives no file.
pub fn scenario_files(arguments: &[String]) -> Result<Vec<PathBuf>, String> {
    let mut files = Vec::new();
    for argument in arguments {
        let path = Path::new(argument);
        let found = if argument.contains(['*', '?']) {
            let dir = path
                .parent()
                .filter(|d| !d.as_os_str().is_empty())
                .unwrap_or(Path::new("."));
            if dir.to_string_lossy().contains(['*', '?']) {
                return Err(format!("{argument}: a wildcard is permitted only in the file name"));
            }
            let pattern = path.file_name().and_then(|n| n.to_str()).unwrap_or_default();
            matching_files(dir, pattern)?
        } else if path.is_dir() {
            matching_files(path, "*.json")?
        } else if path.is_file() {
            vec![path.to_path_buf()]
        } else {
            return Err(format!("the scenario {argument} does not exist"));
        };
        if found.is_empty() {
            return Err(format!("the argument {argument} gives no scenario file"));
        }
        files.extend(found);
    }
    let mut seen = HashSet::new();
    files.retain(|file| seen.insert(file.clone()));
    Ok(files)
}

/// One run to do.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Job {
    /// The tag: the file name without `.json`, and [`QUERY_SUFFIX`] for a query run
    pub tag: String,
    /// The scenario file
    pub scenario: PathBuf,
    /// True for a query run
    pub queries: bool,
}

/// Return the runs of the scenario files: one plain run each, and one query run each if `queries` is true and
/// `records` (if given) has the record of the query run. O(files).
///
/// # Errors
///
/// If two files have the same name, because their tags would be the same.
pub fn jobs(files: &[PathBuf], queries: bool, records: Option<&Path>) -> Result<Vec<Job>, String> {
    let mut result = Vec::new();
    let mut tags = HashSet::new();
    for file in files {
        let name = file
            .file_stem()
            .and_then(|s| s.to_str())
            .ok_or_else(|| format!("{}: no file name", file.display()))?;
        if !tags.insert(name.to_owned()) {
            return Err(format!(
                "two scenarios have the name {name}. Give scenarios with different file names"
            ));
        }
        result.push(Job {
            tag: name.to_owned(),
            scenario: file.clone(),
            queries: false,
        });
        let tag = format!("{name}{QUERY_SUFFIX}");
        if queries && records.is_none_or(|dir| dir.join(format!("{tag}.json")).is_file()) {
            result.push(Job {
                tag,
                scenario: file.clone(),
                queries: true,
            });
        }
    }
    Ok(result)
}

/// The header line of a run file that gives the exit code.
const EXIT_HEADER: &str = "# exit\t";
/// The header line of a run file that gives the total self `Ir` of all objects.
const TOTAL_HEADER: &str = "# total_self_ir_all_objects\t";

/// Return the text of a run file: the exit code, the total, and one `addr<TAB>ir` row for each address in sequence.
///
/// The sort makes the complexity O(A log A) for A addresses.
fn run_file_text(exit: Option<i32>, costs: &callgrind::Costs) -> String {
    let mut rows: Vec<(u64, u64)> = costs.by_address.iter().map(|(&a, &c)| (a, c)).collect();
    rows.sort_unstable();
    let exit = exit.map_or_else(|| "signal".to_owned(), |code| code.to_string());
    let mut text = format!("{EXIT_HEADER}{exit}\n{TOTAL_HEADER}{}\n", costs.total);
    for (address, cost) in rows {
        let _ = writeln!(text, "{address:#x}\t{cost}");
    }
    text
}

/// Read the text of a run file. Return the exit code and the costs. O(rows).
///
/// # Errors
///
/// If a line is not valid.
fn parse_run_file(text: &str) -> Result<(Option<i32>, callgrind::Costs), String> {
    let mut exit = None;
    let mut costs = callgrind::Costs::default();
    for line in text.lines() {
        if let Some(value) = line.strip_prefix(EXIT_HEADER) {
            exit = value.parse().ok();
        } else if let Some(value) = line.strip_prefix(TOTAL_HEADER) {
            costs.total = value.parse().map_err(|e| format!("the total {value:?}: {e}"))?;
        } else if let Some((address, cost)) = line.split_once('\t') {
            let address = address
                .strip_prefix("0x")
                .and_then(|hex| u64::from_str_radix(hex, 16).ok())
                .ok_or_else(|| format!("the address {address:?} is not hex with 0x"))?;
            let cost = cost.parse().map_err(|e| format!("the cost {cost:?}: {e}"))?;
            costs.by_address.insert(address, cost);
        }
    }
    Ok((exit, costs))
}

/// The paths and the settings that each run uses.
struct Setup<'a> {
    /// The `play` example
    play: &'a Path,
    /// The original library
    library: &'a Path,
    /// The directory of the run files
    runs: &'a Path,
    /// The directory of the temporary files of valgrind
    tmp: &'a Path,
    /// The time limit of one run, in seconds
    timeout: u64,
}

/// Do one run under callgrind, reduce the output, write the run file, and remove the raw output.
///
/// If the run file exists from an earlier call, read it and do not run again.
fn run_one(setup: &Setup, job: &Job) -> Result<Run, String> {
    let file = setup.runs.join(format!("{}.tsv", job.tag));
    let mut run = Run {
        tag: job.tag.clone(),
        scenario: job.scenario.clone(),
        queries: job.queries,
        exit: None,
        reused: false,
        costs: None,
    };
    if let Ok(text) = fs::read_to_string(&file) {
        let (exit, costs) = parse_run_file(&text).map_err(|e| format!("{}: {e}", file.display()))?;
        run.exit = exit;
        run.costs = Some(costs);
        run.reused = true;
        return Ok(run);
    }
    let raw = setup.runs.join(format!("{}.callgrind", job.tag));
    let errors = fs::File::create(setup.runs.join(format!("{}.err", job.tag)))
        .map_err(|e| format!("cannot make the error file of {}: {e}", job.tag))?;
    let mut command = Command::new("timeout");
    command
        .args([
            "--kill-after=30",
            &setup.timeout.to_string(),
            "valgrind",
            "--tool=callgrind",
            "--dump-instr=yes",
        ])
        .args(["--dump-line=no", "--compress-pos=no", "--compress-strings=no"])
        .arg(format!("--callgrind-out-file={}", raw.display()))
        .arg(setup.play)
        .arg(&job.scenario)
        .arg("--json");
    if job.queries {
        command.arg("--queries");
    }
    let status = command
        .env_remove("DEBUGINFOD_URLS")
        .env(LIBRARY_VARIABLE, setup.library)
        .env("TMPDIR", setup.tmp)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(errors)
        .status()
        .map_err(|e| format!("cannot run timeout and valgrind: {e}. Install coreutils and valgrind"))?;
    run.exit = status.code();
    if raw.is_file() {
        let suffix = setup
            .library
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("libdcu2d.so");
        let costs = callgrind::reduce_file(&raw, suffix);
        fs::remove_file(&raw).map_err(|e| format!("cannot remove {}: {e}", raw.display()))?;
        let costs = costs?;
        let partial = file.with_extension("tsv.partial");
        fs::write(&partial, run_file_text(run.exit, &costs))
            .and_then(|()| fs::rename(&partial, &file))
            .map_err(|e| format!("cannot write {}: {e}", file.display()))?;
        run.costs = Some(costs);
    }
    Ok(run)
}

/// Do the runs with `jobs` parallel threads, and return them in the sequence of `list`.
///
/// The time is the sum of the run times divided by `jobs`. The memory is O(A) for A addresses of all runs, because
/// the report needs the costs of each run.
fn run_all(setup: &Setup, list: &[Job], jobs: usize) -> Result<Vec<Run>, String> {
    let next = AtomicUsize::new(0);
    let done = AtomicUsize::new(0);
    let results: Mutex<Vec<Option<Result<Run, String>>>> = Mutex::new((0..list.len()).map(|_| None).collect());
    std::thread::scope(|scope| {
        for _ in 0..jobs.min(list.len()) {
            scope.spawn(|| {
                loop {
                    let index = next.fetch_add(1, Ordering::Relaxed);
                    let Some(job) = list.get(index) else { break };
                    let result = run_one(setup, job);
                    let count = done.fetch_add(1, Ordering::Relaxed) + 1;
                    match &result {
                        Ok(run) => eprintln!(
                            "[{count}/{}] {} exit {:?}{}{}",
                            list.len(),
                            run.tag,
                            run.exit,
                            if run.reused { ", reused" } else { "" },
                            if run.costs.is_none() {
                                ", no callgrind output"
                            } else {
                                ""
                            }
                        ),
                        Err(error) => eprintln!("[{count}/{}] {}: {error}", list.len(), job.tag),
                    }
                    results.lock().expect("no run thread panics with the lock")[index] = Some(result);
                }
            });
        }
    });
    results
        .into_inner()
        .expect("no run thread panics with the lock")
        .into_iter()
        .map(|result| result.expect("each job has a result"))
        .collect()
}

/// Build the example `play` of `dcm-oracle` in release, and return its path.
fn build_play(root: &Path) -> Result<PathBuf, String> {
    let cargo = env::var("CARGO").unwrap_or_else(|_| "cargo".to_owned());
    let status = Command::new(cargo)
        .args([
            "build",
            "--quiet",
            "--release",
            "--package",
            "dcm-oracle",
            "--example",
            "play",
        ])
        .current_dir(root)
        .status()
        .map_err(|e| format!("cannot run cargo: {e}"))?;
    if !status.success() {
        return Err("the build of the example play of dcm-oracle failed".to_owned());
    }
    let target = env::var_os("CARGO_TARGET_DIR").map_or_else(|| root.join("target"), PathBuf::from);
    Ok(target.join("release/examples/play"))
}

/// Return an absolute form of `path`, with the parts that exist resolved. The path itself need not exist.
fn absolute(path: &Path) -> Result<PathBuf, String> {
    let absolute = std::path::absolute(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut existing = absolute.as_path();
    let mut tail = Vec::new();
    while !existing.exists() {
        let Some(parent) = existing.parent() else { break };
        tail.push(existing.file_name().unwrap_or_default().to_owned());
        existing = parent;
    }
    let mut result = existing
        .canonicalize()
        .map_err(|e| format!("{}: {e}", existing.display()))?;
    result.extend(tail.iter().rev());
    Ok(result)
}

/// Read the baseline: an `addresses.tsv` file, or a directory with one. O(rows).
fn read_baseline(path: &Path) -> Result<Baseline, String> {
    let file = if path.is_dir() {
        path.join("addresses.tsv")
    } else {
        path.to_path_buf()
    };
    let text = fs::read_to_string(&file).map_err(|e| format!("cannot read the baseline {}: {e}", file.display()))?;
    let addresses = report::parse_addresses(&text).map_err(|e| format!("{}: {e}", file.display()))?;
    Ok(Baseline { path: file, addresses })
}

/// Do the command: run the scenarios, join the costs, and write the report.
///
/// # Errors
///
/// If the options are not valid, the output directory is in the repository, the build fails, a run cannot start, or a
/// file cannot be read or written. A run that fails or that stops at the time limit is not an error: the report gives
/// its exit status.
pub fn run(root: &Path, arguments: &[&str]) -> Result<bool, String> {
    let preset = env::var_os(LIBRARY_VARIABLE).map_or_else(|| PathBuf::from(DEFAULT_LIBRARY), PathBuf::from);
    let options = parse(arguments, preset)?;
    let out = absolute(&options.out)?;
    if out.starts_with(absolute(root)?) {
        return Err(format!(
            "the output directory {} is in the repository. Use a directory in /tmp",
            out.display()
        ));
    }
    let library = absolute(&options.library)?;
    let baseline = options.baseline.as_deref().map(read_baseline).transpose()?;
    let files = scenario_files(&options.scenarios)?;
    let list = jobs(&files, options.queries, options.records.as_deref())?;
    let original = original::Original::load(
        &options.features,
        &options.features.with_file_name("dcu2d_merge_map.json"),
    )?;
    let (mentions, outside) = mentions::by_function(&original, &mentions::scan_port(root)?);
    let play = build_play(root)?;
    let (runs_dir, tmp) = (out.join("runs"), out.join("tmp"));
    for dir in [&runs_dir, &tmp] {
        fs::create_dir_all(dir).map_err(|e| format!("cannot make {}: {e}", dir.display()))?;
    }
    let files: Vec<PathBuf> = list
        .iter()
        .map(|job| absolute(&job.scenario))
        .collect::<Result<_, _>>()?;
    let list: Vec<Job> = list
        .into_iter()
        .zip(files)
        .map(|(job, scenario)| Job { scenario, ..job })
        .collect();
    eprintln!(
        "{} runs of {} scenarios with {} jobs, output in {}",
        list.len(),
        list.iter().filter(|j| !j.queries).count(),
        options.jobs,
        out.display()
    );
    let setup = Setup {
        play: &play,
        library: &library,
        runs: &runs_dir,
        tmp: &tmp,
        timeout: options.timeout,
    };
    let runs = run_all(&setup, &list, options.jobs)?;
    let _ = fs::remove_dir_all(&tmp);
    let mut report = Report::compute(&original, &mentions, outside, &runs, baseline.as_ref());
    report.set_not_instruction_starts(callgrind::not_instruction_starts(&library, &report.addresses())?);
    let outputs = [
        ("functions.tsv", report.functions_tsv()),
        ("addresses.tsv", report.addresses_tsv()),
        ("runs.tsv", report.runs_tsv()),
        ("summary.txt", report.summary()),
    ];
    for (name, text) in &outputs {
        fs::write(out.join(name), text).map_err(|e| format!("cannot write {}: {e}", out.join(name).display()))?;
    }
    remove_run_files(&runs_dir, &runs, options.keep_runs)?;
    print!("{}", outputs[3].1);
    Ok(true)
}

/// Remove the run file of each run unless `keep`, and the error output of each run with the exit code 0. Then remove
/// the directory if it is empty. O(runs).
///
/// # Errors
///
/// If a file that exists cannot be removed.
fn remove_run_files(dir: &Path, runs: &[Run], keep: bool) -> Result<(), String> {
    for run in runs {
        let mut files = Vec::new();
        if !keep {
            files.push(dir.join(format!("{}.tsv", run.tag)));
        }
        if run.exit == Some(0) {
            files.push(dir.join(format!("{}.err", run.tag)));
        }
        for file in files.iter().filter(|f| f.exists()) {
            fs::remove_file(file).map_err(|e| format!("cannot remove {}: {e}", file.display()))?;
        }
    }
    let _ = fs::remove_dir(dir);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The options give their values, and the errors name the problem.
    #[test]
    fn parse_reads_the_options() {
        let options = parse(
            &["--out", "/tmp/x", "--queries", "--jobs", "3", "a.json", "b"],
            PathBuf::from("lib"),
        )
        .unwrap();
        assert_eq!(options.out, PathBuf::from("/tmp/x"));
        assert_eq!((options.jobs, options.queries, options.timeout), (3, true, 3600));
        assert_eq!(options.scenarios, vec!["a.json".to_owned(), "b".to_owned()]);
        assert_eq!(options.library, PathBuf::from("lib"));
        assert!(parse(&["a.json"], PathBuf::new()).unwrap_err().contains("--out"));
        assert!(
            parse(&["--out", "x"], PathBuf::new())
                .unwrap_err()
                .contains("scenarios")
        );
        assert!(
            parse(&["--out", "x", "--bad", "a"], PathBuf::new())
                .unwrap_err()
                .contains("--bad")
        );
        assert!(
            parse(&["--out", "x", "a", "--jobs"], PathBuf::new())
                .unwrap_err()
                .contains("needs a value")
        );
    }

    /// `*` matches any text and `?` one character.
    #[test]
    fn wildcard_matches_the_file_names() {
        assert!(wildcard("*.json", "a.json"));
        assert!(wildcard("difference_00?.json", "difference_001.json"));
        assert!(!wildcard("*.json", "a.json.bak"));
        assert!(wildcard("*", ""));
        assert!(!wildcard("?", ""));
    }

    /// A query run follows each plain run, and the records directory can prevent it.
    #[test]
    fn jobs_add_the_query_runs() {
        let files = [PathBuf::from("d/a.json"), PathBuf::from("d/b.json")];
        let tags = |list: Vec<Job>| list.into_iter().map(|j| j.tag).collect::<Vec<_>>();
        assert_eq!(tags(jobs(&files, false, None).unwrap()), vec!["a", "b"]);
        assert_eq!(
            tags(jobs(&files, true, None).unwrap()),
            vec!["a", "a_with_queries", "b", "b_with_queries"]
        );
        assert_eq!(
            tags(jobs(&files, true, Some(Path::new("/nonexistent"))).unwrap()),
            vec!["a", "b"]
        );
        let same = [PathBuf::from("d/a.json"), PathBuf::from("e/a.json")];
        assert!(jobs(&same, false, None).unwrap_err().contains("the name a"));
    }

    /// A directory and a pattern give the scenario files of the corpus.
    #[test]
    fn scenario_files_expand_directories_and_patterns() {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../crates/dcm-oracle/scenarios");
        let all = scenario_files(&[dir.display().to_string()]).unwrap();
        let some = scenario_files(&[format!("{}/b4_*.json", dir.display())]).unwrap();
        assert!(all.len() > some.len() && !some.is_empty());
        assert!(
            some.iter()
                .all(|f| f.file_name().unwrap().to_str().unwrap().starts_with("b4_"))
        );
        let twice = scenario_files(&[some[0].display().to_string(), some[0].display().to_string()]).unwrap();
        assert_eq!(twice.len(), 1);
        assert!(
            scenario_files(&["/nonexistent/x.json".to_owned()])
                .unwrap_err()
                .contains("does not exist")
        );
    }

    /// A run file gives back its exit code and its costs.
    #[test]
    fn run_files_keep_the_exit_and_the_costs() {
        let costs = callgrind::Costs {
            by_address: [(0x20, 3), (0x10, 1)].into_iter().collect(),
            total: 9,
        };
        let text = run_file_text(Some(1), &costs);
        assert_eq!(
            text.lines().filter(|l| l.starts_with("0x")).collect::<Vec<_>>(),
            vec!["0x10\t1", "0x20\t3"]
        );
        assert_eq!(parse_run_file(&text).unwrap(), (Some(1), costs));
        assert_eq!(parse_run_file("# exit\tsignal\n").unwrap().0, None);
    }

    /// The absolute form resolves the parts that exist and keeps the parts that do not.
    #[test]
    fn absolute_keeps_the_missing_parts() {
        let path = absolute(Path::new("/tmp/../tmp/nonexistent-dcmcov/x")).unwrap();
        assert_eq!(
            path,
            Path::new("/tmp").canonicalize().unwrap().join("nonexistent-dcmcov/x")
        );
    }

    /// The baseline is a report directory or its `addresses.tsv`, and a missing file is an error with its path.
    #[test]
    fn read_baseline_reads_a_directory_or_a_file() {
        let dir = env::temp_dir().join(format!("xtask-baseline-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        fs::write(dir.join("addresses.tsv"), "addr\tir\truns\tfunction\n0x10\t1\t1\t-\n").unwrap();
        let from_dir = read_baseline(&dir).map(|b| b.addresses);
        let from_file = read_baseline(&dir.join("addresses.tsv")).map(|b| b.path);
        fs::remove_dir_all(&dir).unwrap();
        assert_eq!(from_dir.unwrap(), HashSet::from([0x10]));
        assert_eq!(from_file.unwrap(), dir.join("addresses.tsv"));
        assert!(read_baseline(&dir).unwrap_err().contains("cannot read the baseline"));
    }

    /// The run files go, and only the error output of a failed run stays.
    #[test]
    fn remove_run_files_keeps_the_errors_of_a_failed_run() {
        let dir = env::temp_dir().join(format!("xtask-runs-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        for name in ["a.tsv", "a.err", "b.tsv", "b.err"] {
            fs::write(dir.join(name), "x").unwrap();
        }
        let run = |tag: &str, exit| Run {
            tag: tag.to_owned(),
            scenario: PathBuf::new(),
            queries: false,
            exit: Some(exit),
            reused: false,
            costs: None,
        };
        remove_run_files(&dir, &[run("a", 0), run("b", 1)], false).unwrap();
        let mut left: Vec<String> = fs::read_dir(&dir)
            .unwrap()
            .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
            .collect();
        left.sort();
        fs::remove_dir_all(&dir).unwrap();
        assert_eq!(left, vec!["b.err"]);
    }
}
