//! Join the executed addresses of the runs with the functions of the original and the mentions of the port.
//!
//! The report has four files:
//!
//! - `functions.tsv`: one row for each function of the original, with its category, its mention class, its family,
//!   and its executed instructions
//! - `addresses.tsv`: one row for each executed address of `libdcu2d.so`. A later call reads it as the baseline
//! - `runs.tsv`: one row for each run, with its exit status and its executed and new DCM instructions
//! - `summary.txt`: the tables of the text summary
//!
//! "Distinct" is the number of different executed instruction addresses. "Dynamic" is the sum of the self `Ir`.
//! "New" is the number of executed addresses that the baseline does not execute.

use super::callgrind::Costs;
use super::mentions::{Claim, Context, FunctionMentions};
use super::original::{Category, Original, family};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::fmt::Write;
use std::path::PathBuf;

/// The number of rows of the family table in the summary.
const TOP_FAMILIES: usize = 30;
/// The number of rows of the other ranked tables in the summary.
const TOP_ROWS: usize = 30;
/// The number of scenarios of the greedy selection.
const TOP_SCENARIOS: usize = 10;

/// One run of one scenario on the original.
#[derive(Debug)]
pub struct Run {
    /// The name of the run: the file name of the scenario without `.json`, and `_with_queries` for a query run
    pub tag: String,
    /// The scenario file
    pub scenario: PathBuf,
    /// True if the run registered the query callbacks
    pub queries: bool,
    /// The exit code of the run, or `None` if a signal stopped it
    pub exit: Option<i32>,
    /// True if the costs come from an earlier call of the command
    pub reused: bool,
    /// The costs, or `None` if callgrind wrote no output
    pub costs: Option<Costs>,
}

/// The baseline: the executed addresses of an earlier report.
#[derive(Debug)]
pub struct Baseline {
    /// The path of the `addresses.tsv` file
    pub path: PathBuf,
    /// The addresses
    pub addresses: HashSet<u64>,
}

/// The executed part of one function of the original.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Executed {
    /// The number of different executed addresses
    pub distinct: u64,
    /// The sum of the self `Ir`
    pub dynamic: u64,
    /// The number of runs that execute the function
    pub runs: u64,
    /// The number of executed addresses that the baseline does not execute
    pub new: u64,
}

/// The statistics of one run.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RunStats {
    /// The number of executed addresses of `libdcu2d.so`
    pub addresses: usize,
    /// The number of executed addresses of DCM functions
    pub dcm: usize,
    /// The number of executed addresses of DCM functions that the baseline does not execute
    pub dcm_new: usize,
}

/// One scenario of the greedy selection.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Pick {
    /// The scenario file
    pub scenario: PathBuf,
    /// The new DCM addresses of the scenario that the earlier picks do not execute
    pub gain: usize,
    /// The new DCM addresses of the scenario alone
    pub own: usize,
}

/// The full report.
#[derive(Debug)]
pub struct Report<'a> {
    /// The functions of the original
    original: &'a Original,
    /// The mentions of each function
    mentions: &'a [FunctionMentions],
    /// The number of mentions outside all functions
    outside_mentions: usize,
    /// The runs
    runs: &'a [Run],
    /// The baseline, if the call gives one
    baseline: Option<&'a Baseline>,
    /// The executed addresses of all runs: the sum of the self `Ir`, the number of runs, and the function
    union: BTreeMap<u64, (u64, u64, Option<usize>)>,
    /// The executed part of each function
    executed: Vec<Executed>,
    /// The statistics of each run
    run_stats: Vec<RunStats>,
    /// The greedy selection of the scenarios, if the call gives a baseline
    picks: Vec<Pick>,
    /// The number of executed addresses that are not an instruction start, if the check ran
    not_instruction_starts: Option<usize>,
}

/// Return `part` as a percent of `whole`, or 0 if `whole` is 0.
fn percent(part: u64, whole: u64) -> f64 {
    if whole == 0 {
        0.0
    } else {
        100.0 * part as f64 / whole as f64
    }
}

/// Return the new DCM addresses of each scenario, and select the scenarios one at a time, each time the scenario with
/// the most new addresses that the earlier picks do not execute. Equal gains select the first scenario path.
///
/// The complexity is O(picks * N) for N new addresses of all scenarios.
fn greedy(sets: BTreeMap<PathBuf, HashSet<u64>>, picks: usize) -> Vec<Pick> {
    let mut covered: HashSet<u64> = HashSet::new();
    let mut result = Vec::new();
    let mut remaining: Vec<(PathBuf, HashSet<u64>)> = sets.into_iter().collect();
    while result.len() < picks {
        let best = remaining
            .iter()
            .enumerate()
            .map(|(i, (_, set))| (set.iter().filter(|a| !covered.contains(a)).count(), i))
            .max_by_key(|&(gain, i)| (gain, std::cmp::Reverse(i)));
        let Some((gain, index)) = best.filter(|&(gain, _)| gain > 0) else {
            break;
        };
        let (scenario, set) = remaining.remove(index);
        result.push(Pick {
            scenario,
            gain,
            own: set.len(),
        });
        covered.extend(set);
    }
    result
}

impl<'a> Report<'a> {
    /// Join the runs with the functions and the mentions.
    ///
    /// The complexity is O(A log F) for A executed addresses of all runs and F chunks, and the greedy selection adds
    /// O(picks * N) for N new addresses.
    pub fn compute(
        original: &'a Original,
        mentions: &'a [FunctionMentions],
        outside_mentions: usize,
        runs: &'a [Run],
        baseline: Option<&'a Baseline>,
    ) -> Self {
        let mut union: BTreeMap<u64, (u64, u64, Option<usize>)> = BTreeMap::new();
        let mut executed = vec![Executed::default(); original.functions.len()];
        let mut last_run = vec![usize::MAX; original.functions.len()];
        let mut run_stats = Vec::with_capacity(runs.len());
        let mut sets: BTreeMap<PathBuf, HashSet<u64>> = BTreeMap::new();
        let is_new = |address: &u64| baseline.is_none_or(|b| !b.addresses.contains(address));
        for (r, run) in runs.iter().enumerate() {
            let mut stats = RunStats::default();
            let Some(costs) = &run.costs else {
                run_stats.push(stats);
                continue;
            };
            let set = sets.entry(run.scenario.clone()).or_default();
            for (&address, &ir) in &costs.by_address {
                let function = original.function_of(address);
                let entry = union.entry(address).or_insert((0, 0, function));
                entry.0 += ir;
                entry.1 += 1;
                stats.addresses += 1;
                let Some(index) = function else { continue };
                if last_run[index] != r {
                    last_run[index] = r;
                    executed[index].runs += 1;
                }
                if original.functions[index].category == Category::Dcm {
                    stats.dcm += 1;
                    if is_new(&address) {
                        stats.dcm_new += 1;
                        set.insert(address);
                    }
                }
            }
            run_stats.push(stats);
        }
        for (&address, &(ir, _, function)) in &union {
            if let Some(index) = function {
                executed[index].distinct += 1;
                executed[index].dynamic += ir;
                if is_new(&address) {
                    executed[index].new += 1;
                }
            }
        }
        let picks = if baseline.is_some() {
            greedy(sets, TOP_SCENARIOS)
        } else {
            Vec::new()
        };
        Self {
            original,
            mentions,
            outside_mentions,
            runs,
            baseline,
            union,
            executed,
            run_stats,
            picks,
            not_instruction_starts: None,
        }
    }

    /// Return the set of all executed addresses, for the check of the instruction starts.
    pub fn addresses(&self) -> HashSet<u64> {
        self.union.keys().copied().collect()
    }

    /// Record the result of the check of the instruction starts.
    pub fn set_not_instruction_starts(&mut self, count: usize) {
        self.not_instruction_starts = Some(count);
    }

    /// Return the indices of the functions of one category.
    fn of_category(&self, category: Category) -> impl Iterator<Item = usize> + '_ {
        (0..self.original.functions.len()).filter(move |&i| self.original.functions[i].category == category)
    }

    /// Return the text of a count of new addresses, or `-` if the call gives no baseline.
    fn new_text(&self, count: impl ToString) -> String {
        if self.baseline.is_some() {
            count.to_string()
        } else {
            "-".to_owned()
        }
    }

    /// Return the text of `functions.tsv`. O(F).
    pub fn functions_tsv(&self) -> String {
        let mut text = String::from("addr\tcategory\tclaim\tstratum\tfamily\tinsn\tdistinct\tdynamic\truns\tnew");
        for context in Context::ALL {
            write!(text, "\tn_{}", context.as_str()).expect("a String accepts text");
        }
        text.push_str("\tfiles\tname\n");
        for (i, f) in self.original.functions.iter().enumerate() {
            let m = &self.mentions[i];
            let e = &self.executed[i];
            let claim = m.claim();
            write!(
                text,
                "{:#x}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}",
                f.ea,
                f.category.as_str(),
                claim.as_str(),
                claim.stratum(),
                family(&f.demangled),
                f.insn,
                e.distinct,
                e.dynamic,
                e.runs,
                self.new_text(e.new)
            )
            .expect("a String accepts text");
            for count in m.counts {
                write!(text, "\t{count}").expect("a String accepts text");
            }
            let files: Vec<&str> = m.files.iter().map(String::as_str).collect();
            writeln!(text, "\t{}\t{}", files.join(" "), f.demangled.replace('\t', " ")).expect("a String accepts text");
        }
        text
    }

    /// Return the text of `addresses.tsv`: the address, the sum of the self `Ir`, the number of runs, and the start of
    /// the function (or `-`). O(A).
    pub fn addresses_tsv(&self) -> String {
        let mut text = String::from("addr\tir\truns\tfunction\n");
        for (&address, &(ir, runs, function)) in &self.union {
            let owner = function.map_or_else(|| "-".to_owned(), |i| format!("{:#x}", self.original.functions[i].ea));
            writeln!(text, "{address:#x}\t{ir}\t{runs}\t{owner}").expect("a String accepts text");
        }
        text
    }

    /// Return the text of `runs.tsv`. O(runs).
    pub fn runs_tsv(&self) -> String {
        let mut text =
            String::from("tag\tqueries\texit\treused\ttotal_ir\taddresses\tdcm_distinct\tdcm_new\tscenario\n");
        for (run, stats) in self.runs.iter().zip(&self.run_stats) {
            let exit = run.exit.map_or_else(|| "signal".to_owned(), |code| code.to_string());
            let total = run
                .costs
                .as_ref()
                .map_or_else(|| "-".to_owned(), |c| c.total.to_string());
            writeln!(
                text,
                "{}\t{}\t{exit}\t{}\t{total}\t{}\t{}\t{}\t{}",
                run.tag,
                run.queries,
                run.reused,
                stats.addresses,
                stats.dcm,
                self.new_text(stats.dcm_new),
                run.scenario.display()
            )
            .expect("a String accepts text");
        }
        text
    }

    /// Return the text of `summary.txt`. O(F log F).
    pub fn summary(&self) -> String {
        let mut text = String::new();
        self.write_runs(&mut text);
        self.write_categories(&mut text);
        self.write_claims(&mut text);
        self.write_families(&mut text);
        self.write_unmentioned(&mut text);
        if self.baseline.is_some() {
            self.write_baseline(&mut text);
        }
        text
    }

    /// Write the counts of the runs and the checks. O(A + F) for A addresses and F functions.
    fn write_runs(&self, text: &mut String) {
        let ok = self
            .runs
            .iter()
            .filter(|r| r.exit == Some(0) && r.costs.is_some())
            .count();
        let missing = self.runs.iter().filter(|r| r.costs.is_none()).count();
        let reused = self.runs.iter().filter(|r| r.reused).count();
        let unmapped: Vec<u64> = self.union.values().filter(|v| v.2.is_none()).map(|v| v.0).collect();
        let over = self
            .executed
            .iter()
            .zip(&self.original.functions)
            .filter(|(e, f)| e.distinct > f.insn)
            .count();
        let starts = self
            .not_instruction_starts
            .map_or_else(|| "not measured".to_owned(), |n| n.to_string());
        let total: u64 = self.union.values().map(|v| v.0).sum();
        let _ = writeln!(
            text,
            "Runs: {} ({ok} with exit 0, {} with a different exit, {missing} without callgrind output, {reused} \
             reused from an earlier call).",
            self.runs.len(),
            self.runs.len() - ok - missing
        );
        let _ = writeln!(
            text,
            "Executed addresses of libdcu2d.so: {}, dynamic Ir {total}.",
            self.union.len()
        );
        let _ = writeln!(
            text,
            "Checks: {} addresses outside the functions (Ir {}), {starts} addresses that are not an instruction start, \
             {over} functions with more executed addresses than instructions, {} port mentions outside the functions.",
            unmapped.len(),
            unmapped.iter().sum::<u64>(),
            self.outside_mentions
        );
        let dcm: Vec<usize> = self.of_category(Category::Dcm).collect();
        let insn: u64 = dcm.iter().map(|&i| self.original.functions[i].insn).sum();
        let distinct: u64 = dcm.iter().map(|&i| self.executed[i].distinct).sum();
        let functions = dcm.iter().filter(|&&i| self.executed[i].distinct > 0).count();
        let _ = writeln!(
            text,
            "\nDCM logic: {distinct} of {insn} instructions executed ({:.2}%), in {functions} of {} functions.",
            percent(distinct, insn),
            dcm.len()
        );
    }

    /// Write the table of the categories. O(F) for F functions.
    fn write_categories(&self, text: &mut String) {
        let _ = writeln!(
            text,
            "\nBy category:\ncategory\tfunctions\texecuted\tinsn\tdistinct\tpercent"
        );
        for category in Category::ALL {
            let indices: Vec<usize> = self.of_category(category).collect();
            let insn: u64 = indices.iter().map(|&i| self.original.functions[i].insn).sum();
            let distinct: u64 = indices.iter().map(|&i| self.executed[i].distinct).sum();
            let executed = indices.iter().filter(|&&i| self.executed[i].distinct > 0).count();
            let _ = writeln!(
                text,
                "{}\t{}\t{executed}\t{insn}\t{distinct}\t{:.2}%",
                category.as_str(),
                indices.len(),
                percent(distinct, insn)
            );
        }
    }

    /// Write the table of the mention classes and the strata, for the DCM functions. O(F) for F functions.
    fn write_claims(&self, text: &mut String) {
        let _ = writeln!(
            text,
            "\nBy the mention class of the port (DCM only):\nclass\tfunctions\tinsn\texecuted_functions\tdistinct\t\
             percent\tnew"
        );
        let mut rows: Vec<(String, Vec<usize>)> = Claim::ALL
            .iter()
            .map(|claim| {
                let set = self
                    .of_category(Category::Dcm)
                    .filter(|&i| self.mentions[i].claim() == *claim)
                    .collect();
                (claim.as_str().to_owned(), set)
            })
            .collect();
        for stratum in ["S1", "S2", "S3"] {
            let set = self
                .of_category(Category::Dcm)
                .filter(|&i| self.mentions[i].claim().stratum() == stratum);
            rows.push((stratum.to_owned(), set.collect()));
        }
        for (name, indices) in rows {
            let insn: u64 = indices.iter().map(|&i| self.original.functions[i].insn).sum();
            let distinct: u64 = indices.iter().map(|&i| self.executed[i].distinct).sum();
            let new: u64 = indices.iter().map(|&i| self.executed[i].new).sum();
            let executed = indices.iter().filter(|&&i| self.executed[i].distinct > 0).count();
            let _ = writeln!(
                text,
                "{name}\t{}\t{insn}\t{executed}\t{distinct}\t{:.2}%\t{}",
                indices.len(),
                percent(distinct, insn),
                self.new_text(new)
            );
        }
    }

    /// Write the table of the families, for the DCM functions, in the sequence of the instructions. O(F log F).
    fn write_families(&self, text: &mut String) {
        let mut families: HashMap<String, [u64; 5]> = HashMap::new();
        for i in self.of_category(Category::Dcm) {
            let f = &self.original.functions[i];
            let row = families.entry(family(&f.demangled)).or_default();
            row[0] += f.insn;
            row[1] += 1;
            if self.mentions[i].claim() == Claim::DocFnStart {
                row[2] += f.insn;
            }
            row[3] += self.executed[i].distinct;
            row[4] += self.executed[i].new;
        }
        let mut rows: Vec<(String, [u64; 5])> = families.into_iter().collect();
        rows.sort_by(|a, b| b.1[0].cmp(&a.1[0]).then_with(|| a.0.cmp(&b.0)));
        let _ = writeln!(
            text,
            "\nFamilies (DCM only, the {TOP_FAMILIES} largest of {}):\nfamily\tinsn\tfunctions\tclaimed\tdistinct\t\
             percent\tnew",
            rows.len()
        );
        for (name, [insn, functions, claimed, distinct, new]) in rows.iter().take(TOP_FAMILIES) {
            let _ = writeln!(
                text,
                "{name}\t{insn}\t{functions}\t{:.0}%\t{distinct}\t{:.2}%\t{}",
                percent(*claimed, *insn),
                percent(*distinct, *insn),
                self.new_text(new)
            );
        }
    }

    /// Write a ranked table of DCM functions, with the key `key` and a filter. O(F log F) for F functions.
    fn write_ranked(
        &self,
        text: &mut String,
        title: &str,
        key: impl Fn(&Executed) -> u64,
        keep: impl Fn(usize) -> bool,
    ) {
        let mut rows: Vec<usize> = self.of_category(Category::Dcm).filter(|&i| keep(i)).collect();
        rows.sort_by(|&a, &b| {
            key(&self.executed[b])
                .cmp(&key(&self.executed[a]))
                .then(self.original.functions[a].ea.cmp(&self.original.functions[b].ea))
        });
        let sum: u64 = rows.iter().map(|&i| key(&self.executed[i])).sum();
        let _ = writeln!(
            text,
            "\n{title} ({} functions, {sum} instructions; the first {TOP_ROWS}):\naddr\tkey\tdistinct\tinsn\tclaim\tname",
            rows.len()
        );
        for &i in rows.iter().take(TOP_ROWS) {
            let f = &self.original.functions[i];
            let e = &self.executed[i];
            let _ = writeln!(
                text,
                "{:#x}\t{}\t{}\t{}\t{}\t{}",
                f.ea,
                key(e),
                e.distinct,
                f.insn,
                self.mentions[i].claim().as_str(),
                f.demangled
            );
        }
    }

    /// Write the executed DCM functions that the port does not mention. O(F log F) for F functions.
    fn write_unmentioned(&self, text: &mut String) {
        self.write_ranked(
            text,
            "Executed DCM functions with no port mention, by executed instructions",
            |e| e.distinct,
            |i| self.executed[i].distinct > 0 && self.mentions[i].claim() == Claim::Absent,
        );
    }

    /// Write the new instructions against the baseline, and the greedy selection of the scenarios. O(F log F).
    fn write_baseline(&self, text: &mut String) {
        let Some(baseline) = self.baseline else { return };
        let dcm: Vec<usize> = self.of_category(Category::Dcm).collect();
        let new: u64 = dcm.iter().map(|&i| self.executed[i].new).sum();
        let functions = dcm.iter().filter(|&&i| self.executed[i].new > 0).count();
        let fresh = dcm
            .iter()
            .filter(|&&i| self.executed[i].new > 0 && self.executed[i].new == self.executed[i].distinct)
            .count();
        let _ = writeln!(
            text,
            "\nBaseline: {} ({} addresses).\nNew DCM instructions against the baseline: {new}, in {functions} functions. \
             The baseline executes no instruction of {fresh} of these functions.",
            baseline.path.display(),
            baseline.addresses.len()
        );
        self.write_ranked(
            text,
            "DCM functions with new instructions, by new instructions",
            |e| e.new,
            |i| self.executed[i].new > 0,
        );
        let _ = writeln!(
            text,
            "\nScenarios that add the most new DCM instructions (greedy, the first {TOP_SCENARIOS}):\nrank\tgain\townnew\t\
             cumulative\tscenario"
        );
        let mut cumulative = 0;
        for (rank, pick) in self.picks.iter().enumerate() {
            cumulative += pick.gain;
            let _ = writeln!(
                text,
                "{}\t{}\t{}\t{cumulative}\t{}",
                rank + 1,
                pick.gain,
                pick.own,
                pick.scenario.display()
            );
        }
    }
}

/// Read the addresses of an `addresses.tsv` file: the first column of each row after the header. O(rows).
///
/// # Errors
///
/// If an address is not hex with `0x`.
pub fn parse_addresses(text: &str) -> Result<HashSet<u64>, String> {
    text.lines()
        .skip(1)
        .filter(|line| !line.is_empty())
        .map(|line| {
            let field = line.split('\t').next().unwrap_or_default();
            field
                .strip_prefix("0x")
                .and_then(|hex| u64::from_str_radix(hex, 16).ok())
                .ok_or_else(|| format!("the address {field:?} is not hex with 0x"))
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::super::original::Feature;
    use super::*;

    /// Make an original with two DCM functions and one thunk.
    fn original() -> Original {
        let feature = |ea: u64, name: &str, end: u64, seg: &str| Feature {
            ea,
            name: name.to_owned(),
            demangled: Some(name.to_owned()),
            chunks: vec![(ea, end)],
            insn: (end - ea) / 2,
            seg: seg.to_owned(),
            thunk: false,
        };
        let features = vec![
            feature(0x100, "a::f(int)", 0x110, ".text"),
            feature(0x200, "b_g(int)", 0x220, ".text"),
            feature(0x300, ".memcpy", 0x302, ".plt"),
        ];
        Original::build(features, &HashMap::new(), &HashMap::new())
    }

    /// Make a run of `scenario` with the given costs.
    fn run(scenario: &str, costs: &[(u64, u64)]) -> Run {
        Run {
            tag: scenario.to_owned(),
            scenario: PathBuf::from(scenario),
            queries: false,
            exit: Some(0),
            reused: false,
            costs: Some(Costs {
                by_address: costs.iter().copied().collect(),
                total: 100,
            }),
        }
    }

    /// The join counts the distinct and dynamic costs, the runs, and the new addresses against the baseline.
    #[test]
    fn compute_joins_the_runs_with_the_functions() {
        let original = original();
        let mut mentions = vec![FunctionMentions::default(); 3];
        mentions[0].doc_fn_start = true;
        let runs = vec![
            run("s1", &[(0x100, 5), (0x102, 1), (0x300, 1), (0x900, 4)]),
            run("s2", &[(0x100, 2), (0x200, 3)]),
        ];
        let baseline = Baseline {
            path: PathBuf::from("b"),
            addresses: HashSet::from([0x100]),
        };
        let report = Report::compute(&original, &mentions, 0, &runs, Some(&baseline));
        assert_eq!(
            report.executed[0],
            Executed {
                distinct: 2,
                dynamic: 8,
                runs: 2,
                new: 1
            }
        );
        assert_eq!(
            report.executed[1],
            Executed {
                distinct: 1,
                dynamic: 3,
                runs: 1,
                new: 1
            }
        );
        assert_eq!(
            report.run_stats[0],
            RunStats {
                addresses: 4,
                dcm: 2,
                dcm_new: 1
            }
        );
        let gains: Vec<(&str, usize)> = report
            .picks
            .iter()
            .map(|p| (p.scenario.to_str().unwrap(), p.gain))
            .collect();
        assert_eq!(gains, vec![("s1", 1), ("s2", 1)]);
        let summary = report.summary();
        assert!(
            summary.contains("DCM logic: 3 of 24 instructions executed (12.50%), in 2 of 2 functions."),
            "{summary}"
        );
        assert!(
            summary.contains("Checks: 1 addresses outside the functions (Ir 4)"),
            "{summary}"
        );
        assert!(
            summary.contains("New DCM instructions against the baseline: 2, in 2 functions."),
            "{summary}"
        );
        assert!(report.addresses_tsv().contains("0x900\t4\t1\t-\n"));
        assert!(
            report
                .functions_tsv()
                .contains("0x100\tdcm\tdoc_fn_start\tS1\tclass a\t8\t2\t8\t2\t1\t")
        );
        assert!(report.runs_tsv().contains("s2\tfalse\t0\tfalse\t100\t2\t2\t1\ts2\n"));
    }

    /// Without a baseline, the new counts are `-`, the summary has no baseline part, and no greedy selection occurs.
    #[test]
    fn without_a_baseline_the_new_counts_are_dashes() {
        let original = original();
        let mentions = vec![FunctionMentions::default(); 3];
        let runs = vec![run("s1", &[(0x100, 5)])];
        let report = Report::compute(&original, &mentions, 0, &runs, None);
        assert!(report.runs_tsv().contains("s1\tfalse\t0\tfalse\t100\t1\t1\t-\ts1\n"));
        assert!(
            report.summary().contains("absent\t2\t24\t1\t1\t4.17%\t-\n"),
            "{}",
            report.summary()
        );
        assert!(!report.summary().contains("Baseline"));
        assert!(report.picks.is_empty());
    }

    /// The greedy selection takes the largest gain first, and the second pick counts only what the first does not have.
    #[test]
    fn greedy_counts_only_the_addresses_that_earlier_picks_do_not_have() {
        let sets = BTreeMap::from([
            (PathBuf::from("a"), HashSet::from([1, 2, 3])),
            (PathBuf::from("b"), HashSet::from([1, 2, 3, 4])),
            (PathBuf::from("c"), HashSet::from([5])),
        ]);
        let picks = greedy(sets, 10);
        let summary: Vec<(&str, usize, usize)> = picks
            .iter()
            .map(|p| (p.scenario.to_str().unwrap(), p.gain, p.own))
            .collect();
        assert_eq!(summary, vec![("b", 4, 4), ("c", 1, 1)]);
    }

    /// The baseline file gives its first column, and a bad address is an error.
    #[test]
    fn parse_addresses_reads_the_first_column() {
        assert_eq!(
            parse_addresses("addr\tir\n0x10\t3\n0x20\t1\n").unwrap(),
            HashSet::from([0x10, 0x20])
        );
        assert!(parse_addresses("addr\n10\n").is_err());
    }
}
