//! Read the output of callgrind, and read the instruction starts of `objdump`.
//!
//! The command runs callgrind with `--dump-instr=yes --dump-line=no --compress-pos=no --compress-strings=no`. Then each
//! cost line starts with the absolute instruction address in hex. Callgrind writes the address of a shared object
//! relative to its load bias. For `libdcu2d.so` the first `LOAD` segment has the virtual address 0, thus the address of
//! callgrind is the static address of the file. The report verifies this assumption: each address must be the start
//! of an instruction of `objdump`.

use std::collections::{HashMap, HashSet};
use std::io::{BufRead, BufReader};
use std::path::Path;
use std::process::{Command, Stdio};

/// The self cost of each instruction of one shared object in one callgrind run.
#[derive(Debug, Default, PartialEq, Eq)]
pub struct Costs {
    /// The self `Ir` of each address of the object
    pub by_address: HashMap<u64, u64>,
    /// The self `Ir` of all objects
    pub total: u64,
}

/// Read one callgrind output and return the self costs of the object whose name ends with `suffix`.
///
/// The rules are the rules of the audit script `reduce.py`:
///
/// - A line that starts with `0x` is a cost line: the positions and then the cost of the first event. A missing
///   cost is zero. The `positions:` line gives the number of positions (`instr`, or `instr line`).
/// - The cost line directly after a `calls=` line is the inclusive cost of the call, thus it is not a self cost.
/// - An `ob=` line sets the object of the cost lines that follow. A `cob=` line names only the object of a call.
///
/// The complexity is O(lines).
///
/// # Errors
///
/// If the input cannot be read, a position is relative (the run did not use `--compress-pos=no`), the positions do
/// not include `instr`, or a number is not valid.
pub fn reduce(input: impl BufRead, suffix: &str) -> Result<Costs, String> {
    let mut costs = Costs::default();
    let mut positions = 1;
    let mut in_object = false;
    let mut skip_next = false;
    for line in input.lines() {
        let line = line.map_err(|e| format!("cannot read the callgrind output: {e}"))?;
        if line.starts_with("0x") {
            if skip_next {
                skip_next = false;
                continue;
            }
            let mut fields = line.split_ascii_whitespace();
            let address = fields.next().unwrap_or_default();
            let cost = match fields.nth(positions - 1) {
                Some(text) => text
                    .parse::<u64>()
                    .map_err(|e| format!("the cost line {line:?}: {e}"))?,
                None => 0,
            };
            costs.total += cost;
            if in_object && cost > 0 {
                let address = u64::from_str_radix(&address[2..], 16).map_err(|e| format!("the line {line:?}: {e}"))?;
                *costs.by_address.entry(address).or_default() += cost;
            }
        } else if let Some(name) = line.strip_prefix("ob=") {
            in_object = name.ends_with(suffix);
        } else if line.starts_with("calls=") {
            skip_next = true;
        } else if let Some(list) = line.strip_prefix("positions:") {
            let names: Vec<&str> = list.split_ascii_whitespace().collect();
            if names.first() != Some(&"instr") {
                return Err(format!(
                    "the positions are {list:?}. Run callgrind with --dump-instr=yes"
                ));
            }
            positions = names.len();
        } else if line.starts_with(['+', '-', '*']) {
            return Err(format!(
                "a relative position {line:?}. Run callgrind with --compress-pos=no"
            ));
        }
    }
    Ok(costs)
}

/// Read one callgrind output file. Refer to [`reduce`].
///
/// # Errors
///
/// If the file cannot be opened, or [`reduce`] fails.
pub fn reduce_file(path: &Path, suffix: &str) -> Result<Costs, String> {
    let file = std::fs::File::open(path).map_err(|e| format!("cannot open {}: {e}", path.display()))?;
    reduce(BufReader::new(file), suffix).map_err(|e| format!("{}: {e}", path.display()))
}

/// Return the address of an instruction line of `objdump -d --no-show-raw-insn -w`, for example
/// `  5a3b2c:\tmov ...`, or `None` for a different line.
pub fn instruction_address(line: &str) -> Option<u64> {
    let (head, _) = line.split_once(":\t")?;
    let hex = head.trim_start();
    (!hex.is_empty() && hex.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f')))
        .then(|| u64::from_str_radix(hex, 16).ok())
        .flatten()
}

/// Return the number of `addresses` that are not the start of an instruction of `library`, with `objdump -d`.
///
/// The output of `objdump` streams through, thus the memory is O(addresses). The time is O(instructions).
///
/// # Errors
///
/// If `objdump` cannot run or fails.
pub fn not_instruction_starts(library: &Path, addresses: &HashSet<u64>) -> Result<usize, String> {
    let mut child = Command::new("objdump")
        .args(["-d", "--no-show-raw-insn", "-w"])
        .arg(library)
        .stdout(Stdio::piped())
        .spawn()
        .map_err(|e| format!("cannot run objdump: {e}. Install binutils"))?;
    let stdout = child.stdout.take().expect("the stdout of objdump is piped");
    let mut found = HashSet::new();
    for line in BufReader::new(stdout).lines() {
        let line = line.map_err(|e| format!("cannot read the output of objdump: {e}"))?;
        if let Some(address) = instruction_address(&line).filter(|a| addresses.contains(a)) {
            found.insert(address);
        }
    }
    let status = child.wait().map_err(|e| format!("objdump failed: {e}"))?;
    if !status.success() {
        return Err(format!("objdump failed on {} with {status}", library.display()));
    }
    Ok(addresses.len() - found.len())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A callgrind output with two objects, a call, and a zero cost.
    const OUTPUT: &str = "\
version: 1
positions: instr
events: Ir
ob=/lib/libc.so.6
fn=memcpy
0x1000 7
ob=/home/x/libdcu2d.so
fn=f
0x5a3b2c 3
0x5a3b30 2
cob=/lib/libc.so.6
cfn=memcpy
calls=1 0x1000
0x5a3b34 7
0x5a3b38
0x5a3b2c 1
totals: 20
";

    /// Only the self costs of the object count, and the inclusive cost of the call does not.
    #[test]
    fn reduce_keeps_the_self_costs_of_the_object() {
        let costs = reduce(OUTPUT.as_bytes(), "libdcu2d.so").unwrap();
        assert_eq!(costs.total, 13);
        assert_eq!(costs.by_address, HashMap::from([(0x5a_3b2c, 4), (0x5a_3b30, 2)]));
    }

    /// A relative position or a line number position is an error with the option to use.
    #[test]
    fn reduce_rejects_the_wrong_options() {
        let relative = "positions: instr\nob=libdcu2d.so\n0x10 1\n+4 2\n";
        assert!(
            reduce(relative.as_bytes(), "libdcu2d.so")
                .unwrap_err()
                .contains("--compress-pos=no")
        );
        let lines = "positions: line\n";
        assert!(
            reduce(lines.as_bytes(), "libdcu2d.so")
                .unwrap_err()
                .contains("--dump-instr=yes")
        );
    }

    /// With two positions, the cost is the third field.
    #[test]
    fn reduce_reads_the_cost_after_two_positions() {
        let text = "positions: instr line\nob=libdcu2d.so\n0x10 12 5\n";
        let costs = reduce(text.as_bytes(), "libdcu2d.so").unwrap();
        assert_eq!(costs.by_address, HashMap::from([(0x10, 5)]));
    }

    /// Only an instruction line of objdump gives an address.
    #[test]
    fn instruction_address_reads_only_instruction_lines() {
        assert_eq!(instruction_address("  5a3b2c:\tmov    %rax,%rbx"), Some(0x5a_3b2c));
        assert_eq!(instruction_address("00000000001fc000 <.init>:"), None);
        assert_eq!(instruction_address("Disassembly of section .text:"), None);
    }

    /// A file gives the same costs as the text, and a missing file is an error with its path.
    #[test]
    fn reduce_file_reads_a_file() {
        let path = std::env::temp_dir().join(format!("xtask-callgrind-{}.out", std::process::id()));
        std::fs::write(&path, OUTPUT).unwrap();
        let costs = reduce_file(&path, "libdcu2d.so");
        std::fs::remove_file(&path).unwrap();
        assert_eq!(costs.unwrap().total, 13);
        assert!(
            reduce_file(Path::new("/nonexistent/x.out"), "x")
                .unwrap_err()
                .contains("/nonexistent/x.out")
        );
    }

    /// In the disassembly of the test program, address 0 is not an instruction start. A missing library is an error.
    #[test]
    fn not_instruction_starts_counts_the_addresses_that_objdump_does_not_show() {
        let program = std::env::current_exe().unwrap();
        assert_eq!(not_instruction_starts(&program, &HashSet::from([0])).unwrap(), 1);
        assert!(not_instruction_starts(Path::new("/nonexistent/lib.so"), &HashSet::new()).is_err());
    }
}
