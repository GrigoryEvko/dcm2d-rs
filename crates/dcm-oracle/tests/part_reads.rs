//! The read callbacks of a part child in the solve (task K.3 part d).
//!
//! The geometry of a part child is a plain `DCM2_geometry` with no cache. Thus each value read in the solve of its
//! partition calls `line_point` or `line_direction` of the application. The probe records the return addresses of
//! the original at each of these callbacks, and maps each address to its function in the `.symtab`.

use std::cell::RefCell;
use std::ffi::{c_int, c_void};
use std::path::Path;
use std::rc::Rc;

use object::read::elf::ElfFile64;
use object::{Object, ObjectSymbol, SymbolKind};

use dcm_oracle::frustum::observe_callbacks;
use dcm_oracle::{Runner, Scenario, acquire};

unsafe extern "C" {
    /// The glibc `backtrace` (execinfo.h): write the return addresses of the active frames into `buffer`.
    fn backtrace(buffer: *mut *mut c_void, size: c_int) -> c_int;
}

/// Read a scenario file.
fn scenario(file: &str) -> Scenario {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("scenarios")
        .join(format!("{file}.json"));
    Scenario::read(&path).unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()))
}

/// The function symbols of the `.symtab`, sorted by address: (address, size, name). O(n log n) in the symbols.
fn functions(path: &Path) -> Vec<(u64, u64, String)> {
    let data = std::fs::read(path).expect("read the original library");
    let file = ElfFile64::<object::Endianness>::parse(&*data).expect("parse the original library");
    let mut all: Vec<_> = file
        .symbols()
        .filter(|s| s.kind() == SymbolKind::Text && s.address() != 0)
        .filter_map(|s| s.name().ok().map(|n| (s.address(), s.size(), n.to_owned())))
        .collect();
    all.sort();
    all
}

/// The short name of a mangled name: the identifiers of its nested name, with "::" between them. O(n) in the length.
fn short(mangled: &str) -> String {
    let rest = mangled
        .strip_prefix("_ZNK")
        .or_else(|| mangled.strip_prefix("_ZN"))
        .or_else(|| mangled.strip_prefix("_Z"));
    let Some(mut rest) = rest else {
        return mangled.to_owned();
    };
    let mut parts = Vec::new();
    loop {
        let digits = rest.chars().take_while(char::is_ascii_digit).count();
        let Ok(n) = rest[..digits].parse::<usize>() else { break };
        let Some(id) = rest.get(digits..digits + n) else { break };
        parts.push(id);
        rest = &rest[digits + n..];
    }
    parts.join("::")
}

/// The function that contains the offset `at`, as "name+offset". O(log n).
fn function_at(all: &[(u64, u64, String)], at: u64) -> String {
    let i = all.partition_point(|(a, ..)| *a <= at);
    match i.checked_sub(1).map(|i| &all[i]) {
        Some(&(a, size, ref name)) if at < a + size.max(1) => {
            let s = short(name);
            format!("{}@{:#x}", if s.is_empty() { name.as_str() } else { &s }, at)
        }
        _ => format!("{at:#x}"),
    }
}

/// Print the call chains of the line reads of the solve after the first `steps` steps of `file`: `re_evaluate` if `re`
/// is true, else `evaluate`. Each chain stops at the first function of `DCM2_idimension_system`. The reads of the
/// refresh are not in the result. Return one entry for each read: the callback and the last function of its chain.
/// O(r · f) in the reads and the frames.
fn read_sites(oracle: &dcm_oracle::Oracle, file: &str, steps: usize, re: bool) -> Vec<String> {
    let all = functions(&oracle.paths().library);
    let base = oracle.base();
    let mut s = scenario(file);
    s.steps.truncate(steps);
    let re_evaluate = oracle.api().re_evaluate;
    let evaluate = oracle.api().evaluate;
    let (_, chains) = Runner::original(oracle)
        .run_with(&s, |hook| {
            let chains = Rc::new(RefCell::new(Vec::new()));
            let sink = Rc::clone(&chains);
            let guard = observe_callbacks(move |name| {
                let mut frames = [std::ptr::null_mut(); 64];
                // SAFETY: the buffer has 64 entries.
                let n = unsafe { backtrace(frames.as_mut_ptr(), 64) };
                let n = usize::try_from(n).unwrap_or(0);
                let inside: Vec<u64> = frames[..n]
                    .iter()
                    .map(|f| f.addr().wrapping_sub(base) as u64)
                    .filter(|&o| o < 0x0100_0000)
                    .collect();
                sink.borrow_mut().push((name.to_owned(), inside));
            });
            // SAFETY: the system is active during the hook.
            unsafe {
                if re {
                    re_evaluate(hook.ds(), 1);
                } else {
                    evaluate(hook.ds());
                }
            };
            drop(guard);
            chains.take()
        })
        .expect("run the scenario on the original");
    eprintln!("== {file} after {steps} steps, re_evaluate {re}");
    let mut sites = Vec::new();
    for (i, (name, frames)) in chains.iter().enumerate() {
        let mut chain = Vec::new();
        for &f in frames.iter().skip(1).take(24) {
            let text = function_at(&all, f);
            let stop = text.starts_with("DCM2_idimension_system::") || text.starts_with("DCM2_idim_sys_manager::");
            chain.push(text);
            if stop {
                break;
            }
        }
        if !name.starts_with("line_") || chain.iter().any(|c| c.contains("update_cached_value")) {
            continue;
        }
        eprintln!("{i} {name}: {}", chain.join(" < "));
        let step = chain.last().map_or("", |c| c.split('@').next().unwrap_or(""));
        sites.push(format!(
            "{name} {}",
            step.trim_start_matches("DCM2_idimension_system::")
        ));
    }
    sites
}

/// The line reads of the part child in the first `re_evaluate` of `k3b_shared_fixed_line`, with the first function of
/// `DCM2_idimension_system` in the call chain of each read. Set `PART_READS` to `r5b`, `between`, `erase`, `join`, or
/// `evaluate` to see the chains of the other scenarios of task K.3.
#[test]
fn the_call_chains_of_the_line_reads_of_the_part_child() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let other: &[(&str, usize, bool)] = match std::env::var("PART_READS").as_deref() {
        Ok("r5b") => &[("r5b_comsol_statuses_mode", 3, true)],
        Ok("between") => &[("k3c_between_fixed_line", 4, true)],
        Ok("erase") => &[("k3c_erase_shared_group", 4, true)],
        Ok("join") => &[("k3c_join_shared_line", 8, true)],
        Ok("evaluate") => &[("k3b_shared_fixed_line", 3, false)],
        Ok("vertical") => &[("k3d_shared_vertical_line", 2, true)],
        _ => &[],
    };
    for &(file, steps, re) in other {
        let _ = read_sites(&oracle, file, steps, re);
    }
    let (p, d) = ("line_point", "line_direction");
    let runs: &[(&str, &[&str])] = &[
        ("initialise_nodes", &[d, p]),
        ("initialise_accuracies", &[p]),
        ("update_type_classes_from_constraints", &[d, d, d, p, d, p, d, p, d]),
        ("prune_overconstrained", &[p, d, d, p, d, d, d, p, d, d]),
        ("resolve_more", &[d, p]),
        ("compute_node", &[d, p, d, p]),
        ("set_solved_statuses", &[p, d, p, d, p]),
        ("post_solve_satisfied", &[d, p, p, d, d, p]),
    ];
    let expected: Vec<String> = runs
        .iter()
        .flat_map(|(step, names)| names.iter().map(move |name| format!("{name} {step}")))
        .collect();
    assert_eq!(read_sites(&oracle, "k3b_shared_fixed_line", 2, true), expected);
}
