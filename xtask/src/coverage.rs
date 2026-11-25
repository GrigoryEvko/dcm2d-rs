//! The coverage check: compare the exports of the C library with the specification.

use crate::codegen::implemented_capi;
use crate::spec::Spec;
use std::collections::BTreeSet;
use std::env;
use std::path::{Path, PathBuf};
use std::process::Command;

/// Return the defined dynamic symbols of a shared library that start with `DCM`.
///
/// This reads the symbol table with `nm`. It does not load or run the library.
fn exports(library: &Path) -> Result<BTreeSet<String>, String> {
    let output = Command::new("nm")
        .args(["-D", "--defined-only"])
        .arg(library)
        .output()
        .map_err(|e| format!("cannot run nm: {e}. Install binutils"))?;
    if !output.status.success() {
        return Err(format!(
            "nm failed on {}: {}",
            library.display(),
            String::from_utf8_lossy(&output.stderr)
        ));
    }
    Ok(String::from_utf8_lossy(&output.stdout)
        .lines()
        .filter_map(|line| line.split_whitespace().nth(2))
        .filter(|name| name.starts_with("DCM"))
        .map(str::to_owned)
        .collect())
}

/// Print one difference of two name sets, and return true if it is empty.
fn report(label: &str, names: &BTreeSet<&String>) -> bool {
    if names.is_empty() {
        return true;
    }
    println!("{label} ({}):", names.len());
    for name in names {
        println!("    {name}");
    }
    false
}

/// Build the C library, and compare its exports with the specification and, optionally, with the original.
///
/// # Errors
///
/// If the build fails, or `nm` cannot read a library.
pub fn run(root: &Path, spec: &Spec, original: Option<&Path>) -> Result<bool, String> {
    let cargo = env::var("CARGO").unwrap_or_else(|_| "cargo".to_owned());
    let status = Command::new(cargo)
        .args(["build", "--quiet", "--package", "dcm-capi"])
        .current_dir(root)
        .status()
        .map_err(|e| format!("cannot run cargo: {e}"))?;
    if !status.success() {
        return Err("the build of dcm-capi failed".to_owned());
    }
    let target = env::var_os("CARGO_TARGET_DIR").map_or_else(|| root.join("target"), PathBuf::from);
    let exported = exports(&target.join("debug/libdcm_capi.so"))?;
    let variables = spec.variables.iter().map(|v| v.name.clone());
    let expected: BTreeSet<String> = spec
        .capi
        .iter()
        .filter(|f| f.status == "ok")
        .map(|f| f.name.clone())
        .chain(variables.clone())
        .collect();
    let excluded: Vec<&str> = spec
        .capi
        .iter()
        .filter(|f| f.status == "excluded")
        .map(|f| f.name.as_str())
        .collect();
    let implemented = implemented_capi(root)?;
    println!(
        "C symbols: {} in the specification ({} variables), {} exported, {} functions implemented, {} stubs",
        expected.len(),
        spec.variables.len(),
        exported.len(),
        implemented.len(),
        expected.len().saturating_sub(implemented.len() + spec.variables.len())
    );
    println!("Excluded by the specification: {}", excluded.join(", "));
    let mut ok = report(
        "In the specification but not exported",
        &expected.difference(&exported).collect(),
    );
    ok &= report(
        "Exported but not in the specification",
        &exported.difference(&expected).collect(),
    );
    if let Some(original) = original {
        let theirs = exports(original)?;
        let all: BTreeSet<String> = spec.capi.iter().map(|f| f.name.clone()).chain(variables).collect();
        println!("The original library exports {} DCM symbols", theirs.len());
        ok &= report(
            "In the original but not in the specification",
            &theirs.difference(&all).collect(),
        );
        ok &= report(
            "In the specification but not in the original",
            &all.difference(&theirs).collect(),
        );
    }
    Ok(ok)
}
