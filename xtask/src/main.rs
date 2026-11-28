//! Development tasks of the dcm-rs workspace.
//!
//! - `cargo xtask gen`: make the generated files from `spec/*.json`
//! - `cargo xtask gen --check`: make sure that the generated files agree with `spec/*.json`
//! - `cargo xtask coverage [--original PATH]`: compare the exports of the C library with the
//!   specification, and with the original library if you give its path.
//! - `cargo xtask coverage --out DIR [OPTIONS] SCENARIO...`: measure which code of the original library the
//!   scenarios execute. Refer to the module `executed` for the options.

mod codegen;
mod coverage;
mod executed;
mod spec;
mod types;

use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode, Stdio};
use std::{env, fs};

/// Return the root of the workspace.
fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("xtask is in the workspace root")
        .to_path_buf()
}

/// Format Rust source text with `rustfmt`.
fn rustfmt(text: &str, root: &Path) -> Result<String, String> {
    let mut child = Command::new("rustfmt")
        .args(["--edition", "2024"])
        .current_dir(root)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|e| format!("cannot run rustfmt: {e}. Install it with `rustup component add rustfmt`"))?;
    child
        .stdin
        .take()
        .expect("the stdin of rustfmt is piped")
        .write_all(text.as_bytes())
        .map_err(|e| format!("cannot write to rustfmt: {e}"))?;
    let output = child.wait_with_output().map_err(|e| format!("rustfmt failed: {e}"))?;
    if !output.status.success() {
        return Err(format!(
            "rustfmt rejected generated code: {}",
            String::from_utf8_lossy(&output.stderr)
        ));
    }
    String::from_utf8(output.stdout).map_err(|e| format!("rustfmt gave text that is not UTF-8: {e}"))
}

/// Make the generated files, or make sure that they agree with the specification.
fn generate(root: &Path, check: bool) -> Result<bool, String> {
    let spec = spec::Spec::load(&root.join("spec"))?;
    let mut ok = true;
    for output in codegen::all(&spec, root)? {
        let content = if output.rust {
            rustfmt(&output.content, root)?
        } else {
            output.content
        };
        let path = root.join(&output.path);
        let current = fs::read_to_string(&path).unwrap_or_default();
        if current == content {
            continue;
        }
        if check {
            println!(
                "{} does not agree with spec/*.json. Run `cargo xtask gen`.",
                output.path.display()
            );
            ok = false;
        } else {
            fs::create_dir_all(path.parent().expect("a generated file is in a directory"))
                .map_err(|e| format!("cannot make the directory of {}: {e}", path.display()))?;
            fs::write(&path, content).map_err(|e| format!("cannot write {}: {e}", path.display()))?;
            println!("wrote {}", output.path.display());
        }
    }
    Ok(ok)
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    let root = root();
    let result = match args.iter().map(String::as_str).collect::<Vec<_>>().as_slice() {
        ["gen"] => generate(&root, false),
        ["gen", "--check"] => generate(&root, true),
        ["coverage"] => spec::Spec::load(&root.join("spec")).and_then(|s| coverage::run(&root, &s, None)),
        ["coverage", "--original", path] => {
            spec::Spec::load(&root.join("spec")).and_then(|s| coverage::run(&root, &s, Some(Path::new(path))))
        }
        ["coverage", rest @ ..] => executed::run(&root, rest),
        _ => Err(format!(
            "usage: cargo xtask gen [--check] | cargo xtask coverage [--original PATH] | {}",
            executed::USAGE
        )),
    };
    match result {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::FAILURE,
        Err(message) => {
            eprintln!("xtask: {message}");
            ExitCode::FAILURE
        }
    }
}
