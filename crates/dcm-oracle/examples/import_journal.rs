//! Make a scenario from a journal of the original DCM, or write the normal form of a journal.
//!
//! Usage:
//!
//! - `cargo run -p dcm-oracle --example import_journal -- scenario JOURNAL NAME OUT.json [DESCRIPTION]`: write the
//!   scenario of the journal to `OUT.json`, and write the counts to the standard output stream.
//! - `cargo run -p dcm-oracle --example import_journal -- normal JOURNAL`: write the normal form of the journal, one line
//!   for each entry, to the standard output stream. Compare two normal forms with `diff`.
//!
//! Refer to the module [`dcm_oracle::journal_import`] for the full procedure.

use std::process::ExitCode;

use dcm_oracle::Error;
use dcm_oracle::journal_import::{import, normal_form, parse_journal};

/// Read the arguments and do the command.
fn main() -> ExitCode {
    let arguments: Vec<String> = std::env::args().skip(1).collect();
    let result = match arguments.iter().map(String::as_str).collect::<Vec<_>>().as_slice() {
        ["scenario", journal, name, out, rest @ ..] => scenario(journal, name, out, rest.first().copied()),
        ["normal", journal] => normal(journal),
        _ => Err(Error::new(
            "usage: import_journal scenario JOURNAL NAME OUT.json [DESCRIPTION] | import_journal normal JOURNAL",
        )),
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("{error}");
            ExitCode::FAILURE
        }
    }
}

/// Read a journal file.
fn read(journal: &str) -> Result<String, Error> {
    std::fs::read_to_string(journal).map_err(|error| Error::new(format!("cannot read the journal {journal}: {error}")))
}

/// Write the scenario of the journal to the file `out`, with two spaces of indent.
fn scenario(journal: &str, name: &str, out: &str, description: Option<&str>) -> Result<(), Error> {
    let import = import(&read(journal)?, name, description.unwrap_or_default())?;
    let text = serde_json::to_string_pretty(&import.scenario)
        .map_err(|error| Error::new(format!("cannot write the scenario as JSON: {error}")))?;
    std::fs::write(out, text + "\n").map_err(|error| Error::new(format!("cannot write {out}: {error}")))?;
    println!(
        "{name}: {} geometries, {} dimensions, {} steps ({} from API entries, {} edits), {} callbacks, {} default \
         callbacks, profile {:?}",
        import.scenario.geometry.len(),
        import.scenario.dimensions.len(),
        import.scenario.steps.len(),
        import.api_steps,
        import.edits,
        import.callbacks,
        import.defaults,
        import.scenario.profile
    );
    Ok(())
}

/// Write the normal form of the journal.
fn normal(journal: &str) -> Result<(), Error> {
    for line in normal_form(&parse_journal(&read(journal)?)?) {
        println!("{line}");
    }
    Ok(())
}
