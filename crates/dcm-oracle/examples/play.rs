//! Play a scenario file on the original library, and write the log.
//!
//! Usage: `cargo run -p dcm-oracle --example play -- SCENARIO.json [--json] [--queries]`
//!
//! Without `--json`, the program writes one line for each entry. With `--json`, it writes the log as
//! JSON, which [`dcm_oracle::Log::from_json`] reads. With `--queries`, the program also registers the query
//! callbacks of [`dcm_oracle::frustum::QUERY_CALLBACKS`].

use std::path::PathBuf;
use std::process::ExitCode;

use dcm_oracle::frustum::QUERY_CALLBACKS;
use dcm_oracle::{Runner, Scenario, acquire};

/// Read the arguments, play the scenario, and write the log to the standard output stream.
fn main() -> ExitCode {
    let arguments: Vec<String> = std::env::args().skip(1).collect();
    let json = arguments.iter().any(|argument| argument == "--json");
    let queries = arguments.iter().any(|argument| argument == "--queries");
    let Some(path) = arguments
        .iter()
        .find(|argument| !argument.starts_with("--"))
        .map(PathBuf::from)
    else {
        eprintln!("usage: play SCENARIO.json [--json] [--queries]");
        return ExitCode::FAILURE;
    };
    let result = Scenario::read(&path).and_then(|scenario| {
        let scenario = if queries {
            scenario.with_callbacks("_with_queries", &QUERY_CALLBACKS)
        } else {
            scenario
        };
        let oracle = acquire()?.ok_or_else(|| dcm_oracle::Error::new("the original library is not available"))?;
        eprintln!("maths functions: {:?}", oracle.maths_providers());
        Runner::original(&oracle).run(&scenario)
    });
    match result {
        Ok(log) if json => match log.to_json() {
            Ok(text) => {
                println!("{text}");
                ExitCode::SUCCESS
            }
            Err(error) => {
                eprintln!("cannot write the log as JSON: {error}");
                ExitCode::FAILURE
            }
        },
        Ok(log) => {
            print!("{log}");
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("{error}");
            ExitCode::FAILURE
        }
    }
}
