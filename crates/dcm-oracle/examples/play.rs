//! Play a scenario file on the original library, and write the log.
//!
//! Usage: `cargo run -p dcm-oracle --example play -- SCENARIO.json [--json] [--queries] [--port | --cpp]`
//!
//! Without `--json`, the program writes one line for each entry. With `--json`, it writes the log as
//! JSON, which [`dcm_oracle::Log::from_json`] reads. With `--queries`, the program also registers the query
//! callbacks of [`dcm_oracle::frustum::QUERY_CALLBACKS`]. With `--port`, the program plays the scenario on the port
//! ([`dcm_oracle::port::PortRunner`]) and not on the original. Thus the two logs of a scenario can be compared line
//! for line. With `--cpp`, the program plays the scenario on the original through the C++ methods of
//! `dimension_system` ([`dcm_oracle::DcmApi::load_cpp`] and [`dcm_oracle::Runner::cpp_calls`]). The environment
//! variable `DCM_PLAY_CPP` with any value has the same effect.

use std::path::PathBuf;
use std::process::ExitCode;

use dcm_oracle::frustum::QUERY_CALLBACKS;
use dcm_oracle::port::PortRunner;
use dcm_oracle::{DcmApi, Runner, Scenario, acquire};

/// The environment variable that selects the C++ path as `--cpp` does, for a tool that starts the program with the
/// scenario as its only argument (for example the block tracer of task C.1eh).
const CPP_VARIABLE: &str = "DCM_PLAY_CPP";

/// Read the arguments, play the scenario, and write the log to the standard output stream.
fn main() -> ExitCode {
    let arguments: Vec<String> = std::env::args().skip(1).collect();
    let json = arguments.iter().any(|argument| argument == "--json");
    let queries = arguments.iter().any(|argument| argument == "--queries");
    let port = arguments.iter().any(|argument| argument == "--port");
    let cpp = arguments.iter().any(|argument| argument == "--cpp") || std::env::var_os(CPP_VARIABLE).is_some();
    let Some(path) = arguments
        .iter()
        .find(|argument| !argument.starts_with("--"))
        .map(PathBuf::from)
    else {
        eprintln!("usage: play SCENARIO.json [--json] [--queries] [--port | --cpp]");
        return ExitCode::FAILURE;
    };
    let result = Scenario::read(&path).and_then(|scenario| {
        let scenario = if queries {
            scenario.with_callbacks("_with_queries", &QUERY_CALLBACKS)
        } else {
            scenario
        };
        if port {
            let run = PortRunner.run(&scenario)?;
            if let Some(stop) = &run.stop {
                eprintln!("the port stops: {stop:?}");
            }
            return Ok(run.log);
        }
        let oracle = acquire()?.ok_or_else(|| dcm_oracle::Error::new("the original library is not available"))?;
        eprintln!("maths functions: {:?}", oracle.maths_providers());
        if cpp {
            let library = oracle.library();
            let api = DcmApi::load_cpp(library)?;
            return Runner::with_library(&api, oracle.label(), library)
                .cpp_calls(library)
                .run(&scenario);
        }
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
