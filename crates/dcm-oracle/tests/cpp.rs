//! Play each recorded scenario through the C++ methods of `dimension_system`, in the drop-in `libdcu2d.so` of
//! `dcm-cpp` and in the original, and compare the two logs.
//!
//! [`DcmApi::load_cpp`] makes the table of the runner from the C++ methods. Its adapters keep the methods in a variable
//! of the process, and a fatal stop of the drop-in library stops the process. Thus each library plays in a child process:
//! this test program with the ignored test `child_process` and the variable `DCM_CPP_CHILD`. The child writes the log
//! as JSON to the standard output.
//!
//! The stop rule is the rule of `tests/capi.rs`: the parent plays the scenario on the port first (`PortRunner`).
//!
//! - If the port does all steps, the two children play all steps and the delete.
//! - If the port panics in step k, the two children play the steps up to step k. The system of the drop-in becomes
//!   failed in step k, as the system of `libdcm_capi.so` does.
//! - If the port stops before step k, the two children play only the steps before step k.
//!
//! When the port stops, the comparisons use only the entries of the port log, plus the two registration entries.
//!
//! Each test makes three comparisons:
//!
//! - The log of the original through its C++ methods with the record of the original through its C functions. The two
//!   must be equal. This comparison makes sure of the adapters of the oracle.
//! - The log of the drop-in library with the log of the original, with the known differences of `dcm_oracle::known`.
//! - The log of the drop-in library without the registration entries with the log of the port.
//!
//! The scenarios have no step that the C++ interface cannot express: [`DcmApi::load_cpp`] gives each function of the
//! table. If the original is missing, each test stops with no error. Run the tests with
//! `cargo test -p dcm-oracle --test cpp -- --nocapture`.
//!
//! The number of compared entries must not be less than the floor of the scenario variant in `dcm_oracle::floors`
//! plus the registration entries.

use std::ffi::{CStr, c_int, c_void};
use std::path::{Path, PathBuf};
use std::process::Command;

use dcm_oracle::floors;
use dcm_oracle::frustum::QUERY_CALLBACKS;
use dcm_oracle::known::{REGISTRATION_ENTRIES, capi_index, known_difference};
use dcm_oracle::port::{PortRunner, without_registration};
use dcm_oracle::{DcmApi, Entry, Library, Log, Paths, Runner, Scenario, acquire, first_difference};

/// The suffix of the name of the variant that registers the query callbacks.
const QUERIES_SUFFIX: &str = "_with_queries";

/// The variable that tells the test `child_process` what to play: `library:file:queries:steps`.
const CHILD_VARIABLE: &str = "DCM_CPP_CHILD";

/// The variable that gives the path of the drop-in library. The default is `libdcu2d.so` in the directory of this
/// test program, where Cargo writes the dev-dependency `dcm-cpp`.
const LIBRARY_VARIABLE: &str = "DCM_CPP_LIBRARY";

/// The text before the log on the standard output of the child process.
const BEGIN: &str = "<<dcm-cpp-log>>";

/// The text after the log on the standard output of the child process.
const END: &str = "<</dcm-cpp-log>>";

/// The start of the cause of a stop of the port in a step, from `PortRunner`.
const PANICKED: &str = "the port panicked";

/// The library that a child process plays.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Which {
    /// The original `libdcu2d.so`, opened with its runtime libraries by `dcm_oracle::acquire`
    Original,
    /// The drop-in `libdcu2d.so` of `dcm-cpp`
    DropIn,
}

impl Which {
    /// The name of the library in [`CHILD_VARIABLE`].
    const fn name(self) -> &'static str {
        match self {
            Self::Original => "original",
            Self::DropIn => "drop-in",
        }
    }
}

/// Read a scenario file, or its variant with the query callbacks if `queries` is set.
fn scenario(file: &str, queries: bool) -> Scenario {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("scenarios")
        .join(format!("{file}.json"));
    let scenario = Scenario::read(&path).unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()));
    if queries {
        scenario.with_callbacks(QUERIES_SUFFIX, &QUERY_CALLBACKS)
    } else {
        scenario
    }
}

/// Return the record of a scenario on the original through its C functions, with `libm.so.6`.
fn record(name: &str) -> Log {
    let path: PathBuf = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("records")
        .join(format!("{name}.json"));
    let text = std::fs::read_to_string(&path).unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()));
    Log::from_json(&text).expect("read the record")
}

/// Return the path of the drop-in library.
fn drop_in_path() -> PathBuf {
    if let Some(path) = std::env::var_os(LIBRARY_VARIABLE) {
        return path.into();
    }
    let program = std::env::current_exe().expect("find the path of the test program");
    program
        .parent()
        .expect("the test program is in a directory")
        .join("libdcu2d.so")
}

/// Play `scenario` through the C++ methods of one library in this process.
fn play(which: Which, scenario: &Scenario) -> Log {
    match which {
        Which::Original => {
            let oracle = acquire()
                .expect("open the original")
                .expect("the parent makes sure that the original is there");
            let api = DcmApi::load_cpp(oracle.library()).expect("load the C++ methods of the original");
            let label = format!("{} (C++ methods)", oracle.label());
            Runner::with_library(&api, label, oracle.library())
                .cpp_calls(oracle.library())
                .run(scenario)
                .unwrap_or_else(|error| panic!("cannot play {}: {error}", scenario.name))
        }
        Which::DropIn => {
            let path = drop_in_path();
            let library = Library::open(&path)
                .unwrap_or_else(|error| panic!("cannot open the drop-in library {}: {error}", path.display()));
            let api = DcmApi::load_cpp(&library).expect("load the C++ methods of the drop-in library");
            // A step `call` calls the C++ method of each function of `dcm_oracle::cpp::CALL_METHODS` that the drop-in
            // library exports, and the C function of the others. A stub stops the run before the call.
            let log = Runner::with_library(&api, "libdcu2d.so (dcm-cpp, C++ methods)", &library)
                .cpp_calls(&library)
                .stop_at_stubs()
                .run(scenario)
                .unwrap_or_else(|error| panic!("cannot play {}: {error}", scenario.name));
            // The process ends with the library open. A close of the library is not necessary, and it runs no Rust
            // code.
            std::mem::forget(library);
            log
        }
    }
}

/// The file name of the request that stops the drop-in library with a null object, not a scenario.
const FATAL_REQUEST: &str = "fatal";

/// The mangled name of the method that the request calls: `dimension_system::replace_spline(g_node *, DCM_bs_data *)`
/// (0x39d950).
const FATAL_METHOD: &CStr = c"_ZN16dimension_system14replace_splineEP6g_nodeP11DCM_bs_data";

/// Call [`FATAL_METHOD`] of the drop-in library with a null object. The method reads no other argument: the C function
/// that it calls stops the process because the system is null.
fn call_with_null_object() -> ! {
    let path = drop_in_path();
    let library = Library::open(&path)
        .unwrap_or_else(|error| panic!("cannot open the drop-in library {}: {error}", path.display()));
    let address = library
        .symbol(FATAL_METHOD)
        .expect("the drop-in library exports the method");
    // SAFETY: the symbol is a method with `this`, a g node pointer, and a data pointer. With a null `this`, it reads no
    // other argument.
    let method = unsafe {
        std::mem::transmute::<*mut c_void, unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_void) -> c_int>(
            address.as_ptr(),
        )
    };
    let null = std::ptr::null_mut();
    // SAFETY: refer to the transmute. The method does not return.
    unsafe { method(null, null, null) };
    panic!("the method {} returned", FATAL_METHOD.to_string_lossy())
}

/// The work of the child process: play the first steps of one scenario through the C++ methods of one library, and
/// write the log as JSON between [`BEGIN`] and [`END`]. Without the variable [`CHILD_VARIABLE`], the test does nothing.
/// The file name [`FATAL_REQUEST`] calls a method of the drop-in library with a null object.
#[test]
#[ignore = "a test of the scenarios starts this test in a child process"]
fn child_process() {
    let Ok(request) = std::env::var(CHILD_VARIABLE) else {
        return;
    };
    let parts: Vec<&str> = request.split(':').collect();
    let &[library, file, queries, steps] = parts.as_slice() else {
        panic!("{CHILD_VARIABLE} must be library:file:queries:steps, not {request}");
    };
    let which = [Which::Original, Which::DropIn]
        .into_iter()
        .find(|which| which.name() == library)
        .unwrap_or_else(|| panic!("the library {library} is not \"original\" or \"drop-in\""));
    if file == FATAL_REQUEST {
        call_with_null_object();
    }
    let mut scenario = scenario(file, queries == "1");
    let steps: usize = steps
        .parse()
        .unwrap_or_else(|error| panic!("the step count {steps} is not a number: {error}"));
    scenario.steps.truncate(steps);
    let log = play(which, &scenario);
    println!("{BEGIN}{}{END}", log.to_json().expect("write the log as JSON"));
}

/// Play the first `steps` steps of a scenario through one library in a child process, and return the log or the cause
/// of a failure.
fn run_child(which: Which, file: &str, queries: bool, steps: usize) -> Result<Log, String> {
    let program = std::env::current_exe().map_err(|error| format!("cannot find the test program: {error}"))?;
    let output = Command::new(program)
        .args([
            "child_process",
            "--exact",
            "--ignored",
            "--nocapture",
            "--test-threads=1",
            "--quiet",
        ])
        .env(
            CHILD_VARIABLE,
            format!("{}:{file}:{}:{steps}", which.name(), u8::from(queries)),
        )
        .output()
        .map_err(|error| format!("cannot start the child process: {error}"))?;
    let stdout = String::from_utf8_lossy(&output.stdout);
    let json = stdout
        .split_once(BEGIN)
        .and_then(|(_, rest)| rest.split_once(END))
        .map(|(json, _)| json);
    match json {
        Some(json) if output.status.success() => {
            Log::from_json(json).map_err(|error| format!("cannot read the log of the child process: {error}"))
        }
        _ => {
            let stderr = String::from_utf8_lossy(&output.stderr);
            let lines: Vec<&str> = stderr.lines().collect();
            let tail = lines[lines.len().saturating_sub(12)..].join("\n");
            Err(format!(
                "the child process of the {} library ended with {}. The end of its standard error stream:\n{tail}",
                which.name(),
                output.status
            ))
        }
    }
}

/// Return `true` if the original and its runtime libraries are at their paths. Else write the cause.
fn original_is_there() -> bool {
    let paths = Paths::from_environment().expect("read the paths of the original");
    match paths.first_missing() {
        None => true,
        Some(missing) => {
            eprintln!("the test stops with no error, because {} is missing", missing.display());
            false
        }
    }
}

/// Play a scenario through the C++ methods of the drop-in library and of the original, and compare the logs. Panic
/// with the first difference.
fn check(file: &str, queries: bool) {
    if !original_is_there() {
        return;
    }
    let scenario = scenario(file, queries);
    let port = PortRunner.run(&scenario).expect("run the scenario on the port");
    let stop = port.stop.as_ref().map_or_else(
        || "the port did all steps".to_owned(),
        |stop| format!("the port stopped at step {} ({}): {}", stop.index, stop.op, stop.cause),
    );
    let steps = port.stop.as_ref().map_or(scenario.steps.len(), |stop| {
        let end = if stop.cause.starts_with(PANICKED) {
            stop.index + 1
        } else {
            stop.index
        };
        end.min(scenario.steps.len())
    });
    let mut ours = run_child(Which::DropIn, file, queries, steps).unwrap_or_else(|cause| {
        panic!(
            "{}: the drop-in library stopped the process. {stop}.\n{cause}",
            scenario.name
        )
    });
    let mut theirs = run_child(Which::Original, file, queries, steps)
        .unwrap_or_else(|cause| panic!("{}: the original stopped the process. {stop}.\n{cause}", scenario.name));
    if let Some(stop) = &port.stop {
        let cut = port.log.entries.len() + REGISTRATION_ENTRIES;
        // After a panic, the failed system gives its failure values and makes no callback, also in the destructor.
        let callback = ours
            .entries
            .get(cut..)
            .unwrap_or_default()
            .iter()
            .find(|entry| matches!(entry, Entry::Callback { .. }));
        assert!(
            !stop.cause.starts_with(PANICKED) || callback.is_none(),
            "{}: the failed system made a callback after the panic: {callback:?}",
            scenario.name
        );
        ours.entries.truncate(cut);
        theirs.entries.truncate(cut);
    }

    // The C++ methods of the original agree with its C functions.
    let mut expected = record(&scenario.name);
    assert_eq!(
        expected.callbacks, theirs.callbacks,
        "the registered callbacks of {} are different",
        scenario.name
    );
    expected.entries.truncate(theirs.entries.len());
    if let Some(difference) = first_difference(&expected, &theirs) {
        panic!(
            "{}: the C++ methods of the original are different from its record. {stop}\n{difference}",
            scenario.name
        );
    }

    // The drop-in library agrees with the original, except for a known difference of the core.
    let difference = first_difference(&theirs, &ours);
    let known = known_difference(&scenario.name).map(|(index, task)| (capi_index(index), task));
    match (difference, known) {
        (None, None) => {}
        (Some(difference), Some((index, task))) if difference.index == index => {
            eprintln!(
                "{}: the known difference at entry {index} remains ({task})",
                scenario.name
            );
        }
        (Some(difference), _) => panic!(
            "{}: the drop-in library is different from the original. {stop}\n{difference}",
            scenario.name
        ),
        (None, Some((index, task))) => panic!(
            "{}: the known difference at entry {index} ({task}) is gone: remove it from dcm_oracle::known",
            scenario.name
        ),
    }

    // The comparison covers the length too: a log of the drop-in library that is shorter or longer is a difference.
    if let Some(difference) = first_difference(&port.log, &without_registration(&ours)) {
        panic!(
            "{}: the drop-in library is different from the port. {stop}\n{difference}",
            scenario.name
        );
    }
    eprintln!(
        "{}: {} entries compared through the C++ methods. {stop}",
        scenario.name,
        ours.entries.len()
    );
    assert_floor(&scenario.name, ours.entries.len(), &stop);
}

/// Panic if the number of entries compared through the C++ methods of the drop-in library is less than the floor of
/// the scenario variant. This floor is the floor of `dcm_oracle::floors` plus the registration entries.
fn assert_floor(scenario: &str, count: usize, stop: &str) {
    if let Err(message) = floors::check(scenario, floors::library_floor(scenario), count, stop) {
        panic!("{message}");
    }
}

/// Make one test for a scenario and one for its variant with the query callbacks, and the list `TESTED` of the
/// scenario names.
macro_rules! cpp_tests {
    ($($file:ident),* $(,)?) => {
        /// The scenario names that have a test, in the order of the macro call.
        const TESTED: &[&str] = &[$(stringify!($file)),*];
        mod plain {
            $(
                /// The scenario file through the C++ methods of the drop-in library agrees with the original.
                #[test]
                fn $file() {
                    super::check(stringify!($file), false);
                }
            )*
        }
        mod with_queries {
            $(
                /// The variant with the query callbacks through the C++ methods of the drop-in library agrees with the
                /// original.
                #[test]
                fn $file() {
                    super::check(stringify!($file), true);
                }
            )*
        }
    };
}

dcm_oracle::for_each_scenario!(cpp_tests);

/// Each scenario file has a test above.
#[test]
fn each_scenario_file_has_a_test() {
    let mut files: Vec<String> = std::fs::read_dir(Path::new(env!("CARGO_MANIFEST_DIR")).join("scenarios"))
        .expect("read the scenario directory")
        .map(|entry| entry.expect("read a directory entry").path())
        .filter(|path| path.extension().is_some_and(|extension| extension == "json"))
        .filter_map(|path| path.file_stem().map(|stem| stem.to_string_lossy().into_owned()))
        .collect();
    files.sort();
    let mut tested = TESTED.to_vec();
    tested.sort_unstable();
    assert_eq!(files, tested, "add each new scenario file to dcm_oracle::scenario_list");
}

/// The variable that tells the test `enquire_child_process` which library to examine.
const ENQUIRE_VARIABLE: &str = "DCM_CPP_ENQUIRE";

/// The fields of the table that the test of `enquire_frustum_functions` registers: fields with a default (12, 29, 116,
/// 118, 119, and 121) and fields with no default (0, 1, and 44). The library calls none of them, because the system
/// gets no node. The table has no pair of a deprecated field and its replacement, thus the registration sends no
/// message.
const REGISTERED_FIELDS: [usize; 9] = [0, 1, 12, 29, 44, 116, 118, 119, 121];

/// The number of fields of `DCM_frustum_functions`: 976 bytes of function pointers.
const FIELDS: usize = 122;

/// The function in each registered field. The library does not call it.
extern "C" fn never_called() {
    eprintln!("the library called a callback of the test of enquire_frustum_functions. The process stops.");
    std::process::abort()
}

/// Return the address of [`never_called`].
fn registered_address() -> usize {
    (never_called as extern "C" fn() as *const ()).addr()
}

/// Return the fields of a table as text: `-` for null, `R` for the registered function, and `?` for a different
/// value.
fn fields_text(table: &[usize; FIELDS]) -> String {
    let registered = registered_address();
    table
        .iter()
        .map(|&field| match field {
            0 => '-',
            field if field == registered => 'R',
            _ => '?',
        })
        .collect()
}

/// Make a system with the C++ constructor, enquire the table, register a table, and enquire the table again. Return
/// the two results of the enquiry and the result of the registration as text.
fn enquire(library: &Library) -> String {
    type Construct = unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_void);
    type Destruct = unsafe extern "C" fn(*mut c_void);
    type Table = unsafe extern "C" fn(*mut c_void, *mut [usize; FIELDS]) -> c_int;
    type Enquire = unsafe extern "C" fn(*mut c_void, *mut [usize; FIELDS]);
    let find = |name: &CStr| library.symbol(name).expect("the library exports the method").as_ptr();
    // SAFETY: the library exports each method with this mangled name and this signature, with `this` first. The
    // pointer types are opaque, and the table is 976 bytes of function pointers.
    let (construct, destruct, register, enquire) = unsafe {
        (
            std::mem::transmute::<*mut c_void, Construct>(find(c"_ZN16dimension_systemC1EPvP20DCM_MEMORY_FUNCTIONS")),
            std::mem::transmute::<*mut c_void, Destruct>(find(c"_ZN16dimension_systemD1Ev")),
            std::mem::transmute::<*mut c_void, Table>(find(
                c"_ZN16dimension_system26register_frustum_functionsEP21DCM_frustum_functions",
            )),
            std::mem::transmute::<*mut c_void, Enquire>(find(
                c"_ZN16dimension_system25enquire_frustum_functionsEP21DCM_frustum_functions",
            )),
        )
    };
    let mut table = [0_usize; FIELDS];
    for field in REGISTERED_FIELDS {
        table[field] = registered_address();
    }
    let mut object = 0_usize;
    let mut app = 0_u8;
    let this: *mut c_void = (&raw mut object).cast();
    let mut before = [usize::MAX; FIELDS];
    let mut after = [usize::MAX; FIELDS];
    // SAFETY: `object` has 8 writable bytes, aligned for a pointer, and it stays until the destructor. Each table has
    // 976 bytes. The library calls no function of the table, because the system has no node.
    let result = unsafe {
        construct(this, (&raw mut app).cast(), std::ptr::null_mut());
        enquire(this, &raw mut before);
        let result = register(this, &raw mut table);
        enquire(this, &raw mut after);
        destruct(this);
        result
    };
    format!("{}|{result}|{}", fields_text(&before), fields_text(&after))
}

/// The work of the child process of the test `enquire_agrees`: write the text of [`enquire`] between [`BEGIN`] and
/// [`END`]. Without the variable [`ENQUIRE_VARIABLE`], the test does nothing.
#[test]
#[ignore = "the test enquire_agrees starts this test in a child process"]
fn enquire_child_process() {
    let Ok(library) = std::env::var(ENQUIRE_VARIABLE) else {
        return;
    };
    let text = if library == Which::Original.name() {
        let oracle = acquire()
            .expect("open the original")
            .expect("the parent makes sure that the original is there");
        enquire(oracle.library())
    } else {
        let path = drop_in_path();
        let library = Library::open(&path).unwrap_or_else(|error| panic!("cannot open {}: {error}", path.display()));
        let text = enquire(&library);
        std::mem::forget(library);
        text
    };
    println!("{BEGIN}{text}{END}");
}

/// Return the text of [`enquire`] from a child process for one library.
fn enquire_in_child(which: Which) -> String {
    let program = std::env::current_exe().expect("find the test program");
    let output = Command::new(program)
        .args([
            "enquire_child_process",
            "--exact",
            "--ignored",
            "--nocapture",
            "--quiet",
        ])
        .env(ENQUIRE_VARIABLE, which.name())
        .output()
        .expect("start the child process");
    let stdout = String::from_utf8_lossy(&output.stdout);
    stdout
        .split_once(BEGIN)
        .and_then(|(_, rest)| rest.split_once(END))
        .map(|(text, _)| text.to_owned())
        .unwrap_or_else(|| {
            panic!(
                "the child process of the {} library ended with {}: {}",
                which.name(),
                output.status,
                String::from_utf8_lossy(&output.stderr)
            )
        })
}

/// `enquire_frustum_functions` of the drop-in library gives the same table as the original: before the registration,
/// and after the registration of a table with fields that have a default and fields that have none.
#[test]
fn enquire_agrees() {
    if !original_is_there() {
        return;
    }
    let ours = enquire_in_child(Which::DropIn);
    let theirs = enquire_in_child(Which::Original);
    assert_eq!(
        ours, theirs,
        "the drop-in library (left) and the original (right) give different tables"
    );
    let mut registered = ["-"; FIELDS];
    for field in REGISTERED_FIELDS {
        registered[field] = "R";
    }
    let expected = format!("{}|1|{}", "-".repeat(FIELDS), registered.concat());
    assert_eq!(
        ours, expected,
        "null fields before the registration, then the registered table"
    );
}

/// A fatal stop of the drop-in library stops the child process, and the parent gets the name of the C function from the
/// standard error stream. The drop-in library has no stub.
#[test]
fn a_fatal_stop_stops_only_the_child_process() {
    // The child calls the C++ method `replace_spline` with a null object.
    let cause = run_child(Which::DropIn, FATAL_REQUEST, false, 0)
        .expect_err("replace_spline with a null object stops the child process");
    assert!(
        cause.contains("DCM_replace_spline: the dimension system is null"),
        "{cause}"
    );
}
