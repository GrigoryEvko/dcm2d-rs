//! The searches of one variable with virtual functions of the application (task C.1fm): `brent::initialise`,
//! `brent::doit`, `brent_stepper::take_step`, `line_search_minimum::doit`, and `line_search_minimum::do_step` of the
//! original and of the drop-in `libdcu2d.so`.
//!
//! The test builds C++ objects in the memory of the test: a `brent` with its virtual table, the offset of its virtual
//! base `brent_enquiry`, and the virtual functions of this file, and a `line_search_minimum` with its virtual table.
//! The functions of the application record each call with the bits of its arguments. Each case runs on the two
//! libraries, and the records, the results, the outputs, and all bytes of the objects must be equal. Slot 3 of the
//! `brent` table is `brent::initialise` of the library of the case. If the original is missing, the test stops with no
//! error.

use std::cell::{Cell, RefCell};
use std::ffi::{CStr, c_int, c_void};

use dcm_oracle::{Library, Paths, acquire};

/// `brent::initialise()`.
const INITIALISE: &CStr = c"_ZN6DCubed4dcm27utility2v15brent10initialiseEv";
/// `brent::doit(double *, double *, int *)`.
const BRENT_DOIT: &CStr = c"_ZN6DCubed4dcm27utility2v15brent4doitEPdS4_Pi";
/// `brent_stepper::take_step(double *, double *)`.
const TAKE_STEP: &CStr = c"_ZN6DCubed4dcm27utility2v113brent_stepper9take_stepEPdS4_";
/// `line_search_minimum::doit(int)`.
const LINE_DOIT: &CStr = c"_ZN6DCubed4dcm27utility2v119line_search_minimum4doitEi";
/// `line_search_minimum::do_step()`.
const DO_STEP: &CStr = c"_ZN6DCubed4dcm27utility2v119line_search_minimum7do_stepEv";

/// The settings of one case.
#[derive(Clone, Copy, Debug)]
struct Case {
    /// The result of `initial_bound` of the `brent`, which also writes the values if it gives true
    bound_given: bool,
    /// The two bounds of the `brent`
    bounds: (f64, f64),
    /// The result of `tolerance()`
    tolerance: f64,
    /// The call of `function_value` (from 1) that sets the flag, or 0
    flag_at: usize,
    /// The maximum number of steps (+0x98)
    steps: c_int,
    /// The offset of the virtual base `brent_enquiry` in the object
    base: usize,
}

thread_local! {
    /// The record of the calls of the virtual functions.
    static RECORD: RefCell<Vec<String>> = const { RefCell::new(Vec::new()) };
    /// The settings of the running case.
    static CASE: Cell<Case> = const { Cell::new(Case {
        bound_given: false,
        bounds: (0.0, 2.0),
        tolerance: 1e-12,
        flag_at: 0,
        steps: 20,
        base: 0,
    }) };
    /// The number of calls of `function_value`.
    static CALLS: Cell<usize> = const { Cell::new(0) };
}

/// Add a line to the record.
fn record(line: String) {
    RECORD.with(|r| r.borrow_mut().push(line));
}

/// Return the bits of a double as text.
fn bits(value: f64) -> String {
    format!("{:016x}", value.to_bits())
}

/// `brent_enquiry::function_value(&x, &f, flag)`: f = x² − 2, and the flag at the call of the case.
unsafe extern "C" fn brent_function(_: *mut c_void, x: *mut f64, f: *mut f64, flag: *mut u8) -> u32 {
    let call = CALLS.with(|c| {
        c.set(c.get() + 1);
        c.get()
    });
    // SAFETY: the library gives a readable and writable x and f, and a null or writable flag.
    unsafe {
        let value = *x * *x - 2.0;
        *f = value;
        record(format!("function_value {} flag {}", bits(*x), !flag.is_null()));
        if !flag.is_null() && call == CASE.with(Cell::get).flag_at {
            *flag = 1;
        }
    }
    1
}

/// `brent_enquiry::converged(f, x)`: the tolerance is more than |f|.
unsafe extern "C" fn brent_converged(_: *mut c_void, f: f64, x: f64) -> u32 {
    record(format!("converged {} {}", bits(f), bits(x)));
    u32::from(CASE.with(Cell::get).tolerance > f.abs())
}

/// `brent_enquiry::tolerance()` and `line_search_minimum::tolerance()`.
unsafe extern "C" fn tolerance(_: *mut c_void) -> f64 {
    record("tolerance".to_owned());
    CASE.with(Cell::get).tolerance
}

/// `brent::initial_bound(&a, &b, &fa, &fb)`: the bounds of the case, and with `bound_given` their values.
unsafe extern "C" fn brent_bound(_: *mut c_void, a: *mut f64, b: *mut f64, fa: *mut f64, fb: *mut f64) -> u32 {
    let case = CASE.with(Cell::get);
    record("initial_bound".to_owned());
    // SAFETY: the library gives four writable fields of the object.
    unsafe {
        *a = case.bounds.0;
        *b = case.bounds.1;
        if case.bound_given {
            *fa = case.bounds.0 * case.bounds.0 - 2.0;
            *fb = case.bounds.1 * case.bounds.1 - 2.0;
        }
    }
    u32::from(case.bound_given)
}

/// `line_search_minimum::initial_bound(&x0, &f0, &x1, &f1)`: the bracket [0, 1].
unsafe extern "C" fn line_bound(this: *mut c_void, x0: *mut f64, f0: *mut f64, x1: *mut f64, f1: *mut f64) -> u32 {
    record("line initial_bound".to_owned());
    // SAFETY: the library gives four writable fields of the object.
    unsafe {
        *x0 = 0.0;
        *f0 = line_function(this, 0.0);
        *x1 = 1.0;
        *f1 = line_function(this, 1.0);
    }
    1
}

thread_local! {
    /// `true` for the constant function of the tie case of the line search.
    static FLAT: Cell<bool> = const { Cell::new(false) };
}

/// `line_search_minimum::function_value(x)`: (x − 0.3)², or 1 in the tie case.
unsafe extern "C" fn line_function(_: *mut c_void, x: f64) -> f64 {
    record(format!("line function_value {}", bits(x)));
    if FLAT.with(Cell::get) {
        1.0
    } else {
        (x - 0.3) * (x - 0.3)
    }
}

/// `brent::doit(&x, &f, &n)`
type BrentDoit = unsafe extern "C" fn(*mut c_void, *mut f64, *mut f64, *mut c_int) -> c_int;
/// `brent_stepper::take_step(&x, &f)`
type TakeStep = unsafe extern "C" fn(*mut c_void, *mut f64, *mut f64) -> c_int;
/// `line_search_minimum::doit(n)`
type LineDoit = unsafe extern "C" fn(*mut c_void, c_int) -> u32;
/// `line_search_minimum::do_step()`
type DoStep = unsafe extern "C" fn(*mut c_void);

/// The functions of the library under test.
struct Functions {
    /// `brent::initialise`
    initialise: *mut c_void,
    /// `brent::doit`
    brent_doit: BrentDoit,
    /// `brent_stepper::take_step`
    take_step: TakeStep,
    /// `line_search_minimum::doit`
    line_doit: LineDoit,
    /// `line_search_minimum::do_step`
    do_step: DoStep,
}

impl Functions {
    /// Find the functions in a library.
    fn of(library: &Library) -> Self {
        let find = |name: &CStr| {
            library
                .symbol(name)
                .unwrap_or_else(|error| panic!("the library has no {}: {error}", name.to_string_lossy()))
                .as_ptr()
        };
        // SAFETY: each symbol is the function with the signature of its mangled name, with `this` first.
        unsafe {
            Self {
                initialise: find(INITIALISE),
                brent_doit: std::mem::transmute::<*mut c_void, BrentDoit>(find(BRENT_DOIT)),
                take_step: std::mem::transmute::<*mut c_void, TakeStep>(find(TAKE_STEP)),
                line_doit: std::mem::transmute::<*mut c_void, LineDoit>(find(LINE_DOIT)),
                do_step: std::mem::transmute::<*mut c_void, DoStep>(find(DO_STEP)),
            }
        }
    }
}

/// Return the bytes of an object as text.
fn memory(words: &[u64]) -> String {
    words
        .iter()
        .map(|word| format!("{word:016x}"))
        .collect::<Vec<_>>()
        .join(" ")
}

/// Run each `brent` case and the two line search cases on one library, and return the record.
fn run(library: &Library) -> Vec<String> {
    let functions = Functions::of(library);
    let cases = [
        Case {
            bound_given: false,
            bounds: (0.0, 2.0),
            tolerance: 1e-12,
            flag_at: 0,
            steps: 20,
            base: 0,
        },
        Case {
            bound_given: true,
            bounds: (0.0, 2.0),
            tolerance: 1e-12,
            flag_at: 0,
            steps: 20,
            base: 0,
        },
        Case {
            bound_given: false,
            bounds: (0.0, 2.0),
            tolerance: 1e-12,
            flag_at: 3,
            steps: 20,
            base: 0,
        },
        Case {
            bound_given: false,
            bounds: (2.0, 3.0),
            tolerance: 1e-12,
            flag_at: 0,
            steps: 20,
            base: 0,
        },
        Case {
            bound_given: false,
            bounds: (0.0, 2.0),
            tolerance: 1e-12,
            flag_at: 0,
            steps: 2,
            base: 0,
        },
        Case {
            bound_given: false,
            bounds: (0.0, 2.0),
            tolerance: 0.0,
            flag_at: 0,
            steps: 20,
            base: 0,
        },
        Case {
            bound_given: false,
            bounds: (0.0, 2.0),
            tolerance: 1e-12,
            flag_at: 4,
            steps: 20,
            base: 0xA0,
        },
    ];
    RECORD.with(|r| r.borrow_mut().clear());
    for case in cases {
        CASE.with(|c| c.set(case));
        CALLS.with(|c| c.set(0));
        record(format!("case {case:?}"));
        // The virtual table of the `brent`: the offset of the virtual base (−48), three offsets of the calls (0), the
        // offset to the top (0), the type information (0), then slot 0 thru slot 4.
        let table: [usize; 11] = [
            case.base,
            0,
            0,
            0,
            0,
            0,
            brent_function as *const () as usize,
            brent_converged as *const () as usize,
            tolerance as *const () as usize,
            functions.initialise as usize,
            brent_bound as *const () as usize,
        ];
        // The table of a virtual base at an offset that is not 0: slot 0 thru slot 2.
        let base_table: [usize; 3] = [
            brent_function as *const () as usize,
            brent_converged as *const () as usize,
            tolerance as *const () as usize,
        ];
        let mut object = [0_u64; 40];
        object[0] = std::ptr::from_ref(&table[6]) as u64;
        object[0x98 / 8] = u64::from(u32::from_ne_bytes(case.steps.to_ne_bytes()));
        if case.base != 0 {
            object[case.base / 8] = base_table.as_ptr() as u64;
        }
        let this: *mut c_void = object.as_mut_ptr().cast();
        let (mut x, mut f, mut n) = (f64::NAN, f64::NAN, -7);
        // SAFETY: the object has the layout of a `brent` with its tables, which live until the end of the case.
        let result = unsafe { (functions.brent_doit)(this, &raw mut x, &raw mut f, &raw mut n) };
        record(format!("doit {result} x {} f {} n {n}", bits(x), bits(f)));
        record(format!("memory {}", memory(&object)));
        // One more step of the stepper on the final state.
        // SAFETY: as above.
        let step = unsafe { (functions.take_step)(this, &raw mut x, &raw mut f) };
        record(format!("take_step {step} x {} f {}", bits(x), bits(f)));
        record(format!("memory {}", memory(&object)));
    }
    for (flat, n) in [(false, 30), (true, 3)] {
        FLAT.with(|c| c.set(flat));
        record(format!("line search flat {flat} n {n}"));
        let table: [usize; 3] = [
            line_bound as *const () as usize,
            tolerance as *const () as usize,
            line_function as *const () as usize,
        ];
        CASE.with(|c| {
            c.set(Case {
                tolerance: 1e-6,
                ..c.get()
            });
        });
        let mut object = [0_u64; 14];
        object[0] = table.as_ptr() as u64;
        let this: *mut c_void = object.as_mut_ptr().cast();
        // SAFETY: the object has the layout of a `line_search_minimum` with its table.
        let result = unsafe { (functions.line_doit)(this, n) };
        record(format!("line doit {}", result & 0xff));
        record(format!("memory {}", memory(&object)));
        // SAFETY: as above.
        unsafe { (functions.do_step)(this) };
        record(format!("memory {}", memory(&object)));
    }
    RECORD.with(|r| r.borrow().clone())
}

/// The searches of the drop-in library give the record of the original.
#[test]
fn the_searches_agree_with_the_original() {
    let paths = Paths::from_environment().expect("read the paths of the original");
    if let Some(missing) = paths.first_missing() {
        eprintln!("the test stops with no error, because {} is missing", missing.display());
        return;
    }
    let oracle = acquire().expect("open the original").expect("the original is there");
    let theirs = run(oracle.library());
    let program = std::env::current_exe().expect("find the path of the test program");
    let path = program
        .parent()
        .expect("the test program is in a directory")
        .join("libdcu2d.so");
    let library = Library::open(&path).unwrap_or_else(|error| panic!("cannot open {}: {error}", path.display()));
    let ours = run(&library);
    assert!(theirs.len() > 100, "the record of the original is too short");
    // The first case converges to the square root of 2 in five steps (measured on the original).
    assert!(
        theirs
            .iter()
            .any(|line| line == "doit 0 x 3ff6a09e667f3c87 f 3d40800000000000 n 5"),
        "the first case of the original converges to the square root of 2"
    );
    for (index, (a, b)) in theirs.iter().zip(&ours).enumerate() {
        assert_eq!(a, b, "the line {index} of the record is different");
    }
    assert_eq!(theirs.len(), ours.len(), "the number of lines of the record");
    std::mem::forget(library);
}
