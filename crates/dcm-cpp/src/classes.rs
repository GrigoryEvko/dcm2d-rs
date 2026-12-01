//! The small C++ classes of the original with no system: the two mutexes and the random generator of
//! `DCubed::dcm2::common::v1`, the helpers of `DCubed::dcm2::utility::v1`, the timer `DCM2_timer`, and the experiment
//! classes `DCM2_experiment_base` and `DCM2_experiment` (task C.1fj).
//!
//! The caller allocates each object, thus each method works on the layout of the original. A constructor and a
//! destructor have the two symbols C1 and C2 (D1 and D2) at one address in the original. A deleting destructor D0
//! frees the object with `free`, as `operator delete` of the original does.
//!
//! The layouts (from the constructors, and measured with gdb on the original):
//!
//! - `mutex` (0xb67c40): a `pthread_mutex_t` at +0, 40 bytes.
//! - `recursive_mutex` (0xb67cc0): a `pthread_mutexattr_t` at +0 and a `pthread_mutex_t` at +8, 48 bytes.
//! - `random_generator` (0xb68e30): the three words of `d3u::random::Ran` at +0, +8, and +16, 24 bytes.
//! - `DCM2_timer` (0x3365e0): the time function at +0, the stack of the experiment names at +8, and 0 at +16, 24 bytes.
//!   The original keeps the stack in an object of 0x420 bytes. This library keeps it in a [`TimerStack`], because no
//!   caller reads it.
//! - `DCM2_experiment_base` (0x336790): the virtual table at +0 and the timer at +8, 16 bytes.
//! - `DCM2_experiment` (0x336920): the base, the start time at +16, and the active byte at +24, 32 bytes.

use core::ffi::{CStr, c_char, c_int, c_void};
use core::sync::atomic::{AtomicI32, AtomicPtr, Ordering};
use std::sync::OnceLock;
use std::time::SystemTime;

use d3u::random::Ran;

use crate::fatal;

unsafe extern "C" {
    fn pthread_mutex_init(mutex: *mut c_void, attributes: *const c_void) -> c_int;
    fn pthread_mutex_destroy(mutex: *mut c_void) -> c_int;
    fn pthread_mutex_trylock(mutex: *mut c_void) -> c_int;
    fn pthread_mutex_lock(mutex: *mut c_void) -> c_int;
    fn pthread_mutex_unlock(mutex: *mut c_void) -> c_int;
    fn pthread_mutexattr_init(attributes: *mut c_void) -> c_int;
    fn pthread_mutexattr_settype(attributes: *mut c_void, kind: c_int) -> c_int;
    fn pthread_mutexattr_destroy(attributes: *mut c_void) -> c_int;
    fn getenv(name: *const c_char) -> *mut c_char;
    fn sscanf(text: *const c_char, format: *const c_char, ...) -> c_int;
    fn printf(format: *const c_char, ...) -> c_int;
    fn free(pointer: *mut c_void);
}

/// The type `PTHREAD_MUTEX_RECURSIVE` of glibc.
const RECURSIVE: c_int = 1;

/// The number of `pthread_mutex_trylock` calls after the first one, before the lock waits (0xb67c65: 998).
const TRIES: i32 = 998;

/// The lock of `mutex::lock` (0xb67c60) and `recursive_mutex::lock` (0xb67d10): `pthread_mutex_trylock` up to 999
/// times, then `pthread_mutex_lock`. The result is the result of the last call.
///
/// # Safety
///
/// `mutex` must be an initialised `pthread_mutex_t`.
unsafe fn spin_lock(mutex: *mut c_void) -> c_int {
    // SAFETY (of each call): the caller guarantees an initialised mutex.
    let mut result = unsafe { pthread_mutex_trylock(mutex) };
    let mut count = TRIES;
    while result != 0 {
        result = unsafe { pthread_mutex_trylock(mutex) };
        count -= 1;
        if count == 0 {
            if result != 0 {
                return unsafe { pthread_mutex_lock(mutex) };
            }
            return result;
        }
    }
    result
}

/// `mutex::mutex()`, the symbol C1 (0xb67c40): `pthread_mutex_init(this, NULL)`.
///
/// # Safety
///
/// `this` must point to 40 writable bytes, aligned for a pointer.
#[unsafe(export_name = "_ZN6DCubed4dcm26common2v15mutexC1Ev")]
pub unsafe extern "C" fn mutex_c1(this: *mut c_void) -> c_int {
    // SAFETY: the caller guarantees the memory of a `pthread_mutex_t`.
    unsafe { pthread_mutex_init(this, core::ptr::null()) }
}

/// The symbol C2 of [`mutex_c1`] (0xb67c40).
///
/// # Safety
///
/// As [`mutex_c1`].
#[unsafe(export_name = "_ZN6DCubed4dcm26common2v15mutexC2Ev")]
pub unsafe extern "C" fn mutex_c2(this: *mut c_void) -> c_int {
    // SAFETY: the caller obeys the contract.
    unsafe { mutex_c1(this) }
}

/// `mutex::~mutex()`, the symbol D1 (0xb67c50): `pthread_mutex_destroy(this)`.
///
/// # Safety
///
/// `this` must be a mutex of a constructor of this library, which is not locked.
#[unsafe(export_name = "_ZN6DCubed4dcm26common2v15mutexD1Ev")]
pub unsafe extern "C" fn mutex_d1(this: *mut c_void) -> c_int {
    // SAFETY: the caller guarantees an initialised mutex.
    unsafe { pthread_mutex_destroy(this) }
}

/// The symbol D2 of [`mutex_d1`] (0xb67c50).
///
/// # Safety
///
/// As [`mutex_d1`].
#[unsafe(export_name = "_ZN6DCubed4dcm26common2v15mutexD2Ev")]
pub unsafe extern "C" fn mutex_d2(this: *mut c_void) -> c_int {
    // SAFETY: the caller obeys the contract.
    unsafe { mutex_d1(this) }
}

/// `mutex::lock()` (0xb67c60): `pthread_mutex_trylock` up to 999 times, then `pthread_mutex_lock`.
///
/// # Safety
///
/// `this` must be a mutex of a constructor of this library.
#[unsafe(export_name = "_ZN6DCubed4dcm26common2v15mutex4lockEv")]
pub unsafe extern "C" fn mutex_lock(this: *mut c_void) -> c_int {
    // SAFETY: the caller guarantees an initialised mutex.
    unsafe { spin_lock(this) }
}

/// `mutex::unlock()` (0xb67cb0): `pthread_mutex_unlock(this)`.
///
/// # Safety
///
/// `this` must be a mutex of a constructor of this library that this thread locked.
#[unsafe(export_name = "_ZN6DCubed4dcm26common2v15mutex6unlockEv")]
pub unsafe extern "C" fn mutex_unlock(this: *mut c_void) -> c_int {
    // SAFETY: the caller guarantees an initialised mutex.
    unsafe { pthread_mutex_unlock(this) }
}

/// Return the `pthread_mutex_t` of a `recursive_mutex`: the bytes at +8.
const fn recursive_inner(this: *mut c_void) -> *mut c_void {
    this.wrapping_byte_add(8)
}

/// `recursive_mutex::recursive_mutex()`, the symbol C1 (0xb67cc0): the attributes at +0 with the type
/// `PTHREAD_MUTEX_RECURSIVE`, and the mutex at +8.
///
/// # Safety
///
/// `this` must point to 48 writable bytes, aligned for a pointer.
#[unsafe(export_name = "_ZN6DCubed4dcm26common2v115recursive_mutexC1Ev")]
pub unsafe extern "C" fn recursive_mutex_c1(this: *mut c_void) -> c_int {
    // SAFETY: the caller guarantees the memory of the attributes and of the mutex.
    unsafe {
        pthread_mutexattr_init(this);
        pthread_mutexattr_settype(this, RECURSIVE);
        pthread_mutex_init(recursive_inner(this), this)
    }
}

/// The symbol C2 of [`recursive_mutex_c1`] (0xb67cc0).
///
/// # Safety
///
/// As [`recursive_mutex_c1`].
#[unsafe(export_name = "_ZN6DCubed4dcm26common2v115recursive_mutexC2Ev")]
pub unsafe extern "C" fn recursive_mutex_c2(this: *mut c_void) -> c_int {
    // SAFETY: the caller obeys the contract.
    unsafe { recursive_mutex_c1(this) }
}

/// `recursive_mutex::~recursive_mutex()`, the symbol D1 (0xb67cf0): destroy the mutex at +8, then the attributes.
///
/// # Safety
///
/// `this` must be a recursive mutex of a constructor of this library, which is not locked.
#[unsafe(export_name = "_ZN6DCubed4dcm26common2v115recursive_mutexD1Ev")]
pub unsafe extern "C" fn recursive_mutex_d1(this: *mut c_void) -> c_int {
    // SAFETY: the caller guarantees an initialised mutex and attributes.
    unsafe {
        pthread_mutex_destroy(recursive_inner(this));
        pthread_mutexattr_destroy(this)
    }
}

/// The symbol D2 of [`recursive_mutex_d1`] (0xb67cf0).
///
/// # Safety
///
/// As [`recursive_mutex_d1`].
#[unsafe(export_name = "_ZN6DCubed4dcm26common2v115recursive_mutexD2Ev")]
pub unsafe extern "C" fn recursive_mutex_d2(this: *mut c_void) -> c_int {
    // SAFETY: the caller obeys the contract.
    unsafe { recursive_mutex_d1(this) }
}

/// `recursive_mutex::lock()` (0xb67d10): the lock of `mutex::lock` on the mutex at +8.
///
/// # Safety
///
/// `this` must be a recursive mutex of a constructor of this library.
#[unsafe(export_name = "_ZN6DCubed4dcm26common2v115recursive_mutex4lockEv")]
pub unsafe extern "C" fn recursive_mutex_lock(this: *mut c_void) -> c_int {
    // SAFETY: the caller guarantees an initialised mutex.
    unsafe { spin_lock(recursive_inner(this)) }
}

/// `recursive_mutex::unlock()` (0xb67d60): `pthread_mutex_unlock` of the mutex at +8.
///
/// # Safety
///
/// `this` must be a recursive mutex of a constructor of this library that this thread locked.
#[unsafe(export_name = "_ZN6DCubed4dcm26common2v115recursive_mutex6unlockEv")]
pub unsafe extern "C" fn recursive_mutex_unlock(this: *mut c_void) -> c_int {
    // SAFETY: the caller guarantees an initialised mutex.
    unsafe { pthread_mutex_unlock(recursive_inner(this)) }
}

/// Run `work` on the generator of the object `this`, and write the words back.
///
/// # Safety
///
/// `this` must point to 24 readable and writable bytes, aligned for a `u64`.
unsafe fn with_generator<R>(this: *mut c_void, work: impl FnOnce(&mut Ran) -> R) -> R {
    let words = this.cast::<[u64; 3]>();
    // SAFETY: the caller guarantees the three words.
    let mut ran = Ran::from_words(unsafe { words.read() });
    let result = work(&mut ran);
    // SAFETY: as above.
    unsafe { words.write(ran.words()) };
    result
}

/// `random_generator::random_generator(seed)`, the symbol C1 (0xb68e30): zero the three words, then `set_seed`.
///
/// # Safety
///
/// `this` must point to 24 writable bytes, aligned for a `u64`.
#[unsafe(export_name = "_ZN6DCubed4dcm26common2v116random_generatorC1Ej")]
pub unsafe extern "C" fn random_generator_c1(this: *mut c_void, seed: u32) {
    // SAFETY: the caller guarantees the three words.
    unsafe { this.cast::<[u64; 3]>().write(Ran::new(seed).words()) };
}

/// The symbol C2 of [`random_generator_c1`] (0xb68e30).
///
/// # Safety
///
/// As [`random_generator_c1`].
#[unsafe(export_name = "_ZN6DCubed4dcm26common2v116random_generatorC2Ej")]
pub unsafe extern "C" fn random_generator_c2(this: *mut c_void, seed: u32) {
    // SAFETY: the caller obeys the contract.
    unsafe { random_generator_c1(this, seed) }
}

/// `random_generator::set_seed(seed)` (0xb68de0).
///
/// # Safety
///
/// `this` must point to 24 writable bytes, aligned for a `u64`.
#[unsafe(export_name = "_ZN6DCubed4dcm26common2v116random_generator8set_seedEj")]
pub unsafe extern "C" fn random_generator_set_seed(this: *mut c_void, seed: u32) {
    // SAFETY: the caller guarantees the three words.
    unsafe { with_generator(this, |ran| ran.set_seed(seed)) }
}

/// `random_generator::random_int64()` (0xb68d50).
///
/// # Safety
///
/// `this` must be a generator of a constructor of this library.
#[unsafe(export_name = "_ZN6DCubed4dcm26common2v116random_generator12random_int64Ev")]
pub unsafe extern "C" fn random_generator_int64(this: *mut c_void) -> u64 {
    // SAFETY: the caller guarantees the three words.
    unsafe { with_generator(this, Ran::next_u64) }
}

/// `random_generator::random_int32()` (0xb68e50): the original returns the 64-bit value of `random_int64` in `rax`,
/// and a caller reads its low 32 bits.
///
/// # Safety
///
/// `this` must be a generator of a constructor of this library.
#[unsafe(export_name = "_ZN6DCubed4dcm26common2v116random_generator12random_int32Ev")]
pub unsafe extern "C" fn random_generator_int32(this: *mut c_void) -> u64 {
    // SAFETY: the caller guarantees the three words.
    unsafe { with_generator(this, Ran::next_u64) }
}

/// `random_generator::random_double()` (0xb68e60).
///
/// # Safety
///
/// `this` must be a generator of a constructor of this library.
#[unsafe(export_name = "_ZN6DCubed4dcm26common2v116random_generator13random_doubleEv")]
pub unsafe extern "C" fn random_generator_double(this: *mut c_void) -> f64 {
    // SAFETY: the caller guarantees the three words.
    unsafe { with_generator(this, Ran::next_f64) }
}

/// `DCubed::dcm2::utility::v1::new_size_t_ptr(value)` (0xb67bb0): a new `size_t` with the value.
#[unsafe(export_name = "_ZN6DCubed4dcm27utility2v114new_size_t_ptrEm")]
pub extern "C" fn new_size_t_ptr(value: usize) -> *mut usize {
    Box::into_raw(Box::new(value))
}

/// `DCubed::dcm2::utility::v1::delete_size_t_ptr(pointer)` (0xb67bd0): free a `size_t` of [`new_size_t_ptr`]. A null
/// pointer does nothing.
///
/// # Safety
///
/// `pointer` must be null or a pointer of [`new_size_t_ptr`] or [`new_atomic_size_t_ptr`] that is not freed.
#[unsafe(export_name = "_ZN6DCubed4dcm27utility2v117delete_size_t_ptrEPm")]
pub unsafe extern "C" fn delete_size_t_ptr(pointer: *mut usize) {
    if !pointer.is_null() {
        // SAFETY: the caller guarantees a pointer of `Box::into_raw`.
        drop(unsafe { Box::from_raw(pointer) });
    }
}

/// `DCubed::dcm2::utility::v1::new_atomic_size_t_ptr(value)` (0xb67bf0): a new `std::atomic<size_t>` with the value.
/// The atomic has the layout of a `size_t`.
#[unsafe(export_name = "_ZN6DCubed4dcm27utility2v121new_atomic_size_t_ptrEm")]
pub extern "C" fn new_atomic_size_t_ptr(value: usize) -> *mut usize {
    new_size_t_ptr(value)
}

/// `DCubed::dcm2::utility::v1::delete_atomic_size_t_ptr(pointer)` (0xb67c10): refer to [`delete_size_t_ptr`].
///
/// # Safety
///
/// As [`delete_size_t_ptr`].
#[unsafe(export_name = "_ZN6DCubed4dcm27utility2v124delete_atomic_size_t_ptrEPSt6atomicImE")]
pub unsafe extern "C" fn delete_atomic_size_t_ptr(pointer: *mut usize) {
    // SAFETY: the caller obeys the contract.
    unsafe { delete_size_t_ptr(pointer) }
}

/// `DCubed::dcm2::common::v1::env_variable(name, fallback)` (0xb67560): the value of the environment variable as a
/// decimal `int` (`sscanf` with `%d`), or `fallback` if the variable is not set or has no number.
///
/// # Safety
///
/// `name` must be a C text.
#[unsafe(export_name = "_ZN6DCubed4dcm26common2v112env_variableEPKci")]
pub unsafe extern "C" fn env_variable_int(name: *const c_char, fallback: c_int) -> c_int {
    // SAFETY: the caller guarantees a C text.
    let text = unsafe { getenv(name) };
    if text.is_null() {
        return fallback;
    }
    let mut value: c_int = 0;
    // SAFETY: `text` is a C text of the environment, and the format reads one `int` into `value`.
    if unsafe { sscanf(text, c"%d".as_ptr(), &raw mut value) } == 1 {
        value
    } else {
        fallback
    }
}

/// `DCubed::dcm2::common::v1::env_variable(name, fallback)` (0xb67540): the value of the environment variable, or
/// `fallback` if it is not set.
///
/// # Safety
///
/// `name` must be a C text.
#[unsafe(export_name = "_ZN6DCubed4dcm26common2v112env_variableEPKcS4_")]
pub unsafe extern "C" fn env_variable_text(name: *const c_char, fallback: *const c_char) -> *const c_char {
    // SAFETY: the caller guarantees a C text.
    let text = unsafe { getenv(name) };
    if text.is_null() { fallback } else { text }
}

/// The time function of a timer: it writes the time into its argument.
type TimeFunction = unsafe extern "C" fn(*mut f64);

/// The names of the started experiments of a timer, the newest last (the stack at +8 of `DCM2_timer`).
#[derive(Debug, Default)]
pub struct TimerStack {
    /// The names, in the sequence of `new_experiment`
    names: Vec<*const c_char>,
}

/// The object `DCM2_timer` of the original: 24 bytes.
#[repr(C)]
struct Timer {
    /// The time function (+0)
    time: Option<TimeFunction>,
    /// The stack of the names (+8)
    stack: *mut TimerStack,
    /// The word +16, 0 after the constructor
    zero: u64,
}

/// `DCM2_timer::DCM2_timer()`, the symbol C1 (0x3365e0): no time function, and an empty stack.
///
/// # Safety
///
/// `this` must point to 24 writable bytes, aligned for a pointer.
#[unsafe(export_name = "_ZN10DCM2_timerC1Ev")]
pub unsafe extern "C" fn timer_c1(this: *mut c_void) {
    let stack = Box::into_raw(Box::new(TimerStack {
        names: Vec::with_capacity(128),
    }));
    // SAFETY: the caller guarantees 24 writable and aligned bytes.
    unsafe {
        this.cast::<Timer>().write(Timer {
            time: None,
            stack,
            zero: 0,
        });
    }
}

/// The symbol C2 of [`timer_c1`] (0x3365e0).
///
/// # Safety
///
/// As [`timer_c1`].
#[unsafe(export_name = "_ZN10DCM2_timerC2Ev")]
pub unsafe extern "C" fn timer_c2(this: *mut c_void) {
    // SAFETY: the caller obeys the contract.
    unsafe { timer_c1(this) }
}

/// `DCM2_timer::~DCM2_timer()`, the symbol D1 (0x336630): free the stack.
///
/// # Safety
///
/// `this` must be a timer of a constructor of this library.
#[unsafe(export_name = "_ZN10DCM2_timerD1Ev")]
pub unsafe extern "C" fn timer_d1(this: *mut c_void) {
    // SAFETY: the caller guarantees a timer of this library, whose stack comes from `Box::into_raw` or is null.
    unsafe {
        let timer = this.cast::<Timer>();
        let stack = (*timer).stack;
        if !stack.is_null() {
            drop(Box::from_raw(stack));
        }
    }
}

/// The symbol D2 of [`timer_d1`] (0x336630).
///
/// # Safety
///
/// As [`timer_d1`].
#[unsafe(export_name = "_ZN10DCM2_timerD2Ev")]
pub unsafe extern "C" fn timer_d2(this: *mut c_void) {
    // SAFETY: the caller obeys the contract.
    unsafe { timer_d1(this) }
}

/// `DCM2_timer::new_experiment(name, &time)` (0x336670): push the name onto the stack, and call the time function with
/// `time`. The result is 1. A timer with no time function stops the process, where the original calls a null
/// function.
///
/// # Safety
///
/// `this` must be a timer of a constructor of this library. `time` must be valid for the time function.
#[unsafe(export_name = "_ZN10DCM2_timer14new_experimentEPKcPd")]
pub unsafe extern "C" fn timer_new_experiment(this: *mut c_void, name: *const c_char, time: *mut f64) -> c_int {
    // SAFETY: the caller guarantees a timer of this library, with a live stack.
    unsafe {
        let timer = this.cast::<Timer>();
        (*(*timer).stack).names.push(name);
        let Some(function) = (*timer).time else {
            fatal("DCM2_timer::new_experiment", "the timer has no time function");
        };
        function(time);
    }
    1
}

/// Return the label of `DCM2_timer::output` (0x336950): `INT_timer ` and the names from the newest, with ` - ` before
/// each name after the first. The labels stop at a null name. An empty name adds no text, but ` - ` comes before the
/// next name. O(n) in the names.
///
/// # Safety
///
/// Each name must be null or a C text.
unsafe fn timer_label(names: &[*const c_char]) -> Vec<u8> {
    let mut label = b"INT_timer ".to_vec();
    for (index, &name) in names.iter().rev().enumerate() {
        if name.is_null() {
            break;
        }
        if index > 0 {
            label.extend_from_slice(b" - ");
        }
        // SAFETY: the caller guarantees a C text.
        label.extend_from_slice(unsafe { CStr::from_ptr(name) }.to_bytes());
    }
    label
}

/// `DCM2_timer::output(value)` (0x336950): write the label of the experiments and the value with `printf("%s %g\n")`
/// to the standard output stream of C, then pop the newest name.
///
/// # Safety
///
/// `this` must be a timer of a constructor of this library, whose names are C texts.
#[unsafe(export_name = "_ZN10DCM2_timer6outputEd")]
pub unsafe extern "C" fn timer_output(this: *mut c_void, value: f64) {
    // SAFETY: the caller guarantees a timer of this library, with a live stack and C texts.
    unsafe {
        let stack = &mut *(*this.cast::<Timer>()).stack;
        let mut label = timer_label(&stack.names);
        label.push(0);
        printf(c"%s %g\n".as_ptr(), label.as_ptr().cast::<c_char>(), value);
        stack.names.pop();
    }
}

/// `D3U_perf_time()` (0xb77f80): the seconds of the system clock since its first call. The original changes the
/// nanoseconds to an `int` before the division, thus the value wraps after 2.1 seconds.
fn perf_time() -> f64 {
    static BASE: OnceLock<SystemTime> = OnceLock::new();
    let base = *BASE.get_or_init(SystemTime::now);
    let nanoseconds = SystemTime::now()
        .duration_since(base)
        .map_or(0, |elapsed| elapsed.as_nanos());
    #[expect(
        clippy::cast_possible_truncation,
        reason = "the original changes the 64-bit nanoseconds to an int"
    )]
    let wrapped = nanoseconds as i64 as i32;
    f64::from(wrapped) / 1_000_000_000.0
}

/// `current_system_time(&time)` (0x3365c0): the time function of the shared timer of the experiments.
unsafe extern "C" fn current_system_time(time: *mut f64) {
    // SAFETY: the timer gives a writable double.
    unsafe { time.write(perf_time()) };
}

/// The shared timer of the experiments (`internal_timer`): a timer of [`timer_c1`] in a box, or null.
static INTERNAL_TIMER: AtomicPtr<Timer> = AtomicPtr::new(core::ptr::null_mut());

/// The number of experiments of the shared timer (`n_internals`).
static INTERNALS: AtomicI32 = AtomicI32::new(0);

/// One slot of a virtual table of the experiment classes: a function of the object, or null.
type Slot = Option<unsafe extern "C" fn(*mut c_void)>;

/// A virtual table of the Itanium C++ ABI: the offset to the top, the type information, and the slots. The objects keep
/// the address of the first slot.
#[repr(C)]
struct VirtualTable {
    /// The offset to the top of the object: 0
    offset_to_top: isize,
    /// The type information. This library has none, thus `typeid` and `dynamic_cast` of an object of this library are
    /// not available.
    type_info: *const c_void,
    /// The slots: `output_results`, `inactive_object`, D1, D0, and `stop`
    slots: [Slot; 5],
}

// SAFETY: the table holds only constant addresses, which no code changes.
unsafe impl Sync for VirtualTable {}

/// `__cxa_pure_virtual` of the slot `inactive_object` of the abstract base: a call stops the process.
unsafe extern "C" fn pure_virtual(_: *mut c_void) {
    fatal("DCM2_experiment_base", "a pure virtual function was called");
}

/// The virtual table of `DCM2_experiment_base` (0xdacc50): the slots D1 and D0 of the original have no relocation,
/// thus they are null.
static BASE_TABLE: VirtualTable = VirtualTable {
    offset_to_top: 0,
    type_info: core::ptr::null(),
    slots: [
        Some(base_output_results),
        Some(pure_virtual),
        None,
        None,
        Some(experiment_base_stop),
    ],
};

/// The slot `inactive_object` of [`EXPERIMENT_TABLE`], with the signature of a slot.
unsafe extern "C" fn inactive_slot(this: *mut c_void) {
    // SAFETY: the table belongs to an experiment of this library.
    let _ = unsafe { experiment_inactive_object(this) };
}

/// The virtual table of `DCM2_experiment` (0xdacc88).
static EXPERIMENT_TABLE: VirtualTable = VirtualTable {
    offset_to_top: 0,
    type_info: core::ptr::null(),
    slots: [
        Some(experiment_output_results),
        Some(inactive_slot),
        Some(experiment_d1),
        Some(experiment_d0),
        Some(experiment_base_stop),
    ],
};

/// The object `DCM2_experiment_base` of the original: 16 bytes.
#[repr(C)]
struct ExperimentBase {
    /// The address of the first slot of the virtual table (+0)
    table: *const Slot,
    /// The timer (+8), or null
    timer: *mut Timer,
}

/// The object `DCM2_experiment` of the original: 32 bytes.
#[repr(C)]
struct Experiment {
    /// The base (+0)
    base: ExperimentBase,
    /// The start time (+16)
    start: f64,
    /// The active byte (+24)
    active: u8,
}

/// `DCM2_experiment_base::output_results()` (0x336df0): the function of the original has no body.
unsafe extern "C" fn base_output_results(_: *mut c_void) {}

/// `DCM2_experiment_base::DCM2_experiment_base()`, the symbol C1 (0x336790): the object uses the shared timer, and
/// the first object makes it, with the time function `current_system_time`.
///
/// # Safety
///
/// `this` must point to 16 writable bytes, aligned for a pointer.
#[unsafe(export_name = "_ZN20DCM2_experiment_baseC1Ev")]
pub unsafe extern "C" fn experiment_base_c1(this: *mut c_void) {
    let mut timer = INTERNAL_TIMER.load(Ordering::Relaxed);
    if timer.is_null() {
        timer = Box::into_raw(Box::new(Timer {
            time: None,
            stack: core::ptr::null_mut(),
            zero: 0,
        }));
        // SAFETY: the box has the 24 bytes of a timer.
        unsafe {
            timer_c1(timer.cast());
            (*timer).time = Some(current_system_time);
        }
        INTERNAL_TIMER.store(timer, Ordering::Relaxed);
    }
    // SAFETY: the caller guarantees 16 writable and aligned bytes.
    unsafe {
        this.cast::<ExperimentBase>().write(ExperimentBase {
            table: BASE_TABLE.slots.as_ptr(),
            timer,
        });
    }
    INTERNALS.fetch_add(1, Ordering::Relaxed);
}

/// The symbol C2 of [`experiment_base_c1`] (0x336790).
///
/// # Safety
///
/// As [`experiment_base_c1`].
#[unsafe(export_name = "_ZN20DCM2_experiment_baseC2Ev")]
pub unsafe extern "C" fn experiment_base_c2(this: *mut c_void) {
    // SAFETY: the caller obeys the contract.
    unsafe { experiment_base_c1(this) }
}

/// `DCM2_experiment_base::DCM2_experiment_base(name)`, the symbol C1 (0x336810): no timer. The original does not read
/// the name.
///
/// # Safety
///
/// `this` must point to 16 writable bytes, aligned for a pointer.
#[unsafe(export_name = "_ZN20DCM2_experiment_baseC1EPKc")]
pub unsafe extern "C" fn experiment_base_named_c1(this: *mut c_void, name: *const c_char) {
    let _ = name;
    // SAFETY: the caller guarantees 16 writable and aligned bytes.
    unsafe {
        this.cast::<ExperimentBase>().write(ExperimentBase {
            table: BASE_TABLE.slots.as_ptr(),
            timer: core::ptr::null_mut(),
        });
    }
}

/// The symbol C2 of [`experiment_base_named_c1`] (0x336810).
///
/// # Safety
///
/// As [`experiment_base_named_c1`].
#[unsafe(export_name = "_ZN20DCM2_experiment_baseC2EPKc")]
pub unsafe extern "C" fn experiment_base_named_c2(this: *mut c_void, name: *const c_char) {
    // SAFETY: the caller obeys the contract.
    unsafe { experiment_base_named_c1(this, name) }
}

/// `DCM2_experiment_base::~DCM2_experiment_base()`, the symbol D1 (0x3368a0): the function of the original has no body.
#[unsafe(export_name = "_ZN20DCM2_experiment_baseD1Ev")]
pub extern "C" fn experiment_base_d1(this: *mut c_void) {
    let _ = this;
}

/// The symbol D2 of [`experiment_base_d1`] (0x3368a0).
#[unsafe(export_name = "_ZN20DCM2_experiment_baseD2Ev")]
pub extern "C" fn experiment_base_d2(this: *mut c_void) {
    experiment_base_d1(this);
}

/// The deleting destructor D0 of `DCM2_experiment_base` (0x336900): D1, then `free` of the 16 bytes.
///
/// # Safety
///
/// `this` must be an object of this library in memory of `malloc` (or of `operator new`).
#[unsafe(export_name = "_ZN20DCM2_experiment_baseD0Ev")]
pub unsafe extern "C" fn experiment_base_d0(this: *mut c_void) {
    experiment_base_d1(this);
    // SAFETY: the caller guarantees memory of `malloc`.
    unsafe { free(this) };
}

/// `DCM2_experiment_base::cleanup_timer()` (0x336830): forget the timer of the object. The last experiment of the
/// shared timer destroys it.
///
/// # Safety
///
/// `this` must be an object of a constructor of this library.
#[unsafe(export_name = "_ZN20DCM2_experiment_base13cleanup_timerEv")]
pub unsafe extern "C" fn experiment_base_cleanup_timer(this: *mut c_void) {
    let last = INTERNALS.fetch_sub(1, Ordering::Relaxed) == 1;
    // SAFETY: the caller guarantees an object of this library.
    unsafe { (*this.cast::<ExperimentBase>()).timer = core::ptr::null_mut() };
    if last {
        let timer = INTERNAL_TIMER.swap(core::ptr::null_mut(), Ordering::Relaxed);
        if !timer.is_null() {
            // SAFETY: the shared timer comes from `Box::into_raw` in `experiment_base_c1`.
            unsafe {
                timer_d1(timer.cast());
                drop(Box::from_raw(timer));
            }
        }
    }
}

/// `DCM2_experiment_base::stop()` (0x336880): slot 0 of the virtual table (`output_results`), then `cleanup_timer`.
///
/// # Safety
///
/// `this` must be an object of a constructor of this library, or of a subclass with the virtual table of the original
/// layout.
#[unsafe(export_name = "_ZN20DCM2_experiment_base4stopEv")]
pub unsafe extern "C" fn experiment_base_stop(this: *mut c_void) {
    // SAFETY: the caller guarantees an object with a virtual table whose slot 0 is a function of the object.
    unsafe {
        let table = (*this.cast::<ExperimentBase>()).table;
        if let Some(output) = *table {
            output(this);
        }
        experiment_base_cleanup_timer(this);
    }
}

/// `DCM2_experiment::DCM2_experiment(name)`, the symbol C1 (0x336920): the base with the name, the start time 0, and
/// the active byte 0.
///
/// # Safety
///
/// `this` must point to 32 writable bytes, aligned for a pointer.
#[unsafe(export_name = "_ZN15DCM2_experimentC1EPKc")]
pub unsafe extern "C" fn experiment_c1(this: *mut c_void, name: *const c_char) {
    // SAFETY: the caller guarantees 32 writable and aligned bytes.
    unsafe {
        experiment_base_named_c1(this, name);
        let experiment = this.cast::<Experiment>();
        (*experiment).active = 0;
        (*experiment).start = 0.0;
        (*experiment).base.table = EXPERIMENT_TABLE.slots.as_ptr();
    }
}

/// The symbol C2 of [`experiment_c1`] (0x336920).
///
/// # Safety
///
/// As [`experiment_c1`].
#[unsafe(export_name = "_ZN15DCM2_experimentC2EPKc")]
pub unsafe extern "C" fn experiment_c2(this: *mut c_void, name: *const c_char) {
    // SAFETY: the caller obeys the contract.
    unsafe { experiment_c1(this, name) }
}

/// `DCM2_experiment::inactive_object()` (0x3365a0): 1 if the object has no timer or its timer has no time function,
/// else 1 if the active byte is 0.
///
/// # Safety
///
/// `this` must be an experiment of a constructor of this library.
#[unsafe(export_name = "_ZN15DCM2_experiment15inactive_objectEv")]
pub unsafe extern "C" fn experiment_inactive_object(this: *mut c_void) -> u8 {
    // SAFETY: the caller guarantees an experiment of this library, whose timer is null or live.
    unsafe {
        let experiment = this.cast::<Experiment>();
        let timer = (*experiment).base.timer;
        if timer.is_null() || (*timer).time.is_none() {
            return 1;
        }
        (*experiment).active ^ 1
    }
}

/// `DCM2_experiment::output_results()` (0x336dc0): the time of the timer minus the start time, through
/// `DCM2_timer::output`. An experiment with no timer stops the process, where the original reads a null timer.
///
/// # Safety
///
/// `this` must be an experiment of a constructor of this library.
#[unsafe(export_name = "_ZN15DCM2_experiment14output_resultsEv")]
pub unsafe extern "C" fn experiment_output_results(this: *mut c_void) {
    // SAFETY: the caller guarantees an experiment of this library, whose timer is null or live.
    unsafe {
        let experiment = this.cast::<Experiment>();
        let timer = (*experiment).base.timer;
        let Some(time) = timer.as_ref().and_then(|timer| timer.time) else {
            fatal("DCM2_experiment::output_results", "the experiment has no timer");
        };
        let mut now = 0.0;
        time(&raw mut now);
        timer_output(timer.cast(), now - (*experiment).start);
    }
}

/// `DCM2_experiment::~DCM2_experiment()`, the symbol D1 (0x3368b0): `stop` if the object is active, then the
/// destructor of the base.
///
/// # Safety
///
/// `this` must be an experiment of a constructor of this library.
#[unsafe(export_name = "_ZN15DCM2_experimentD1Ev")]
pub unsafe extern "C" fn experiment_d1(this: *mut c_void) {
    // SAFETY: the caller guarantees an experiment of this library.
    unsafe {
        (*this.cast::<ExperimentBase>()).table = EXPERIMENT_TABLE.slots.as_ptr();
        if experiment_inactive_object(this) == 0 {
            experiment_base_stop(this);
        }
    }
    experiment_base_d1(this);
}

/// The symbol D2 of [`experiment_d1`] (0x3368b0).
///
/// # Safety
///
/// As [`experiment_d1`].
#[unsafe(export_name = "_ZN15DCM2_experimentD2Ev")]
pub unsafe extern "C" fn experiment_d2(this: *mut c_void) {
    // SAFETY: the caller obeys the contract.
    unsafe { experiment_d1(this) }
}

/// The deleting destructor D0 of `DCM2_experiment` (0x3368e0): D1, then `free` of the 32 bytes.
///
/// # Safety
///
/// `this` must be an experiment of this library in memory of `malloc` (or of `operator new`).
#[unsafe(export_name = "_ZN15DCM2_experimentD0Ev")]
pub unsafe extern "C" fn experiment_d0(this: *mut c_void) {
    // SAFETY: the caller obeys the contract.
    unsafe {
        experiment_d1(this);
        free(this);
    }
}

/// The argument of slot 0 of a positioner in `output_all_positions`: the name and the number.
#[repr(C)]
struct PositionRecord {
    /// The name
    name: *const c_char,
    /// The number
    n: u32,
}

/// The slots of the virtual table of a `DCM2_positioner` of the application that `output_all_positions` calls: slot 0
/// with the record at the start, and slot 12 at the end.
#[repr(C)]
struct PositionerSlots {
    /// Slot 0: the start of the output
    start: unsafe extern "C" fn(*mut c_void, *mut PositionRecord),
    /// Slots 1 thru 11, which the function does not call
    other: [*const c_void; 11],
    /// Slot 12: the end of the output
    end: unsafe extern "C" fn(*mut c_void),
}

/// `DCM2_positioner::set_manager(manager)` (0x2b2990): keep the manager at +8. The manager is the first word of a
/// `dimension_system` object.
///
/// # Safety
///
/// `this` must point to a positioner of the application, with 16 writable bytes.
#[unsafe(export_name = "_ZN15DCM2_positioner11set_managerEPv")]
pub unsafe extern "C" fn positioner_set_manager(this: *mut c_void, manager: *mut c_void) {
    // SAFETY: the caller guarantees the word +8 of the positioner.
    unsafe { this.cast::<*mut c_void>().add(1).write(manager) };
}

/// `DCM2_positioner::output_all_positions(name, n)` (0x2b29a0): with the application pointer of the manager in
/// `DCM_application_pointer`, slot 0 of the positioner with the record of the name and the number, then
/// `DCM2_idim_sys_manager::position_all_gnodes_in_application` (0x814fb0), which does nothing in the original and gives
/// 1, then slot 12.
///
/// # Safety
///
/// `this` must be a positioner of the application whose virtual table has the slots 0 and 12, after `set_manager` with
/// the manager of a live system of this library.
#[unsafe(export_name = "_ZN15DCM2_positioner20output_all_positionsEPKcj")]
pub unsafe extern "C" fn positioner_output_all_positions(this: *mut c_void, name: *const c_char, n: u32) {
    // SAFETY: the caller guarantees a positioner with its virtual table at +0 and the manager at +8.
    unsafe {
        let manager = this.cast::<*mut c_void>().add(1).read();
        let _scope =
            dcm_capi::app_pointer::ApplicationPointerScope::enter(dcm_capi::system::manager_app_pointer(manager));
        let slots = &**this.cast::<*const PositionerSlots>();
        let mut record = PositionRecord { name, n };
        (slots.start)(this, &raw mut record);
        (slots.end)(this);
    }
}

/// `DCM2_rigidity_analyser_dcm::DCM2_rigidity_analyser_dcm(internal)`, the symbol C1 (0x270fe0): keep the internal
/// analyser at +0.
///
/// # Safety
///
/// `this` must point to 8 writable bytes, aligned for a pointer.
#[unsafe(export_name = "_ZN26DCM2_rigidity_analyser_dcmC1EP31DCM2_rigidity_analyser_internal")]
pub unsafe extern "C" fn rigidity_analyser_c1(this: *mut c_void, internal: *mut c_void) {
    // SAFETY: the caller guarantees 8 writable and aligned bytes.
    unsafe { this.cast::<*mut c_void>().write(internal) };
}

/// The symbol C2 of [`rigidity_analyser_c1`] (0x270fe0).
///
/// # Safety
///
/// As [`rigidity_analyser_c1`].
#[unsafe(export_name = "_ZN26DCM2_rigidity_analyser_dcmC2EP31DCM2_rigidity_analyser_internal")]
pub unsafe extern "C" fn rigidity_analyser_c2(this: *mut c_void, internal: *mut c_void) {
    // SAFETY: the caller obeys the contract.
    unsafe { rigidity_analyser_c1(this, internal) }
}

/// `DCM2_rigidity_analyser_dcm::~DCM2_rigidity_analyser_dcm()`, the symbol D1 (0x270ff0): the function of the original
/// has no body.
#[unsafe(export_name = "_ZN26DCM2_rigidity_analyser_dcmD1Ev")]
pub extern "C" fn rigidity_analyser_d1(this: *mut c_void) {
    let _ = this;
}

/// The symbol D2 of [`rigidity_analyser_d1`] (0x270ff0).
#[unsafe(export_name = "_ZN26DCM2_rigidity_analyser_dcmD2Ev")]
pub extern "C" fn rigidity_analyser_d2(this: *mut c_void) {
    rigidity_analyser_d1(this);
}

/// The fields of `line_search_minimum` that `quadratic_minimum` reads: the points at +32, +40, +48, and the values at
/// +80, +88, +96.
#[repr(C)]
struct LineSearchFields {
    /// The words +0 thru +24, which the method does not read
    head: [f64; 4],
    /// The three points (+32, +40, +48)
    points: [f64; 3],
    /// The words +56 thru +72
    middle: [f64; 3],
    /// The three values (+80, +88, +96)
    values: [f64; 3],
}

/// `line_search_minimum::quadratic_minimum(&x) const` (0xb675b0): refer to `d3u::search::quadratic_minimum`. The
/// result is 1 with `x` written, or 0.
///
/// # Safety
///
/// `this` must point to 104 readable bytes of a line search, aligned for a `double`. `x` must be writable.
#[unsafe(export_name = "_ZNK6DCubed4dcm27utility2v119line_search_minimum17quadratic_minimumEPd")]
pub unsafe extern "C" fn line_search_quadratic_minimum(this: *const c_void, x: *mut f64) -> u8 {
    // SAFETY: the caller guarantees the fields of a line search.
    let fields = unsafe { &*this.cast::<LineSearchFields>() };
    match d3u::search::quadratic_minimum(fields.points, fields.values) {
        Some(value) => {
            // SAFETY: the caller guarantees a writable output.
            unsafe { x.write(value) };
            1
        }
        None => 0,
    }
}

/// `brent_stepper::current_bound(&low, &high)` (0xb66a40): refer to `d3u::search::current_bound`. A bound that the
/// original does not write stays.
///
/// # Safety
///
/// `this` must point to 128 readable bytes of a Brent stepper, aligned for a `double`. `low` and `high` must be
/// writable.
#[unsafe(export_name = "_ZN6DCubed4dcm27utility2v113brent_stepper13current_boundEPdS4_")]
pub unsafe extern "C" fn brent_stepper_current_bound(this: *const c_void, low: *mut f64, high: *mut f64) {
    // SAFETY: the caller guarantees the three abscissas at +104, +112, and +120.
    let values = unsafe { this.byte_add(104).cast::<[f64; 3]>().read() };
    let (first, second) = d3u::search::current_bound(values);
    // SAFETY: the caller guarantees two writable outputs.
    unsafe {
        if let Some(value) = first {
            low.write(value);
        }
        if let Some(value) = second {
            high.write(value);
        }
    }
}
