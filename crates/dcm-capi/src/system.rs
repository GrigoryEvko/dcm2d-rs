//! The dimension system of the C interface: its constructors, its delete, the registration of the callbacks, and the
//! guard of each C function.
//!
//! A `dimension_system *` of this library is the address of an [`Object`] of 8 bytes, as in the original: the C++
//! class `dimension_system` has one field, the pointer to its manager (constructor at 0x39c5a0), and the C wrappers
//! allocate 8 bytes for it (0x39a5f0). Here the pointer goes to a [`CSystem`]: the system of the core, a busy flag,
//! and a failed flag. Thus the C functions and the C++ methods of the drop-in library (`dcm-cpp`) use the same
//! objects. [`construct_in`] and [`destruct`] do the work of the C++ constructor and destructor on an object that the
//! caller allocates. Each C function of a system runs its work through [`with_system`]:
//!
//! 1. A null system stops the process. The wrappers of the original read the system with no check. An object with no
//!    inner system (after a failed constructor or after the destructor) also stops the process.
//! 2. A call during a different call of the same system stops the process. The original permits an `erase` from a
//!    callback (the erase stack of the manager, 0x68a700), but the core takes the system as `&mut` during a call.
//! 3. A failed system does no work, and the function gives its failure value.
//! 4. A scope sets `DCM_application_pointer` to the application pointer of the system, as `DCM2_app_ptr_handler`
//!    (0x697fe0 and 0x698000) does in each wrapper of `dim_sys.cpp`.
//! 5. A panic of the core does not go through the C frame. The function writes the text of the panic to the standard
//!    error stream, the system becomes failed, and the function gives its failure value.
//!
//! A panic of the core shows a path that the port does not have. After the panic, the state of the system is not
//! known. Thus a failed system makes no more callbacks and gives no more results, and its delete makes no
//! `erased_node` callback. The failure values come from the error paths of the original: a null node for an add,
//! `DCM_EVAL_ABORTED` and `DCM_DRAG_FAILED` for a solve (the first values that `dynamic_evaluate_internal`, 0x69d330,
//! writes), `DCM_SET_OPT_ERROR` for `DCM_set_option2`, and 0 for the registration (the failed licence test of
//! 0x3b16a0). The status functions of the original have no error path, and they give 0 (unknown).

use core::cell::UnsafeCell;
use core::ffi::{CStr, c_char, c_int, c_void};
use core::sync::atomic::{AtomicBool, Ordering};
use std::any::Any;
use std::panic::{AssertUnwindSafe, catch_unwind};

use dcm_core::manager::Resolutions;
use dcm_core::system::System;
use dcm_types::AppPtr;
use dcm_types::enums::DebugMessageType;
use dcm_types::ffi;

use crate::app_pointer::{ApplicationPointerScope, construction_value};
use crate::fatal;
use crate::frustum::CApp;
use crate::globals::DCM_application_pointer;

/// The object behind a `dimension_system *`: the 8 bytes of the C++ class `dimension_system` of the original. The
/// constructors (0x39c5a0 and 0x39c640) write only the pointer to the manager into it. The application can allocate
/// it, as COMSOL does with `operator new(8)` before the C++ constructor.
#[repr(C)]
#[derive(Debug)]
pub struct Object {
    /// The inner system. It is null after a failed constructor and after the destructor.
    system: *mut CSystem,
}

/// The original allocates 8 bytes for each object (0x39a5f0), and COMSOL does the same.
const _: () = assert!(size_of::<Object>() == 8);

/// The inner system of a `dimension_system *`.
#[derive(Debug)]
pub struct CSystem {
    /// The system of the core. Only the call that sets [`Self::busy`] can use it.
    system: UnsafeCell<System<CApp>>,
    /// `true` during a call of a C function on this system
    busy: AtomicBool,
    /// `true` after a panic of the core in a call on this system
    failed: AtomicBool,
    /// The address of the application of the system (`AppFrustum::app_ptr`): a reader can find the application
    /// without a read of the system, which a call can hold as `&mut`. The address does not change after the
    /// constructor.
    app: *const CApp,
}

/// Clear the busy flag of a system at the end of a call, also when the call stops with a panic.
struct BusyGuard<'a>(&'a AtomicBool);

impl Drop for BusyGuard<'_> {
    fn drop(&mut self) {
        self.0.store(false, Ordering::Release);
    }
}

/// Return the text of a panic payload.
fn panic_text(payload: &(dyn Any + Send)) -> String {
    payload
        .downcast_ref::<&str>()
        .map(|text| (*text).to_owned())
        .or_else(|| payload.downcast_ref::<String>().cloned())
        .unwrap_or_else(|| "a panic with no text".to_owned())
}

/// Run `work`, and return `None` if it panics. The text of the panic goes to the standard error stream.
///
/// A panic can stop the core between a record and a send of the read log of the geometries with no cache, which is a
/// log of the thread (`dcm_core::construct::geometry::record_frustum_read`). The failed system does no more work, but
/// a different system of the same thread sends the log at its next refresh. Thus the reads of the failed system go,
/// so that they cannot go to the application of a different system.
fn caught<R>(name: &str, work: impl FnOnce() -> R) -> Option<R> {
    catch_unwind(AssertUnwindSafe(work))
        .map_err(|payload| {
            let _ = dcm_core::construct::geometry::take_frustum_reads();
            eprintln!(
                "dcm-capi: {name}: the port panicked: {}. The system is failed and does no more work.",
                panic_text(payload.as_ref())
            );
        })
        .ok()
}

/// Run the work of the C function `name` on the system `ds`, or give `failure` if the system is failed or becomes
/// failed. Refer to the module documentation for the five steps.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library that is not deleted.
pub unsafe fn with_system<R>(
    ds: *mut ffi::dimension_system,
    name: &str,
    failure: R,
    work: impl FnOnce(&mut System<CApp>) -> R,
) -> R {
    if ds.is_null() {
        fatal(
            name,
            "the dimension system is null, and the original reads it with no check",
        );
    }
    // SAFETY: the caller guarantees that `ds` is an object of this library, thus it has 8 readable bytes.
    let c_system = unsafe { (*ds.cast::<Object>()).system };
    if c_system.is_null() {
        fatal(
            name,
            "the dimension system has no inner system: its constructor failed, or its destructor ran",
        );
    }
    // SAFETY: the inner pointer is not null, thus it is the live `CSystem` of `construct_in`. The busy flag stays
    // valid also during `destruct`, which moves the system out first. Thus the call reads only the flag before the
    // test.
    let busy = unsafe { &(*c_system).busy };
    if busy.swap(true, Ordering::Acquire) {
        fatal(
            name,
            "the system is in a different call. The port has no call into a system during a callback of the same system",
        );
    }
    let _busy = BusyGuard(busy);
    // SAFETY: the busy flag was clear, thus no delete moved the system out, and the full object is valid.
    let c_system = unsafe { &*c_system };
    if c_system.failed.load(Ordering::Relaxed) {
        return failure;
    }
    // SAFETY: the busy flag gives this call the only access to the system until the guard drops.
    let system = unsafe { &mut *c_system.system.get() };
    let _scope = ApplicationPointerScope::enter(system.ds_app.as_raw());
    let journalled = || {
        dcm_core::journal::api_guard(system, name);
        work(system)
    };
    caught(name, journalled).unwrap_or_else(|| {
        c_system.failed.store(true, Ordering::Relaxed);
        failure
    })
}

/// Return the application pointer of the system of `manager`, the first word of a `dimension_system` object of this
/// library (the original keeps the manager there, and its globals +80 hold the application pointer). A null manager
/// gives null. O(1).
///
/// # Safety
///
/// `manager` must be null or the inner system of a live object of this library, with no call on the system at the
/// same time.
#[must_use]
pub unsafe fn manager_app_pointer(manager: *const c_void) -> *mut c_void {
    let c_system = manager.cast::<CSystem>();
    if c_system.is_null() {
        return core::ptr::null_mut();
    }
    // SAFETY: the caller guarantees a live inner system with no call at the same time, thus a read of one field of the
    // system is not a data race.
    unsafe { (*(*c_system).system.get()).ds_app.as_raw() }
}

/// Return the address of the application of the system `ds`, or null for a null object or an object with no inner
/// system. The function makes no reference to the system, thus it is correct also during a call on the system. O(1).
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library that is not deleted.
pub unsafe fn app_address(ds: *mut ffi::dimension_system) -> *const CApp {
    if ds.is_null() {
        return core::ptr::null();
    }
    // SAFETY: the caller guarantees that `ds` is an object of this library, thus it has 8 readable bytes.
    let c_system = unsafe { (*ds.cast::<Object>()).system };
    if c_system.is_null() {
        return core::ptr::null();
    }
    // SAFETY: the inner pointer is the live `CSystem` of `construct_in`. The read of the field `app` is not a read of
    // the system in the `UnsafeCell`.
    unsafe { (*c_system).app }
}

/// Make a system in the object `ds` with the application pointer `app` and the two resolution values: the C++
/// constructors of `dimension_system` (0x39c5a0 and 0x39c640). The result is `true` if the object has a system.
///
/// The constructor writes the application pointer of the new system into `DCM_application_pointer`, or the address of
/// the object `ds` if `app` is null. It does not write the previous value again. The manager keeps the same value as
/// the application pointer of the system (manager globals +80): the argument of `abort_dcm` and of the messages.
///
/// If the core panics, the object gets a null inner system and the result is `false`. In the original, a failed
/// `operator new` throws `std::bad_alloc`.
///
/// # Safety
///
/// `ds` must point to 8 writable bytes that are aligned for a pointer. The caller keeps the allocation until
/// [`destruct`], and the object has no live system at the call.
pub unsafe fn construct_in(
    name: &str,
    ds: *mut ffi::dimension_system,
    app: *mut c_void,
    linear: f64,
    size: f64,
) -> bool {
    let object = ds.cast::<Object>();
    // SAFETY: the caller guarantees 8 writable and aligned bytes at `ds`.
    unsafe {
        object.write(Object {
            system: core::ptr::null_mut(),
        });
    }
    let made = caught(name, || {
        let value = construction_value(app, ds);
        DCM_application_pointer.store(value, Ordering::Relaxed);
        let mut c_system = Box::new(CSystem {
            system: UnsafeCell::new(System::new(CApp::default(), linear, size)),
            busy: AtomicBool::new(false),
            failed: AtomicBool::new(false),
            app: core::ptr::null(),
        });
        let system = c_system.system.get_mut();
        let ds_app = AppPtr::from_raw(value);
        system.ds_app = ds_app;
        system.app.set_ds_app(ds_app);
        system.app.set_journal_system(ds.addr());
        system.app.handles().set_system(ds.expose_provenance());
        c_system.app = system.app.app_ptr();
        Box::into_raw(c_system)
    });
    let Some(c_system) = made else { return false };
    // SAFETY: the caller guarantees 8 writable and aligned bytes at `ds`.
    unsafe { (*object).system = c_system };
    true
}

/// Erase each node of the system of the object `ds` with its `erased_node` callback, and free the system: the C++
/// destructor of `dimension_system` (0x39c6f0). Refer to [`System::delete`]. The object stays, with a null inner
/// system. An object with no inner system does nothing. The delete of a failed system makes no callback, and a panic
/// during the delete stops the callbacks of the delete.
///
/// # Safety
///
/// `ds` must be an object of [`construct_in`]. The application must not use the nodes of the system after the call.
pub unsafe fn destruct(name: &str, ds: *mut ffi::dimension_system) {
    let object = ds.cast::<Object>();
    // SAFETY: the caller guarantees that `ds` is an object of this library, thus it has 8 readable bytes.
    let c_system = unsafe { (*object).system };
    if c_system.is_null() {
        return;
    }
    // SAFETY: the inner pointer is not null, thus it is the live `CSystem` of `construct_in`.
    let busy = unsafe { &(*c_system).busy };
    if busy.swap(true, Ordering::Acquire) {
        fatal(
            name,
            "the system is in a different call. The port has no delete of a system during its own callback",
        );
    }
    // SAFETY: the pointer came from `Box::into_raw` in `construct_in`, and the busy flag shows that no call uses it.
    let c_system = unsafe { Box::from_raw(c_system) };
    // The partial move keeps the allocation with the busy flag until the end of this function, and the object points
    // to it. Thus a call of the application into `ds` during the delete finds the flag set and stops the process.
    let system = c_system.system.into_inner();
    if !c_system.failed.load(Ordering::Relaxed) {
        let _scope = ApplicationPointerScope::enter(system.ds_app.as_raw());
        drop(caught(name, move || dcm_core::journal::delete(system, System::delete)));
    }
    // SAFETY: the caller guarantees that `ds` is an object of this library, thus it has 8 writable bytes.
    unsafe { (*object).system = core::ptr::null_mut() };
}

/// Allocate an object of 8 bytes and make a system in it, as each C constructor of the original does with
/// `operator new(8)` (0x39a5f0). If the core panics, the result is null. Refer to [`construct_in`].
fn construct(name: &str, app: *mut c_void, linear: f64, size: f64) -> *mut ffi::dimension_system {
    let ds = Box::into_raw(Box::new(Object {
        system: core::ptr::null_mut(),
    }))
    .cast::<ffi::dimension_system>();
    // SAFETY: `ds` is a new allocation of 8 aligned bytes, and the function keeps it until the delete.
    if unsafe { construct_in(name, ds, app, linear, size) } {
        return ds;
    }
    // SAFETY: `ds` came from `Box::into_raw` above, and no other pointer to it exists.
    drop(unsafe { Box::from_raw(ds.cast::<Object>()) });
    core::ptr::null_mut()
}

/// `DCM_dimension_system()` (0x39a4d0): a new system with no application pointer and the resolutions 1e-8 and 1000.
#[unsafe(no_mangle)]
pub extern "C" fn DCM_dimension_system() -> *mut ffi::dimension_system {
    construct(
        "DCM_dimension_system",
        core::ptr::null_mut(),
        Resolutions::DEFAULT_LINEAR,
        Resolutions::DEFAULT_SIZE,
    )
}

/// `DCM_dimension_system1(app_ptr)` (0x39a510): a new system with the resolutions 1e-8 and 1000.
#[unsafe(no_mangle)]
pub extern "C" fn DCM_dimension_system1(app_ptr: *mut c_void) -> *mut ffi::dimension_system {
    construct(
        "DCM_dimension_system1",
        app_ptr,
        Resolutions::DEFAULT_LINEAR,
        Resolutions::DEFAULT_SIZE,
    )
}

/// `DCM_dimension_system2(linear, size)` (0x39a550): a new system with no application pointer.
#[unsafe(no_mangle)]
pub extern "C" fn DCM_dimension_system2(value1: f64, value2: f64) -> *mut ffi::dimension_system {
    construct("DCM_dimension_system2", core::ptr::null_mut(), value1, value2)
}

/// `DCM_dimension_system3(linear, size, app_ptr)` (0x39a5a0).
#[unsafe(no_mangle)]
pub extern "C" fn DCM_dimension_system3(value1: f64, value2: f64, app_ptr: *mut c_void) -> *mut ffi::dimension_system {
    construct("DCM_dimension_system3", app_ptr, value1, value2)
}

/// `DCM_dimension_system4(linear, size, app_ptr, memory_functions)` (0x39a5f0). The constructor of 78.3.0 does not
/// read the memory functions.
#[unsafe(no_mangle)]
pub extern "C" fn DCM_dimension_system4(
    value1: f64,
    value2: f64,
    app_ptr: *mut c_void,
    memory_functions: *mut ffi::DCM_MEMORY_FUNCTIONS,
) -> *mut ffi::dimension_system {
    let _ = memory_functions;
    construct("DCM_dimension_system4", app_ptr, value1, value2)
}

/// `DCM_delete_dimension_system(ds)` (0x39a650): the destructor of `dimension_system` (0x39c6f0, refer to
/// [`destruct`]), then the free of the 8 bytes of the object. A null system does nothing.
///
/// # Safety
///
/// `ds` must be null or a system from a C constructor of this library that is not deleted. The application must not
/// use the system or its nodes after the call.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_delete_dimension_system(ds: *mut ffi::dimension_system) {
    if ds.is_null() {
        return;
    }
    // SAFETY: the caller guarantees that `ds` is an object of a C constructor of this library.
    unsafe { destruct("DCM_delete_dimension_system", ds) };
    // SAFETY: a C constructor allocated `ds` with `Box::into_raw` in `construct`, and the destructor does not free it.
    drop(unsafe { Box::from_raw(ds.cast::<Object>()) });
}

/// The text of the message "invalid resolutions": `DCM2_manager_globals::resolutions_overridden_by_default`
/// (0x5a6870) writes it with `snprintf` into 256 bytes.
fn resolutions_text(resolutions: &Resolutions) -> [c_char; 256] {
    unsafe extern "C" {
        /// The C function `snprintf`. The text of the original uses the C format `%g`.
        fn snprintf(buffer: *mut c_char, size: usize, format: *const c_char, ...) -> c_int;
    }
    let mut buffer: [c_char; 256] = [0; 256];
    // SAFETY: the buffer has 256 bytes, and `snprintf` writes 256 bytes or less with the zero at the end. The format
    // takes two zero-terminated texts and two `double` values, and the arguments agree with it.
    unsafe {
        snprintf(
            buffer.as_mut_ptr(),
            buffer.len(),
            c"%s%g%s%g".as_ptr(),
            c"Using default resolutions res_linear = ".as_ptr(),
            resolutions.linear,
            c", size = ".as_ptr(),
            resolutions.linear / resolutions.angular,
        );
    }
    buffer
}

/// `DCM_register_frustum_functions(ds, table)` (0x39af40): `dimension_system::register_frustum_functions` (0x3b16a0).
///
/// The library keeps a copy of the 976 bytes of the table. Then it sends the messages of `set_default_frustum` for
/// the deprecated functions, and the message "invalid resolutions" if the constructor used the fallback resolutions.
/// The result is 1: the licence test `DCM_c_l_l_p` of 78.3.0 always passes.
///
/// # Safety
///
/// `ds` must be a live system of this library. `frustum_functions` must point to a table of 976 bytes, and each
/// function of the table must have the C signature of its field.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_register_frustum_functions(
    ds: *mut ffi::dimension_system,
    frustum_functions: *mut ffi::DCM_frustum_functions,
) -> c_int {
    const NAME: &str = "DCM_register_frustum_functions";
    let work = |system: &mut System<CApp>| {
        // SAFETY: the caller guarantees a table of 976 bytes, or null.
        let Some(table) = (unsafe { frustum_functions.as_ref() }) else {
            fatal(NAME, "the table is null, and the original copies it with no check")
        };
        system.app.register(*table);
        if system.globals.requested.is_some() {
            let text = resolutions_text(&system.globals.resolutions);
            // SAFETY: `snprintf` wrote a zero-terminated text into the buffer.
            let text = unsafe { CStr::from_ptr(text.as_ptr()) };
            system
                .app
                .message(DebugMessageType::InvalidArgument.into(), c"invalid resolutions", text);
        }
        1
    };
    // SAFETY: the caller guarantees a table of 976 bytes, or null. The table has 122 fields of 8 bytes in the order of
    // `dcm_frustum::FIELDS` (the test `fields_agree_with_the_table` of dcm-frustum), and each field is an `Option` of a
    // function pointer with the null value for `None`.
    let words = unsafe { frustum_functions.cast::<[usize; 122]>().as_ref() };
    let function = |field: &str| {
        let index = dcm_frustum::FIELDS.iter().position(|known| known.name == field);
        words.zip(index).map_or(0, |(words, index)| words[index])
    };
    let journalled = |s: &mut System<CApp>| dcm_core::journal::register_frustum_functions_with_table(s, function, work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, 0, journalled) }
}

/// `DCM_enquire_frustum_functions(ds, table)` (0x39af60): `dimension_system::enquire_frustum_functions` (0x3b1b30)
/// calls `DCM2_application_frustum::enquire_functions` (0x552da0).
///
/// The original copies its 976 bytes of the table into `table`. Then `set_default_frustum(table, false)` (0x550de0)
/// writes null into each field that holds a default. The stored table is the registered table with a default in each
/// null field that has one. Thus the result is the table of the last registration, which [`CApp`] keeps. A failed
/// system writes nothing.
///
/// # Safety
///
/// `ds` must be a live system of this library. `frustum_functions` must point to 976 writable bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_enquire_frustum_functions(
    ds: *mut ffi::dimension_system,
    frustum_functions: *mut ffi::DCM_frustum_functions,
) {
    const NAME: &str = "DCM_enquire_frustum_functions";
    let work = |system: &mut System<CApp>| {
        if frustum_functions.is_null() {
            fatal(NAME, "the table is null, and the original writes it with no check");
        }
        // SAFETY: the caller guarantees 976 writable bytes at the pointer, and it is not null. The write does not
        // read the previous bytes, which can be not initialized.
        unsafe { frustum_functions.write(*system.app.table()) };
    };
    let journalled =
        |s: &mut System<CApp>| dcm_core::journal::enquire_frustum_functions(s, frustum_functions.addr(), work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, (), journalled) }
}

/// `DCM_register_maths_frustum_functions(ds, table)` (0x39af50): `dimension_system::register_maths_frustum_functions`
/// (0x3b18f0). Refer to [`CApp::register_maths`]. The result is 1 if the library keeps the table, else 0.
///
/// # Safety
///
/// `ds` must be a live system of this library. `maths_frustum_functions` must point to a readable table.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_register_maths_frustum_functions(
    ds: *mut ffi::dimension_system,
    maths_frustum_functions: *mut ffi::DCM_maths_frustum_functions,
) -> c_int {
    const NAME: &str = "DCM_register_maths_frustum_functions";
    let work = |system: &mut System<CApp>| {
        // SAFETY: the caller guarantees a readable table, or null.
        let Some(table) = (unsafe { maths_frustum_functions.as_ref() }) else {
            fatal(NAME, "the table is null, and the original reads it with no check")
        };
        c_int::from(system.app.register_maths(*table))
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, 0, work) }
}

/// `DCM_enquire_maths_frustum_functions(ds, table)` (0x39af70): `dimension_system::enquire_maths_frustum_functions`
/// (0x3b1cc0) copies the table of the manager globals (+152) into `table`: the null fields of the constructor, or the
/// table of the last registration that the library kept.
///
/// # Safety
///
/// `ds` must be a live system of this library. `maths_frustum_functions` must point to a writable table.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_enquire_maths_frustum_functions(
    ds: *mut ffi::dimension_system,
    maths_frustum_functions: *mut ffi::DCM_maths_frustum_functions,
) {
    const NAME: &str = "DCM_enquire_maths_frustum_functions";
    let work = |system: &mut System<CApp>| {
        if maths_frustum_functions.is_null() {
            fatal(NAME, "the table is null, and the original writes it with no check");
        }
        // SAFETY: the caller guarantees a writable table at the pointer, and it is not null.
        unsafe { maths_frustum_functions.write(*system.app.maths()) };
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, (), work) }
}

/// `DCM_register_thread()` (0x3306f0): the function of the original has no body. The thread pool of the library needs
/// no registration in 78.3.0.
#[unsafe(no_mangle)]
pub extern "C" fn DCM_register_thread() {}

/// `DCM_unregister_thread()` (0x330700): the function of the original has no body, as [`DCM_register_thread`].
#[unsafe(no_mangle)]
pub extern "C" fn DCM_unregister_thread() {}

/// `DCM2_set_all_numerical(ds, on)` (0x2aeeb0): the backdoor that writes the byte +237 of the manager globals, with
/// the journal lines of a backdoor (`dcm_core::journal::backdoor`). Then `resolve_more` (0x64a0a0) gives each unknown
/// node to the numerical solver. A null system does nothing.
///
/// The original exports the function with its mangled C++ name only. The test oracle calls it. The other backdoors
/// are in `dcm-cpp`.
///
/// # Safety
///
/// `ds` must be null or a live system of this library.
#[unsafe(export_name = "_Z22DCM2_set_all_numericalPvi")]
pub unsafe extern "C" fn dcm2_set_all_numerical(ds: *mut c_void, on: c_int) {
    if ds.is_null() {
        return;
    }
    let work = |system: &mut System<CApp>| {
        system.system_int_backdoor(dcm_core::system::backdoors::SystemInt::AllNumerical, on);
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds.cast(), "DCM2_set_all_numerical", (), work) }
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;
    use dcm_core::construct::geometry::{FrustumRead, record_frustum_read, take_frustum_reads};
    use dcm_types::AppPtr;

    use super::caught;

    #[test]
    fn a_panic_removes_the_reads_that_the_failed_system_did_not_send() {
        let _ = take_frustum_reads();
        let result = caught("a test call", || {
            record_frustum_read(FrustumRead::LinePoint(AppPtr::from_addr(7), Vec2::new(1.0, 2.0)));
            panic!("a stop of the port in the middle of a refresh");
        });
        assert_eq!(result, None::<()>, "the panic gives no result");
        assert!(
            take_frustum_reads().is_empty(),
            "a different system of the thread must not get the reads of the failed system"
        );
    }

    #[test]
    fn the_thread_functions_have_no_effect() {
        super::DCM_register_thread();
        super::DCM_unregister_thread();
        super::DCM_register_thread();
    }

    /// A LAPACK function with the signature of `dgesv`, which the test does not call.
    unsafe extern "C" fn no_dgesv(
        _: *mut core::ffi::c_int,
        _: *mut core::ffi::c_int,
        _: *mut f64,
        _: *mut core::ffi::c_int,
        _: *mut core::ffi::c_int,
        _: *mut f64,
        _: *mut core::ffi::c_int,
        _: *mut core::ffi::c_int,
    ) {
    }

    #[test]
    fn the_maths_table_needs_all_three_lapack_functions_or_none() {
        use dcm_types::ffi::DCM_maths_frustum_functions as Table;
        let ds = super::DCM_dimension_system1(core::ptr::null_mut());
        let mut table = Table::default();
        // SAFETY: `ds` is a live system of this library, and the table is readable and writable.
        unsafe {
            assert_eq!(super::DCM_register_maths_frustum_functions(ds, &raw mut table), 1);
            let mut partial = Table {
                dgesv: Some(no_dgesv),
                ..Table::default()
            };
            assert_eq!(super::DCM_register_maths_frustum_functions(ds, &raw mut partial), 0);
            let mut read = partial;
            super::DCM_enquire_maths_frustum_functions(ds, &raw mut read);
            assert!(read.dgesv.is_none() && read.dgels.is_none() && read.maths_get_version.is_none());
            super::DCM_delete_dimension_system(ds);
        }
    }

    #[test]
    fn a_call_with_no_panic_keeps_its_reads() {
        let _ = take_frustum_reads();
        let read = FrustumRead::LinePoint(AppPtr::from_addr(9), Vec2::new(3.0, 4.0));
        assert_eq!(caught("a test call", || record_frustum_read(read)), Some(()));
        assert_eq!(
            take_frustum_reads(),
            [read],
            "the reads of a call with no panic stay for the send"
        );
    }
}
