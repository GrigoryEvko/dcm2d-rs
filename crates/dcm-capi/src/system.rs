//! The dimension system of the C interface: its constructors, its delete, the registration of the callbacks, and the
//! guard of each C function.
//!
//! A `dimension_system *` of this library is the address of a [`CSystem`]: the system of the core and a busy flag.
//! The application cannot read it. Each C function of a system runs its work through [`with_system`]:
//!
//! 1. A null system stops the process. The wrappers of the original read the system with no check.
//! 2. A call during a different call of the same system stops the process. The original permits an `erase` from a
//!    callback, but the core takes the system as `&mut` during a call, and the port has no erase.
//! 3. A scope sets `DCM_application_pointer` to the application pointer of the system, as `DCM2_app_ptr_handler`
//!    (0x697fe0 and 0x698000) does in each wrapper of `dim_sys.cpp`.
//! 4. A panic of the core stops the process with its text. The wrappers of the original have no `catch` handler, thus
//!    an exception of the original goes to the application, and a C application stops. A panic of the port is a
//!    path that the port does not have, and a return value after it can be incorrect.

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

/// The object behind a `dimension_system *` of this library.
#[derive(Debug)]
pub struct CSystem {
    /// The system of the core. Only the call that sets [`Self::busy`] can use it.
    system: UnsafeCell<System<CApp>>,
    /// `true` during a call of a C function on this system
    busy: AtomicBool,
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

/// Run `work` and stop the process if it panics, because no panic can go through a C frame.
pub fn guarded<R>(name: &str, work: impl FnOnce() -> R) -> R {
    catch_unwind(AssertUnwindSafe(work))
        .unwrap_or_else(|payload| fatal(name, &format!("the port panicked: {}", panic_text(payload.as_ref()))))
}

/// Run the work of the C function `name` on the system `ds`. Refer to the module documentation for the four steps.
///
/// # Safety
///
/// `ds` must be null or a system from a constructor of this library that is not deleted.
pub unsafe fn with_system<R>(
    ds: *mut ffi::dimension_system,
    name: &str,
    work: impl FnOnce(&mut System<CApp>) -> R,
) -> R {
    let c_system = ds.cast::<CSystem>();
    if c_system.is_null() {
        fatal(
            name,
            "the dimension system is null, and the original reads it with no check",
        );
    }
    // SAFETY: the caller guarantees that `ds` is a live `CSystem` of this library. The busy flag stays valid also
    // during `DCM_delete_dimension_system`, which moves the system out first. Thus the call reads only the flag
    // before the test.
    let busy = unsafe { &(*c_system).busy };
    if busy.swap(true, Ordering::Acquire) {
        fatal(
            name,
            "the system is in a different call. The port has no call into a system during a callback of the same system",
        );
    }
    let _busy = BusyGuard(busy);
    // SAFETY: the busy flag gives this call the only access to the system until the guard drops.
    let system = unsafe { &mut *(*c_system).system.get() };
    let _scope = ApplicationPointerScope::enter(system.ds_app.as_raw());
    guarded(name, || work(system))
}

/// Make a system with the application pointer `app` and the two resolution values: the constructors of
/// `dimension_system` (0x39c5a0 and 0x39c640).
///
/// The constructor writes the application pointer of the new system into `DCM_application_pointer`, or the address of
/// the system if `app` is null. It does not write the previous value again. The manager keeps the same value as the
/// application pointer of the system (manager globals +80): the argument of `abort_dcm` and of the messages.
fn construct(name: &str, app: *mut c_void, linear: f64, size: f64) -> *mut ffi::dimension_system {
    guarded(name, || {
        let c_system = Box::new(CSystem {
            system: UnsafeCell::new(System::new(CApp::default(), linear, size)),
            busy: AtomicBool::new(false),
        });
        let ds = Box::into_raw(c_system);
        let value = construction_value(app, ds.cast());
        DCM_application_pointer.store(value, Ordering::Relaxed);
        // SAFETY: `ds` is the new allocation, and no other reference to it exists.
        let system = unsafe { (*ds).system.get_mut() };
        let ds_app = AppPtr::from_raw(value);
        system.ds_app = ds_app;
        system.app.set_ds_app(ds_app);
        ds.cast()
    })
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

/// `DCM_delete_dimension_system(ds)` (0x39a650): the destructor of `dimension_system` (0x39c6f0) erases each node with
/// its `erased_node` callback (refer to [`System::delete`]), and frees the system. A null system does nothing.
///
/// # Safety
///
/// `ds` must be null or a system from a constructor of this library that is not deleted. The application must not use
/// the system or its nodes after the call.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_delete_dimension_system(ds: *mut ffi::dimension_system) {
    const NAME: &str = "DCM_delete_dimension_system";
    if ds.is_null() {
        return;
    }
    // SAFETY: the caller guarantees that `ds` is a live `CSystem` of this library.
    let busy = unsafe { &(*ds.cast::<CSystem>()).busy };
    if busy.swap(true, Ordering::Acquire) {
        fatal(
            NAME,
            "the system is in a different call. The port has no delete of a system during its own callback",
        );
    }
    // SAFETY: `ds` came from `Box::into_raw` in `construct`, and the busy flag shows that no call uses it.
    let c_system = unsafe { Box::from_raw(ds.cast::<CSystem>()) };
    // The partial move keeps the allocation with the busy flag until the end of this function. Thus a call of the
    // application into `ds` during the delete finds the flag set and stops the process.
    let system = c_system.system.into_inner();
    let _scope = ApplicationPointerScope::enter(system.ds_app.as_raw());
    let app = guarded(NAME, move || system.delete());
    drop(app);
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
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, work) }
}

/// `DCM2_set_all_numerical(ds, on)` (0x2aeeb0): the backdoor that writes the byte +237 of the manager globals. Then
/// `resolve_more` (0x64a0a0) gives each unknown node to the numerical solver. A null system does nothing.
///
/// The original exports the function with its mangled C++ name only. The test oracle calls it.
///
/// # Safety
///
/// `ds` must be null or a live system of this library.
#[unsafe(export_name = "_Z22DCM2_set_all_numericalPvi")]
pub unsafe extern "C" fn dcm2_set_all_numerical(ds: *mut c_void, on: c_int) {
    if ds.is_null() {
        return;
    }
    let work = |system: &mut System<CApp>| system.globals.all_numerical = on != 0;
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds.cast(), "DCM2_set_all_numerical", work) }
}
