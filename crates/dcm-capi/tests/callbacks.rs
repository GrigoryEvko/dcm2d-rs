//! The callback path of the C interface: the application pointers in the callbacks, the node pointers of
//! `DCM_erased_node`, `DCM_application_pointer`, the messages of the registration, and the fallback of `DCM_abort_dcm`
//! to the deprecated `DCM_abort`. One test also reads the counts of `DCM_constraint_balance` after a solve.
//!
//! The scenarios of the oracle (`crates/dcm-oracle/tests/capi.rs`) compare the full logs of the C interface with the
//! original. They do not read `DCM_application_pointer`, and they register neither `abort` nor `debug_message`. These
//! tests do.

use std::cell::RefCell;
use std::ffi::{CStr, c_char, c_int, c_longlong, c_void};
use std::sync::Mutex;
use std::sync::atomic::Ordering;

use dcm_capi::accessors::{
    DCM_application_d_pointer, DCM_application_g_pointer, DCM_application_v_pointer, DCM_change_d_pointer,
    DCM_change_g_pointer, DCM_last_evaluation_type, DCM_last_evaluation_type_d, DCM_last_evaluation_type_g,
};
use dcm_capi::balance::DCM_constraint_balance;
use dcm_capi::edit::{DCM_add_d, DCM_add_g, DCM_erase_d, DCM_erase_g, DCM_fix};
use dcm_capi::globals::DCM_application_pointer;
use dcm_capi::query::DCM_set_option;
use dcm_capi::solve::DCM_re_evaluate;
use dcm_capi::system::{
    DCM_delete_dimension_system, DCM_dimension_system1, DCM_dimension_system3, DCM_register_frustum_functions,
};
use dcm_capi::versions::{
    DCM_get_all_behaviour_versions, DCM_get_behaviour_version, DCM_get_version, DCM_option_default, DCM_option_state,
    DCM_set_behaviour_version,
};
use dcm_types::enums::{ConstraintBalanceResult, EvaluationType, Option as DcmOption};
use dcm_types::ffi;

/// The tests change the process-wide `DCM_application_pointer`, thus they run one at a time.
static SERIAL: Mutex<()> = Mutex::new(());

/// The first application pointer of the tests.
const APP_BASE: usize = 0x7a00_0000;

thread_local! {
    /// The callbacks of the current test, in sequence
    static LOG: RefCell<Vec<String>> = const { RefCell::new(Vec::new()) };
}

/// Add a line to the log of this thread.
fn record(line: String) {
    LOG.with(|log| log.borrow_mut().push(line));
}

/// Return the log of this thread and clear it.
fn take_log() -> Vec<String> {
    LOG.with(|log| std::mem::take(&mut *log.borrow_mut()))
}

/// Return the application pointer with the number `id`.
fn app(id: usize) -> *mut c_void {
    std::ptr::without_provenance_mut(APP_BASE + id * 16)
}

/// Return the number of an application pointer, or `usize::MAX` for a different pointer.
fn id(pointer: *mut c_void) -> usize {
    pointer
        .addr()
        .checked_sub(APP_BASE)
        .map_or(usize::MAX, |offset| offset / 16)
}

/// Return the text of a C string of the library.
///
/// # Safety
///
/// `text` must point to a zero-terminated text.
unsafe fn text(text: *const c_char) -> String {
    // SAFETY: the caller guarantees a zero-terminated text.
    unsafe { CStr::from_ptr(text) }.to_string_lossy().into_owned()
}

/// `DCM_g_identify`: each geometry is a point.
unsafe extern "C" fn g_identify(_: *mut c_void) -> ffi::DCM_g_type {
    ffi::DCM_g_type::DCM_POINT
}

/// `DCM_point_point`: the point 1 is at (0, 0), and each other point is at (3, 4).
unsafe extern "C" fn point_point(values: *mut f64, g: *mut c_void) {
    let point = if id(g) == 1 { [0.0, 0.0] } else { [3.0, 4.0] };
    // SAFETY: the library gives room for two values.
    unsafe { values.copy_from_nonoverlapping(point.as_ptr(), 2) };
}

/// `DCM_dimension_type`: each dimension is a distance.
unsafe extern "C" fn dimension_type(_: *mut c_void) -> ffi::DCM_d_type {
    ffi::DCM_d_type::DCM_DISTANCE
}

/// `DCM_dimension_value`: each distance is 10.
unsafe extern "C" fn dimension_value(_: *mut c_void) -> f64 {
    10.0
}

/// `DCM_dimension_point`: no help point.
unsafe extern "C" fn dimension_point(_: *mut f64, _: *mut c_void, _: *mut c_void) -> c_longlong {
    0
}

/// `DCM_transform`: record the geometry and the value of `DCM_application_pointer` during the call.
unsafe extern "C" fn transform(_: *mut f64, g: *mut c_void) {
    let global = DCM_application_pointer.load(Ordering::Relaxed);
    record(format!("transform {} global {}", id(g), id(global)));
}

/// `DCM_erased_node`: record the node type, the node pointer, and the application pointer.
unsafe extern "C" fn erased_node(kind: ffi::DCM_node_type, node: *mut c_void, pointer: *mut c_void) {
    record(format!("erased {} {:#x} {}", kind.0, node.addr(), id(pointer)));
}

/// `DCM_integration_debug_message`: record the system pointer, the type, and the two texts.
unsafe extern "C" fn integration_debug_message(
    ds: *mut c_void,
    kind: ffi::DCM_debug_message_type,
    text1: *const c_char,
    text2: *const c_char,
) {
    // SAFETY: the library gives zero-terminated texts.
    let (text1, text2) = unsafe { (text(text1), text(text2)) };
    record(format!("message {} {} {text1} / {text2}", id(ds), kind.0));
}

/// `DCM_debug_message`: record the type and the two texts.
unsafe extern "C" fn debug_message(kind: ffi::DCM_debug_message_type, text1: *const c_char, text2: *const c_char) {
    // SAFETY: the library gives zero-terminated texts.
    let (text1, text2) = unsafe { (text(text1), text(text2)) };
    record(format!("debug {} {text1} / {text2}", kind.0));
}

/// `DCM_abort_dcm`: record the system pointer, and do not stop.
unsafe extern "C" fn abort_dcm(ds: *mut c_void) -> c_longlong {
    record(format!("abort_dcm {:#x}", ds.addr()));
    0
}

/// `DCM_abort`: record the call, and do not stop.
unsafe extern "C" fn abort() -> c_int {
    record("abort".to_owned());
    0
}

/// Return the table of the geometry and dimension callbacks, the transform, and the erase.
fn base_table() -> ffi::DCM_frustum_functions {
    ffi::DCM_frustum_functions {
        g_identify: Some(g_identify),
        point_point: Some(point_point),
        dimension_type: Some(dimension_type),
        dimension_value: Some(dimension_value),
        dimension_point: Some(dimension_point),
        transform: Some(transform),
        erased_node: Some(erased_node),
        ..ffi::DCM_frustum_functions::default()
    }
}

/// Add the points 1 and 2 and the distance 3 to `ds`, fix the point 1, and solve. Return the three node pointers.
///
/// # Safety
///
/// `ds` must be a live system of the C interface with the callbacks of [`base_table`].
unsafe fn two_points(ds: *mut ffi::dimension_system) -> [*mut c_void; 3] {
    // SAFETY: the caller guarantees a live system. Each node pointer comes from this system.
    unsafe {
        let g1 = DCM_add_g(ds, app(1));
        let g2 = DCM_add_g(ds, app(2));
        let d = DCM_add_d(ds, app(3), g1, g2);
        assert!(!g1.is_null() && !g2.is_null() && !d.is_null());
        DCM_fix(ds, g1);
        DCM_re_evaluate(ds, 1);
        [g1.cast(), g2.cast(), d.cast()]
    }
}

#[test]
fn the_callbacks_get_the_pointers_of_the_application() {
    let _serial = SERIAL.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    take_log();
    let ds = DCM_dimension_system1(app(0));
    // The constructor writes the application pointer, and it does not write the previous value again.
    assert_eq!(DCM_application_pointer.load(Ordering::Relaxed), app(0));
    let before = app(99);
    DCM_application_pointer.store(before, Ordering::Relaxed);
    let mut table = base_table();
    // SAFETY: `ds` is live, the table has 976 bytes, and each function has the signature of its field.
    let [g1, g2, d] = unsafe {
        assert_eq!(DCM_register_frustum_functions(ds, &raw mut table), 1);
        two_points(ds)
    };
    // Each call writes the previous value again at its end.
    assert_eq!(DCM_application_pointer.load(Ordering::Relaxed), before);
    assert_eq!(take_log(), ["transform 2 global 0"]);
    // SAFETY: `ds` is live, and the test does not use it after the call.
    unsafe { DCM_delete_dimension_system(ds) };
    assert_eq!(DCM_application_pointer.load(Ordering::Relaxed), before);
    // The delete erases the d node, then the points in the reverse order of the add, with the pointers of the add.
    assert_eq!(
        take_log(),
        [
            format!("erased 1 {:#x} 3", d.addr()),
            format!("erased 0 {:#x} 2", g2.addr()),
            format!("erased 0 {:#x} 1", g1.addr()),
        ]
    );
}

#[test]
fn the_accessors_give_and_change_the_pointers_of_the_application() {
    let _serial = SERIAL.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    let ds = DCM_dimension_system1(app(0));
    let mut table = base_table();
    // SAFETY: `ds` is live, the table has 976 bytes, and each function has the signature of its field. Each node
    // pointer comes from this system, and the test changes each pointer back before the delete.
    unsafe {
        assert_eq!(DCM_register_frustum_functions(ds, &raw mut table), 1);
        let [g1, g2, d] = two_points(ds);
        take_log();
        assert_eq!(DCM_application_g_pointer(ds, g1.cast()), app(1));
        assert_eq!(DCM_application_v_pointer(ds, g2.cast()), app(2));
        assert_eq!(DCM_application_d_pointer(ds, d.cast()), app(3));
        DCM_change_g_pointer(ds, g2.cast(), app(7));
        DCM_change_d_pointer(ds, core::ptr::null_mut(), app(8));
        assert_eq!(DCM_application_g_pointer(ds, g2.cast()), app(7));
        DCM_change_g_pointer(ds, g2.cast(), app(2));
        assert_eq!(DCM_application_g_pointer(ds, g2.cast()), app(2));
        let system = DCM_last_evaluation_type(ds).0;
        assert_eq!(system, EvaluationType::FullEval as i32);
        assert_eq!(DCM_last_evaluation_type_g(ds, core::ptr::null_mut()).0, system);
        assert_eq!(DCM_last_evaluation_type_d(ds, d.cast()).0, system);
        assert_eq!(DCM_last_evaluation_type_g(ds, g2.cast()).0, system);
        assert!(take_log().is_empty());
        DCM_delete_dimension_system(ds);
    }
    assert_eq!(take_log().len(), 3);
}

#[test]
fn the_version_queries_give_78_3_0_and_the_option_queries_give_the_values() {
    let _serial = SERIAL.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    let ds = DCM_dimension_system1(app(0));
    let version = |major, minor, patch| ffi::DCM_version_info { major, minor, patch };
    // SAFETY: `ds` is live. Each pointer points to writable memory of the size that the function writes.
    unsafe {
        let mut info = version(-1, -1, -1);
        DCM_get_version(ds, &raw mut info);
        assert_eq!((info.major, info.minor, info.patch), (78, 3, 0));
        assert_eq!(DCM_get_behaviour_version(ds, core::ptr::null_mut()).0, 2);
        assert_eq!(DCM_set_behaviour_version(ds, version(78, 3, 999)).0, 0);
        assert_eq!(DCM_set_behaviour_version(ds, version(78, 3, 1)).0, 1);
        let mut all = [version(-1, -1, -1); 2];
        assert_eq!(DCM_get_all_behaviour_versions(ds, 0, all.as_mut_ptr()), 1);
        assert_eq!(all[0].major, -1);
        assert_eq!(DCM_get_all_behaviour_versions(ds, -3, all.as_mut_ptr()), 1);
        assert_eq!((all[0].major, all[1].major), (78, -1));
        let mut value = 0;
        assert_eq!(DCM_option_default(ds, 10060, &raw mut value).0, 1);
        assert_eq!(value, 420);
        assert_eq!(DCM_option_state(ds, 12345, &raw mut value).0, 2);
        assert_eq!(value, -1);
        DCM_delete_dimension_system(ds);
    }
}

#[test]
fn the_erase_gives_the_pointers_of_the_add_and_a_null_node_does_nothing() {
    let _serial = SERIAL.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    let ds = DCM_dimension_system1(app(0));
    let mut table = base_table();
    // SAFETY: `ds` is live, the table has 976 bytes, and each function has the signature of its field. Each node
    // pointer comes from this system, and the test does not use a pointer after its erase.
    let [g1, g2, d] = unsafe {
        assert_eq!(DCM_register_frustum_functions(ds, &raw mut table), 1);
        let nodes = two_points(ds);
        take_log();
        DCM_erase_g(ds, core::ptr::null_mut());
        DCM_erase_d(ds, core::ptr::null_mut());
        assert!(take_log().is_empty());
        DCM_erase_d(ds, nodes[2].cast());
        nodes
    };
    assert_eq!(take_log(), [format!("erased 1 {:#x} 3", d.addr())]);
    // SAFETY: `g2` is a live g node of `ds`, and the test does not use it after the erase.
    unsafe { DCM_erase_g(ds, g2.cast()) };
    assert_eq!(take_log(), [format!("erased 0 {:#x} 2", g2.addr())]);
    // SAFETY: `ds` is live, and the test does not use it after the call.
    unsafe { DCM_delete_dimension_system(ds) };
    assert_eq!(take_log(), [format!("erased 0 {:#x} 1", g1.addr())]);
}

#[test]
fn a_null_application_pointer_gives_the_address_of_the_system() {
    let _serial = SERIAL.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    take_log();
    let ds = DCM_dimension_system1(std::ptr::null_mut());
    assert_eq!(DCM_application_pointer.load(Ordering::Relaxed), ds.cast::<c_void>());
    let mut table = ffi::DCM_frustum_functions {
        abort_dcm: Some(abort_dcm),
        ..base_table()
    };
    // SAFETY: `ds` is live, the table has 976 bytes, and each function has the signature of its field.
    unsafe {
        DCM_register_frustum_functions(ds, &raw mut table);
        DCM_set_option(ds, DcmOption::AbortOn.into());
        two_points(ds);
        DCM_delete_dimension_system(ds);
    }
    let log = take_log();
    let expected = format!("abort_dcm {:#x}", ds.addr());
    assert!(log.contains(&expected), "{log:?}");
}

#[test]
fn the_registration_sends_the_messages_of_the_original() {
    let _serial = SERIAL.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    take_log();
    // A NaN resolution gives the fallback resolutions, and the registration tells the application.
    let ds = DCM_dimension_system3(f64::NAN, 1.0, app(0));
    let mut table = ffi::DCM_frustum_functions {
        abort_dcm: Some(abort_dcm),
        abort: Some(abort),
        integration_debug_message: Some(integration_debug_message),
        debug_message: Some(debug_message),
        ..base_table()
    };
    // SAFETY: `ds` is live, the table has 976 bytes, and each function has the signature of its field.
    unsafe {
        assert_eq!(DCM_register_frustum_functions(ds, &raw mut table), 1);
        DCM_delete_dimension_system(ds);
    }
    let log = take_log();
    assert_eq!(
        log[..3],
        [
            "message 0 1 equivalent functions registered / abort_dcm hides deprecated function abort",
            "message 0 1 equivalent functions registered / integration_debug_message hides deprecated function \
             debug_message",
            "message 0 2 invalid resolutions / Using default resolutions res_linear = 1e-08, size = 1000",
        ]
    );
}

#[test]
fn abort_dcm_with_no_function_calls_the_deprecated_abort() {
    let _serial = SERIAL.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    take_log();
    let ds = DCM_dimension_system1(app(0));
    let mut table = ffi::DCM_frustum_functions {
        abort: Some(abort),
        debug_message: Some(debug_message),
        ..base_table()
    };
    // SAFETY: `ds` is live, the table has 976 bytes, and each function has the signature of its field.
    unsafe {
        DCM_register_frustum_functions(ds, &raw mut table);
        DCM_set_option(ds, DcmOption::AbortOn.into());
        two_points(ds);
        DCM_delete_dimension_system(ds);
    }
    let log = take_log();
    assert!(log.iter().any(|line| line == "abort"), "{log:?}");
    assert!(!log.iter().any(|line| line.starts_with("abort_dcm")), "{log:?}");
    // With only `debug_message`, no registration message goes to the application.
    assert!(!log.iter().any(|line| line.starts_with("debug")), "{log:?}");
}

#[test]
fn the_balance_after_a_solve_gives_the_counts_with_no_callback() {
    let _serial = SERIAL.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    let ds = DCM_dimension_system1(app(0));
    let mut table = base_table();
    let mut counts: [c_int; 3] = [-1; 3];
    let [n1, n2, n3] = counts.each_mut().map(std::ptr::from_mut);
    // SAFETY: `ds` is live, the table has 976 bytes, and each function has the signature of its field. Each count
    // pointer points to one writable `int`.
    let result = unsafe {
        DCM_register_frustum_functions(ds, &raw mut table);
        two_points(ds);
        take_log();
        DCM_constraint_balance(ds, n1, n2, n3)
    };
    assert_eq!(result, ConstraintBalanceResult::Succeeded.into());
    // The free point has 2 freedoms, and the distance has 1 row. The fixed point counts no freedom.
    assert_eq!(&counts[..2], &[2, 1]);
    assert!(take_log().is_empty());
    // SAFETY: `ds` is live, and the test does not use it after the call.
    unsafe { DCM_delete_dimension_system(ds) };
    take_log();
}
