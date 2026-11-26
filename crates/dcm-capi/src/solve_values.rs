//! The `DCM_value` calls of a residual callback during a solve.
//!
//! The residual callback of COMSOL (`CGVarParLinEquation::equation_residual`) calls `DCM_value` on the system that
//! makes the callback (notes section 47.7). At that point the system is in a call (`DCM_re_evaluate`), thus
//! [`crate::system::with_system`] cannot give it to a second call: the core holds the system as `&mut`.
//!
//! The core gives the residual callback a reader of the values (`VariableValues`). `with_values` keeps that reader and
//! the application of the system on a stack of this thread during the C call. `DCM_value` first asks
//! `value_in_callback`: if a residual callback of the same system runs, the reader gives the value with no access to
//! the system. The reader holds only shared references, and the core does not change the system during the callback.

use core::cell::RefCell;
use core::ffi::c_void;

use dcm_core::system::delete::v_handle;
use dcm_frustum::app::VariableValues;
use dcm_types::handles::AnyNode;

use crate::frustum::CApp;
use crate::handles::NodeId;

/// The reader of one residual callback.
#[derive(Clone, Copy)]
struct Reader {
    /// The application of the system that makes the callback
    app: *const CApp,
    /// The values of the core. The lifetime is removed: [`with_values`] removes the reader before the values end.
    values: *const (dyn VariableValues + 'static),
}

thread_local! {
    /// The readers of the residual callbacks that run on this thread, the innermost last.
    static READERS: RefCell<Vec<Reader>> = const { RefCell::new(Vec::new()) };
}

/// Remove the innermost reader at the end of [`with_values`], also when the callback stops with a panic.
struct PopGuard;

impl Drop for PopGuard {
    fn drop(&mut self) {
        READERS.with_borrow_mut(|readers| readers.pop());
    }
}

/// Run the C call `call` of a residual callback of the application `app`, with `values` as the reader of `DCM_value`.
/// O(1).
pub(crate) fn with_values<R>(app: &CApp, values: &dyn VariableValues, call: impl FnOnce() -> R) -> R {
    let values: *const (dyn VariableValues + '_) = values;
    // SAFETY: the change of the lifetime only changes the type. The guard removes the reader before this function
    // returns, thus no read uses the pointer after the end of `values`.
    let values: *const (dyn VariableValues + 'static) = unsafe { core::mem::transmute(values) };
    READERS.with_borrow_mut(|readers| readers.push(Reader { app, values }));
    let _guard = PopGuard;
    call()
}

/// Return the value of the variable `vn` if a residual callback of the system with the application `app` runs on this
/// thread, else `None`. A pointer that is not a variable of the system also gives `None`. O(r) in the active
/// readers.
pub(crate) fn value_in_callback(app: *const CApp, vn: *mut c_void) -> Option<f64> {
    let reader = READERS.with_borrow(|readers| readers.iter().rev().find(|reader| reader.app == app).copied())?;
    // SAFETY: the reader is on the stack, thus its callback runs, and the two shared references of `with_values` are
    // live. The core does not change the system during the callback.
    let (app, values) = unsafe { (&*reader.app, &*reader.values) };
    let found = app.handles().find(vn);
    let Some(NodeId::V(v)) = found else {
        return None;
    };
    match v_handle(v) {
        AnyNode::V(handle) => values.value(handle),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use dcm_types::handles::VNode;

    struct Two;
    impl VariableValues for Two {
        fn value(&self, v: VNode) -> Option<f64> {
            Some(f64::from(v.index()) * 2.0)
        }
    }

    #[test]
    fn a_reader_is_live_only_during_its_call_and_only_for_its_application() {
        let app = CApp::default();
        let other = CApp::default();
        let v = dcm_core::model::arena::Arena::<dcm_core::system::nodes::GNode>::new().next_id();
        let pointer = app.pointer(NodeId::V(v));
        assert_eq!(value_in_callback(&raw const app, pointer), None);
        let inside = with_values(&app, &Two, || {
            (
                value_in_callback(&raw const app, pointer),
                value_in_callback(&raw const other, pointer),
                value_in_callback(&raw const app, core::ptr::null_mut()),
            )
        });
        assert_eq!(inside, (Some(2.0), None, None));
        assert_eq!(value_in_callback(&raw const app, pointer), None);
    }

    #[test]
    fn the_address_of_the_application_is_null_only_for_a_null_system() {
        // SAFETY: a null system is permitted.
        assert!(unsafe { crate::system::app_address(core::ptr::null_mut()) }.is_null());
        let ds = crate::system::DCM_dimension_system1(core::ptr::null_mut());
        // SAFETY: `ds` is a live system of this library until the delete.
        let app = unsafe { crate::system::app_address(ds) };
        assert!(!app.is_null());
        // With no reader on the stack, `DCM_value` of the system takes its usual path.
        assert_eq!(value_in_callback(app, core::ptr::null_mut()), None);
        // SAFETY: `ds` is live, and the test does not use it after the delete.
        unsafe { crate::system::DCM_delete_dimension_system(ds) };
    }
}
