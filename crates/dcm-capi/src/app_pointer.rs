//! The rules of the original library for the global application pointer.
//!
//! The Linux build exports the variable `DCM_application_pointer`. The library writes it at two
//! times:
//!
//! - A constructor of `dimension_system` writes the application pointer of the new system, or the
//!   address of the system if that pointer is null. The constructor does not write the previous
//!   value again (0x39c5a0 and 0x39c640).
//! - Each method wrapper in `dim_sys.cpp` writes the application pointer of its system at the
//!   start, and the previous value at the end. The class `DCM2_app_ptr_handler` does this work
//!   (constructor at 0x697fe0, destructor at 0x698000).
//!
//! The frustum callbacks `DCM_abort` and `DCM_debug_message` have no application pointer
//! argument. Interpretation: the application reads this variable in these callbacks to find
//! its system.
//!
//! The original writes the variable without a lock. Thus two threads that use two systems at the
//! same time can read the value of the other system. This module keeps that behaviour.

use core::ffi::c_void;
use core::sync::atomic::Ordering;

use dcm_types::ffi;

use crate::globals::DCM_application_pointer;

/// Return the value that a constructor writes into `DCM_application_pointer`.
///
/// The constructors at 0x39c5a0 and 0x39c640 use the application pointer. If it is null, they use
/// the address of the new `dimension_system` object. The manager keeps the same value as the
/// application pointer of the system (`DCM2_manager_globals` offset 80, written at 0x5a6ba0).
#[must_use]
pub fn construction_value(app: *mut c_void, system: *mut ffi::dimension_system) -> *mut c_void {
    if app.is_null() { system.cast() } else { app }
}

/// A scope that sets `DCM_application_pointer` and sets the previous value again when it ends.
///
/// This type does the work of `DCM2_app_ptr_handler`. Each C function of a system must keep one
/// scope for the full call, also for the frustum callbacks during the call.
#[must_use = "the previous value comes back when the scope ends"]
#[derive(Debug)]
pub struct ApplicationPointerScope {
    previous: *mut c_void,
}

impl ApplicationPointerScope {
    /// Write `app` into `DCM_application_pointer` and keep the previous value.
    pub fn enter(app: *mut c_void) -> Self {
        let previous = DCM_application_pointer.swap(app, Ordering::Relaxed);
        Self { previous }
    }
}

impl Drop for ApplicationPointerScope {
    /// Write the previous value into `DCM_application_pointer` again.
    fn drop(&mut self) {
        DCM_application_pointer.store(self.previous, Ordering::Relaxed);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn null_application_pointer_gives_the_system_address() {
        // The test compares addresses only. It does not read the system.
        let address = core::ptr::NonNull::<ffi::dimension_system>::dangling().as_ptr();
        let mut app = 7_u8;
        let app: *mut c_void = (&raw mut app).cast();
        assert_eq!(construction_value(core::ptr::null_mut(), address), address.cast());
        assert_eq!(construction_value(app, address), app);
    }

    #[test]
    fn scopes_set_the_previous_value_again() {
        let mut first = 1_u8;
        let mut second = 2_u8;
        let first: *mut c_void = (&raw mut first).cast();
        let second: *mut c_void = (&raw mut second).cast();
        let before = DCM_application_pointer.load(Ordering::Relaxed);
        {
            let _outer = ApplicationPointerScope::enter(first);
            {
                let _inner = ApplicationPointerScope::enter(second);
                assert_eq!(DCM_application_pointer.load(Ordering::Relaxed), second);
            }
            assert_eq!(DCM_application_pointer.load(Ordering::Relaxed), first);
        }
        assert_eq!(DCM_application_pointer.load(Ordering::Relaxed), before);
    }
}
