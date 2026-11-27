//! The C function of the constraint balance: `DCM_constraint_balance`.

use core::ffi::c_int;

use dcm_core::journal;
use dcm_core::system::System;
use dcm_types::enums::ConstraintBalanceResult;
use dcm_types::ffi;

use crate::fatal;
use crate::frustum::CApp;
use crate::system::with_system;

/// `DCM_constraint_balance(ds, &n1, &n2, &n3)` (0x39ade0): `dimension_system::constraint_balance` (0x3aafc0) calls
/// `DCM2_idim_sys_manager::constraint_balance` (0x69b830). Refer to `System::constraint_balance` of the core. O(n) in
/// the nodes after a solve.
///
/// The function writes the freedoms into `n1`, the constraints into `n2`, and the rigid freedoms into `n3`. The
/// manager writes 0 into the three counts before its first step, and an abort gives these counts with the result
/// `DCM_CONSBAL_SUCCEEDED`. Thus a failed system gives the same counts and result. The manager writes the counts with
/// no null test, thus a null pointer stops the process.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `n1`, `n2`, and `n3` must each point to one writable `int`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_constraint_balance(
    ds: *mut ffi::dimension_system,
    n1: *mut c_int,
    n2: *mut c_int,
    n3: *mut c_int,
) -> ffi::DCM_constraint_balance_result {
    const NAME: &str = "DCM_constraint_balance";
    let addresses = [n1.addr(), n2.addr(), n3.addr()];
    // SAFETY: the caller guarantees that each pointer that is not null points to one writable `int`.
    let outputs = unsafe { [n1.as_mut(), n2.as_mut(), n3.as_mut()] };
    let [Some(n1), Some(n2), Some(n3)] = outputs else {
        fatal(NAME, "a count pointer is null, and the original writes it with no test");
    };
    (*n1, *n2, *n3) = (0, 0, 0);
    let work = |system: &mut System<CApp>| {
        let (result, [freedoms, constraints, rigid]) = system.constraint_balance();
        (*n1, *n2, *n3) = (freedoms, constraints, rigid);
        (
            ffi::DCM_constraint_balance_result::from(result).0,
            [freedoms, constraints, rigid],
        )
    };
    let journalled =
        |s: &mut System<CApp>| ffi::DCM_constraint_balance_result(journal::constraint_balance(s, addresses, work).0);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, ConstraintBalanceResult::Succeeded.into(), journalled) }
}
