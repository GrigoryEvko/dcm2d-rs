//! The drop-in `libdcu2d.so`: the C++ methods of `dimension_system` that COMSOL 6.4 imports, more methods for the test
//! oracle (refer to [`methods`]), and the `DCM_*` functions of `dcm-capi`.
//!
//! # The object
//!
//! The C++ class `dimension_system` of the original has 8 bytes, no virtual table, and one field: the pointer to its
//! manager. The constructor (0x39c5a0) writes only that pointer, and the C wrappers allocate 8 bytes with
//! `operator new(8)` (0x39a5f0) and free them with `operator delete(p, 8)` (0x39a650). This library keeps the same
//! layout: the 8 bytes hold a pointer to the inner system of `dcm-capi` (refer to `dcm_capi::system::Object`). Thus a
//! C++ method and a C function can use the same object.
//!
//! COMSOL allocates the object itself. In `libcsbasiccghandler.so`, `BasicCGHandler::BasicCGHandler()` calls
//! `operator new(8)` at 0x3e566 and the constructor C1 at 0x3e576 with its own `this` as the application pointer and
//! null memory functions. A `std::shared_ptr` keeps the object. Its dispose function at 0x48600 calls the destructor D1
//! at 0x4860d and then `operator delete(void *)` at 0x48616. Thus the constructor and the destructor of this library
//! must not allocate or free the 8 bytes. COMSOL imports no other symbol of `libdcu2d.so`, thus no inline code of
//! COMSOL reads the field.
//!
//! # The symbols
//!
//! The calling convention of a C++ method that is not virtual is the C convention with `this` as the first argument.
//! Thus each method in [`methods`] is a C function with `export_name` set to the mangled name. A method with the same
//! arguments as its C wrapper calls that C function of `dcm-capi` with `this` as the system. The constructors, the
//! destructor, `evaluate`, and `re_evaluate` have their own path, because their C wrappers allocate the object or set
//! arguments to constant values. Each of the 50 COMSOL imports has an implementation: no method is a stub.
//!
//! A `cdylib` exports the `#[no_mangle]` functions of a dependency that it links. Thus this library also exports each
//! `DCM_*` function, the variable `DCM_application_pointer`, and the backdoor `DCM2_set_all_numerical` of `dcm-capi`,
//! as the original does.
//!
//! [`backdoors`] exports the backdoors `DCM2_*` of the original that have a port, and [`statuses`] the backdoors of the
//! solve statuses and of the transformation achieved signature. The crate test `exports.rs` gives the
//! C++ functions of the original that this library does not export yet, in `tests/not_exported.txt`.
//!
//! The original has no `SONAME` and no symbol versions, and this library has none too. The application finds it by the
//! file name `libdcu2d.so`.
//!
//! # Failures
//!
//! No panic goes through a C++ frame. The C functions of `dcm-capi` catch the panics of the core (refer to
//! `dcm_capi::system::with_system`). This library stops the process with a message on the standard error stream when
//! a method gets an argument that the port cannot use.

pub mod backdoors;
pub mod classes;
pub mod methods;
pub mod search;
pub mod statuses;

/// Write the name of a method and the cause of a stop, and stop the process.
#[cold]
#[inline(never)]
pub(crate) fn fatal(method: &str, cause: &str) -> ! {
    eprintln!("dcm-cpp: {method}: {cause}. The process stops.");
    std::process::abort()
}
