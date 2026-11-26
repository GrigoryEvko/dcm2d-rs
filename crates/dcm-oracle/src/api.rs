//! The table of the C functions that the scenario runner calls.
//!
//! The original library and the C library of this project (`libdcm_capi.so`) export the same names.
//! Thus [`DcmApi::load`] works for the two libraries, and the runner gets the library only through
//! this table. The signatures agree with `crates/dcm-capi/src/generated/stubs.rs`.

use std::ffi::{c_int, c_void};

use dcm_types::ffi;

use crate::loader::{Error, Library};

/// Define [`DcmApi`] and its loader from a list of fields, C names, and signatures.
macro_rules! api_table {
    ($($(#[$doc:meta])* $field:ident = $name:literal: fn($($arg:ty),*) $(-> $ret:ty)?;)*) => {
        /// The C functions of one library, found by name with `dlsym`.
        #[derive(Clone, Copy, Debug)]
        pub struct DcmApi {
            $($(#[$doc])* pub $field: unsafe extern "C" fn($($arg),*) $(-> $ret)?,)*
        }

        impl DcmApi {
            /// Find each function of the table in `library`.
            ///
            /// # Errors
            ///
            /// If the library does not export one of the functions.
            pub fn load(library: &Library) -> Result<Self, Error> {
                Ok(Self {
                    $($field: {
                        let address = library.symbol($name)?;
                        // SAFETY: the library exports the function with this C name. The signature is
                        // the signature of the original (spec/capi.json, and the stubs of dcm-capi).
                        unsafe {
                            std::mem::transmute::<*mut c_void, unsafe extern "C" fn($($arg),*) $(-> $ret)?>(
                                address.as_ptr(),
                            )
                        }
                    },)*
                })
            }
        }
    };
}

api_table! {
    /// `DCM_dimension_system1(app_ptr)`: a new system with the default resolutions
    dimension_system1 = c"DCM_dimension_system1": fn(*mut c_void) -> *mut ffi::dimension_system;
    /// `DCM_dimension_system3(linear, size, app_ptr)`: a new system with two resolution values
    dimension_system3 = c"DCM_dimension_system3": fn(f64, f64, *mut c_void) -> *mut ffi::dimension_system;
    /// `DCM_delete_dimension_system(ds)`
    delete_dimension_system = c"DCM_delete_dimension_system": fn(*mut ffi::dimension_system);
    /// `DCM_register_frustum_functions(ds, table)`: the library copies the 976 bytes of the table
    register_frustum_functions = c"DCM_register_frustum_functions":
        fn(*mut ffi::dimension_system, *mut ffi::DCM_frustum_functions) -> c_int;
    /// `DCM_add_g(ds, app_ptr)`
    add_g = c"DCM_add_g": fn(*mut ffi::dimension_system, *mut c_void) -> *mut ffi::g_node;
    /// `DCM_add_d(ds, app_ptr, g1, g2)`
    add_d = c"DCM_add_d":
        fn(*mut ffi::dimension_system, *mut c_void, *mut ffi::g_node, *mut ffi::g_node) -> *mut ffi::d_node;
    /// `DCM_add_d3(ds, app_ptr, g1, g2, g3)`
    add_d3 = c"DCM_add_d3": fn(
        *mut ffi::dimension_system,
        *mut c_void,
        *mut ffi::g_node,
        *mut ffi::g_node,
        *mut ffi::g_node
    ) -> *mut ffi::d_node;
    /// `DCM_add_d4(ds, app_ptr, g1, g2, g3, g4)`
    add_d4 = c"DCM_add_d4": fn(
        *mut ffi::dimension_system,
        *mut c_void,
        *mut ffi::g_node,
        *mut ffi::g_node,
        *mut ffi::g_node,
        *mut ffi::g_node
    ) -> *mut ffi::d_node;
    /// `DCM_add_r(ds, app_ptr, g)`
    add_r = c"DCM_add_r": fn(*mut ffi::dimension_system, *mut c_void, *mut ffi::g_node) -> *mut ffi::r_node;
    /// `DCM_fix(ds, g)`
    fix = c"DCM_fix": fn(*mut ffi::dimension_system, *mut ffi::g_node);
    /// `DCM_erase_g(ds, g)`
    erase_g = c"DCM_erase_g": fn(*mut ffi::dimension_system, *mut ffi::g_node);
    /// `DCM_erase_d(ds, d)`
    erase_d = c"DCM_erase_d": fn(*mut ffi::dimension_system, *mut ffi::d_node);
    /// `DCM_erase_r(ds, r)`
    erase_r = c"DCM_erase_r": fn(*mut ffi::dimension_system, *mut ffi::r_node);
    /// `DCM_set_option(ds, option)`
    set_option = c"DCM_set_option": fn(*mut ffi::dimension_system, ffi::DCM_option);
    /// `DCM_set_option2(ds, key, value)`
    set_option2 = c"DCM_set_option2": fn(*mut ffi::dimension_system, c_int, c_int) -> ffi::DCM_set_option_return;
    /// `DCM_evaluate(ds)`
    evaluate = c"DCM_evaluate": fn(*mut ffi::dimension_system) -> ffi::DCM_evaluation_type;
    /// `DCM_re_evaluate(ds, flag)`: the flag selects the computation of the statuses (notes, section 26.1)
    re_evaluate = c"DCM_re_evaluate": fn(*mut ffi::dimension_system, c_int) -> ffi::DCM_evaluation_type;
    /// `DCM_reset(ds, n)`
    reset = c"DCM_reset": fn(*mut ffi::dimension_system, c_int);
    /// `DCM_undo_evaluation(ds, mode)`
    undo_evaluation = c"DCM_undo_evaluation": fn(*mut ffi::dimension_system, ffi::DCM_undo_mode);
    /// `DCM_dynamic_evaluateg(ds, n, g_nodes, matrices, values, transformations, result, option, mode)`
    dynamic_evaluate = c"DCM_dynamic_evaluateg": fn(
        *mut ffi::dimension_system,
        c_int,
        *mut *mut ffi::g_node,
        *mut *mut [f64; 3],
        *mut f64,
        *mut ffi::DCM_dragging_transformation,
        *mut ffi::DCM_dragging_result,
        ffi::DCM_dragging_option,
        ffi::DCM_solving_mode
    ) -> ffi::DCM_evaluation_type;
    /// `DCM_status_g(ds, g)`
    status_g = c"DCM_status_g": fn(*mut ffi::dimension_system, *mut ffi::g_node) -> ffi::g_node_status;
    /// `DCM_status_d(ds, d)`
    status_d = c"DCM_status_d": fn(*mut ffi::dimension_system, *mut ffi::d_node) -> ffi::d_node_status;
    /// `DCM_status_r(ds, r)`
    status_r = c"DCM_status_r": fn(*mut ffi::dimension_system, *mut ffi::r_node) -> ffi::d_node_status;
    /// `DCM_constraint_balance(ds, &n1, &n2, &n3)`: the freedoms, the constraints, and the rigid freedoms
    constraint_balance = c"DCM_constraint_balance": fn(
        *mut ffi::dimension_system,
        *mut c_int,
        *mut c_int,
        *mut c_int
    ) -> ffi::DCM_constraint_balance_result;
}
