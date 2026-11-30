//! The table of the C functions that the scenario runner calls.
//!
//! The original library and the C library of this project (`libdcm_capi.so`) export the same names.
//! Thus [`DcmApi::load`] works for the two libraries, and the runner gets the library only through
//! this table. The signatures agree with `crates/dcm-capi/src/generated/stubs.rs`.

use std::ffi::{c_char, c_int, c_void};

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
    /// `DCM_add_v(ds, app_ptr)`: a free variable
    add_v = c"DCM_add_v": fn(*mut ffi::dimension_system, *mut c_void) -> *mut ffi::v_node;
    /// `DCM_add_vd(ds, app_ptr, d)`: the variable of a dimension on two geometries
    add_vd = c"DCM_add_vd": fn(*mut ffi::dimension_system, *mut c_void, *mut ffi::d_node) -> *mut ffi::v_node;
    /// `DCM_add_vr(ds, app_ptr, r)`: the variable of a dimension on one geometry
    add_vr = c"DCM_add_vr": fn(*mut ffi::dimension_system, *mut c_void, *mut ffi::r_node) -> *mut ffi::v_node;
    /// `DCM_add_e(ds, app_ptr)`: an equation
    add_e = c"DCM_add_e": fn(*mut ffi::dimension_system, *mut c_void) -> *mut ffi::e_node;
    /// `DCM_add_v_to_e(ds, coefficient_ptr, e, v)`
    add_v_to_e = c"DCM_add_v_to_e":
        fn(*mut ffi::dimension_system, *mut c_void, *mut ffi::e_node, *mut ffi::v_node) -> c_int;
    /// `DCM_add_g_to_e(ds, coefficient_ptr, e, g)`
    add_g_to_e = c"DCM_add_g_to_e":
        fn(*mut ffi::dimension_system, *mut c_void, *mut ffi::e_node, *mut ffi::g_node) -> c_int;
    /// `DCM_add_p_to_e(ds, coefficient_ptr, e, p)`
    add_p_to_e = c"DCM_add_p_to_e":
        fn(*mut ffi::dimension_system, *mut c_void, *mut ffi::e_node, *mut ffi::p_node) -> c_int;
    /// `DCM_parameter_node(ds, app_ptr, g, d)`
    parameter_node = c"DCM_parameter_node":
        fn(*mut ffi::dimension_system, *mut c_void, *mut ffi::g_node, *mut ffi::d_node) -> *mut ffi::p_node;
    /// `DCM_parameter_node_at_end(ds, app_ptr, d, end)`
    parameter_node_at_end = c"DCM_parameter_node_at_end": fn(
        *mut ffi::dimension_system,
        *mut c_void,
        *mut ffi::d_node,
        ffi::DCM_constraint_end
    ) -> *mut ffi::p_node;
    /// `DCM_fix_p(ds, p)`
    fix_p = c"DCM_fix_p": fn(*mut ffi::dimension_system, *mut ffi::p_node);
    /// `DCM_erase_v(ds, v)`
    erase_v = c"DCM_erase_v": fn(*mut ffi::dimension_system, *mut ffi::v_node);
    /// `DCM_erase_e(ds, e)`
    erase_e = c"DCM_erase_e": fn(*mut ffi::dimension_system, *mut ffi::e_node);
    /// `DCM_erase_p(ds, p)`
    erase_p = c"DCM_erase_p": fn(*mut ffi::dimension_system, *mut ffi::p_node);
    /// `DCM_status_v(ds, v)`
    status_v = c"DCM_status_v": fn(*mut ffi::dimension_system, *mut ffi::v_node) -> ffi::g_node_status;
    /// `DCM_status_e(ds, e)`
    status_e = c"DCM_status_e": fn(*mut ffi::dimension_system, *mut ffi::e_node) -> ffi::d_node_status;
    /// `DCM_status_p(ds, p)`
    status_p = c"DCM_status_p": fn(*mut ffi::dimension_system, *mut ffi::p_node) -> ffi::g_node_status;
    /// `DCM_value(ds, v)`: the value of a variable
    value = c"DCM_value": fn(*mut ffi::dimension_system, *mut ffi::v_node) -> f64;
    /// `DCM_add_pattern(ds, app_ptr, g)`: a linear or a circular pattern of the reference `g`
    add_pattern = c"DCM_add_pattern": fn(*mut ffi::dimension_system, *mut c_void, *mut ffi::g_node) -> *mut ffi::g_node;
    /// `DCM_add_pattern_2d(ds, app_ptr, g1, g2)`: a 2D pattern of two references
    add_pattern_2d = c"DCM_add_pattern_2d":
        fn(*mut ffi::dimension_system, *mut c_void, *mut ffi::g_node, *mut ffi::g_node) -> *mut ffi::g_node;
    /// `DCM_add_relative_transform(ds, app_ptr)`: a relative transform node
    add_relative_transform = c"DCM_add_relative_transform":
        fn(*mut ffi::dimension_system, *mut c_void) -> *mut ffi::g_node;
    /// `DCM_add_copy_g(ds, app_ptr, g)`: a copy of the geometry `g`
    add_copy_g = c"DCM_add_copy_g": fn(*mut ffi::dimension_system, *mut c_void, *mut ffi::g_node) -> *mut ffi::g_node;
    /// `DCM_add_offset_g(ds, app_ptr, g)`: an offset curve of the curve `g`
    add_offset_g = c"DCM_add_offset_g": fn(*mut ffi::dimension_system, *mut c_void, *mut ffi::g_node) -> *mut ffi::g_node;
    /// `DCM_constraint_balance(ds, &n1, &n2, &n3)`: the freedoms, the constraints, and the rigid freedoms
    constraint_balance = c"DCM_constraint_balance": fn(
        *mut ffi::dimension_system,
        *mut c_int,
        *mut c_int,
        *mut c_int
    ) -> ffi::DCM_constraint_balance_result;
    /// `DCM_add_spline_g(ds, app_ptr, data, status)`: a B-spline from a `DCM_bs_data` (the struct
    /// [`crate::curves::BsData`])
    add_spline_g = c"DCM_add_spline_g":
        fn(*mut ffi::dimension_system, *mut c_void, *mut ffi::DCM_bs_data, *mut ffi::DCM_bs_status) -> *mut ffi::g_node;
    /// `DCM_add_conic_g(ds, app_ptr, data, status)`: a conic from a `DCM_conic_data` (the struct
    /// [`crate::curves::ConicData`])
    add_conic_g = c"DCM_add_conic_g": fn(
        *mut ffi::dimension_system,
        *mut c_void,
        *mut ffi::DCM_conic_data,
        *mut ffi::DCM_conic_status
    ) -> *mut ffi::g_node;
    /// `DCM_update_conic(ds, g, data)`: change the fields of the mask of `data` on the conic `g`. The callback
    /// `conic_update` of the test application calls it as its answer
    update_conic = c"DCM_update_conic":
        fn(*mut ffi::dimension_system, *mut ffi::g_node, *mut ffi::DCM_conic_data) -> ffi::DCM_conic_status;
    /// `DCM_help_parameter(ds, g, d)`: the help parameter of the dimension `d` on the geometry `g`
    help_parameter = c"DCM_help_parameter": fn(*mut ffi::dimension_system, *mut ffi::g_node, *mut ffi::d_node) -> f64;
    /// `DCM_help_parameters(ds, d, values)`: the two help parameters of the dimension `d`
    help_parameters = c"DCM_help_parameters": fn(*mut ffi::dimension_system, *mut ffi::d_node, *mut f64) -> c_int;
    /// `DCM_spline_evaluator(ds, g, t, n, side, values)`: the point and the first n derivatives of a spline
    spline_evaluator = c"DCM_spline_evaluator": fn(
        *mut ffi::dimension_system,
        *mut ffi::g_node,
        f64,
        c_int,
        ffi::DCM_discontinuity_side,
        *mut f64
    ) -> ffi::DCM_bs_status;
    /// `DCM_enquire_spline(ds, g, data)`: the fields of the mask of the data from the spline `g`
    enquire_spline = c"DCM_enquire_spline":
        fn(*mut ffi::dimension_system, *mut ffi::g_node, *mut ffi::DCM_bs_data) -> ffi::DCM_bs_status;
    /// `DCM_add_dp(ds, app_ptr, p1, p2)`: the d node `DCM_EQUAL_PARAMETER` between two p nodes
    add_dp = c"DCM_add_dp":
        fn(*mut ffi::dimension_system, *mut c_void, *mut ffi::p_node, *mut ffi::p_node) -> *mut ffi::d_node;
    /// `DCM_application_g_pointer(ds, g)`: the application pointer of a g node
    application_g_pointer = c"DCM_application_g_pointer": fn(*mut ffi::dimension_system, *mut ffi::g_node) -> *mut c_void;
    /// `DCM_application_d_pointer(ds, d)`
    application_d_pointer = c"DCM_application_d_pointer": fn(*mut ffi::dimension_system, *mut ffi::d_node) -> *mut c_void;
    /// `DCM_application_r_pointer(ds, r)`
    application_r_pointer = c"DCM_application_r_pointer": fn(*mut ffi::dimension_system, *mut ffi::r_node) -> *mut c_void;
    /// `DCM_application_v_pointer(ds, v)`
    application_v_pointer = c"DCM_application_v_pointer": fn(*mut ffi::dimension_system, *mut ffi::v_node) -> *mut c_void;
    /// `DCM_application_e_pointer(ds, e)`
    application_e_pointer = c"DCM_application_e_pointer": fn(*mut ffi::dimension_system, *mut ffi::e_node) -> *mut c_void;
    /// `DCM_application_p_pointer(ds, p)`
    application_p_pointer = c"DCM_application_p_pointer": fn(*mut ffi::dimension_system, *mut ffi::p_node) -> *mut c_void;
    /// `DCM_change_g_pointer(ds, g, app_ptr)`
    change_g_pointer = c"DCM_change_g_pointer": fn(*mut ffi::dimension_system, *mut ffi::g_node, *mut c_void);
    /// `DCM_change_d_pointer(ds, d, app_ptr)`
    change_d_pointer = c"DCM_change_d_pointer": fn(*mut ffi::dimension_system, *mut ffi::d_node, *mut c_void);
    /// `DCM_change_r_pointer(ds, r, app_ptr)`
    change_r_pointer = c"DCM_change_r_pointer": fn(*mut ffi::dimension_system, *mut ffi::r_node, *mut c_void);
    /// `DCM_change_v_pointer(ds, v, app_ptr)`
    change_v_pointer = c"DCM_change_v_pointer": fn(*mut ffi::dimension_system, *mut ffi::v_node, *mut c_void);
    /// `DCM_change_e_pointer(ds, e, app_ptr)`
    change_e_pointer = c"DCM_change_e_pointer": fn(*mut ffi::dimension_system, *mut ffi::e_node, *mut c_void);
    /// `DCM_change_p_pointer(ds, p, app_ptr)`
    change_p_pointer = c"DCM_change_p_pointer": fn(*mut ffi::dimension_system, *mut ffi::p_node, *mut c_void);
    /// `DCM_last_evaluation_type(ds)`: the result of the last evaluation
    last_evaluation_type = c"DCM_last_evaluation_type": fn(*mut ffi::dimension_system) -> ffi::DCM_evaluation_type;
    /// `DCM_last_evaluation_type_g(ds, g)`
    last_evaluation_type_g = c"DCM_last_evaluation_type_g":
        fn(*mut ffi::dimension_system, *mut ffi::g_node) -> ffi::DCM_evaluation_type;
    /// `DCM_last_evaluation_type_d(ds, d)`
    last_evaluation_type_d = c"DCM_last_evaluation_type_d":
        fn(*mut ffi::dimension_system, *mut ffi::d_node) -> ffi::DCM_evaluation_type;
    /// `DCM_last_evaluation_type_r(ds, r)`
    last_evaluation_type_r = c"DCM_last_evaluation_type_r":
        fn(*mut ffi::dimension_system, *mut ffi::r_node) -> ffi::DCM_evaluation_type;
    /// `DCM_last_evaluation_type_v(ds, v)`
    last_evaluation_type_v = c"DCM_last_evaluation_type_v":
        fn(*mut ffi::dimension_system, *mut ffi::v_node) -> ffi::DCM_evaluation_type;
    /// `DCM_last_evaluation_type_e(ds, e)`
    last_evaluation_type_e = c"DCM_last_evaluation_type_e":
        fn(*mut ffi::dimension_system, *mut ffi::e_node) -> ffi::DCM_evaluation_type;
    /// `DCM_last_evaluation_type_p(ds, p)`
    last_evaluation_type_p = c"DCM_last_evaluation_type_p":
        fn(*mut ffi::dimension_system, *mut ffi::p_node) -> ffi::DCM_evaluation_type;
    /// `DCM_get_version(ds, version_info)`
    get_version = c"DCM_get_version": fn(*mut ffi::dimension_system, *mut ffi::DCM_version_info);
    /// `DCM_get_behaviour_version(ds, version_info)`
    get_behaviour_version = c"DCM_get_behaviour_version":
        fn(*mut ffi::dimension_system, *mut ffi::DCM_version_info) -> ffi::DCM_behaviour_version_result;
    /// `DCM_set_behaviour_version(ds, version)`: the struct goes by value
    set_behaviour_version = c"DCM_set_behaviour_version":
        fn(*mut ffi::dimension_system, ffi::DCM_version_info) -> ffi::DCM_behaviour_version_result;
    /// `DCM_get_all_behaviour_versions(ds, n, version_info)`
    get_all_behaviour_versions = c"DCM_get_all_behaviour_versions":
        fn(*mut ffi::dimension_system, c_int, *mut ffi::DCM_version_info) -> c_int;
    /// `DCM_option_state(ds, key, value)`
    option_state = c"DCM_option_state": fn(*mut ffi::dimension_system, c_int, *mut c_int) -> ffi::DCM_set_option_return;
    /// `DCM_option_default(ds, key, value)`
    option_default = c"DCM_option_default":
        fn(*mut ffi::dimension_system, c_int, *mut c_int) -> ffi::DCM_set_option_return;
    /// `DCM_replace_spline(ds, g, data)`: replace the data of a spline
    replace_spline = c"DCM_replace_spline":
        fn(*mut ffi::dimension_system, *mut ffi::g_node, *mut ffi::DCM_bs_data) -> ffi::DCM_bs_status;
    /// `DCM_update_spline(ds, g, data)`: change the data of a spline
    update_spline = c"DCM_update_spline":
        fn(*mut ffi::dimension_system, *mut ffi::g_node, *mut ffi::DCM_bs_data) -> ffi::DCM_bs_status;
    /// `DCM_get_d_of_g(ds, gn, n, dns, app_ptrs)`
    get_d_of_g = c"DCM_get_d_of_g": fn(*mut ffi::dimension_system, *mut c_void, c_int, Nodes, Nodes) -> c_int;
    /// `DCM_get_d_of_p(ds, pn, n, dns, app_ptrs)`
    get_d_of_p = c"DCM_get_d_of_p": fn(*mut ffi::dimension_system, *mut c_void, c_int, Nodes, Nodes) -> c_int;
    /// `DCM_get_d_of_v(ds, vn, n, dns, app_ptrs)`
    get_d_of_v = c"DCM_get_d_of_v": fn(*mut ffi::dimension_system, *mut c_void, c_int, Nodes, Nodes) -> c_int;
    /// `DCM_get_e_of_g(ds, gn, n, ens, app_ptrs)`
    get_e_of_g = c"DCM_get_e_of_g": fn(*mut ffi::dimension_system, *mut c_void, c_int, Nodes, Nodes) -> c_int;
    /// `DCM_get_e_of_p(ds, pn, n, ens, app_ptrs)`
    get_e_of_p = c"DCM_get_e_of_p": fn(*mut ffi::dimension_system, *mut c_void, c_int, Nodes, Nodes) -> c_int;
    /// `DCM_get_e_of_v(ds, vn, n, ens, app_ptrs)`
    get_e_of_v = c"DCM_get_e_of_v": fn(*mut ffi::dimension_system, *mut c_void, c_int, Nodes, Nodes) -> c_int;
    /// `DCM_get_g_of_d(ds, dn, n, gns, app_ptrs)`
    get_g_of_d = c"DCM_get_g_of_d": fn(*mut ffi::dimension_system, *mut c_void, c_int, Nodes, Nodes) -> c_int;
    /// `DCM_get_g_of_e(ds, en, n, gns, app_ptrs)`
    get_g_of_e = c"DCM_get_g_of_e": fn(*mut ffi::dimension_system, *mut c_void, c_int, Nodes, Nodes) -> c_int;
    /// `DCM_get_g_of_g(ds, gn, n, gns, app_ptrs)`
    get_g_of_g = c"DCM_get_g_of_g": fn(*mut ffi::dimension_system, *mut c_void, c_int, Nodes, Nodes) -> c_int;
    /// `DCM_get_g_of_p(ds, pn, gns, app_ptrs)`
    get_g_of_p = c"DCM_get_g_of_p": fn(*mut ffi::dimension_system, *mut c_void, Nodes, Nodes) -> c_int;
    /// `DCM_get_g_of_r(ds, rn, gns, app_ptrs)`
    get_g_of_r = c"DCM_get_g_of_r": fn(*mut ffi::dimension_system, *mut c_void, Nodes, Nodes) -> c_int;
    /// `DCM_get_p_of_d(ds, dn, n, pns, app_ptrs)`
    get_p_of_d = c"DCM_get_p_of_d": fn(*mut ffi::dimension_system, *mut c_void, c_int, Nodes, Nodes) -> c_int;
    /// `DCM_get_p_of_e(ds, en, n, pns, app_ptrs)`
    get_p_of_e = c"DCM_get_p_of_e": fn(*mut ffi::dimension_system, *mut c_void, c_int, Nodes, Nodes) -> c_int;
    /// `DCM_get_p_of_g(ds, gn, n, pns, app_ptrs)`
    get_p_of_g = c"DCM_get_p_of_g": fn(*mut ffi::dimension_system, *mut c_void, c_int, Nodes, Nodes) -> c_int;
    /// `DCM_get_r_of_g(ds, gn, n, rns, app_ptrs)`
    get_r_of_g = c"DCM_get_r_of_g": fn(*mut ffi::dimension_system, *mut c_void, c_int, Nodes, Nodes) -> c_int;
    /// `DCM_get_r_of_v(ds, vn, rns, app_ptrs)`
    get_r_of_v = c"DCM_get_r_of_v": fn(*mut ffi::dimension_system, *mut c_void, Nodes, Nodes) -> c_int;
    /// `DCM_get_s_of_g(ds, gn, gns, app_ptrs)`
    get_s_of_g = c"DCM_get_s_of_g": fn(*mut ffi::dimension_system, *mut c_void, Nodes, Nodes) -> c_int;
    /// `DCM_get_v_of_d(ds, dn, vns, app_ptrs)`
    get_v_of_d = c"DCM_get_v_of_d": fn(*mut ffi::dimension_system, *mut c_void, Nodes, Nodes) -> c_int;
    /// `DCM_get_v_of_e(ds, en, n, vns, app_ptrs)`
    get_v_of_e = c"DCM_get_v_of_e": fn(*mut ffi::dimension_system, *mut c_void, c_int, Nodes, Nodes) -> c_int;
    /// `DCM_get_v_of_r(ds, rn, vns, app_ptrs)`
    get_v_of_r = c"DCM_get_v_of_r": fn(*mut ffi::dimension_system, *mut c_void, Nodes, Nodes) -> c_int;
    /// `DCM_list_g_nodes(n, ds, gns, app_ptrs)`: the count comes before the system
    list_g_nodes = c"DCM_list_g_nodes": fn(c_int, *mut ffi::dimension_system, Nodes, Nodes) -> c_int;
    /// `DCM_list_d_nodes(n, ds, dns, vns, app_ptrs)`
    list_d_nodes = c"DCM_list_d_nodes": fn(c_int, *mut ffi::dimension_system, Nodes, Nodes, Nodes) -> c_int;
    /// `DCM_list_r_nodes(n, ds, rns, vns, app_ptrs)`
    list_r_nodes = c"DCM_list_r_nodes": fn(c_int, *mut ffi::dimension_system, Nodes, Nodes, Nodes) -> c_int;
    /// `DCM_list_e_nodes(n, ds, ens, app_ptrs)`
    list_e_nodes = c"DCM_list_e_nodes": fn(c_int, *mut ffi::dimension_system, Nodes, Nodes) -> c_int;
    /// `DCM_list_v_nodes(n, ds, vns, app_ptrs)`
    list_v_nodes = c"DCM_list_v_nodes": fn(c_int, *mut ffi::dimension_system, Nodes, Nodes) -> c_int;
    /// `DCM_list_p_nodes(n, ds, pns, app_ptrs)`
    list_p_nodes = c"DCM_list_p_nodes": fn(c_int, *mut ffi::dimension_system, Nodes, Nodes) -> c_int;
    /// `DCM_set_g_label(ds, gn, text)`
    set_g_label = c"DCM_set_g_label": fn(*mut ffi::dimension_system, *mut c_void, *const c_char);
    /// `DCM_set_d_label(ds, dn, text)`
    set_d_label = c"DCM_set_d_label": fn(*mut ffi::dimension_system, *mut c_void, *const c_char);
    /// `DCM_set_r_label(ds, rn, text)`
    set_r_label = c"DCM_set_r_label": fn(*mut ffi::dimension_system, *mut c_void, *const c_char);
    /// `DCM_set_v_label(ds, vn, text)`
    set_v_label = c"DCM_set_v_label": fn(*mut ffi::dimension_system, *mut c_void, *const c_char);
    /// `DCM_set_e_label(ds, en, text)`
    set_e_label = c"DCM_set_e_label": fn(*mut ffi::dimension_system, *mut c_void, *const c_char);
    /// `DCM_set_p_label(ds, pn, text)`
    set_p_label = c"DCM_set_p_label": fn(*mut ffi::dimension_system, *mut c_void, *const c_char);
    /// `DCM_reset_g(ds, gn)`
    reset_g = c"DCM_reset_g": fn(*mut ffi::dimension_system, *mut c_void);
    /// `DCM_reset_d(ds, dn)`
    reset_d = c"DCM_reset_d": fn(*mut ffi::dimension_system, *mut c_void);
    /// `DCM_reset_r(ds, rn)`
    reset_r = c"DCM_reset_r": fn(*mut ffi::dimension_system, *mut c_void);
    /// `DCM_reset_v(ds, vn)`
    reset_v = c"DCM_reset_v": fn(*mut ffi::dimension_system, *mut c_void);
    /// `DCM_reset_e(ds, en)`
    reset_e = c"DCM_reset_e": fn(*mut ffi::dimension_system, *mut c_void);
    /// `DCM_reset_p(ds, pn)`
    reset_p = c"DCM_reset_p": fn(*mut ffi::dimension_system, *mut c_void);
    /// `DCM_list_singular_d_nodes(counts, n, ds, dns, app_ptrs)`: the count and n come before the system
    list_singular_d_nodes = c"DCM_list_singular_d_nodes":
        fn(*mut c_int, c_int, *mut ffi::dimension_system, Nodes, Nodes) -> ffi::DCM_dos_status;
    /// `DCM_list_singular_r_nodes(counts, n, ds, rns, app_ptrs)`
    list_singular_r_nodes = c"DCM_list_singular_r_nodes":
        fn(*mut c_int, c_int, *mut ffi::dimension_system, Nodes, Nodes) -> ffi::DCM_dos_status;
    /// `DCM_list_singular_e_nodes(counts, n, ds, ens, app_ptrs)`
    list_singular_e_nodes = c"DCM_list_singular_e_nodes":
        fn(*mut c_int, c_int, *mut ffi::dimension_system, Nodes, Nodes) -> ffi::DCM_dos_status;
    /// `DCM_is_evaluated(ds)`
    is_evaluated = c"DCM_is_evaluated": fn(*mut ffi::dimension_system) -> ffi::DCM_evaluated_outcome;
    /// `DCM_measured_value(ds, dn, value)`
    measured_value = c"DCM_measured_value":
        fn(*mut ffi::dimension_system, *mut ffi::d_node, *mut f64) -> ffi::DCM_measured_status;
    /// `DCM_enquire_winding_angle(ds, dn, angle)`
    enquire_winding_angle = c"DCM_enquire_winding_angle": fn(*mut ffi::dimension_system, *mut ffi::d_node, *mut f64) -> c_int;
    /// `DCM_underdefined_status(ds, gn)`
    underdefined_status = c"DCM_underdefined_status": fn(*mut ffi::dimension_system, *mut ffi::g_node) -> c_int;
    /// `DCM_d_satisfied(ds, dn, linear, size)`
    d_satisfied = c"DCM_d_satisfied":
        fn(*mut ffi::dimension_system, *mut ffi::d_node, f64, f64) -> ffi::DCM_satisfied_status;
    /// `DCM_r_satisfied(ds, rn, linear, size)`
    r_satisfied = c"DCM_r_satisfied":
        fn(*mut ffi::dimension_system, *mut ffi::r_node, f64, f64) -> ffi::DCM_satisfied_status;
    /// `DCM_e_satisfied(ds, en, linear, size)`
    e_satisfied = c"DCM_e_satisfied":
        fn(*mut ffi::dimension_system, *mut ffi::e_node, f64, f64) -> ffi::DCM_satisfied_status;
    /// `DCM_model_satisfied(ds, all, linear, size)`
    model_satisfied = c"DCM_model_satisfied": fn(*mut ffi::dimension_system, c_int, f64, f64) -> ffi::DCM_satisfied_status;
    /// `DCM_degree_of_singularity(ds, degree)`
    degree_of_singularity = c"DCM_degree_of_singularity": fn(*mut ffi::dimension_system, *mut c_int) -> ffi::DCM_dos_status;
    /// `DCM_freeze(ds, gn)`
    freeze = c"DCM_freeze": fn(*mut ffi::dimension_system, *mut ffi::g_node);
    /// `DCM_erase_all(ds)`
    erase_all = c"DCM_erase_all": fn(*mut ffi::dimension_system);
    /// `DCM_journal_by_name(ds, name, options, n)` (0x39b250): open or close the journal file `name`
    journal_by_name = c"DCM_journal_by_name": fn(*mut ffi::dimension_system, *const c_char, u32, c_int) -> c_int;
    /// `DCM_debug_xmit_opts2(ds, name, n, flush)` (`dimension_system::debug_xmit`, 0x3b0c20): write the debug
    /// transmit file `name`
    debug_xmit_opts2 = c"DCM_debug_xmit_opts2": fn(*mut ffi::dimension_system, *const c_char, c_int, c_int) -> c_int;
    /// `DCM_run_single_task(ds, tasks, n)` (`dimension_system::run_single_task`, 0x3abc20): run the task `n` of the set
    /// of tasks that the library gives to `run_multiple_tasks`
    run_single_task = c"DCM_run_single_task":
        fn(*mut ffi::dimension_system, *mut c_void, c_int) -> ffi::DCM_task_outcome;
}

/// The type of an array argument of the walks `DCM_get_X_of_Y` in [`DcmApi`]: an array of node pointers or of
/// application pointers. Each node pointer type of the C interface has the size and the calling convention of
/// `void *`, thus one type serves for all the walks.
pub type Nodes = *mut *mut c_void;
