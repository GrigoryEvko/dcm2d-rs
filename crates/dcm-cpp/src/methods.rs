//! The C++ methods of `dimension_system` that call the core: the 50 COMSOL imports, and the other methods of the
//! original: the second names of the constructors and the destructor, the constructors with two resolution values,
//! `evaluate`, and each method whose C function of `dcm-capi` has an implementation. The crate test `exports.rs` and its
//! file `not_exported.txt` give the methods that are not here, with the reasons.
//!
//! Each method takes `this` as its first argument: the address of the object of 8 bytes (refer to the crate
//! documentation).

use core::ffi::{c_char, c_int, c_void};

use dcm_capi::{
    accessors, balance, conics, curves, edit, enquiries, equations, labels, offsets, patterns, query, solve,
    solve_lists, system, versions, walks,
};
use dcm_core::manager::Resolutions;
use dcm_types::ffi;

use crate::fatal;

/// Make a system in the object `this`: the work of the four constructor symbols.
///
/// # Safety
///
/// `this` must point to 8 writable bytes that are aligned for a pointer, and that stay allocated until the destructor.
unsafe fn construct(method: &str, this: *mut ffi::dimension_system, app: *mut c_void, linear: f64, size: f64) {
    if this.is_null() {
        fatal(method, "the object is null");
    }
    // A panic of the core leaves a null inner system. Then each method of the object stops the process with a message,
    // because a C++ constructor has no failure value.
    // SAFETY: the caller guarantees 8 writable and aligned bytes at `this`.
    let _made = unsafe { system::construct_in(method, this, app, linear, size) };
}

/// `dimension_system::dimension_system(void *, DCM_MEMORY_FUNCTIONS *)`, the symbol C1 (0x39c5a0): make a system with
/// the resolutions 1e-8 and 1000 in the object `this`. COMSOL calls this constructor. The constructor of 78.3.0 does
/// not read the memory functions.
///
/// # Safety
///
/// `this` must point to 8 writable bytes that are aligned for a pointer, and that stay allocated until the destructor.
#[unsafe(export_name = "_ZN16dimension_systemC1EPvP20DCM_MEMORY_FUNCTIONS")]
pub unsafe extern "C" fn dimension_system_c1(
    this: *mut ffi::dimension_system,
    app_ptr: *mut c_void,
    memory_functions: *mut ffi::DCM_MEMORY_FUNCTIONS,
) {
    let _ = memory_functions;
    let (linear, size) = (Resolutions::DEFAULT_LINEAR, Resolutions::DEFAULT_SIZE);
    // SAFETY: the caller obeys the contract of the constructor.
    unsafe {
        construct(
            "dimension_system::dimension_system(void *, DCM_MEMORY_FUNCTIONS *)",
            this,
            app_ptr,
            linear,
            size,
        )
    }
}

/// The symbol C2 of [`dimension_system_c1`]: the original gives the two symbols the same address (0x39c5a0).
///
/// # Safety
///
/// As [`dimension_system_c1`].
#[unsafe(export_name = "_ZN16dimension_systemC2EPvP20DCM_MEMORY_FUNCTIONS")]
pub unsafe extern "C" fn dimension_system_c2(
    this: *mut ffi::dimension_system,
    app_ptr: *mut c_void,
    memory_functions: *mut ffi::DCM_MEMORY_FUNCTIONS,
) {
    // SAFETY: the caller obeys the contract of the constructor.
    unsafe { dimension_system_c1(this, app_ptr, memory_functions) }
}

/// `dimension_system::dimension_system(double, double, void *, DCM_MEMORY_FUNCTIONS *)`, the symbol C1 (0x39c640):
/// make a system with the resolutions `linear` and `size` in the object `this`. COMSOL does not import it. The test
/// oracle calls it for a scenario with two resolution values.
///
/// # Safety
///
/// `this` must point to 8 writable bytes that are aligned for a pointer, and that stay allocated until the destructor.
#[unsafe(export_name = "_ZN16dimension_systemC1EddPvP20DCM_MEMORY_FUNCTIONS")]
pub unsafe extern "C" fn dimension_system_dd_c1(
    this: *mut ffi::dimension_system,
    linear: f64,
    size: f64,
    app_ptr: *mut c_void,
    memory_functions: *mut ffi::DCM_MEMORY_FUNCTIONS,
) {
    let _ = memory_functions;
    let method = "dimension_system::dimension_system(double, double, void *, DCM_MEMORY_FUNCTIONS *)";
    // SAFETY: the caller obeys the contract of the constructor.
    unsafe { construct(method, this, app_ptr, linear, size) }
}

/// The symbol C2 of [`dimension_system_dd_c1`]: the original gives the two symbols the same address (0x39c640).
///
/// # Safety
///
/// As [`dimension_system_dd_c1`].
#[unsafe(export_name = "_ZN16dimension_systemC2EddPvP20DCM_MEMORY_FUNCTIONS")]
pub unsafe extern "C" fn dimension_system_dd_c2(
    this: *mut ffi::dimension_system,
    linear: f64,
    size: f64,
    app_ptr: *mut c_void,
    memory_functions: *mut ffi::DCM_MEMORY_FUNCTIONS,
) {
    // SAFETY: the caller obeys the contract of the constructor.
    unsafe { dimension_system_dd_c1(this, linear, size, app_ptr, memory_functions) }
}

/// `dimension_system::~dimension_system()`, the symbol D1 (0x39c6f0): erase each node with its `erased_node` callback
/// and free the inner system (refer to `dcm_capi::system::destruct`). The 8 bytes of the object stay: the caller frees
/// them, as COMSOL does with `operator delete` after the destructor.
///
/// # Safety
///
/// `this` must be an object of a constructor of this library. The application must not use the nodes after the call.
#[unsafe(export_name = "_ZN16dimension_systemD1Ev")]
pub unsafe extern "C" fn dimension_system_d1(this: *mut ffi::dimension_system) {
    const METHOD: &str = "dimension_system::~dimension_system()";
    if this.is_null() {
        fatal(METHOD, "the object is null");
    }
    // SAFETY: the caller guarantees an object of a constructor of this library.
    unsafe { system::destruct(METHOD, this) }
}

/// The symbol D2 of [`dimension_system_d1`]: the original gives the two symbols the same address (0x39c6f0).
///
/// # Safety
///
/// As [`dimension_system_d1`].
#[unsafe(export_name = "_ZN16dimension_systemD2Ev")]
pub unsafe extern "C" fn dimension_system_d2(this: *mut ffi::dimension_system) {
    // SAFETY: the caller obeys the contract of the destructor.
    unsafe { dimension_system_d1(this) }
}

/// `dimension_system::evaluate(int, g_node **, DCM_solving_mode)` (0x3a9350): calls
/// `DCM2_idim_sys_manager::evaluate` (0x69eb90). Refer to `dcm_capi::solve_lists::evaluate_listed`, which
/// `DCM_evaluate_mode` and `DCM_evaluate_sr` also call. COMSOL does not import it. The test oracle calls it for the
/// `evaluate` steps of the scenarios.
///
/// # Safety
///
/// `this` must be a live object of a constructor of this library. If `n` is more than 0, `gns` must point to `n` live
/// g nodes of it.
#[unsafe(export_name = "_ZN16dimension_system8evaluateEiPP6g_node16DCM_solving_mode")]
pub unsafe extern "C" fn evaluate(
    this: *mut ffi::dimension_system,
    n: c_int,
    gns: *mut *mut ffi::g_node,
    solving_mode_value: ffi::DCM_solving_mode,
) -> ffi::DCM_evaluation_type {
    const METHOD: &str = "dimension_system::evaluate(int, g_node **, DCM_solving_mode)";
    // SAFETY: the caller obeys the contract of the method.
    unsafe { solve_lists::evaluate_listed(this, METHOD, n, gns, solving_mode_value) }
}

/// `dimension_system::re_evaluate(int, g_node **, int, DCM_solving_mode)` (0x3a9dc0): calls
/// `DCM2_idim_sys_manager::re_evaluate` (0x69ff60) with `flag != 0`. Refer to
/// `dcm_capi::solve_lists::re_evaluate_listed`, which `DCM_re_evaluate_mode` and `DCM_re_evaluate_sr` also call.
/// COMSOL calls it with `(0, NULL, 1, DCM_STANDARD_SOLVE)`, the same arguments as `DCM_re_evaluate(ds, 1)`.
///
/// # Safety
///
/// `this` must be a live object of a constructor of this library. If `n` is more than 0, `gns` must point to `n` live
/// g nodes of it.
#[unsafe(export_name = "_ZN16dimension_system11re_evaluateEiPP6g_nodei16DCM_solving_mode")]
pub unsafe extern "C" fn re_evaluate(
    this: *mut ffi::dimension_system,
    n: c_int,
    gns: *mut *mut ffi::g_node,
    flag: c_int,
    solving_mode_value: ffi::DCM_solving_mode,
) -> ffi::DCM_evaluation_type {
    const METHOD: &str = "dimension_system::re_evaluate(int, g_node **, int, DCM_solving_mode)";
    // SAFETY: the caller obeys the contract of the method.
    unsafe { solve_lists::re_evaluate_listed(this, METHOD, n, gns, flag, solving_mode_value) }
}

/// Define methods that call a C function of `dcm-capi` with `this` as the system and with the same arguments.
macro_rules! forward {
    ($(
        $(#[$doc:meta])*
        $name:ident = $symbol:literal => $target:path: fn($($arg:ident: $ty:ty),*) $(-> $ret:ty)?;
    )*) => {$(
        $(#[$doc])*
        ///
        /// # Safety
        ///
        /// `this` must be a live object of a constructor of this library. The other arguments must obey the contract of
        /// the C function.
        #[unsafe(export_name = $symbol)]
        pub unsafe extern "C" fn $name(this: *mut ffi::dimension_system, $($arg: $ty),*) $(-> $ret)? {
            // SAFETY: the C function takes the object as its system and the same arguments in the same sequence. The
            // caller obeys its contract.
            unsafe { $target(this, $($arg),*) }
        }
    )*};
}

forward! {
    /// `dimension_system::register_frustum_functions(DCM_frustum_functions *)` (0x3b16a0). Refer to
    /// `DCM_register_frustum_functions` (0x39af40).
    register_frustum_functions = "_ZN16dimension_system26register_frustum_functionsEP21DCM_frustum_functions"
        => system::DCM_register_frustum_functions: fn(frustum_functions: *mut ffi::DCM_frustum_functions) -> c_int;
    /// `dimension_system::enquire_frustum_functions(DCM_frustum_functions *)` (0x3b1b30). Refer to
    /// `DCM_enquire_frustum_functions` (0x39af60).
    enquire_frustum_functions = "_ZN16dimension_system25enquire_frustum_functionsEP21DCM_frustum_functions"
        => system::DCM_enquire_frustum_functions: fn(frustum_functions: *mut ffi::DCM_frustum_functions);
    /// `dimension_system::set_option(DCM_option)` (0x3b0fe0). Refer to `DCM_set_option` (0x39af00).
    set_option = "_ZN16dimension_system10set_optionE10DCM_option"
        => query::DCM_set_option: fn(option: ffi::DCM_option);
    /// `dimension_system::set_option(int, int)` (0x3b1160). Refer to `DCM_set_option2` (0x39af10).
    set_option2 = "_ZN16dimension_system10set_optionEii"
        => query::DCM_set_option2: fn(n1: c_int, n2: c_int) -> ffi::DCM_set_option_return;
    /// `dimension_system::add_g(void *)` (0x39ca60). Refer to `DCM_add_g` (0x39a690).
    add_g = "_ZN16dimension_system5add_gEPv"
        => edit::DCM_add_g: fn(app_ptr: *mut c_void) -> *mut ffi::g_node;
    /// `dimension_system::add_d(void *, g_node *, g_node *)` (0x39f400). Refer to `DCM_add_d` (0x39a7a0).
    add_d = "_ZN16dimension_system5add_dEPvP6g_nodeS2_"
        => edit::DCM_add_d: fn(app_ptr: *mut c_void, gn1: *mut ffi::g_node, gn2: *mut ffi::g_node) -> *mut ffi::d_node;
    /// `dimension_system::add_d(void *, g_node *, g_node *, g_node *)` (0x39f7e0). Refer to `DCM_add_d3` (0x39a7c0).
    add_d3 = "_ZN16dimension_system5add_dEPvP6g_nodeS2_S2_"
        => edit::DCM_add_d3: fn(
            app_ptr: *mut c_void,
            gn1: *mut ffi::g_node,
            gn2: *mut ffi::g_node,
            gn3: *mut ffi::g_node
        ) -> *mut ffi::d_node;
    /// `dimension_system::add_d(void *, g_node *, g_node *, g_node *, g_node *)` (0x39f9f0). Refer to `DCM_add_d4`
    /// (0x39a7d0).
    add_d4 = "_ZN16dimension_system5add_dEPvP6g_nodeS2_S2_S2_"
        => edit::DCM_add_d4: fn(
            app_ptr: *mut c_void,
            gn1: *mut ffi::g_node,
            gn2: *mut ffi::g_node,
            gn3: *mut ffi::g_node,
            gn4: *mut ffi::g_node
        ) -> *mut ffi::d_node;
    /// `dimension_system::add_r(void *, g_node *)` (0x39fe60). Refer to `DCM_add_r` (0x39a7f0).
    add_r = "_ZN16dimension_system5add_rEPvP6g_node"
        => edit::DCM_add_r: fn(app_ptr: *mut c_void, gn: *mut ffi::g_node) -> *mut ffi::r_node;
    /// `dimension_system::add_pattern(void *, g_node *)` (0x3a1230). Refer to `DCM_add_pattern` (0x39a8a0).
    add_pattern = "_ZN16dimension_system11add_patternEPvP6g_node"
        => patterns::DCM_add_pattern: fn(app_ptr: *mut c_void, gn: *mut ffi::g_node) -> *mut ffi::g_node;
    /// `dimension_system::add_pattern_2d(void *, g_node *, g_node *)` (0x3a13f0). Refer to `DCM_add_pattern_2d`
    /// (0x39a8b0).
    add_pattern_2d = "_ZN16dimension_system14add_pattern_2dEPvP6g_nodeS2_"
        => patterns::DCM_add_pattern_2d:
            fn(app_ptr: *mut c_void, gn1: *mut ffi::g_node, gn2: *mut ffi::g_node) -> *mut ffi::g_node;
    /// `dimension_system::add_relative_transform(void *)` (0x39d210). Refer to `DCM_add_relative_transform`
    /// (0x39a6d0).
    add_relative_transform = "_ZN16dimension_system22add_relative_transformEPv"
        => patterns::DCM_add_relative_transform: fn(app_ptr: *mut c_void) -> *mut ffi::g_node;
    /// `dimension_system::add_copy_g(void *, g_node *)` (0x39cdd0). Refer to `DCM_add_copy_g` (0x39a6b0).
    add_copy_g = "_ZN16dimension_system10add_copy_gEPvP6g_node"
        => patterns::DCM_add_copy_g: fn(app_ptr: *mut c_void, gn: *mut ffi::g_node) -> *mut ffi::g_node;
    /// `dimension_system::add_offset_g(void *, g_node *)` (0x39cc10). Refer to `DCM_add_offset_g` (0x39a6a0).
    add_offset_g = "_ZN16dimension_system12add_offset_gEPvP6g_node"
        => offsets::DCM_add_offset_g: fn(app_ptr: *mut c_void, gn: *mut ffi::g_node) -> *mut ffi::g_node;
    /// `dimension_system::add_spline_g(void *, DCM_bs_data *, DCM_bs_status *)` (0x39cf90). Refer to
    /// `DCM_add_spline_g` (0x39a6c0).
    add_spline_g = "_ZN16dimension_system12add_spline_gEPvP11DCM_bs_dataP13DCM_bs_status"
        => curves::DCM_add_spline_g: fn(
            app_ptr: *mut c_void,
            bs_data: *mut ffi::DCM_bs_data,
            bs_status: *mut ffi::DCM_bs_status
        ) -> *mut ffi::g_node;
    /// `dimension_system::add_conic_g(void *, DCM_conic_data *, DCM_conic_status *)` (0x39ea00). Refer to
    /// `DCM_add_conic_g` (0x39a750).
    add_conic_g = "_ZN16dimension_system11add_conic_gEPvP14DCM_conic_dataP16DCM_conic_status"
        => conics::DCM_add_conic_g: fn(
            app_ptr: *mut c_void,
            conic_data: *mut ffi::DCM_conic_data,
            conic_status: *mut ffi::DCM_conic_status
        ) -> *mut ffi::g_node;
    /// `dimension_system::update_conic(g_node *, DCM_conic_data *)` (0x39ec50). Refer to `DCM_update_conic`
    /// (0x39a760).
    update_conic = "_ZN16dimension_system12update_conicEP6g_nodeP14DCM_conic_data"
        => conics::DCM_update_conic: fn(gn: *mut ffi::g_node, conic_data: *mut ffi::DCM_conic_data) -> ffi::DCM_conic_status;
    /// `dimension_system::replace_spline(g_node *, DCM_bs_data *)` (0x39d950). Refer to `DCM_replace_spline`
    /// (0x39a6f0).
    replace_spline = "_ZN16dimension_system14replace_splineEP6g_nodeP11DCM_bs_data"
        => curves::DCM_replace_spline: fn(gn: *mut ffi::g_node, bs_data: *mut ffi::DCM_bs_data) -> ffi::DCM_bs_status;
    /// `dimension_system::update_spline(g_node *, DCM_bs_data *)` (0x39d3b0). Refer to `DCM_update_spline` (0x39a6e0).
    /// COMSOL does not import it. The test oracle calls it.
    update_spline = "_ZN16dimension_system13update_splineEP6g_nodeP11DCM_bs_data"
        => curves::DCM_update_spline: fn(gn: *mut ffi::g_node, bs_data: *mut ffi::DCM_bs_data) -> ffi::DCM_bs_status;
    /// `dimension_system::enquire_spline(g_node *, DCM_bs_data *)` (0x39db60). Refer to `DCM_enquire_spline` (0x39a700).
    /// COMSOL does not import it. The test oracle calls it.
    enquire_spline = "_ZN16dimension_system14enquire_splineEP6g_nodeP11DCM_bs_data"
        => curves::DCM_enquire_spline: fn(gn: *mut ffi::g_node, bs_data: *mut ffi::DCM_bs_data) -> ffi::DCM_bs_status;
    /// `dimension_system::help_parameter(g_node *, d_node *)` (0x3a5320). Refer to `DCM_help_parameter` (0x39ab00).
    help_parameter = "_ZN16dimension_system14help_parameterEP6g_nodeP6d_node"
        => curves::DCM_help_parameter: fn(gn: *mut ffi::g_node, dn: *mut ffi::d_node) -> f64;
    /// `dimension_system::help_parameters(d_node *, double *)` (0x3a5500). Refer to `DCM_help_parameters` (0x39ab10).
    help_parameters = "_ZN16dimension_system15help_parametersEP6d_nodePd"
        => curves::DCM_help_parameters: fn(dn: *mut ffi::d_node, values: *mut f64) -> c_int;
    /// `dimension_system::spline_evaluator(g_node *, double, int, DCM_discontinuity_side, double *)` (0x39e530).
    /// Refer to `DCM_spline_evaluator` (0x39a730).
    spline_evaluator = "_ZN16dimension_system16spline_evaluatorEP6g_nodedi22DCM_discontinuity_sidePd"
        => curves::DCM_spline_evaluator: fn(
            gn: *mut ffi::g_node,
            value: f64,
            n: c_int,
            discontinuity_side: ffi::DCM_discontinuity_side,
            values: *mut f64
        ) -> ffi::DCM_bs_status;
    /// `dimension_system::fix(g_node *)` (0x3a5fc0). Refer to `DCM_fix` (0x39ab60).
    fix = "_ZN16dimension_system3fixEP6g_node" => edit::DCM_fix: fn(gn: *mut ffi::g_node);
    /// `dimension_system::erase(g_node *)` (0x3a1fb0). Refer to `DCM_erase_g` (0x39a910).
    erase_g = "_ZN16dimension_system5eraseEP6g_node" => edit::DCM_erase_g: fn(gn: *mut ffi::g_node);
    /// `dimension_system::erase(d_node *)` (0x3a2130). Refer to `DCM_erase_d` (0x39a920).
    erase_d = "_ZN16dimension_system5eraseEP6d_node" => edit::DCM_erase_d: fn(dn: *mut ffi::d_node);
    /// `dimension_system::erase(r_node *)` (0x3a22b0). Refer to `DCM_erase_r` (0x39a930).
    erase_r = "_ZN16dimension_system5eraseEP6r_node" => edit::DCM_erase_r: fn(rn: *mut ffi::r_node);
    /// `dimension_system::reset(int)` (0x3a88a0). Refer to `DCM_reset` (0x39aca0).
    reset = "_ZN16dimension_system5resetEi" => solve::DCM_reset: fn(n: c_int);
    /// `dimension_system::dynamic_evaluate(int, g_node **, double (**)[3], double *, DCM_dragging_transformation *,
    /// DCM_dragging_result *, DCM_dragging_option, DCM_solving_mode)` (0x3a7540). Refer to `DCM_dynamic_evaluateg`
    /// (0x39ad90).
    dynamic_evaluate = "_ZN16dimension_system16dynamic_evaluateEiPP6g_nodePPA3_dPdP27DCM_dragging_transformationP19DCM_dragging_result19DCM_dragging_option16DCM_solving_mode"
        => solve::DCM_dynamic_evaluateg: fn(
            n: c_int,
            gns: *mut *mut ffi::g_node,
            mats: *mut *mut [f64; 3],
            values: *mut f64,
            dragging_transformation: *mut ffi::DCM_dragging_transformation,
            dragging_result: *mut ffi::DCM_dragging_result,
            dragging_option: ffi::DCM_dragging_option,
            solving_mode: ffi::DCM_solving_mode
        ) -> ffi::DCM_evaluation_type;
    /// `dimension_system::undo_evaluation(DCM_undo_mode)` (0x3aabc0). Refer to `DCM_undo_evaluation` (0x39adc0).
    undo_evaluation = "_ZN16dimension_system15undo_evaluationE13DCM_undo_mode"
        => solve::DCM_undo_evaluation: fn(undo_mode: ffi::DCM_undo_mode);
    /// `dimension_system::status(g_node *)` (0x3a3b20). Refer to `DCM_status_g` (0x39aa20).
    status_g = "_ZN16dimension_system6statusEP6g_node"
        => query::DCM_status_g: fn(gn: *mut ffi::g_node) -> ffi::g_node_status;
    /// `dimension_system::status(d_node *)` (0x3a3cc0). Refer to `DCM_status_d` (0x39aa30).
    status_d = "_ZN16dimension_system6statusEP6d_node"
        => query::DCM_status_d: fn(dn: *mut ffi::d_node) -> ffi::d_node_status;
    /// `dimension_system::status(r_node *)` (0x3a3e60). Refer to `DCM_status_r` (0x39aa40).
    status_r = "_ZN16dimension_system6statusEP6r_node"
        => query::DCM_status_r: fn(rn: *mut ffi::r_node) -> ffi::d_node_status;
    /// `dimension_system::constraint_balance(int *, int *, int *)` (0x3aafc0). Refer to `DCM_constraint_balance`
    /// (0x39ade0).
    constraint_balance = "_ZN16dimension_system18constraint_balanceEPiS0_S0_"
        => balance::DCM_constraint_balance:
            fn(counts1: *mut c_int, counts2: *mut c_int, counts3: *mut c_int) -> ffi::DCM_constraint_balance_result;
    /// `dimension_system::add_v(void *)` (0x3a0020). Refer to `DCM_add_v` (0x39a800).
    add_v = "_ZN16dimension_system5add_vEPv" => equations::DCM_add_v: fn(app_ptr: *mut c_void) -> *mut ffi::v_node;
    /// `dimension_system::add_v(void *, d_node *)` (0x3a01c0). Refer to `DCM_add_vd` (0x39a810).
    add_vd = "_ZN16dimension_system5add_vEPvP6d_node"
        => equations::DCM_add_vd: fn(app_ptr: *mut c_void, dn: *mut ffi::d_node) -> *mut ffi::v_node;
    /// `dimension_system::add_v(void *, r_node *)` (0x3a0380). Refer to `DCM_add_vr` (0x39a820).
    add_vr = "_ZN16dimension_system5add_vEPvP6r_node"
        => equations::DCM_add_vr: fn(app_ptr: *mut c_void, rn: *mut ffi::r_node) -> *mut ffi::v_node;
    /// `dimension_system::add_e(void *)` (0x3a0540). Refer to `DCM_add_e` (0x39a830).
    add_e = "_ZN16dimension_system5add_eEPv" => equations::DCM_add_e: fn(app_ptr: *mut c_void) -> *mut ffi::e_node;
    /// `dimension_system::parameter_node(void *, g_node *, d_node *)` (0x3a5ba0). Refer to `DCM_parameter_node`
    /// (0x39ab40).
    parameter_node = "_ZN16dimension_system14parameter_nodeEPvP6g_nodeP6d_node"
        => equations::DCM_parameter_node:
            fn(app_ptr: *mut c_void, gn: *mut ffi::g_node, dn: *mut ffi::d_node) -> *mut ffi::p_node;
    /// `dimension_system::parameter_node(void *, d_node *, DCM_constraint_end)` (0x3a5db0). Refer to
    /// `DCM_parameter_node_at_end` (0x39ab50).
    parameter_node_at_end = "_ZN16dimension_system14parameter_nodeEPvP6d_node18DCM_constraint_end"
        => equations::DCM_parameter_node_at_end:
            fn(app_ptr: *mut c_void, dn: *mut ffi::d_node, constraint_end: ffi::DCM_constraint_end) -> *mut ffi::p_node;
    /// `dimension_system::add_d(void *, p_node *, p_node *)` (0x39fc50). Refer to `DCM_add_dp` (0x39a7e0).
    add_dp = "_ZN16dimension_system5add_dEPvP6p_nodeS2_"
        => equations::DCM_add_dp:
            fn(app_ptr: *mut c_void, pn1: *mut ffi::p_node, pn2: *mut ffi::p_node) -> *mut ffi::d_node;
    /// `dimension_system::add_g_to_e(void *, e_node *, g_node *)` (0x3a0e30). Refer to `DCM_add_g_to_e` (0x39a880).
    add_g_to_e = "_ZN16dimension_system10add_g_to_eEPvP6e_nodeP6g_node"
        => equations::DCM_add_g_to_e: fn(app_ptr: *mut c_void, en: *mut ffi::e_node, gn: *mut ffi::g_node) -> c_int;
    /// `dimension_system::add_p_to_e(void *, e_node *, p_node *)` (0x3a1010). Refer to `DCM_add_p_to_e` (0x39a890).
    add_p_to_e = "_ZN16dimension_system10add_p_to_eEPvP6e_nodeP6p_node"
        => equations::DCM_add_p_to_e: fn(app_ptr: *mut c_void, en: *mut ffi::e_node, pn: *mut ffi::p_node) -> c_int;
    /// `dimension_system::add_v_to_e(void *, e_node *, v_node *)` (0x3a0a60). Refer to `DCM_add_v_to_e` (0x39a860).
    add_v_to_e = "_ZN16dimension_system10add_v_to_eEPvP6e_nodeP6v_node"
        => equations::DCM_add_v_to_e: fn(app_ptr: *mut c_void, en: *mut ffi::e_node, vn: *mut ffi::v_node) -> c_int;
    /// `dimension_system::erase(e_node *)` (0x3a25b0). Refer to `DCM_erase_e` (0x39a950).
    erase_e = "_ZN16dimension_system5eraseEP6e_node" => equations::DCM_erase_e: fn(en: *mut ffi::e_node);
    /// `dimension_system::erase(p_node *)` (0x3a2730). Refer to `DCM_erase_p` (0x39a960).
    erase_p = "_ZN16dimension_system5eraseEP6p_node" => equations::DCM_erase_p: fn(pn: *mut ffi::p_node);
    /// `dimension_system::erase(v_node *)` (0x3a2430). Refer to `DCM_erase_v` (0x39a940).
    erase_v = "_ZN16dimension_system5eraseEP6v_node" => equations::DCM_erase_v: fn(vn: *mut ffi::v_node);
    /// `dimension_system::fix(p_node *)` (0x3a6140). Refer to `DCM_fix_p` (0x39ab70).
    fix_p = "_ZN16dimension_system3fixEP6p_node" => equations::DCM_fix_p: fn(pn: *mut ffi::p_node);
    /// `dimension_system::status(e_node *)` (0x3a4000). Refer to `DCM_status_e` (0x39aa60).
    status_e = "_ZN16dimension_system6statusEP6e_node"
        => equations::DCM_status_e: fn(en: *mut ffi::e_node) -> ffi::d_node_status;
    /// `dimension_system::status(p_node *)` (0x3a4340). Refer to `DCM_status_p` (0x39aa70).
    status_p = "_ZN16dimension_system6statusEP6p_node"
        => equations::DCM_status_p: fn(pn: *mut ffi::p_node) -> ffi::g_node_status;
    /// `dimension_system::status(v_node *)` (0x3a41a0). Refer to `DCM_status_v` (0x39aa50).
    status_v = "_ZN16dimension_system6statusEP6v_node"
        => equations::DCM_status_v: fn(vn: *mut ffi::v_node) -> ffi::g_node_status;
    /// `dimension_system::value(v_node *)` (0x3a4fb0). Refer to `DCM_value` (0x39aae0).
    value = "_ZN16dimension_system5valueEP6v_node" => equations::DCM_value: fn(vn: *mut ffi::v_node) -> f64;
    /// `dimension_system::application_pointer(g_node *)` (0x3ace10). Refer to `DCM_application_g_pointer` (0x39b050).
    application_g_pointer = "_ZN16dimension_system19application_pointerEP6g_node"
        => accessors::DCM_application_g_pointer: fn(gn: *mut ffi::g_node) -> *mut c_void;
    /// `dimension_system::application_pointer(d_node *)` (0x3acfb0). Refer to `DCM_application_d_pointer` (0x39b060).
    application_d_pointer = "_ZN16dimension_system19application_pointerEP6d_node"
        => accessors::DCM_application_d_pointer: fn(dn: *mut ffi::d_node) -> *mut c_void;
    /// `dimension_system::application_pointer(r_node *)` (0x3ad150). Refer to `DCM_application_r_pointer` (0x39b070).
    application_r_pointer = "_ZN16dimension_system19application_pointerEP6r_node"
        => accessors::DCM_application_r_pointer: fn(rn: *mut ffi::r_node) -> *mut c_void;
    /// `dimension_system::application_pointer(e_node *)` (0x3ad2f0). Refer to `DCM_application_e_pointer` (0x39b080).
    application_e_pointer = "_ZN16dimension_system19application_pointerEP6e_node"
        => accessors::DCM_application_e_pointer: fn(en: *mut ffi::e_node) -> *mut c_void;
    /// `dimension_system::application_pointer(v_node *)` (0x3ad490). Refer to `DCM_application_v_pointer` (0x39b090).
    application_v_pointer = "_ZN16dimension_system19application_pointerEP6v_node"
        => accessors::DCM_application_v_pointer: fn(vn: *mut ffi::v_node) -> *mut c_void;
    /// `dimension_system::application_pointer(p_node *)` (0x3ad630). Refer to `DCM_application_p_pointer` (0x39b0a0).
    application_p_pointer = "_ZN16dimension_system19application_pointerEP6p_node"
        => accessors::DCM_application_p_pointer: fn(pn: *mut ffi::p_node) -> *mut c_void;
    /// `dimension_system::change_pointer(g_node *, void *)` (0x3ab230). Refer to `DCM_change_g_pointer` (0x39af80).
    change_g_pointer = "_ZN16dimension_system14change_pointerEP6g_nodePv"
        => accessors::DCM_change_g_pointer: fn(gn: *mut ffi::g_node, app_ptr: *mut c_void);
    /// `dimension_system::change_pointer(d_node *, void *)` (0x3ab3e0). Refer to `DCM_change_d_pointer` (0x39af90).
    change_d_pointer = "_ZN16dimension_system14change_pointerEP6d_nodePv"
        => accessors::DCM_change_d_pointer: fn(dn: *mut ffi::d_node, app_ptr: *mut c_void);
    /// `dimension_system::change_pointer(r_node *, void *)` (0x3ab580). Refer to `DCM_change_r_pointer` (0x39afa0).
    change_r_pointer = "_ZN16dimension_system14change_pointerEP6r_nodePv"
        => accessors::DCM_change_r_pointer: fn(rn: *mut ffi::r_node, app_ptr: *mut c_void);
    /// `dimension_system::change_pointer(v_node *, void *)` (0x3ab720). Refer to `DCM_change_v_pointer` (0x39afb0).
    change_v_pointer = "_ZN16dimension_system14change_pointerEP6v_nodePv"
        => accessors::DCM_change_v_pointer: fn(vn: *mut ffi::v_node, app_ptr: *mut c_void);
    /// `dimension_system::change_pointer(e_node *, void *)` (0x3ab8c0). Refer to `DCM_change_e_pointer` (0x39afc0).
    change_e_pointer = "_ZN16dimension_system14change_pointerEP6e_nodePv"
        => accessors::DCM_change_e_pointer: fn(en: *mut ffi::e_node, app_ptr: *mut c_void);
    /// `dimension_system::change_pointer(p_node *, void *)` (0x3aba60). Refer to `DCM_change_p_pointer` (0x39afd0).
    change_p_pointer = "_ZN16dimension_system14change_pointerEP6p_nodePv"
        => accessors::DCM_change_p_pointer: fn(pn: *mut ffi::p_node, app_ptr: *mut c_void);
    /// `dimension_system::last_evaluation_type()` (0x3b67c0). Refer to `DCM_last_evaluation_type` (0x39ae00).
    last_evaluation_type = "_ZN16dimension_system20last_evaluation_typeEv"
        => accessors::DCM_last_evaluation_type: fn() -> ffi::DCM_evaluation_type;
    /// `dimension_system::last_evaluation_type(g_node *)` (0x3b6940). Refer to `DCM_last_evaluation_type_g` (0x39ae20).
    last_evaluation_type_g = "_ZN16dimension_system20last_evaluation_typeEP6g_node"
        => accessors::DCM_last_evaluation_type_g: fn(gn: *mut ffi::g_node) -> ffi::DCM_evaluation_type;
    /// `dimension_system::last_evaluation_type(d_node *)` (0x3b6ae0). Refer to `DCM_last_evaluation_type_d` (0x39ae30).
    last_evaluation_type_d = "_ZN16dimension_system20last_evaluation_typeEP6d_node"
        => accessors::DCM_last_evaluation_type_d: fn(dn: *mut ffi::d_node) -> ffi::DCM_evaluation_type;
    /// `dimension_system::last_evaluation_type(r_node *)` (0x3b6c80). Refer to `DCM_last_evaluation_type_r` (0x39ae40).
    last_evaluation_type_r = "_ZN16dimension_system20last_evaluation_typeEP6r_node"
        => accessors::DCM_last_evaluation_type_r: fn(rn: *mut ffi::r_node) -> ffi::DCM_evaluation_type;
    /// `dimension_system::last_evaluation_type(v_node *)` (0x3b6e20). Refer to `DCM_last_evaluation_type_v` (0x39ae50).
    last_evaluation_type_v = "_ZN16dimension_system20last_evaluation_typeEP6v_node"
        => accessors::DCM_last_evaluation_type_v: fn(vn: *mut ffi::v_node) -> ffi::DCM_evaluation_type;
    /// `dimension_system::last_evaluation_type(e_node *)` (0x3b6fc0). Refer to `DCM_last_evaluation_type_e` (0x39ae60).
    last_evaluation_type_e = "_ZN16dimension_system20last_evaluation_typeEP6e_node"
        => accessors::DCM_last_evaluation_type_e: fn(en: *mut ffi::e_node) -> ffi::DCM_evaluation_type;
    /// `dimension_system::last_evaluation_type(p_node *)` (0x3b7160). Refer to `DCM_last_evaluation_type_p` (0x39ae70).
    last_evaluation_type_p = "_ZN16dimension_system20last_evaluation_typeEP6p_node"
        => accessors::DCM_last_evaluation_type_p: fn(pn: *mut ffi::p_node) -> ffi::DCM_evaluation_type;
    /// `dimension_system::get_version(DCM_version_info *)` (0x3b7500). Refer to `DCM_get_version` (0x39aa10).
    get_version = "_ZN16dimension_system11get_versionEP16DCM_version_info"
        => versions::DCM_get_version: fn(version_info: *mut ffi::DCM_version_info);
    /// `dimension_system::get_behaviour_version(DCM_version_info *)` (0x3b2bd0). Refer to `DCM_get_behaviour_version`
    /// (0x39b280).
    get_behaviour_version = "_ZN16dimension_system21get_behaviour_versionEP16DCM_version_info"
        => versions::DCM_get_behaviour_version:
            fn(version_info: *mut ffi::DCM_version_info) -> ffi::DCM_behaviour_version_result;
    /// `dimension_system::set_behaviour_version(DCM_version_info)` (0x3b29e0). Refer to `DCM_set_behaviour_version`
    /// (0x39b270).
    set_behaviour_version = "_ZN16dimension_system21set_behaviour_versionE16DCM_version_info"
        => versions::DCM_set_behaviour_version:
            fn(version: ffi::DCM_version_info) -> ffi::DCM_behaviour_version_result;
    /// `dimension_system::get_all_behaviour_versions(int, DCM_version_info *)` (0x3b2e00). Refer to
    /// `DCM_get_all_behaviour_versions` (0x39b290).
    get_all_behaviour_versions = "_ZN16dimension_system26get_all_behaviour_versionsEiP16DCM_version_info"
        => versions::DCM_get_all_behaviour_versions: fn(n: c_int, version_info: *mut ffi::DCM_version_info) -> c_int;
    /// `dimension_system::option_state(int, int *)` (0x3b1320). Refer to `DCM_option_state` (0x39af20).
    option_state = "_ZN16dimension_system12option_stateEiPi"
        => versions::DCM_option_state: fn(n: c_int, counts: *mut c_int) -> ffi::DCM_set_option_return;
    /// `dimension_system::option_default(int, int *)` (0x3b14e0). Refer to `DCM_option_default` (0x39af30).
    option_default = "_ZN16dimension_system14option_defaultEiPi"
        => versions::DCM_option_default: fn(n: c_int, counts: *mut c_int) -> ffi::DCM_set_option_return;
    /// `dimension_system::get_d_of_g(g_node *, int, d_node **, void **)` (0x3ada90). Refer to `DCM_get_d_of_g`.
    get_d_of_g = "_ZN16dimension_system10get_d_of_gEP6g_nodeiPP6d_nodePPv" => walks::DCM_get_d_of_g:
        fn(gn: *mut ffi::g_node, n: c_int, dns: *mut *mut ffi::d_node, app_ptrs: *mut *mut c_void) -> c_int;
    /// `dimension_system::get_d_of_p(p_node *, int, d_node **, void **)` (0x3b0270). Refer to `DCM_get_d_of_p`.
    get_d_of_p = "_ZN16dimension_system10get_d_of_pEP6p_nodeiPP6d_nodePPv" => walks::DCM_get_d_of_p:
        fn(pn: *mut ffi::p_node, n: c_int, dns: *mut *mut ffi::d_node, app_ptrs: *mut *mut c_void) -> c_int;
    /// `dimension_system::get_d_of_v(v_node *, int, d_node **, void **)` (0x3afd50). Refer to `DCM_get_d_of_v`.
    get_d_of_v = "_ZN16dimension_system10get_d_of_vEP6v_nodeiPP6d_nodePPv" => walks::DCM_get_d_of_v:
        fn(vn: *mut ffi::v_node, n: c_int, dns: *mut *mut ffi::d_node, app_ptrs: *mut *mut c_void) -> c_int;
    /// `dimension_system::get_e_of_g(g_node *, int, e_node **, void **)` (0x3adfb0). Refer to `DCM_get_e_of_g`.
    get_e_of_g = "_ZN16dimension_system10get_e_of_gEP6g_nodeiPP6e_nodePPv" => walks::DCM_get_e_of_g:
        fn(gn: *mut ffi::g_node, n: c_int, ens: *mut *mut ffi::e_node, app_ptrs: *mut *mut c_void) -> c_int;
    /// `dimension_system::get_e_of_p(p_node *, int, e_node **, void **)` (0x3b07c0). Refer to `DCM_get_e_of_p`.
    get_e_of_p = "_ZN16dimension_system10get_e_of_pEP6p_nodeiPP6e_nodePPv" => walks::DCM_get_e_of_p:
        fn(pn: *mut ffi::p_node, n: c_int, ens: *mut *mut ffi::e_node, app_ptrs: *mut *mut c_void) -> c_int;
    /// `dimension_system::get_e_of_v(v_node *, int, e_node **, void **)` (0x3affe0). Refer to `DCM_get_e_of_v`.
    get_e_of_v = "_ZN16dimension_system10get_e_of_vEP6v_nodeiPP6e_nodePPv" => walks::DCM_get_e_of_v:
        fn(vn: *mut ffi::v_node, n: c_int, ens: *mut *mut ffi::e_node, app_ptrs: *mut *mut c_void) -> c_int;
    /// `dimension_system::get_g_of_d(d_node *, int, g_node **, void **)` (0x3ae700). Refer to `DCM_get_g_of_d`.
    get_g_of_d = "_ZN16dimension_system10get_g_of_dEP6d_nodeiPP6g_nodePPv" => walks::DCM_get_g_of_d:
        fn(dn: *mut ffi::d_node, n: c_int, gns: *mut *mut ffi::g_node, app_ptrs: *mut *mut c_void) -> c_int;
    /// `dimension_system::get_g_of_e(e_node *, int, g_node **, void **)` (0x3af310). Refer to `DCM_get_g_of_e`.
    get_g_of_e = "_ZN16dimension_system10get_g_of_eEP6e_nodeiPP6g_nodePPv" => walks::DCM_get_g_of_e:
        fn(en: *mut ffi::e_node, n: c_int, gns: *mut *mut ffi::g_node, app_ptrs: *mut *mut c_void) -> c_int;
    /// `dimension_system::get_g_of_g(g_node *, int, g_node **, void **)` (0x3ad800). Refer to `DCM_get_g_of_g`.
    get_g_of_g = "_ZN16dimension_system10get_g_of_gEP6g_nodeiPS1_PPv" => walks::DCM_get_g_of_g:
        fn(gn: *mut ffi::g_node, n: c_int, gns: *mut *mut ffi::g_node, app_ptrs: *mut *mut c_void) -> c_int;
    /// `dimension_system::get_g_of_p(p_node *, g_node **, void **)` (0x3b0530). Refer to `DCM_get_g_of_p`.
    get_g_of_p = "_ZN16dimension_system10get_g_of_pEP6p_nodePP6g_nodePPv" => walks::DCM_get_g_of_p:
        fn(pn: *mut ffi::p_node, gns: *mut *mut ffi::g_node, app_ptrs: *mut *mut c_void) -> c_int;
    /// `dimension_system::get_g_of_r(r_node *, g_node **, void **)` (0x3aeeb0). Refer to `DCM_get_g_of_r`.
    get_g_of_r = "_ZN16dimension_system10get_g_of_rEP6r_nodePP6g_nodePPv" => walks::DCM_get_g_of_r:
        fn(rn: *mut ffi::r_node, gns: *mut *mut ffi::g_node, app_ptrs: *mut *mut c_void) -> c_int;
    /// `dimension_system::get_p_of_d(d_node *, int, p_node **, void **)` (0x3aebf0). Refer to `DCM_get_p_of_d`.
    get_p_of_d = "_ZN16dimension_system10get_p_of_dEP6d_nodeiPP6p_nodePPv" => walks::DCM_get_p_of_d:
        fn(dn: *mut ffi::d_node, n: c_int, pns: *mut *mut ffi::p_node, app_ptrs: *mut *mut c_void) -> c_int;
    /// `dimension_system::get_p_of_e(e_node *, int, p_node **, void **)` (0x3af830). Refer to `DCM_get_p_of_e`.
    get_p_of_e = "_ZN16dimension_system10get_p_of_eEP6e_nodeiPP6p_nodePPv" => walks::DCM_get_p_of_e:
        fn(en: *mut ffi::e_node, n: c_int, pns: *mut *mut ffi::p_node, app_ptrs: *mut *mut c_void) -> c_int;
    /// `dimension_system::get_p_of_g(g_node *, int, p_node **, void **)` (0x3ae240). Refer to `DCM_get_p_of_g`.
    get_p_of_g = "_ZN16dimension_system10get_p_of_gEP6g_nodeiPP6p_nodePPv" => walks::DCM_get_p_of_g:
        fn(gn: *mut ffi::g_node, n: c_int, pns: *mut *mut ffi::p_node, app_ptrs: *mut *mut c_void) -> c_int;
    /// `dimension_system::get_r_of_g(g_node *, int, r_node **, void **)` (0x3add20). Refer to `DCM_get_r_of_g`.
    get_r_of_g = "_ZN16dimension_system10get_r_of_gEP6g_nodeiPP6r_nodePPv" => walks::DCM_get_r_of_g:
        fn(gn: *mut ffi::g_node, n: c_int, rns: *mut *mut ffi::r_node, app_ptrs: *mut *mut c_void) -> c_int;
    /// `dimension_system::get_r_of_v(v_node *, r_node **, void **)` (0x3afaf0). Refer to `DCM_get_r_of_v`.
    get_r_of_v = "_ZN16dimension_system10get_r_of_vEP6v_nodePP6r_nodePPv" => walks::DCM_get_r_of_v:
        fn(vn: *mut ffi::v_node, rns: *mut *mut ffi::r_node, app_ptrs: *mut *mut c_void) -> c_int;
    /// `dimension_system::get_s_of_g(g_node *, g_node **, void **)` (0x3ae500). Refer to `DCM_get_s_of_g`.
    get_s_of_g = "_ZN16dimension_system10get_s_of_gEP6g_nodePS1_PPv" => walks::DCM_get_s_of_g:
        fn(gn: *mut ffi::g_node, gns: *mut *mut ffi::g_node, app_ptrs: *mut *mut c_void) -> c_int;
    /// `dimension_system::get_v_of_d(d_node *, v_node **, void **)` (0x3ae990). Refer to `DCM_get_v_of_d`.
    get_v_of_d = "_ZN16dimension_system10get_v_of_dEP6d_nodePP6v_nodePPv" => walks::DCM_get_v_of_d:
        fn(dn: *mut ffi::d_node, vns: *mut *mut ffi::v_node, app_ptrs: *mut *mut c_void) -> c_int;
    /// `dimension_system::get_v_of_e(e_node *, int, v_node **, void **)` (0x3af5a0). Refer to `DCM_get_v_of_e`.
    get_v_of_e = "_ZN16dimension_system10get_v_of_eEP6e_nodeiPP6v_nodePPv" => walks::DCM_get_v_of_e:
        fn(en: *mut ffi::e_node, n: c_int, vns: *mut *mut ffi::v_node, app_ptrs: *mut *mut c_void) -> c_int;
    /// `dimension_system::get_v_of_r(r_node *, v_node **, void **)` (0x3af0b0). Refer to `DCM_get_v_of_r`.
    get_v_of_r = "_ZN16dimension_system10get_v_of_rEP6r_nodePP6v_nodePPv" => walks::DCM_get_v_of_r:
        fn(rn: *mut ffi::r_node, vns: *mut *mut ffi::v_node, app_ptrs: *mut *mut c_void) -> c_int;
    /// `dimension_system::set_label(g_node *, const char *)`. Refer to `DCM_set_g_label` (0x39a970).
    set_g_label = "_ZN16dimension_system9set_labelEP6g_nodePKc" => labels::DCM_set_g_label:
        fn(gn: *mut ffi::g_node, text: *const c_char);
    /// `dimension_system::set_label(d_node *, const char *)`. Refer to `DCM_set_d_label` (0x39a980).
    set_d_label = "_ZN16dimension_system9set_labelEP6d_nodePKc" => labels::DCM_set_d_label:
        fn(dn: *mut ffi::d_node, text: *const c_char);
    /// `dimension_system::set_label(r_node *, const char *)`. Refer to `DCM_set_r_label` (0x39a990).
    set_r_label = "_ZN16dimension_system9set_labelEP6r_nodePKc" => labels::DCM_set_r_label:
        fn(rn: *mut ffi::r_node, text: *const c_char);
    /// `dimension_system::set_label(v_node *, const char *)` (0x3a3010). Refer to `DCM_set_v_label` (0x39a9a0).
    set_v_label = "_ZN16dimension_system9set_labelEP6v_nodePKc" => labels::DCM_set_v_label:
        fn(vn: *mut ffi::v_node, text: *const c_char);
    /// `dimension_system::set_label(e_node *, const char *)`. Refer to `DCM_set_e_label` (0x39a9b0).
    set_e_label = "_ZN16dimension_system9set_labelEP6e_nodePKc" => labels::DCM_set_e_label:
        fn(en: *mut ffi::e_node, text: *const c_char);
    /// `dimension_system::set_label(p_node *, const char *)`. Refer to `DCM_set_p_label` (0x39a9c0).
    set_p_label = "_ZN16dimension_system9set_labelEP6p_nodePKc" => labels::DCM_set_p_label:
        fn(pn: *mut ffi::p_node, text: *const c_char);
    /// `dimension_system::reset(g_node *)` (0x3a8a30). Refer to `DCM_reset_g` (0x39acb0).
    reset_g = "_ZN16dimension_system5resetEP6g_node" => labels::DCM_reset_g: fn(gn: *mut ffi::g_node);
    /// `dimension_system::reset(d_node *)`. Refer to `DCM_reset_d` (0x39acc0).
    reset_d = "_ZN16dimension_system5resetEP6d_node" => labels::DCM_reset_d: fn(dn: *mut ffi::d_node);
    /// `dimension_system::reset(r_node *)`. Refer to `DCM_reset_r` (0x39acd0).
    reset_r = "_ZN16dimension_system5resetEP6r_node" => labels::DCM_reset_r: fn(rn: *mut ffi::r_node);
    /// `dimension_system::reset(v_node *)` (0x3a9030). Refer to `DCM_reset_v` (0x39ace0).
    reset_v = "_ZN16dimension_system5resetEP6v_node" => labels::DCM_reset_v: fn(vn: *mut ffi::v_node);
    /// `dimension_system::reset(e_node *)`. Refer to `DCM_reset_e` (0x39acf0).
    reset_e = "_ZN16dimension_system5resetEP6e_node" => labels::DCM_reset_e: fn(en: *mut ffi::e_node);
    /// `dimension_system::reset(p_node *)`. Refer to `DCM_reset_p` (0x39ad00).
    reset_p = "_ZN16dimension_system5resetEP6p_node" => labels::DCM_reset_p: fn(pn: *mut ffi::p_node);
    /// `dimension_system::changed(g_node *, DCM_changed_longevity)`. Refer to `DCM_changed_g` (0x39ac60).
    changed_g = "_ZN16dimension_system7changedEP6g_node21DCM_changed_longevity" => labels::DCM_changed_g:
        fn(gn: *mut ffi::g_node, changed_longevity: ffi::DCM_changed_longevity);
    /// `dimension_system::changed(d_node *, DCM_changed_longevity)`. Refer to `DCM_changed_d` (0x39ac70).
    changed_d = "_ZN16dimension_system7changedEP6d_node21DCM_changed_longevity" => labels::DCM_changed_d:
        fn(dn: *mut ffi::d_node, changed_longevity: ffi::DCM_changed_longevity);
    /// `dimension_system::changed(r_node *, DCM_changed_longevity)`. Refer to `DCM_changed_r` (0x39ac80).
    changed_r = "_ZN16dimension_system7changedEP6r_node21DCM_changed_longevity" => labels::DCM_changed_r:
        fn(rn: *mut ffi::r_node, changed_longevity: ffi::DCM_changed_longevity);
    /// `dimension_system::changed(e_node *, DCM_changed_longevity)`. Refer to `DCM_changed_e` (0x39ac90).
    changed_e = "_ZN16dimension_system7changedEP6e_node21DCM_changed_longevity" => labels::DCM_changed_e:
        fn(en: *mut ffi::e_node, changed_longevity: ffi::DCM_changed_longevity);
}

/// Define a method whose C function takes the first argument of the method before the object, as
/// `DCM_list_g_nodes(n, ds, ...)` does (the C wrapper 0x39aff0 exchanges the two registers).
macro_rules! object_second {
    ($(
        $(#[$doc:meta])*
        $name:ident = $symbol:literal => $target:path: fn($first:ident: $first_ty:ty, $($arg:ident: $ty:ty),*) -> $ret:ty;
    )*) => {$(
        $(#[$doc])*
        ///
        /// # Safety
        ///
        /// `this` must be a live object of a constructor of this library. The other arguments must obey the contract of
        /// the C function.
        #[unsafe(export_name = $symbol)]
        pub unsafe extern "C" fn $name(this: *mut ffi::dimension_system, $first: $first_ty, $($arg: $ty),*) -> $ret {
            // SAFETY: the C function takes the first argument, then the object as its system, then the same arguments
            // in the same sequence. The caller obeys its contract.
            unsafe { $target($first, this, $($arg),*) }
        }
    )*};
}

object_second! {
    /// `dimension_system::list_g_nodes(int, g_node **, void **)` (0x3abdd0). Refer to `DCM_list_g_nodes` (0x39aff0).
    list_g_nodes = "_ZN16dimension_system12list_g_nodesEiPP6g_nodePPv" => walks::DCM_list_g_nodes:
        fn(n: c_int, gns: *mut *mut ffi::g_node, app_ptrs: *mut *mut c_void) -> c_int;
    /// `dimension_system::list_d_nodes(int, d_node **, v_node **, void **)` (0x3ac050). Refer to `DCM_list_d_nodes`
    /// (0x39b000).
    list_d_nodes = "_ZN16dimension_system12list_d_nodesEiPP6d_nodePP6v_nodePPv" => walks::DCM_list_d_nodes:
        fn(n: c_int, dns: *mut *mut ffi::d_node, vns: *mut *mut ffi::v_node, app_ptrs: *mut *mut c_void) -> c_int;
    /// `dimension_system::list_r_nodes(int, r_node **, v_node **, void **)`. Refer to `DCM_list_r_nodes` (0x39b010).
    list_r_nodes = "_ZN16dimension_system12list_r_nodesEiPP6r_nodePP6v_nodePPv" => walks::DCM_list_r_nodes:
        fn(n: c_int, rns: *mut *mut ffi::r_node, vns: *mut *mut ffi::v_node, app_ptrs: *mut *mut c_void) -> c_int;
    /// `dimension_system::list_e_nodes(int, e_node **, void **)`. Refer to `DCM_list_e_nodes` (0x39b020).
    list_e_nodes = "_ZN16dimension_system12list_e_nodesEiPP6e_nodePPv" => walks::DCM_list_e_nodes:
        fn(n: c_int, ens: *mut *mut ffi::e_node, app_ptrs: *mut *mut c_void) -> c_int;
    /// `dimension_system::list_v_nodes(int, v_node **, void **)`. Refer to `DCM_list_v_nodes` (0x39b030).
    list_v_nodes = "_ZN16dimension_system12list_v_nodesEiPP6v_nodePPv" => walks::DCM_list_v_nodes:
        fn(n: c_int, vns: *mut *mut ffi::v_node, app_ptrs: *mut *mut c_void) -> c_int;
    /// `dimension_system::list_p_nodes(int, p_node **, void **)`. Refer to `DCM_list_p_nodes` (0x39b040).
    list_p_nodes = "_ZN16dimension_system12list_p_nodesEiPP6p_nodePPv" => walks::DCM_list_p_nodes:
        fn(n: c_int, pns: *mut *mut ffi::p_node, app_ptrs: *mut *mut c_void) -> c_int;
}

/// Define a method whose C function takes the first two arguments of the method before the object, as
/// `DCM_list_singular_d_nodes(counts, n, ds, ...)` does (the C wrapper 0x39b350 moves the three registers).
macro_rules! object_third {
    ($(
        $(#[$doc:meta])*
        $name:ident = $symbol:literal => $target:path:
            fn($first:ident: $first_ty:ty, $second:ident: $second_ty:ty, $($arg:ident: $ty:ty),*) -> $ret:ty;
    )*) => {$(
        $(#[$doc])*
        ///
        /// # Safety
        ///
        /// `this` must be a live object of a constructor of this library. The other arguments must obey the contract of
        /// the C function.
        #[unsafe(export_name = $symbol)]
        pub unsafe extern "C" fn $name(
            this: *mut ffi::dimension_system,
            $first: $first_ty,
            $second: $second_ty,
            $($arg: $ty),*
        ) -> $ret {
            // SAFETY: the C function takes the first two arguments, then the object as its system, then the same
            // arguments in the same sequence. The caller obeys its contract.
            unsafe { $target($first, $second, this, $($arg),*) }
        }
    )*};
}

object_third! {
    /// `dimension_system::list_singular_d_nodes(int *, int, d_node **, void **)` (0x3b81e0). Refer to
    /// `DCM_list_singular_d_nodes` (0x39b350).
    list_singular_d_nodes = "_ZN16dimension_system21list_singular_d_nodesEPiiPP6d_nodePPv"
        => enquiries::DCM_list_singular_d_nodes:
        fn(counts: *mut c_int, n: c_int, dns: *mut *mut ffi::d_node, app_ptrs: *mut *mut c_void) -> ffi::DCM_dos_status;
    /// `dimension_system::list_singular_r_nodes(int *, int, r_node **, void **)` (0x3b8480). Refer to
    /// `DCM_list_singular_r_nodes` (0x39b360).
    list_singular_r_nodes = "_ZN16dimension_system21list_singular_r_nodesEPiiPP6r_nodePPv"
        => enquiries::DCM_list_singular_r_nodes:
        fn(counts: *mut c_int, n: c_int, rns: *mut *mut ffi::r_node, app_ptrs: *mut *mut c_void) -> ffi::DCM_dos_status;
    /// `dimension_system::list_singular_e_nodes(int *, int, e_node **, void **)` (0x3b8720). Refer to
    /// `DCM_list_singular_e_nodes` (0x39b370).
    list_singular_e_nodes = "_ZN16dimension_system21list_singular_e_nodesEPiiPP6e_nodePPv"
        => enquiries::DCM_list_singular_e_nodes:
        fn(counts: *mut c_int, n: c_int, ens: *mut *mut ffi::e_node, app_ptrs: *mut *mut c_void) -> ffi::DCM_dos_status;
}

forward! {
    /// `dimension_system::is_evaluated()` (0x3b6640). Refer to `DCM_is_evaluated` (0x39ae10).
    is_evaluated = "_ZN16dimension_system12is_evaluatedEv" => enquiries::DCM_is_evaluated:
        fn() -> ffi::DCM_evaluated_outcome;
    /// `dimension_system::measured_value(d_node *, double *)` (0x3b7300). Refer to `DCM_measured_value` (0x39ae80).
    measured_value = "_ZN16dimension_system14measured_valueEP6d_nodePd" => enquiries::DCM_measured_value:
        fn(dn: *mut ffi::d_node, values: *mut f64) -> ffi::DCM_measured_status;
    /// `dimension_system::enquire_winding_angle(d_node *, double *)` (0x3b76c0). Refer to `DCM_enquire_winding_angle`
    /// (0x39ae90).
    enquire_winding_angle = "_ZN16dimension_system21enquire_winding_angleEP6d_nodePd"
        => enquiries::DCM_enquire_winding_angle: fn(dn: *mut ffi::d_node, values: *mut f64) -> c_int;
    /// `dimension_system::underdefined_status(g_node *)` (0x3a4510). Refer to `DCM_underdefined_status` (0x39aa80).
    underdefined_status = "_ZN16dimension_system19underdefined_statusEP6g_node"
        => enquiries::DCM_underdefined_status: fn(gn: *mut ffi::g_node) -> c_int;
    /// `dimension_system::satisfied(d_node *, double, double)` (0x3b7a70). Refer to `DCM_d_satisfied` (0x39aeb0).
    d_satisfied = "_ZN16dimension_system9satisfiedEP6d_nodedd" => enquiries::DCM_d_satisfied:
        fn(dn: *mut ffi::d_node, value1: f64, value2: f64) -> ffi::DCM_satisfied_status;
    /// `dimension_system::satisfied(r_node *, double, double)` (0x3b7c60). Refer to `DCM_r_satisfied` (0x39aed0).
    r_satisfied = "_ZN16dimension_system9satisfiedEP6r_nodedd" => enquiries::DCM_r_satisfied:
        fn(rn: *mut ffi::r_node, value1: f64, value2: f64) -> ffi::DCM_satisfied_status;
    /// `dimension_system::satisfied(e_node *, double, double)` (0x3b7e50). Refer to `DCM_e_satisfied` (0x39aec0).
    e_satisfied = "_ZN16dimension_system9satisfiedEP6e_nodedd" => enquiries::DCM_e_satisfied:
        fn(en: *mut ffi::e_node, value1: f64, value2: f64) -> ffi::DCM_satisfied_status;
    /// `dimension_system::model_satisfied(int, double, double)` (0x3b7880). Refer to `DCM_model_satisfied`
    /// (0x39aea0).
    model_satisfied = "_ZN16dimension_system15model_satisfiedEidd" => enquiries::DCM_model_satisfied:
        fn(n: c_int, value1: f64, value2: f64) -> ffi::DCM_satisfied_status;
    /// `dimension_system::degree_of_singularity(int *)` (0x3b8040). Refer to `DCM_degree_of_singularity` (0x39b340).
    degree_of_singularity = "_ZN16dimension_system21degree_of_singularityEPi" => enquiries::DCM_degree_of_singularity:
        fn(counts: *mut c_int) -> ffi::DCM_dos_status;
    /// `dimension_system::freeze(g_node *)` (0x3a62e0). Refer to `DCM_freeze` (0x39ab80).
    freeze = "_ZN16dimension_system6freezeEP6g_node" => enquiries::DCM_freeze: fn(gn: *mut ffi::g_node);
    /// `dimension_system::erase_all()` (0x39c890). Refer to `DCM_erase_all` (0x39a680).
    erase_all = "_ZN16dimension_system9erase_allEv" => enquiries::DCM_erase_all: fn();
}

forward! {
    /// `dimension_system::journal_by_name(const char *, unsigned int, int)` (0x3b1fb0). Refer to
    /// `DCM_journal_by_name` (0x39b250).
    journal_by_name = "_ZN16dimension_system15journal_by_nameEPKcji" => dcm_capi::journal::DCM_journal_by_name:
        fn(text: *const core::ffi::c_char, n1: core::ffi::c_uint, n2: c_int) -> c_int;
}

forward! {
    /// `dimension_system::debug_xmit(const char *, int, int)` (0x3b0c20). Refer to `DCM_debug_xmit_opts2`
    /// (0x39b220).
    debug_xmit = "_ZN16dimension_system10debug_xmitEPKcii" => dcm_capi::journal::DCM_debug_xmit_opts2:
        fn(text: *const core::ffi::c_char, n1: c_int, n2: c_int) -> c_int;
}

// The methods of this block have a C wrapper that is only a jump to the method (`jmp` with no change of a register).
// Where more C functions call the same method, the comment names the C function that is the jump, and the others,
// which set an argument to a constant value.
forward! {
    /// `dimension_system::add_d(void *, g_node *, v_node *)` (0x39f5f0). Refer to `DCM_add_dv` (0x39a7b0).
    add_dv = "_ZN16dimension_system5add_dEPvP6g_nodeP6v_node" => equations::DCM_add_dv:
        fn(app_ptr: *mut c_void, gn: *mut ffi::g_node, vn: *mut ffi::v_node) -> *mut ffi::d_node;
    /// `dimension_system::add_e(double)` (0x3a06e0). Refer to `DCM_add_e_value` (0x39a840).
    add_e_value = "_ZN16dimension_system5add_eEd" => equations::DCM_add_e_value:
        fn(value: f64) -> *mut ffi::e_node;
    /// `dimension_system::add_e(void *, double)` (0x3a0890). Refer to `DCM_add_e_pointer_value` (0x39a850).
    add_e_pointer_value = "_ZN16dimension_system5add_eEPvd" => equations::DCM_add_e_pointer_value:
        fn(app_ptr: *mut c_void, value: f64) -> *mut ffi::e_node;
    /// `dimension_system::add_v_to_e(double, e_node *, v_node *)` (0x3a0c40). Refer to `DCM_add_v_to_e_value`
    /// (0x39a870).
    add_v_to_e_value = "_ZN16dimension_system10add_v_to_eEdP6e_nodeP6v_node" => equations::DCM_add_v_to_e_value:
        fn(value: f64, en: *mut ffi::e_node, vn: *mut ffi::v_node) -> c_int;
    /// `dimension_system::change_chirality(d_node *, g_node *, g_node *)` (0x3b0e00). Refer to
    /// `DCM_change_chirality_ex` (0x39aef0). `DCM_change_chirality` (0x39aee0) gives null for the second g node.
    change_chirality = "_ZN16dimension_system16change_chiralityEP6d_nodeP6g_nodeS3_"
        => dcm_capi::dimension_enquiries::DCM_change_chirality_ex:
        fn(dn: *mut ffi::d_node, gn1: *mut ffi::g_node, gn2: *mut ffi::g_node) -> ffi::DCM_chirality_status;
    /// `dimension_system::check(DCM_d_type, g_node *, g_node *, g_node *, g_node *)` (0x3a1b80). Refer to
    /// `DCM_check_type` (0x39a8f0).
    check_type = "_ZN16dimension_system5checkE10DCM_d_typeP6g_nodeS2_S2_S2_"
        => dcm_capi::dimension_enquiries::DCM_check_type: fn(
            d_type: ffi::DCM_d_type,
            gn1: *mut ffi::g_node,
            gn2: *mut ffi::g_node,
            gn3: *mut ffi::g_node,
            gn4: *mut ffi::g_node
        ) -> ffi::DCM_check_result;
    /// `dimension_system::check(g_node *, g_node *, double *)` (0x3a1db0). Refer to `DCM_check_directed` (0x39a900).
    check_directed = "_ZN16dimension_system5checkEP6g_nodeS1_Pd"
        => dcm_capi::dimension_enquiries::DCM_check_directed:
        fn(gn1: *mut ffi::g_node, gn2: *mut ffi::g_node, values: *mut f64) -> ffi::DCM_check_result;
    /// `dimension_system::check(void *, g_node *, g_node *, g_node *, g_node *)` (0x3a1930). Refer to
    /// `DCM_check_dimension` (0x39a8e0).
    check_dimension = "_ZN16dimension_system5checkEPvP6g_nodeS2_S2_S2_"
        => dcm_capi::dimension_enquiries::DCM_check_dimension: fn(
            app_ptr: *mut c_void,
            gn1: *mut ffi::g_node,
            gn2: *mut ffi::g_node,
            gn3: *mut ffi::g_node,
            gn4: *mut ffi::g_node
        ) -> ffi::DCM_check_result;
    /// `dimension_system::conic_evaluator(g_node *, double, int, double *)` (0x39f1d0). Refer to `DCM_conic_evaluator`
    /// (0x39a790).
    conic_evaluator = "_ZN16dimension_system15conic_evaluatorEP6g_nodediPd" => conics::DCM_conic_evaluator:
        fn(gn: *mut ffi::g_node, value: f64, n: c_int, values: *mut f64) -> ffi::DCM_conic_status;
    /// `dimension_system::enquire_conic(g_node *, DCM_conic_data *)` (0x39ee30). Refer to `DCM_enquire_conic`
    /// (0x39a770).
    enquire_conic = "_ZN16dimension_system13enquire_conicEP6g_nodeP14DCM_conic_data" => conics::DCM_enquire_conic:
        fn(gn: *mut ffi::g_node, conic_data: *mut ffi::DCM_conic_data) -> ffi::DCM_conic_status;
    /// `dimension_system::transform_conic(g_node *, double (*)[3])` (0x39f010). Refer to `DCM_transform_conic`
    /// (0x39a780).
    transform_conic = "_ZN16dimension_system15transform_conicEP6g_nodePA3_d" => conics::DCM_transform_conic:
        fn(gn: *mut ffi::g_node, mat: *mut [f64; 3]) -> ffi::DCM_conic_status;
    /// `dimension_system::enquire_maths_frustum_functions(DCM_maths_frustum_functions *)` (0x3b1cc0). Refer to
    /// `DCM_enquire_maths_frustum_functions` (0x39af70).
    enquire_maths_frustum_functions
        = "_ZN16dimension_system31enquire_maths_frustum_functionsEP27DCM_maths_frustum_functions"
        => system::DCM_enquire_maths_frustum_functions:
        fn(maths_frustum_functions: *mut ffi::DCM_maths_frustum_functions);
    /// `dimension_system::register_maths_frustum_functions(DCM_maths_frustum_functions *)` (0x3b18f0). Refer to
    /// `DCM_register_maths_frustum_functions` (0x39af50).
    register_maths_frustum_functions
        = "_ZN16dimension_system32register_maths_frustum_functionsEP27DCM_maths_frustum_functions"
        => system::DCM_register_maths_frustum_functions:
        fn(maths_frustum_functions: *mut ffi::DCM_maths_frustum_functions) -> c_int;
    /// `dimension_system::equal_distance_help_parameter(g_node *, g_node *, d_node *, double *)` (0x3a5900). Refer to
    /// `DCM_equal_distance_help_parameter` (0x39ab30).
    equal_distance_help_parameter = "_ZN16dimension_system29equal_distance_help_parameterEP6g_nodeS1_P6d_nodePd"
        => dcm_capi::dimension_enquiries::DCM_equal_distance_help_parameter:
        fn(gn1: *mut ffi::g_node, gn2: *mut ffi::g_node, dn: *mut ffi::d_node, value: *mut f64) -> c_int;
    /// `dimension_system::equal_distance_help_point(g_node *, g_node *, d_node *, double *)` (0x3a5710). Refer to
    /// `DCM_equal_distance_help_point` (0x39ab20).
    equal_distance_help_point = "_ZN16dimension_system25equal_distance_help_pointEP6g_nodeS1_P6d_nodePd"
        => dcm_capi::dimension_enquiries::DCM_equal_distance_help_point:
        fn(gn1: *mut ffi::g_node, gn2: *mut ffi::g_node, dn: *mut ffi::d_node, point: *mut f64);
    /// `dimension_system::help_point(g_node *, d_node *, double *)` (0x3a5160). Refer to `DCM_help_point` (0x39aaf0).
    help_point = "_ZN16dimension_system10help_pointEP6g_nodeP6d_nodePd"
        => dcm_capi::dimension_enquiries::DCM_help_point:
        fn(gn: *mut ffi::g_node, dn: *mut ffi::d_node, point: *mut f64);
    /// `dimension_system::underdefined_dof(g_node *, int *, int *, int *, int *, DCM_dof_info_type *, double *,
    /// DCM_dof_info_type *, double *)` (0x3a46b0). Refer to `DCM_underdefined_dof` (0x39aa90).
    underdefined_dof = "_ZN16dimension_system16underdefined_dofEP6g_nodePiS2_S2_S2_P17DCM_dof_info_typePdS4_S5_"
        => dcm_capi::dimension_enquiries::DCM_underdefined_dof: fn(
            gn: *mut ffi::g_node,
            counts1: *mut c_int,
            counts2: *mut c_int,
            counts3: *mut c_int,
            counts4: *mut c_int,
            dof_info_type1: *mut ffi::DCM_dof_info_type,
            values1: *mut f64,
            dof_info_type2: *mut ffi::DCM_dof_info_type,
            values2: *mut f64
        ) -> ffi::DCM_dof_result_status;
    /// `dimension_system::evaluate_partitions(int, void **, int, g_node **, DCM_solving_mode)` (0x3a9690). Refer to
    /// `DCM_evaluate_partitions` (0x39abc0).
    evaluate_partitions = "_ZN16dimension_system19evaluate_partitionsEiPPviPP6g_node16DCM_solving_mode"
        => solve_lists::DCM_evaluate_partitions: fn(
            n1: c_int,
            app_ptrs: *mut *mut c_void,
            n2: c_int,
            gns: *mut *mut ffi::g_node,
            solving_mode: ffi::DCM_solving_mode
        ) -> ffi::DCM_evaluation_type;
    /// `dimension_system::re_evaluate_partitions(int, void **, int, g_node **, int, DCM_solving_mode)` (0x3aa130).
    /// Refer to `DCM_re_evaluate_partitions` (0x39ac50).
    re_evaluate_partitions = "_ZN16dimension_system22re_evaluate_partitionsEiPPviPP6g_nodei16DCM_solving_mode"
        => solve_lists::DCM_re_evaluate_partitions: fn(
            n1: c_int,
            app_ptrs: *mut *mut c_void,
            n2: c_int,
            gns: *mut *mut ffi::g_node,
            n3: c_int,
            solving_mode: ffi::DCM_solving_mode
        ) -> ffi::DCM_evaluation_type;
    /// `dimension_system::undo_evaluation_partitions(int, void **, DCM_undo_mode)` (0x3aad90). Refer to
    /// `DCM_undo_evaluation_partitions` (0x39add0).
    undo_evaluation_partitions = "_ZN16dimension_system26undo_evaluation_partitionsEiPPv13DCM_undo_mode"
        => solve_lists::DCM_undo_evaluation_partitions:
        fn(n: c_int, app_ptrs: *mut *mut c_void, undo_mode: ffi::DCM_undo_mode);
    /// `dimension_system::dynamic_evaluate_partitions(int, void **, int, g_node **, double (**)[3], double *,
    /// DCM_dragging_transformation *, DCM_dragging_result *, DCM_dragging_option, DCM_solving_mode)` (0x3a7bf0).
    /// Refer to `DCM_dynamic_evaluate_partitionsg` (0x39ada0).
    dynamic_evaluate_partitions = "_ZN16dimension_system27dynamic_evaluate_partitionsEiPPviPP6g_nodePPA3_dPdP27DCM_dragging_transformationP19DCM_dragging_result19DCM_dragging_option16DCM_solving_mode"
        => solve_lists::DCM_dynamic_evaluate_partitionsg: fn(
            n1: c_int,
            app_ptrs: *mut *mut c_void,
            n2: c_int,
            gns: *mut *mut ffi::g_node,
            mats: *mut *mut [f64; 3],
            values: *mut f64,
            dragging_transformation: *mut ffi::DCM_dragging_transformation,
            dragging_result: *mut ffi::DCM_dragging_result,
            dragging_option: ffi::DCM_dragging_option,
            solving_mode: ffi::DCM_solving_mode
        ) -> ffi::DCM_evaluation_type;
    /// `dimension_system::move_and_evaluate(int, g_node **, double (**)[3], double *, double *, DCM_solving_mode)`
    /// (0x3a8320). Refer to `DCM_move_and_evaluate` (0x39adb0).
    move_and_evaluate = "_ZN16dimension_system17move_and_evaluateEiPP6g_nodePPA3_dPdS6_16DCM_solving_mode"
        => solve_lists::DCM_move_and_evaluate: fn(
            n: c_int,
            gns: *mut *mut ffi::g_node,
            mats: *mut *mut [f64; 3],
            values1: *mut f64,
            values2: *mut f64,
            solving_mode: ffi::DCM_solving_mode
        ) -> ffi::DCM_m_and_e_outcome;
    /// `dimension_system::next_re_evaluate_type(int, g_node **, DCM_solving_mode)` (0x3b6350). Refer to
    /// `DCM_next_re_evaluate_type_mode` (0x39adf0).
    next_re_evaluate_type = "_ZN16dimension_system21next_re_evaluate_typeEiPP6g_node16DCM_solving_mode"
        => solve_lists::DCM_next_re_evaluate_type_mode:
        fn(n: c_int, gns: *mut *mut ffi::g_node, solving_mode: ffi::DCM_solving_mode) -> ffi::DCM_evaluation_type;
    /// `dimension_system::old_re_evaluate(int, g_node **, int, DCM_solving_mode)` (0x3a9a40). Refer to
    /// `DCM_old_re_evaluate_mode` (0x39ac00). `DCM_old_re_evaluate` (0x39abd0) and `DCM_old_re_evaluate_sr`
    /// (0x39abf0) give `DCM_STANDARD_SOLVE`, and the first also gives no list.
    old_re_evaluate = "_ZN16dimension_system15old_re_evaluateEiPP6g_nodei16DCM_solving_mode"
        => solve_lists::DCM_old_re_evaluate_mode:
        fn(n1: c_int, gns: *mut *mut ffi::g_node, n2: c_int, solving_mode: ffi::DCM_solving_mode) -> c_int;
    /// `dimension_system::old_transform_and_evaluate(int, g_node **, double (*)[3], double *, DCM_dragging_option,
    /// DCM_dragging_result *, DCM_solving_mode)` (0x3a6460). Refer to `DCM_old_transform_and_evaluate_mode`
    /// (0x39ad40). `DCM_old_transform_and_evaluate` (0x39ad20) gives `DCM_STANDARD_SOLVE`.
    old_transform_and_evaluate = "_ZN16dimension_system26old_transform_and_evaluateEiPP6g_nodePA3_dPd19DCM_dragging_optionP19DCM_dragging_result16DCM_solving_mode"
        => solve_lists::DCM_old_transform_and_evaluate_mode: fn(
            n: c_int,
            gns: *mut *mut ffi::g_node,
            mat: *mut [f64; 3],
            values: *mut f64,
            dragging_option: ffi::DCM_dragging_option,
            dragging_result: *mut ffi::DCM_dragging_result,
            solving_mode: ffi::DCM_solving_mode
        ) -> c_int;
    /// `dimension_system::old_transform_and_evaluate(int, g_node **, double (**)[3], double *, DCM_dragging_option,
    /// DCM_dragging_result *, DCM_solving_mode)` (0x3a6910). Refer to `DCM_old_transform_and_eval2_mode` (0x39ad70).
    /// `DCM_old_transform_and_evaluate2` (0x39ad50) gives `DCM_STANDARD_SOLVE`.
    old_transform_and_evaluate2 = "_ZN16dimension_system26old_transform_and_evaluateEiPP6g_nodePPA3_dPd19DCM_dragging_optionP19DCM_dragging_result16DCM_solving_mode"
        => solve_lists::DCM_old_transform_and_eval2_mode: fn(
            n: c_int,
            gns: *mut *mut ffi::g_node,
            mats: *mut *mut [f64; 3],
            values: *mut f64,
            dragging_option: ffi::DCM_dragging_option,
            dragging_result: *mut ffi::DCM_dragging_result,
            solving_mode: ffi::DCM_solving_mode
        ) -> c_int;
    /// `dimension_system::old_transform_and_evaluate(int, g_node **, double (**)[3], double *,
    /// DCM_dragging_transformation *, DCM_dragging_option, DCM_dragging_result *, DCM_solving_mode)` (0x3a6e80). Refer
    /// to `DCM_old_transform_and_evaluate3` (0x39ad80).
    old_transform_and_evaluate3 = "_ZN16dimension_system26old_transform_and_evaluateEiPP6g_nodePPA3_dPdP27DCM_dragging_transformation19DCM_dragging_optionP19DCM_dragging_result16DCM_solving_mode"
        => solve_lists::DCM_old_transform_and_evaluate3: fn(
            n: c_int,
            gns: *mut *mut ffi::g_node,
            mats: *mut *mut [f64; 3],
            values: *mut f64,
            dragging_transformation: *mut ffi::DCM_dragging_transformation,
            dragging_option: ffi::DCM_dragging_option,
            dragging_result: *mut ffi::DCM_dragging_result,
            solving_mode: ffi::DCM_solving_mode
        ) -> c_int;
    /// `dimension_system::journal(const char *)` (0x3b2670). Refer to `DCM_journal2` (0x39b240). `DCM_journal`
    /// (0x39b230) gives the file name `dcm.jou`.
    journal = "_ZN16dimension_system7journalEPKc" => dcm_capi::journal::DCM_journal2: fn(text: *const c_char) -> c_int;
    /// `dimension_system::journal_by_ptr(DCM2_file *, unsigned int, int)` (0x3b22d0). Refer to `DCM_journal_by_ptr`
    /// (0x39b260).
    journal_by_ptr = "_ZN16dimension_system14journal_by_ptrEP9DCM2_fileji" => dcm_capi::journal::DCM_journal_by_ptr:
        fn(file: *mut ffi::DCM2_file, n1: core::ffi::c_uint, n2: c_int) -> c_int;
    /// `dimension_system::move_to_set(g_node *, g_node *)` (0x3a15d0). Refer to `DCM_move_to_set` (0x39a8c0).
    move_to_set = "_ZN16dimension_system11move_to_setEP6g_nodeS1_" => edit::DCM_move_to_set:
        fn(gn: *mut ffi::g_node, set: *mut ffi::g_node) -> c_int;
    /// `dimension_system::pattern_value(g_node *)` (0x3a37b0). Refer to `DCM_pattern_value` (0x39aa00).
    pattern_value = "_ZN16dimension_system13pattern_valueEP6g_node" => dcm_capi::transforms::DCM_pattern_value:
        fn(gn: *mut ffi::g_node) -> f64;
    /// `dimension_system::pattern_2d_value(g_node *, double *, double *)` (0x3a3960). Refer to `DCM_pattern_2d_value`
    /// (0x39a9f0).
    pattern_2d_value = "_ZN16dimension_system16pattern_2d_valueEP6g_nodePdS2_"
        => dcm_capi::transforms::DCM_pattern_2d_value:
        fn(gn: *mut ffi::g_node, values1: *mut f64, values2: *mut f64);
    /// `dimension_system::query_copy_transform(g_node *, double (*)[3])` (0x3a35f0). Refer to
    /// `DCM_query_copy_transform` (0x39a9e0).
    query_copy_transform = "_ZN16dimension_system20query_copy_transformEP6g_nodePA3_d"
        => dcm_capi::transforms::DCM_query_copy_transform: fn(gn: *mut ffi::g_node, mat: *mut [f64; 3]) -> c_int;
    /// `dimension_system::transform(g_node *, double (*)[3], double *, double *, double *, double *)` (0x3a4b00). Refer
    /// to `DCM_enquire_transform2` (0x39aab0). `DCM_enquire_transform` (0x39aaa0) gives null for the last value.
    transform = "_ZN16dimension_system9transformEP6g_nodePA3_dPdS4_S4_S4_"
        => dcm_capi::transforms::DCM_enquire_transform2: fn(
            gn: *mut ffi::g_node,
            mat: *mut [f64; 3],
            values1: *mut f64,
            values2: *mut f64,
            values3: *mut f64,
            values4: *mut f64
        ) -> c_int;
    /// `dimension_system::transform_from_initial(g_node *, double (*)[3], double *, double *, double *, double *)`
    /// (0x3a4d80). Refer to `DCM_enquire_transform_from_initial2` (0x39aad0). `DCM_enquire_transform_from_initial`
    /// (0x39aac0) gives null for the last value.
    transform_from_initial = "_ZN16dimension_system22transform_from_initialEP6g_nodePA3_dPdS4_S4_S4_"
        => dcm_capi::transforms::DCM_enquire_transform_from_initial2: fn(
            gn: *mut ffi::g_node,
            mat: *mut [f64; 3],
            values1: *mut f64,
            values2: *mut f64,
            values3: *mut f64,
            values4: *mut f64
        ) -> c_int;
    /// `dimension_system::query_offset_distance(g_node *, DCM_offset_side *)` (0x3a33d0). Refer to
    /// `DCM_query_offset_distance` (0x39a9d0).
    query_offset_distance = "_ZN16dimension_system21query_offset_distanceEP6g_nodeP15DCM_offset_side"
        => offsets::DCM_query_offset_distance: fn(gn: *mut ffi::g_node, side: *mut ffi::DCM_offset_side) -> f64;
    /// `dimension_system::run_single_task(void *, int)` (0x3abc20). Refer to `DCM_run_single_task` (0x39afe0).
    run_single_task = "_ZN16dimension_system15run_single_taskEPvi" => dcm_capi::tasks::DCM_run_single_task:
        fn(tasks: *mut c_void, n: c_int) -> ffi::DCM_task_outcome;
    /// `dimension_system::set_non_algebraic(int)` (0x3b0a80). Refer to `DCM_set_non_algebraic` (0x39ad10).
    set_non_algebraic = "_ZN16dimension_system17set_non_algebraicEi" => query::DCM_set_non_algebraic: fn(n: c_int);
    /// `dimension_system::spline_discontinuities(g_node *, int, int *, double *)` (0x39e780). Refer to
    /// `DCM_spline_discontinuities` (0x39a740).
    spline_discontinuities = "_ZN16dimension_system22spline_discontinuitiesEP6g_nodeiPiPd"
        => curves::DCM_spline_discontinuities:
        fn(gn: *mut ffi::g_node, n: c_int, counts: *mut c_int, values: *mut f64) -> ffi::DCM_bs_status;
    /// `dimension_system::spline_parameter_limits(g_node *, double *, double *)` (0x39e350). Refer to
    /// `DCM_spline_parameter_limits` (0x39a720).
    spline_parameter_limits = "_ZN16dimension_system23spline_parameter_limitsEP6g_nodePdS2_"
        => curves::DCM_spline_parameter_limits:
        fn(gn: *mut ffi::g_node, min: *mut f64, max: *mut f64) -> ffi::DCM_bs_status;
    /// `dimension_system::transform_spline(g_node *, double (*)[3])` (0x39e190). Refer to `DCM_transform_spline`
    /// (0x39a710).
    transform_spline = "_ZN16dimension_system16transform_splineEP6g_nodePA3_d" => curves::DCM_transform_spline:
        fn(gn: *mut ffi::g_node, mat: *mut [f64; 3]) -> ffi::DCM_bs_status;
    /// `dimension_system::update_extensions(g_node *)` (0x3a1790). Refer to `DCM_update_extensions` (0x39a8d0).
    update_extensions = "_ZN16dimension_system17update_extensionsEP6g_node" => curves::DCM_update_extensions:
        fn(gn: *mut ffi::g_node) -> core::ffi::c_uint;
    /// `dimension_system::autoconstrain(double, double, int, g_node **, int, g_node **, int, g_node **, int,
    /// g_node **, int, g_node **, int, g_node **, int)` (0x3b4360). Refer to `DCM_autoconstrain` (0x39b320).
    autoconstrain = "_ZN16dimension_system13autoconstrainEddiPP6g_nodeiS2_iS2_iS2_iS2_iS2_i"
        => dcm_capi::autoconstrain::DCM_autoconstrain: fn(
            value1: f64,
            value2: f64,
            n1: c_int,
            gns1: *mut *mut ffi::g_node,
            n2: c_int,
            gns2: *mut *mut ffi::g_node,
            n3: c_int,
            gns3: *mut *mut ffi::g_node,
            n4: c_int,
            gns4: *mut *mut ffi::g_node,
            n5: c_int,
            gns5: *mut *mut ffi::g_node,
            n6: c_int,
            gns6: *mut *mut ffi::g_node,
            n7: c_int
        ) -> ffi::DCM_autocon_result;
    /// `dimension_system::autoconstrain(DCM_autocon_options *)` (0x3b4de0). Refer to `DCM_autoconstrain2` (0x39b330).
    autoconstrain2 = "_ZN16dimension_system13autoconstrainEP19DCM_autocon_options"
        => dcm_capi::autoconstrain::DCM_autoconstrain2:
        fn(autocon_options: *mut ffi::DCM_autocon_options) -> ffi::DCM_autocon_result;
    /// `dimension_system::autodimension()` (0x3b3080). `DCM_autodimension` (0x39b2a0) is a jump to the method.
    autodimension = "_ZN16dimension_system13autodimensionEv"
        => dcm_capi::autodimension::DCM_autodimension: fn() -> ffi::DCM_autodim_status;
    /// `dimension_system::autodimension(DCM_autodim_options *)` (0x3b3200). `DCM_autodimension2` (0x39b2b0) is a jump
    /// to the method.
    autodimension2 = "_ZN16dimension_system13autodimensionEP19DCM_autodim_options"
        => dcm_capi::autodimension::DCM_autodimension2:
        fn(autodim_options: *mut ffi::DCM_autodim_options) -> ffi::DCM_autodim_status;
    /// `dimension_system::add_autodimension_mask(DCM_autodim_g_type, DCM_autodim_g_type, DCM_autodim_d_type,
    /// DCM_autodim_mask_option, int, g_node **, g_node **, double *, g_node *)` (0x3b33d0).
    /// `DCM_add_autodimension_mask` (0x39b2c0) is a jump to the method.
    add_autodimension_mask
        = "_ZN16dimension_system22add_autodimension_maskE18DCM_autodim_g_typeS0_18DCM_autodim_d_type23DCM_autodim_mask_optioniPP6g_nodeS5_PdS4_"
        => dcm_capi::autodimension::DCM_add_autodimension_mask: fn(
            autodim_g_type1: ffi::DCM_autodim_g_type,
            autodim_g_type2: ffi::DCM_autodim_g_type,
            autodim_d_type: ffi::DCM_autodim_d_type,
            autodim_mask_option: ffi::DCM_autodim_mask_option,
            n: c_int,
            gns1: *mut *mut ffi::g_node,
            gns2: *mut *mut ffi::g_node,
            values: *mut f64,
            gn: *mut ffi::g_node
        );
    /// `dimension_system::deduce_constraints(double, double, DCM_d_type)` (0x3b3810). Refer to
    /// `DCM_deduce_constraints0` (0x39b2d0).
    deduce_constraints0 = "_ZN16dimension_system18deduce_constraintsEdd10DCM_d_type"
        => dcm_capi::deduce::DCM_deduce_constraints0: fn(value1: f64, value2: f64, d_type: ffi::DCM_d_type) -> c_int;
    /// `dimension_system::deduce_constraints(double, double, DCM_d_type, g_node *)` (0x3b3a00). Refer to
    /// `DCM_deduce_constraints1` (0x39b2e0).
    deduce_constraints1 = "_ZN16dimension_system18deduce_constraintsEdd10DCM_d_typeP6g_node"
        => dcm_capi::deduce::DCM_deduce_constraints1:
        fn(value1: f64, value2: f64, d_type: ffi::DCM_d_type, gn: *mut ffi::g_node) -> c_int;
    /// `dimension_system::deduce_constraints(double, double, DCM_d_type, g_node *, g_node *)` (0x3b3c20). Refer to
    /// `DCM_deduce_constraints2` (0x39b2f0).
    deduce_constraints2 = "_ZN16dimension_system18deduce_constraintsEdd10DCM_d_typeP6g_nodeS2_"
        => dcm_capi::deduce::DCM_deduce_constraints2: fn(
            value1: f64,
            value2: f64,
            d_type: ffi::DCM_d_type,
            gn1: *mut ffi::g_node,
            gn2: *mut ffi::g_node
        ) -> c_int;
    /// `dimension_system::deduce_constraints(double, double, DCM_d_type, g_node *, g_node *, g_node *)` (0x3b3e60).
    /// Refer to `DCM_deduce_constraints3` (0x39b300).
    deduce_constraints3 = "_ZN16dimension_system18deduce_constraintsEdd10DCM_d_typeP6g_nodeS2_S2_"
        => dcm_capi::deduce::DCM_deduce_constraints3: fn(
            value1: f64,
            value2: f64,
            d_type: ffi::DCM_d_type,
            gn1: *mut ffi::g_node,
            gn2: *mut ffi::g_node,
            gn3: *mut ffi::g_node
        ) -> c_int;
    /// `dimension_system::deduce_constraints(double, double, DCM_d_type, g_node *, g_node *, g_node *, g_node *)`
    /// (0x3b40d0). Refer to `DCM_deduce_constraints4` (0x39b310).
    deduce_constraints4 = "_ZN16dimension_system18deduce_constraintsEdd10DCM_d_typeP6g_nodeS2_S2_S2_"
        => dcm_capi::deduce::DCM_deduce_constraints4: fn(
            value1: f64,
            value2: f64,
            d_type: ffi::DCM_d_type,
            gn1: *mut ffi::g_node,
            gn2: *mut ffi::g_node,
            gn3: *mut ffi::g_node,
            gn4: *mut ffi::g_node
        ) -> c_int;
}
