//! A stub for each of the 30 methods of the 50 COMSOL imports that the core does not support. A stub writes the name of
//! its method to the standard error stream and stops the process. Thus no stub can give an incorrect result.
//!
//! The C wrapper of each of these methods is a stub of `dcm-capi` too. A test of this module makes sure of that fact.
//! When `dcm-capi` implements a C wrapper, the test fails. Then move the method to [`crate::methods`], where it calls
//! the C function with the same arguments.

use core::ffi::{c_int, c_void};

use dcm_types::ffi;

/// The facts of one stub.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stub {
    /// The mangled name
    pub symbol: &'static str,
    /// The demangled name, which the stub writes
    pub method: &'static str,
    /// The C function of the original that calls the same method with the same arguments
    pub wrapper: &'static str,
}

/// Define the stubs and the table [`STUBS`].
macro_rules! stubs {
    ($(
        $(#[$doc:meta])*
        $name:ident = $symbol:literal, $method:literal, $wrapper:literal: fn($($arg:ident: $ty:ty),*) $(-> $ret:ty)?;
    )*) => {
        $(
            $(#[$doc])*
            #[unsafe(export_name = $symbol)]
            pub extern "C" fn $name(this: *mut ffi::dimension_system, $($arg: $ty),*) $(-> $ret)? {
                let _ = (this, $($arg),*);
                crate::not_implemented($method)
            }
        )*

        /// Each stub of this module, in the sequence of the definitions.
        pub const STUBS: &[Stub] = &[$(Stub { symbol: $symbol, method: $method, wrapper: $wrapper }),*];
    };
}

stubs! {
    /// `dimension_system::add_copy_g(void *, g_node *)` (0x39cdd0).
    add_copy_g = "_ZN16dimension_system10add_copy_gEPvP6g_node",
        "dimension_system::add_copy_g(void *, g_node *)", "DCM_add_copy_g":
        fn(app_ptr: *mut c_void, gn: *mut ffi::g_node) -> *mut ffi::g_node;
    /// `dimension_system::add_d(void *, g_node *, g_node *, g_node *)` (0x39f7e0).
    add_d3 = "_ZN16dimension_system5add_dEPvP6g_nodeS2_S2_",
        "dimension_system::add_d(void *, g_node *, g_node *, g_node *)", "DCM_add_d3":
        fn(app_ptr: *mut c_void, gn1: *mut ffi::g_node, gn2: *mut ffi::g_node, gn3: *mut ffi::g_node) -> *mut ffi::d_node;
    /// `dimension_system::add_d(void *, g_node *, g_node *, g_node *, g_node *)` (0x39f9f0).
    add_d4 = "_ZN16dimension_system5add_dEPvP6g_nodeS2_S2_S2_",
        "dimension_system::add_d(void *, g_node *, g_node *, g_node *, g_node *)", "DCM_add_d4":
        fn(
            app_ptr: *mut c_void,
            gn1: *mut ffi::g_node,
            gn2: *mut ffi::g_node,
            gn3: *mut ffi::g_node,
            gn4: *mut ffi::g_node
        ) -> *mut ffi::d_node;
    /// `dimension_system::add_d(void *, p_node *, p_node *)` (0x39fc50).
    add_dp = "_ZN16dimension_system5add_dEPvP6p_nodeS2_",
        "dimension_system::add_d(void *, p_node *, p_node *)", "DCM_add_dp":
        fn(app_ptr: *mut c_void, pn1: *mut ffi::p_node, pn2: *mut ffi::p_node) -> *mut ffi::d_node;
    /// `dimension_system::add_e(void *)` (0x3a0540).
    add_e = "_ZN16dimension_system5add_eEPv", "dimension_system::add_e(void *)", "DCM_add_e":
        fn(app_ptr: *mut c_void) -> *mut ffi::e_node;
    /// `dimension_system::add_g_to_e(void *, e_node *, g_node *)` (0x3a0e30).
    add_g_to_e = "_ZN16dimension_system10add_g_to_eEPvP6e_nodeP6g_node",
        "dimension_system::add_g_to_e(void *, e_node *, g_node *)", "DCM_add_g_to_e":
        fn(app_ptr: *mut c_void, en: *mut ffi::e_node, gn: *mut ffi::g_node) -> c_int;
    /// `dimension_system::add_p_to_e(void *, e_node *, p_node *)` (0x3a1010).
    add_p_to_e = "_ZN16dimension_system10add_p_to_eEPvP6e_nodeP6p_node",
        "dimension_system::add_p_to_e(void *, e_node *, p_node *)", "DCM_add_p_to_e":
        fn(app_ptr: *mut c_void, en: *mut ffi::e_node, pn: *mut ffi::p_node) -> c_int;
    /// `dimension_system::add_v_to_e(void *, e_node *, v_node *)` (0x3a0a60).
    add_v_to_e = "_ZN16dimension_system10add_v_to_eEPvP6e_nodeP6v_node",
        "dimension_system::add_v_to_e(void *, e_node *, v_node *)", "DCM_add_v_to_e":
        fn(app_ptr: *mut c_void, en: *mut ffi::e_node, vn: *mut ffi::v_node) -> c_int;
    /// `dimension_system::add_pattern(void *, g_node *)` (0x3a1230).
    add_pattern = "_ZN16dimension_system11add_patternEPvP6g_node",
        "dimension_system::add_pattern(void *, g_node *)", "DCM_add_pattern":
        fn(app_ptr: *mut c_void, gn: *mut ffi::g_node) -> *mut ffi::g_node;
    /// `dimension_system::add_pattern_2d(void *, g_node *, g_node *)` (0x3a13f0).
    add_pattern_2d = "_ZN16dimension_system14add_pattern_2dEPvP6g_nodeS2_",
        "dimension_system::add_pattern_2d(void *, g_node *, g_node *)", "DCM_add_pattern_2d":
        fn(app_ptr: *mut c_void, gn1: *mut ffi::g_node, gn2: *mut ffi::g_node) -> *mut ffi::g_node;
    /// `dimension_system::add_spline_g(void *, DCM_bs_data *, DCM_bs_status *)` (0x39cf90).
    add_spline_g = "_ZN16dimension_system12add_spline_gEPvP11DCM_bs_dataP13DCM_bs_status",
        "dimension_system::add_spline_g(void *, DCM_bs_data *, DCM_bs_status *)", "DCM_add_spline_g":
        fn(app_ptr: *mut c_void, bs_data: *mut ffi::DCM_bs_data, bs_status: *mut ffi::DCM_bs_status) -> *mut ffi::g_node;
    /// `dimension_system::add_relative_transform(void *)` (0x39d210).
    add_relative_transform = "_ZN16dimension_system22add_relative_transformEPv",
        "dimension_system::add_relative_transform(void *)", "DCM_add_relative_transform":
        fn(app_ptr: *mut c_void) -> *mut ffi::g_node;
    /// `dimension_system::add_v(void *)` (0x3a0020).
    add_v = "_ZN16dimension_system5add_vEPv", "dimension_system::add_v(void *)", "DCM_add_v":
        fn(app_ptr: *mut c_void) -> *mut ffi::v_node;
    /// `dimension_system::add_v(void *, d_node *)` (0x3a01c0).
    add_vd = "_ZN16dimension_system5add_vEPvP6d_node", "dimension_system::add_v(void *, d_node *)", "DCM_add_vd":
        fn(app_ptr: *mut c_void, dn: *mut ffi::d_node) -> *mut ffi::v_node;
    /// `dimension_system::add_v(void *, r_node *)` (0x3a0380).
    add_vr = "_ZN16dimension_system5add_vEPvP6r_node", "dimension_system::add_v(void *, r_node *)", "DCM_add_vr":
        fn(app_ptr: *mut c_void, rn: *mut ffi::r_node) -> *mut ffi::v_node;
    /// `dimension_system::constraint_balance(int *, int *, int *)` (0x3aafc0).
    constraint_balance = "_ZN16dimension_system18constraint_balanceEPiS0_S0_",
        "dimension_system::constraint_balance(int *, int *, int *)", "DCM_constraint_balance":
        fn(counts1: *mut c_int, counts2: *mut c_int, counts3: *mut c_int) -> ffi::DCM_constraint_balance_result;
    /// `dimension_system::erase(e_node *)` (0x3a25b0).
    erase_e = "_ZN16dimension_system5eraseEP6e_node", "dimension_system::erase(e_node *)", "DCM_erase_e":
        fn(en: *mut ffi::e_node);
    /// `dimension_system::erase(p_node *)` (0x3a2730).
    erase_p = "_ZN16dimension_system5eraseEP6p_node", "dimension_system::erase(p_node *)", "DCM_erase_p":
        fn(pn: *mut ffi::p_node);
    /// `dimension_system::erase(v_node *)` (0x3a2430).
    erase_v = "_ZN16dimension_system5eraseEP6v_node", "dimension_system::erase(v_node *)", "DCM_erase_v":
        fn(vn: *mut ffi::v_node);
    /// `dimension_system::fix(p_node *)` (0x3a6140).
    fix_p = "_ZN16dimension_system3fixEP6p_node", "dimension_system::fix(p_node *)", "DCM_fix_p":
        fn(pn: *mut ffi::p_node);
    /// `dimension_system::help_parameter(g_node *, d_node *)` (0x3a5320).
    help_parameter = "_ZN16dimension_system14help_parameterEP6g_nodeP6d_node",
        "dimension_system::help_parameter(g_node *, d_node *)", "DCM_help_parameter":
        fn(gn: *mut ffi::g_node, dn: *mut ffi::d_node) -> f64;
    /// `dimension_system::help_parameters(d_node *, double *)` (0x3a5500).
    help_parameters = "_ZN16dimension_system15help_parametersEP6d_nodePd",
        "dimension_system::help_parameters(d_node *, double *)", "DCM_help_parameters":
        fn(dn: *mut ffi::d_node, values: *mut f64) -> c_int;
    /// `dimension_system::parameter_node(void *, g_node *, d_node *)` (0x3a5ba0).
    parameter_node = "_ZN16dimension_system14parameter_nodeEPvP6g_nodeP6d_node",
        "dimension_system::parameter_node(void *, g_node *, d_node *)", "DCM_parameter_node":
        fn(app_ptr: *mut c_void, gn: *mut ffi::g_node, dn: *mut ffi::d_node) -> *mut ffi::p_node;
    /// `dimension_system::parameter_node(void *, d_node *, DCM_constraint_end)` (0x3a5db0).
    parameter_node_at_end = "_ZN16dimension_system14parameter_nodeEPvP6d_node18DCM_constraint_end",
        "dimension_system::parameter_node(void *, d_node *, DCM_constraint_end)", "DCM_parameter_node_at_end":
        fn(app_ptr: *mut c_void, dn: *mut ffi::d_node, constraint_end: ffi::DCM_constraint_end) -> *mut ffi::p_node;
    /// `dimension_system::replace_spline(g_node *, DCM_bs_data *)` (0x39d950).
    replace_spline = "_ZN16dimension_system14replace_splineEP6g_nodeP11DCM_bs_data",
        "dimension_system::replace_spline(g_node *, DCM_bs_data *)", "DCM_replace_spline":
        fn(gn: *mut ffi::g_node, bs_data: *mut ffi::DCM_bs_data) -> ffi::DCM_bs_status;
    /// `dimension_system::spline_evaluator(g_node *, double, int, DCM_discontinuity_side, double *)` (0x39e530).
    spline_evaluator = "_ZN16dimension_system16spline_evaluatorEP6g_nodedi22DCM_discontinuity_sidePd",
        "dimension_system::spline_evaluator(g_node *, double, int, DCM_discontinuity_side, double *)",
        "DCM_spline_evaluator":
        fn(
            gn: *mut ffi::g_node,
            value: f64,
            n: c_int,
            discontinuity_side: ffi::DCM_discontinuity_side,
            values: *mut f64
        ) -> ffi::DCM_bs_status;
    /// `dimension_system::status(e_node *)` (0x3a4000).
    status_e = "_ZN16dimension_system6statusEP6e_node", "dimension_system::status(e_node *)", "DCM_status_e":
        fn(en: *mut ffi::e_node) -> ffi::d_node_status;
    /// `dimension_system::status(p_node *)` (0x3a4340).
    status_p = "_ZN16dimension_system6statusEP6p_node", "dimension_system::status(p_node *)", "DCM_status_p":
        fn(pn: *mut ffi::p_node) -> ffi::g_node_status;
    /// `dimension_system::status(v_node *)` (0x3a41a0).
    status_v = "_ZN16dimension_system6statusEP6v_node", "dimension_system::status(v_node *)", "DCM_status_v":
        fn(vn: *mut ffi::v_node) -> ffi::g_node_status;
    /// `dimension_system::value(v_node *)` (0x3a4fb0).
    value = "_ZN16dimension_system5valueEP6v_node", "dimension_system::value(v_node *)", "DCM_value":
        fn(vn: *mut ffi::v_node) -> f64;
}

#[cfg(test)]
mod tests {
    use super::STUBS;

    /// The generated stubs of `dcm-capi`.
    const CAPI_STUBS: &str = include_str!("../../dcm-capi/src/generated/stubs.rs");

    /// The C wrapper of each C++ stub is a stub of `dcm-capi` too. If this test fails, `dcm-capi` implements the C
    /// function: move the method to `methods.rs`, where it calls the C function.
    #[test]
    fn each_wrapper_is_a_c_stub() {
        for stub in STUBS {
            assert!(
                CAPI_STUBS.contains(&format!("fn {}(", stub.wrapper)),
                "dcm-capi implements {}: move {} to methods.rs, where it calls the C function",
                stub.wrapper,
                stub.method
            );
        }
    }

    /// Each stub has its own symbol, and the count agrees with the module documentation.
    #[test]
    fn thirty_different_symbols() {
        let mut symbols: Vec<&str> = STUBS.iter().map(|stub| stub.symbol).collect();
        symbols.sort_unstable();
        symbols.dedup();
        assert_eq!(symbols.len(), 30);
    }
}
