//! A stub for each of the 9 methods of the 50 COMSOL imports that the core does not support. A stub writes the name of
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
    /// `dimension_system::help_parameter(g_node *, d_node *)` (0x3a5320).
    help_parameter = "_ZN16dimension_system14help_parameterEP6g_nodeP6d_node",
        "dimension_system::help_parameter(g_node *, d_node *)", "DCM_help_parameter":
        fn(gn: *mut ffi::g_node, dn: *mut ffi::d_node) -> f64;
    /// `dimension_system::help_parameters(d_node *, double *)` (0x3a5500).
    help_parameters = "_ZN16dimension_system15help_parametersEP6d_nodePd",
        "dimension_system::help_parameters(d_node *, double *)", "DCM_help_parameters":
        fn(dn: *mut ffi::d_node, values: *mut f64) -> c_int;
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
    fn nine_different_symbols() {
        let mut symbols: Vec<&str> = STUBS.iter().map(|stub| stub.symbol).collect();
        symbols.sort_unstable();
        symbols.dedup();
        assert_eq!(symbols.len(), 9);
    }
}
