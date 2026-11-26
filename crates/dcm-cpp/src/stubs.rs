//! A stub for each method of the 50 COMSOL imports that the core does not support (1 method). A stub writes the name of
//! its method to the standard error stream and stops the process. Thus no stub can give an incorrect result.
//!
//! The C wrapper of each of these methods is a stub of `dcm-capi` too. A test of this module makes sure of that fact.
//! When `dcm-capi` implements a C wrapper, the test fails. Then move the method to [`crate::methods`], where it calls
//! the C function with the same arguments.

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
    /// `dimension_system::replace_spline(g_node *, DCM_bs_data *)` (0x39d950).
    replace_spline = "_ZN16dimension_system14replace_splineEP6g_nodeP11DCM_bs_data",
        "dimension_system::replace_spline(g_node *, DCM_bs_data *)", "DCM_replace_spline":
        fn(gn: *mut ffi::g_node, bs_data: *mut ffi::DCM_bs_data) -> ffi::DCM_bs_status;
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
    fn one_different_symbol() {
        let mut symbols: Vec<&str> = STUBS.iter().map(|stub| stub.symbol).collect();
        symbols.sort_unstable();
        symbols.dedup();
        assert_eq!(symbols.len(), 1);
    }
}
