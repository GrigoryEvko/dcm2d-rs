//! The maths functions of the original library, in one place.
//!
//! # Why this module exists
//!
//! The original imports 16 maths functions from the C library (`readelf --dyn-syms` of the Linux build):
//! `acos`, `asin`, `atan`, `atan2`, `cos`, `fmod`, `log`, `log10`, `pow`, `remainder`, `round`, `sin`,
//! `sincos`, `sqrt`, `tan`, and `trunc`. The imports have no symbol version, and the build also needs the
//! Intel `libimf`. Thus the process decides which library gives these functions (notes section 81).
//!
//! Five of them give exact results in every library: `sqrt`, `fmod`, `remainder`, `round`, and `trunc`.
//! This module computes them in Rust. The other 11 can differ in the last bit between two libraries.
//! This module calls them through a [`Library`] of function pointers, which gives two properties:
//!
//! - A test can install `libimf` (or a different library) one time, before the first call, and then
//!   compare the bits with the original.
//! - The compiler cannot fold a call with a constant argument into a constant of its own maths library.
//!
//! The workspace `clippy.toml` forbids the direct `f64` maths methods outside this module, and also
//! `f64::mul_add`: the original has no fused multiply-add, thus each product is rounded before each sum.

use std::sync::OnceLock;

/// A maths function of one `double`.
type Unary = unsafe extern "C" fn(f64) -> f64;
/// A maths function of two `double` values.
type Binary = unsafe extern "C" fn(f64, f64) -> f64;
/// `void sincos(double x, double *sin, double *cos)`.
type SinCos = unsafe extern "C" fn(f64, *mut f64, *mut f64);

/// The maths functions that can give different bits in different libraries.
#[derive(Clone, Copy, Debug)]
pub struct Library {
    name: &'static str,
    sin: Unary,
    cos: Unary,
    tan: Unary,
    asin: Unary,
    acos: Unary,
    atan: Unary,
    atan2: Binary,
    sincos: SinCos,
    log: Unary,
    log10: Unary,
    pow: Binary,
}

mod c {
    //! The functions of the C library of the platform.

    unsafe extern "C" {
        pub fn sin(x: f64) -> f64;
        pub fn cos(x: f64) -> f64;
        pub fn tan(x: f64) -> f64;
        pub fn asin(x: f64) -> f64;
        pub fn acos(x: f64) -> f64;
        pub fn atan(x: f64) -> f64;
        pub fn atan2(y: f64, x: f64) -> f64;
        pub fn log(x: f64) -> f64;
        pub fn log10(x: f64) -> f64;
        pub fn pow(x: f64, y: f64) -> f64;
        pub fn remainder(x: f64, y: f64) -> f64;
        #[cfg(target_env = "gnu")]
        pub fn sincos(x: f64, sin: *mut f64, cos: *mut f64);
    }

    /// `sincos` for a C library without it: two separate calls.
    ///
    /// # Safety
    ///
    /// The two pointers must be valid for a write of one `f64`.
    #[cfg(not(target_env = "gnu"))]
    pub unsafe extern "C" fn sincos(x: f64, sin_out: *mut f64, cos_out: *mut f64) {
        // SAFETY: the caller gives valid pointers, and sin and cos have no precondition.
        unsafe {
            sin_out.write(sin(x));
            cos_out.write(cos(x));
        }
    }
}

impl Library {
    /// Return the maths functions of the C library of the platform (glibc on Linux).
    #[must_use]
    pub fn system() -> Self {
        Self {
            name: "the C library of the platform",
            sin: c::sin,
            cos: c::cos,
            tan: c::tan,
            asin: c::asin,
            acos: c::acos,
            atan: c::atan,
            atan2: c::atan2,
            sincos: c::sincos,
            log: c::log,
            log10: c::log10,
            pow: c::pow,
        }
    }

    /// Make a library from function pointers, for example from `dlsym` on `libimf.so`.
    ///
    /// The arguments are in the order of the fields: `sin`, `cos`, `tan`, `asin`, `acos`, `atan`,
    /// `atan2`, `sincos`, `log`, `log10`, and `pow`.
    ///
    /// # Safety
    ///
    /// Each pointer must be the C function of its name, with its C signature. Each function must have no
    /// precondition, and must stay loaded for the life of the process.
    #[must_use]
    #[allow(clippy::too_many_arguments)] // One argument for each C function of the library.
    pub unsafe fn from_functions(
        name: &'static str,
        sin: Unary,
        cos: Unary,
        tan: Unary,
        asin: Unary,
        acos: Unary,
        atan: Unary,
        atan2: Binary,
        sincos: SinCos,
        log: Unary,
        log10: Unary,
        pow: Binary,
    ) -> Self {
        Self {
            name,
            sin,
            cos,
            tan,
            asin,
            acos,
            atan,
            atan2,
            sincos,
            log,
            log10,
            pow,
        }
    }

    /// Return the name that the library got when it was made.
    #[must_use]
    pub const fn name(&self) -> &'static str {
        self.name
    }
}

/// The library of this process. The first call of a maths function sets the system library.
static LIBRARY: OnceLock<Library> = OnceLock::new();

/// Install the library of the maths functions for this process.
///
/// Call this before the first maths function. Each later call returns the installed library.
///
/// # Errors
///
/// Returns the library that is already installed, if a maths function or an earlier call installed one.
pub fn install(library: Library) -> Result<(), Library> {
    LIBRARY.set(library).map_err(|_| *installed())
}

/// Return the library of this process.
#[must_use]
pub fn installed() -> &'static Library {
    LIBRARY.get_or_init(Library::system)
}

/// The sine.
#[must_use]
pub fn sin(x: f64) -> f64 {
    // SAFETY: `Library` holds only C maths functions with no precondition (refer to `from_functions`).
    unsafe { (installed().sin)(x) }
}

/// The cosine.
#[must_use]
pub fn cos(x: f64) -> f64 {
    // SAFETY: as in `sin`.
    unsafe { (installed().cos)(x) }
}

/// The tangent.
#[must_use]
pub fn tan(x: f64) -> f64 {
    // SAFETY: as in `sin`.
    unsafe { (installed().tan)(x) }
}

/// The arc sine.
#[must_use]
pub fn asin(x: f64) -> f64 {
    // SAFETY: as in `sin`.
    unsafe { (installed().asin)(x) }
}

/// The arc cosine.
#[must_use]
pub fn acos(x: f64) -> f64 {
    // SAFETY: as in `sin`.
    unsafe { (installed().acos)(x) }
}

/// The arc tangent.
#[must_use]
pub fn atan(x: f64) -> f64 {
    // SAFETY: as in `sin`.
    unsafe { (installed().atan)(x) }
}

/// The arc tangent of `y / x` in the correct quadrant: C `atan2(y, x)`.
#[must_use]
pub fn atan2(y: f64, x: f64) -> f64 {
    // SAFETY: as in `sin`.
    unsafe { (installed().atan2)(y, x) }
}

/// The sine and the cosine of one angle: C `sincos`. The original calls `sincos` for each rotation.
#[must_use]
pub fn sincos(x: f64) -> (f64, f64) {
    let (mut s, mut c) = (0.0, 0.0);
    // SAFETY: as in `sin`, and the two pointers point to local values.
    unsafe { (installed().sincos)(x, &raw mut s, &raw mut c) };
    (s, c)
}

/// The natural logarithm.
#[must_use]
pub fn log(x: f64) -> f64 {
    // SAFETY: as in `sin`.
    unsafe { (installed().log)(x) }
}

/// The logarithm to the base 10.
#[must_use]
pub fn log10(x: f64) -> f64 {
    // SAFETY: as in `sin`.
    unsafe { (installed().log10)(x) }
}

/// `x` to the power `y`: C `pow`.
#[must_use]
pub fn pow(x: f64, y: f64) -> f64 {
    // SAFETY: as in `sin`.
    unsafe { (installed().pow)(x, y) }
}

/// The square root. IEEE 754 makes it exact, thus each library gives the same bits.
#[must_use]
#[allow(clippy::disallowed_methods)] // This module is the one permitted place.
pub fn sqrt(x: f64) -> f64 {
    x.sqrt()
}

/// The remainder of `x / y` with the sign of `x`: C `fmod`. The result is exact.
#[must_use]
pub fn fmod(x: f64, y: f64) -> f64 {
    x % y
}

/// The IEEE remainder of `x / y`: C `remainder`. The result is exact.
#[must_use]
pub fn remainder(x: f64, y: f64) -> f64 {
    // SAFETY: remainder has no precondition. The result is exact, thus the system library is sufficient.
    unsafe { c::remainder(x, y) }
}

/// The nearest integer, with halfway cases away from zero: C `round`. The result is exact.
#[must_use]
pub fn round(x: f64) -> f64 {
    x.round()
}

/// The integer part, toward zero: C `trunc`. The result is exact.
#[must_use]
pub fn trunc(x: f64) -> f64 {
    x.trunc()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_second_install_returns_the_installed_library() {
        let _ = installed();
        let rejected = install(Library::system()).expect_err("the first call installed the system library");
        assert_eq!(rejected.name(), Library::system().name());
    }

    #[test]
    fn sincos_of_the_system_library_agrees_with_sin_and_cos() {
        // glibc computes sincos with the code of sin and cos. Other libraries give no such promise.
        for i in -2000..2000 {
            let x = f64::from(i) * 0.013_7;
            assert_eq!(sincos(x), (sin(x), cos(x)), "x = {x}");
        }
    }

    #[test]
    fn the_exact_functions_agree_with_their_definitions() {
        assert_eq!(fmod(7.5, 2.0), 1.5);
        assert_eq!(fmod(-7.5, 2.0), -1.5);
        assert_eq!(remainder(7.5, 2.0), -0.5);
        assert_eq!(round(2.5), 3.0);
        assert_eq!(round(-2.5), -3.0);
        assert_eq!(trunc(-2.7), -2.0);
        assert_eq!(sqrt(2.25), 1.5);
    }

    #[test]
    fn the_functions_give_known_values() {
        assert_eq!(atan2(0.0, -1.0), core::f64::consts::PI);
        assert_eq!(atan(1.0), core::f64::consts::FRAC_PI_4);
        assert_eq!(pow(2.0, 10.0), 1024.0);
        assert_eq!(log10(1000.0), 3.0);
        assert_eq!(sin(0.0), 0.0);
        assert_eq!(cos(0.0), 1.0);
    }
}
