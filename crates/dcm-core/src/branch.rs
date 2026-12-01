//! The floating-point branches of the original that a NaN takes.
//!
//! The original compares two doubles with `comisd a, b` or `ucomisd a, b`, then branches. An unordered compare (a
//! NaN operand) sets the flags ZF, PF, and CF. Thus `jbe` and `jb` are taken for a NaN, but `ja` and `jae` are
//! not. The decompiler writes `a <= b` for `jbe`, but `a <= b` in Rust is `false` for a NaN.
//!
//! Use these functions where the disassembly shows `jbe` or `jb` (or `setbe`, `cmovbe`). Use `a > b` and `a >= b`
//! directly for `ja` and `jae`, because those agree with Rust for a NaN.

/// The branch of `comisd a, b` with `jbe`: `a <= b`, or a NaN operand.
#[must_use]
#[inline]
pub fn jbe(a: f64, b: f64) -> bool {
    !matches!(a.partial_cmp(&b), Some(core::cmp::Ordering::Greater))
}

/// The branch of `comisd a, b` with `jb`: `a < b`, or a NaN operand.
#[must_use]
#[inline]
pub fn jb(a: f64, b: f64) -> bool {
    !matches!(
        a.partial_cmp(&b),
        Some(core::cmp::Ordering::Greater | core::cmp::Ordering::Equal)
    )
}

/// `maxsd a, b`: `a` if `a > b`, else `b`. Thus a NaN operand or two equal values give `b`.
#[must_use]
#[inline]
pub fn maxsd(a: f64, b: f64) -> f64 {
    if a > b { a } else { b }
}

/// `minsd a, b`: `a` if `a < b`, else `b`. Thus a NaN operand or two equal values give `b`.
#[must_use]
#[inline]
pub fn minsd(a: f64, b: f64) -> f64 {
    if a < b { a } else { b }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn maxsd_and_minsd_give_the_second_operand_for_a_nan() {
        assert_eq!(maxsd(2.0, 1.0), 2.0);
        assert_eq!(minsd(2.0, 1.0), 1.0);
        assert_eq!(maxsd(f64::NAN, 1.0), 1.0);
        assert!(maxsd(1.0, f64::NAN).is_nan() && minsd(1.0, f64::NAN).is_nan());
        assert_eq!(maxsd(0.0, -0.0).to_bits(), (-0.0f64).to_bits());
    }

    #[test]
    fn a_nan_takes_the_two_branches() {
        assert!(jbe(1.0, 1.0) && jbe(0.0, 1.0) && !jbe(2.0, 1.0));
        assert!(jb(0.0, 1.0) && !jb(1.0, 1.0) && !jb(2.0, 1.0));
        assert!(jbe(f64::NAN, 1.0) && jbe(1.0, f64::NAN) && jb(f64::NAN, f64::NAN));
        // −0.0 and +0.0 are equal for comisd.
        assert!(jbe(0.0, -0.0) && !jb(0.0, -0.0));
    }
}
