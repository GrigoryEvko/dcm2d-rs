//! Small operations that copy one instruction of the original.

/// The result of the SSE2 instruction `maxsd a, b`.
///
/// If `a > b`, the result is `a`. If not, the result is `b`. Thus a NaN in `a` gives `b`, and a NaN in
/// `b` gives the NaN. `f64::max` is different: it ignores a NaN in each argument.
#[must_use]
pub(crate) fn maxsd(a: f64, b: f64) -> f64 {
    if a > b { a } else { b }
}

/// The branch of `comisd a, b` with `jbe`: `true` if `a <= b` or if one value is a NaN.
#[must_use]
pub(crate) fn jbe(a: f64, b: f64) -> bool {
    !matches!(a.partial_cmp(&b), Some(core::cmp::Ordering::Greater))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn jbe_jumps_for_a_nan() {
        assert!(jbe(1.0, 1.0) && jbe(0.5, 1.0) && !jbe(2.0, 1.0));
        assert!(jbe(f64::NAN, 1.0) && jbe(1.0, f64::NAN));
    }

    #[test]
    fn maxsd_gives_the_second_value_for_a_nan_or_a_tie() {
        assert_eq!(maxsd(2.0, 1.0), 2.0);
        assert_eq!(maxsd(1.0, 2.0), 2.0);
        assert_eq!(maxsd(f64::NAN, 3.0), 3.0);
        assert!(maxsd(3.0, f64::NAN).is_nan());
        assert!(maxsd(0.0, -0.0).is_sign_negative());
    }
}
