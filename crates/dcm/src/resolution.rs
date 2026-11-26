//! The two values that a new dimension system gets from its constructor.

/// The linear resolution and the size of the model of one dimension system.
///
/// The constructor `dimension_system(void *, DCM_MEMORY_FUNCTIONS *)` at 0x39c5a0 gives the
/// manager the values 1e-8 and 1000.0. The constructor `dimension_system(double, double, void *,
/// DCM_MEMORY_FUNCTIONS *)` at 0x39c640 gives the two values of the application. The names
/// "linear resolution" and "size" are an interpretation. The library divides the first value by
/// the second value to get an angle (refer to [`Resolution::stored`]).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Resolution {
    /// The first constructor value: the linear resolution (interpretation)
    pub linear: f64,
    /// The second constructor value: the size of the model (interpretation)
    pub size: f64,
}

impl Resolution {
    /// The values of the constructor without values: 1e-8 and 1000.0 (0x39c5a0).
    pub const DEFAULT: Self = Self {
        linear: 1.0e-8,
        size: 1000.0,
    };

    /// The linear and the angular resolution that the library uses if a value is out of range.
    ///
    /// `DCM2_manager_globals::DCM2_manager_globals` at 0x5a6ba0 copies the 16 bytes at 0xb98670.
    /// They hold the values 1e-8 and 1e-11.
    pub const FALLBACK: (f64, f64) = (1.0e-8, 1.0e-11);

    /// Return the linear and the angular resolution that the library keeps for these values.
    ///
    /// `DCM2_manager_globals::DCM2_manager_globals` at 0x5a6ba0 does these steps:
    ///
    /// 1. If the linear value is not between 1e-20 and 1e20, or the size is not between 1e-10
    ///    and 1e10 (limits not included), it uses [`Resolution::FALLBACK`].
    /// 2. If not, the angular resolution is the linear value divided by the size.
    /// 3. If this ratio is more than 0.1, the angular resolution is the sine of the arc tangent
    ///    of the ratio.
    ///
    /// The comparisons are false for a NaN value, thus a NaN value gives a NaN result.
    ///
    /// The original imports `atan` and `sin` without a symbol version. Its `NEEDED` list has
    /// `libimf.so` before `libm.so.6`, and the `libimf.so` of COMSOL exports these names. Interpretation: in COMSOL, step 3 uses the Intel math library. Thus the last bit
    /// of step 3 can be different from this function.
    #[must_use]
    pub fn stored(self) -> (f64, f64) {
        let Self { linear, size } = self;
        let out_of_range = linear <= 1.0e-20 || linear >= 1.0e20 || size <= 1.0e-10 || size >= 1.0e10;
        if out_of_range {
            return Self::FALLBACK;
        }
        let ratio = linear / size;
        let angular = if ratio > 0.1 { ratio.atan().sin() } else { ratio };
        (linear, angular)
    }
}

impl Default for Resolution {
    fn default() -> Self {
        Self::DEFAULT
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_values_give_a_divided_angle_and_not_the_fallback() {
        let (linear, angular) = Resolution::DEFAULT.stored();
        assert_eq!(linear, 1.0e-8);
        assert_eq!(angular.to_bits(), (1.0e-8_f64 / 1000.0).to_bits());
        // The division is one unit in the last place from the fallback value 1e-11.
        assert_eq!(angular.to_bits(), Resolution::FALLBACK.1.to_bits() + 1);
    }

    #[test]
    fn values_out_of_range_give_the_fallback_pair() {
        let small = Resolution {
            linear: 1.0e-20,
            size: 1.0,
        };
        let large = Resolution {
            linear: 1.0e-6,
            size: 1.0e10,
        };
        assert_eq!(small.stored(), Resolution::FALLBACK);
        assert_eq!(large.stored(), Resolution::FALLBACK);
    }

    #[test]
    fn large_ratio_uses_the_sine_of_the_arc_tangent() {
        let coarse = Resolution { linear: 1.0, size: 1.0 };
        let (linear, angular) = coarse.stored();
        assert_eq!(linear, 1.0);
        assert!((angular - core::f64::consts::FRAC_1_SQRT_2).abs() < 1.0e-15);
    }

    #[test]
    fn nan_value_gives_a_nan_angle() {
        let nan = Resolution {
            linear: f64::NAN,
            size: 1.0,
        };
        assert!(nan.stored().1.is_nan());
    }
}
