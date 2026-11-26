//! The two values that a new dimension system gets from its constructor.

use dcm_core::manager::Resolutions;

/// The linear resolution and the size of the model of one dimension system.
///
/// The constructor `dimension_system(void *, DCM_MEMORY_FUNCTIONS *)` at 0x39c5a0 gives the
/// manager the values 1e-8 and 1000.0. The constructor `dimension_system(double, double, void *,
/// DCM_MEMORY_FUNCTIONS *)` at 0x39c640 gives the two values of the application. The names
/// "linear resolution" and "size" are an interpretation. The library divides the first value by
/// the second value to get an angle.
///
/// This type holds only the two values of the application. The core calculates the resolutions
/// of the manager from them (refer to [`Resolution::resolutions`]).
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
        linear: Resolutions::DEFAULT_LINEAR,
        size: Resolutions::DEFAULT_SIZE,
    };

    /// Return the resolutions that the manager keeps for these values.
    ///
    /// The calculation is in the core ([`Resolutions::calculate`]). The constructor of
    /// `DCM2_manager_globals` (0x5a6ba0) has the same rules in its body. A NaN value gives the fallback.
    ///
    /// The original imports `atan` and `sin` without a symbol version. The oracle showed that the
    /// program that loads the library selects the file: `libm.so.6` or `libimf.so`. It is not known
    /// which file COMSOL uses. Thus the last bit of a coarse angular resolution can be different
    /// from this function, unless `d3u::maths` gets the same functions.
    #[must_use]
    pub fn resolutions(self) -> Resolutions {
        Resolutions::calculate(self.linear, self.size)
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
        let res = Resolution::DEFAULT.resolutions();
        assert_eq!(res.linear, 1.0e-8);
        assert_eq!(res.angular.to_bits(), (1.0e-8_f64 / 1000.0).to_bits());
        // The division is one unit in the last place from the fallback value 1e-11.
        assert_eq!(res.angular.to_bits(), Resolutions::FALLBACK.angular.to_bits() + 1);
    }

    #[test]
    fn nan_value_gives_the_fallback() {
        let nan = Resolution {
            linear: f64::NAN,
            size: 1.0,
        };
        assert_eq!(nan.resolutions(), Resolutions::FALLBACK);
    }
}
