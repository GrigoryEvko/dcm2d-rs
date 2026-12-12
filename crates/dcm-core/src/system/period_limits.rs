//! The bound handler `DCM2_period_limits` (constructor 0x2ba520, vtable 0xd8c9c0) of a curve with no limits and no
//! discontinuity: a periodic spline, a periodic parametric curve of the application with no discontinuity
//! (`DCM2_parametric::new_bound_handler`, 0x772110), and an offset of a curve with no limits
//! (`DCM2_orig_offset_curve::new_bound_handler`, 0x5d7250, for example the offset of an ellipse).
//!
//! The handler holds two `DCM2_periodic_limit` bounds (vtable 0xd8cd30, constructor 0x2c0800): the upper limit at
//! +32 with the value hi (the first output of slot 66, `parametric_limits`) and the byte +48 set, and the lower limit
//! at +96 with the value lo and the byte +48 clear. Slots 2 and 4 of a limit give its value +32
//! (`DCM2_curve_limit::upper_value`, 0x2bf2a0). The value +56 (`next_bound` and `other_value` read it) is the value of
//! the constructor, and `BH_update` (0x2b9d00) writes the two values again.
//!
//! The slots of the handler:
//!
//! - Slot 5 `BH_initialise` is the base `DCM2_limit_handler::BH_initialise` (0x2b99e0): the state +8 of each limit
//!   becomes 0.
//! - Slot 6 `BH_limits(&hi, &lo)` (0x2b9d80) gives the two values and 1: the handler is periodic.
//! - Slot 7 `BH_bracket_parameter` (0x2ba1c0) maps the parameter into the period ([`PeriodLimits::bracket`]) and gives
//!   1, with the upper and the lower limit as the bounds.
//! - Slot 8 `BH_current_bounds` is the base function (0x2b9bb0): the upper and the lower limit.
//! - Slots 9 and 10 `BH_next_higher` and `BH_next_lower` (the one function 0x2b9dc0) give the same two limits and 1.
//! - Slot 11 `BH_parameter_accuracy` is the base function (0x2b9be0), which gives its argument.
//! - Slot 14 `BH_step_over_bound` (0x2b9c70) gives 0.
//!
//! The slots of a limit: slot 6 `is_limit` (0x2c2040) gives 0, slot 8 `discontinuity` (0x2c2020) gives null, and
//! slot 9 `accept_action` (0x2bf940) calls `handle_periodic` of the action if the action overrides it. The actions of
//! the Newton solves that override it: `DCM2_step_action` (0x744380) and `DCM2_bound_update` (0x7446a0) of the 1-D
//! solve ([`super::newton_1d`]), and `DCM2_nr2_step` (0x7447f0) and `DCM2_nr2_bounds` (0x744a90) of the 2-D solve
//! ([`super::newton_2d`]).
//!
//! A solve gets the handler as [`super::newton_1d::Nr1Limits::Period`] (slot 1 of a 1-D interface, slots 1 and 2 of
//! a 2-D interface). `BondGeometry::nr1_curve_limits` gives it for a curve with no limits.

/// The values of a `DCM2_period_limits`: the two limits and the period of the curve (slot 71,
/// `parametric_period`). The fields hold the bits, because [`super::newton_1d::Nr1Limits`] derives `Eq`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct PeriodLimits {
    /// The bits of the value of the lower limit (+96 of the handler, the second output of slot 66)
    lo: u64,
    /// The bits of the value of the upper limit (+32 of the handler, the first output of slot 66)
    hi: u64,
    /// The bits of the period: slot 71 of the curve, which `DCM2_periodic_limit::period` (0x2c0840) reads at each
    /// call
    period: u64,
}

impl PeriodLimits {
    /// The handler of a curve with the limits `hi` and `lo` (slot 66) and the period `period` (slot 71):
    /// `DCM2_period_limits(curve, hi, lo)` (0x2ba520). O(1).
    #[must_use]
    pub const fn new(hi: f64, lo: f64, period: f64) -> Self {
        Self {
            lo: lo.to_bits(),
            hi: hi.to_bits(),
            period: period.to_bits(),
        }
    }

    /// The value of the lower limit (+96 of the handler). O(1).
    #[must_use]
    pub const fn lo(&self) -> f64 {
        f64::from_bits(self.lo)
    }

    /// The value of the upper limit (+32 of the handler). O(1).
    #[must_use]
    pub const fn hi(&self) -> f64 {
        f64::from_bits(self.hi)
    }

    /// The period of the curve (slot 71). O(1).
    #[must_use]
    pub const fn period(&self) -> f64 {
        f64::from_bits(self.period)
    }

    /// The value of the upper limit if `upper`, else of the lower limit: slots 2 and 4 of the limit. O(1).
    #[must_use]
    pub const fn value(&self, upper: bool) -> f64 {
        if upper { self.hi() } else { self.lo() }
    }

    /// `DCM2_period_limits::BH_bracket_parameter(&upper, &lower, &x, mg, flag)` (0x2ba1c0): the parameter `x` in the
    /// period. The result is the mapped parameter. The function always gives 1. O(k) in the periods between the
    /// result of `fmod` and the limits.
    ///
    /// With P the period and E the relative resolution (manager globals +104): v = `fmod(x, P)`. While v > hi
    /// (`comisd` with `ja`), v becomes v − P. Then while lo − E > v, v becomes v + P. A NaN does not change.
    #[must_use]
    pub fn bracket(&self, x: f64, relative: f64) -> f64 {
        let (hi, period) = (self.hi(), self.period());
        let mut v = d3u::maths::fmod(x, period);
        while v > hi {
            v -= period;
        }
        let floor = self.lo() - relative;
        while floor > v {
            v += period;
        }
        v
    }

    /// `DCM2_periodic_limit::next_bound()` (0x2c08f0) of the upper limit (`upper`, the byte +48 set) or of the lower
    /// limit: P + hi for the upper limit, lo − P for the lower limit, with the value +56. O(1).
    #[must_use]
    pub fn next_bound(&self, upper: bool) -> f64 {
        if upper {
            self.period() + self.hi()
        } else {
            self.lo() - self.period()
        }
    }

    /// `DCM2_periodic_limit::other_value()` (0x2c0850) of the upper limit (`upper`) or of the lower limit: hi − P for
    /// the upper limit, P + lo for the lower limit, with the value +32. O(1).
    #[must_use]
    pub fn other_value(&self, upper: bool) -> f64 {
        if upper {
            self.hi() - self.period()
        } else {
            self.period() + self.lo()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TAU: f64 = core::f64::consts::TAU;
    const RELATIVE: f64 = 2.220_446_049_250_313e-15;

    #[test]
    fn the_bracket_maps_a_parameter_into_the_period() {
        let limits = PeriodLimits::new(3.0, 1.0, 2.0);
        // fmod(6.5, 2) = 0.5 is below lo − E: one period up.
        assert_eq!(limits.bracket(6.5, RELATIVE), 2.5);
        // fmod(−0.5, 2) = −0.5: one period up.
        assert_eq!(limits.bracket(-0.5, RELATIVE), 1.5);
        // fmod(1.0, 2) = 1.0 is the lower limit.
        assert_eq!(limits.bracket(1.0, RELATIVE), 1.0);
        // A value just below lo − E stays in [lo − E, hi].
        assert!(limits.bracket(1.0 - 1e-9, RELATIVE) > 2.9);
        assert!(limits.bracket(f64::NAN, RELATIVE).is_nan());
    }

    #[test]
    fn the_bracket_of_an_ellipse_offset_keeps_the_upper_limit() {
        let limits = PeriodLimits::new(TAU, 0.0, TAU);
        assert_eq!(limits.bracket(TAU, RELATIVE), 0.0);
        assert_eq!(limits.bracket(-1.0, RELATIVE), -1.0 + TAU);
        assert_eq!(limits.bracket(-1e-16, RELATIVE), -1e-16);
    }

    #[test]
    fn next_bound_and_other_value_step_one_period() {
        let limits = PeriodLimits::new(3.0, 1.0, 2.0);
        assert_eq!((limits.next_bound(true), limits.next_bound(false)), (5.0, -1.0));
        assert_eq!((limits.other_value(true), limits.other_value(false)), (1.0, 3.0));
        assert_eq!((limits.value(true), limits.value(false)), (3.0, 1.0));
    }
}
