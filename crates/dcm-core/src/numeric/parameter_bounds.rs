//! `DCM2_parameter_bounds` (vtable 0xd98408, constructor 0x794790): the bounds of a step of a help parameter of a
//! parametric row, which `DCM2_subdiagram_parameter::check_step` (0xad0180) makes on its stack.
//!
//! The object is a `DCM2_bound_action`. It keeps the bound handler of the geometry (+8, slot 199 `bounds_handler`),
//! the numeric parameter (+16), the two bounds of the bracket (+24 and +32), the value plus the step (+40), the value
//! of the last bound (+48), and the bytes +56 (a discontinuity bound) and +57. The constructor writes 0 into the
//! bytes, and only `handle_dcon` (0x7946c0) sets +56.
//!
//! The port knows two handlers:
//!
//! - None (an ellipse, measured in task N.3): `step_factor` gives 2.0 at once.
//! - The `DCM2_para_limits` of a spline with limits (`DCM2_parametric::new_bound_handler`, 0x772110, with slot 66
//!   true): the bound +8 is a `DCM2_parametric_limit` with the upper limit, and +16 one with the lower limit. Their
//!   slot 9 (`accept_action`, 0x2bf970) calls `handle_plim` (0x794720), which writes the value of the limit into +48.
//!   Its slot 11 (`BH_parameter_accuracy`, 0x2b9c60) is slot 187 of the spline (`parametric_accuracy`, +440).
//!
//! - The `DCM2_period_limits` of a spline with no limits ([`PeriodLimits`]): the bound +8 is a `DCM2_periodic_limit`
//!   with the upper limit, and +16 one with the lower limit. Their slot 9 (`accept_action`, 0x2bf940) calls
//!   `handle_periodic` (0x794740), which writes (n·99 + v)·0.01 into +48, with the value v of the limit and its
//!   `next_bound` n.
//!
//! A parameter with an active discontinuity (+40 of the numeric parameter) takes the path of `handle_dcon`. The port
//! has none (refer to [`crate::system::System::help_parameter_limits`]).

use crate::model::help_parameter::map_to_period;
use crate::system::period_limits::PeriodLimits;

/// The bound handler of the geometry of a help parameter (slot 199, `bounds_handler`).
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum ParameterHandler {
    /// A `DCM2_para_limits`: the limits of a curve with limits
    Limits(ParaLimits),
    /// A `DCM2_period_limits`: the limits of a curve with no limits
    Period(PeriodLimits),
}

/// The two limits of a `DCM2_para_limits` and the parameter accuracy of its geometry.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ParaLimits {
    /// The upper limit: the value (+32) of the bound +8 of the handler
    pub hi: f64,
    /// The lower limit: the value (+32) of the bound +16 of the handler
    pub lo: f64,
    /// `BH_parameter_accuracy` (slot 11): slot 187 of the geometry
    pub accuracy: f64,
}

/// The factor 2.0 (0xb88230) of a step that no bound limits.
pub const NO_LIMIT: f64 = 2.0;

/// `DCM2_limit_handler::BH_bracket_parameter(&upper, &lower, &t, globals, true)` (0x2b9b00) of a `DCM2_para_limits`.
/// The result is `true` if t is in the limits to the accuracy a. O(1).
///
/// t > hi + a (`comisd` with `jbe`) moves t to hi, and else lo − a > t moves t to lo. The two give `false`. A NaN t
/// stays and gives `true`.
pub fn bracket_parameter(limits: ParaLimits, t: &mut f64) -> bool {
    if *t > limits.hi + limits.accuracy {
        *t = limits.hi;
        return false;
    }
    if limits.lo - limits.accuracy > *t {
        *t = limits.lo;
        return false;
    }
    true
}

/// `DCM2_parameter_bounds::step_factor(x, globals)` (0x7949a0) of a numeric parameter with the value t and the step
/// x, with the handler `limits` (`None` for no handler) and the relative resolution ε (manager globals +104). O(1).
///
/// 1. No handler, or ε > |x| (`comisd` with `jbe`, thus a NaN x continues), gives 2.0.
/// 2. +40 gets u = t + x. `new_bounds` (0x794830) with no active discontinuity (+40 of the numeric parameter is
///    null) is [`bracket_parameter`] of t. A t out of the limits gives 2.0.
/// 3. `set_active_dcon(null)` has no effect with no active discontinuity, and `BH_limits` (slot 6, 0x2b9a00) gives
///    `false`, thus t is not mapped to a period.
/// 4. The upper bound writes hi into +48. Then u ≥ hi (`comisd` with `jnb`) gives (hi − t) / x.
/// 5. Else +56 becomes 0, the lower bound writes lo into +48, and lo ≥ u gives (lo − t) / x. Else (also for a NaN
///    u) the result is 2.0.
///
/// Measured with `gdb` in the generated CAD model of seed 16055: each call of the first solve has t in (0, 1) and u
/// in the limits, and gives 2.0 (for example t = 0x3FD62A6B61558E05 and x = 0x3F70567E3D190F3C).
///
/// A [`ParameterHandler::Period`] handler: `new_bounds` gives `DCM2_period_limits::BH_bracket_parameter` (0x2ba1c0),
/// which maps t into the period ([`PeriodLimits::bracket`]) and gives 1. `BH_limits` (0x2b9d80) gives 1, thus the
/// base value s is `map_to_period` of the mapped t (with ε and the two limits), and u = s + x. The values of +48 of
/// steps 4 and 5 are those of `handle_periodic` (0x794740): (n·99 + hi)·0.01 with n = P + hi for the upper limit,
/// and (n·99 + lo)·0.01 with n = lo − P for the lower limit. The results are (+48 − s)/x.
#[must_use]
pub fn step_factor(t: f64, x: f64, handler: Option<ParameterHandler>, relative: f64) -> f64 {
    let Some(handler) = handler else {
        return NO_LIMIT;
    };
    if relative > x.abs() {
        return NO_LIMIT;
    }
    let (base, upper, lower) = match handler {
        ParameterHandler::Limits(limits) => {
            let mut value = t;
            if !bracket_parameter(limits, &mut value) {
                return NO_LIMIT;
            }
            (t, limits.hi, limits.lo)
        }
        ParameterHandler::Period(p) => {
            let mapped = p.bracket(t, relative);
            let base = map_to_period(mapped, relative, p.hi(), p.lo());
            let periodic_value = |upper: bool| (p.next_bound(upper) * 99.0 + p.value(upper)) * 0.01;
            (base, periodic_value(true), periodic_value(false))
        }
    };
    let u = base + x;
    if !crate::branch::jb(u, upper) {
        return (upper - base) / x;
    }
    if !crate::branch::jb(lower, u) {
        return (lower - base) / x;
    }
    NO_LIMIT
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The limits [0, 1] with the accuracy 1e-12.
    const UNIT: ParaLimits = ParaLimits {
        hi: 1.0,
        lo: 0.0,
        accuracy: 1.0e-12,
    };

    /// The bits of the factor of the value t and the step x in [`UNIT`] with ε = 1e-10.
    fn factor(t: f64, x: f64) -> u64 {
        step_factor(t, x, Some(ParameterHandler::Limits(UNIT)), 1.0e-10).to_bits()
    }

    /// The periodic limits [0, 1] with the period 1: the values of `handle_periodic` are 1.99 (upper) and −0.99
    /// (lower), thus only a step of more than 1.49 from 0.5 has a factor.
    #[test]
    fn the_factor_of_a_periodic_spline_uses_the_next_bounds() {
        let p = Some(ParameterHandler::Period(PeriodLimits::new(1.0, 0.0, 1.0)));
        assert_eq!(step_factor(0.5, 1.0, p, 1.0e-10).to_bits(), NO_LIMIT.to_bits());
        let (hi, lo, period) = (1.0_f64, 0.0_f64, 1.0_f64);
        let upper = ((period + hi) * 99.0 + hi) * 0.01;
        assert_eq!(
            step_factor(0.5, 2.0, p, 1.0e-10).to_bits(),
            ((upper - 0.5) / 2.0).to_bits()
        );
        let lower = ((lo - period) * 99.0 + lo) * 0.01;
        assert_eq!(
            step_factor(0.5, -2.0, p, 1.0e-10).to_bits(),
            ((lower - 0.5) / -2.0).to_bits()
        );
        // The value 3.25 maps to 0.25 first.
        assert_eq!(
            step_factor(3.25, 2.0, p, 1.0e-10).to_bits(),
            ((upper - 0.25) / 2.0).to_bits()
        );
    }

    /// A step in the limits gives 2.0. A step past a limit gives the fraction of the step to that limit.
    #[test]
    fn the_factor_is_the_fraction_of_the_step_to_the_limit() {
        assert_eq!(factor(0.5, 0.25), NO_LIMIT.to_bits());
        assert_eq!(factor(0.5, 1.0), 0.5_f64.to_bits());
        assert_eq!(factor(0.5, -2.0), 0.25_f64.to_bits());
        assert_eq!(factor(0.5, 0.5), 1.0_f64.to_bits());
    }

    /// No handler, a small step, a value out of the limits, and a NaN step give 2.0.
    #[test]
    fn the_paths_that_give_two() {
        assert_eq!(step_factor(0.5, 1.0, None, 1.0e-10).to_bits(), NO_LIMIT.to_bits());
        assert_eq!(factor(0.5, 1.0e-11), NO_LIMIT.to_bits());
        assert_eq!(factor(1.5, -0.1), NO_LIMIT.to_bits());
        assert_eq!(factor(0.5, f64::NAN), NO_LIMIT.to_bits());
    }

    /// The bracket moves a value out of the limits by more than the accuracy to the limit, and keeps a NaN.
    #[test]
    fn the_bracket_moves_a_value_out_of_the_limits() {
        let mut t = 1.5;
        assert!(!bracket_parameter(UNIT, &mut t));
        assert_eq!(t, 1.0);
        let mut t = -0.5;
        assert!(!bracket_parameter(UNIT, &mut t));
        assert_eq!(t, 0.0);
        let mut t = 1.0 + 1.0e-13;
        assert!(bracket_parameter(UNIT, &mut t));
        let mut t = f64::NAN;
        assert!(bracket_parameter(UNIT, &mut t));
        assert!(t.is_nan());
    }
}
