//! The help parameter of a dimension end on a parametric geometry: `DCM2_help_parameter` (0x88 bytes, vtable
//! 0xDE26A0) and the `DCM2_dim_end` that holds it at +24 (notes section 123.4).
//!
//! A help parameter keeps a base parameter (+120) and one parameter for each transform slot (+80 + 8·k), as a help
//! vector keeps its vectors (`crate::measure::dimension_points::HelpVector`). The apply-transforms state selects the
//! slot. The table `CSWTCH_115` (0xB9A608) of the slot 2 states is the table of [`ApplyState::slot`].

use crate::model::view::ApplyState;

/// The parametric limits of a geometry: slot 66 (`parametric_limits(&hi, &lo)`) of the geometry.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ParametricLimits {
    /// The result of the slot: `true` if the geometry has limits
    pub limited: bool,
    /// The first output (the upper limit)
    pub hi: f64,
    /// The second output (the lower limit)
    pub lo: f64,
}

impl ParametricLimits {
    /// The limits of an ellipse with no extension: `DCM2_ellipse::parametric_limits` (0x43c250) writes 2π and 0.0 and
    /// gives `false`.
    pub const ELLIPSE: Self = Self {
        limited: false,
        hi: core::f64::consts::TAU,
        lo: 0.0,
    };

    /// The parameter accuracy of the geometry: `DCM2_parametric::calc_par_acc` (0x773000), which the constructor and
    /// slot 175 write into +440 (slot 187 reads it). `relative` × `maxsd(hi − lo, maxsd(|lo|, |hi|))`, with `relative`
    /// the manager globals +104. O(1).
    #[must_use]
    pub fn accuracy(&self, relative: f64) -> f64 {
        let (lo, hi) = (self.lo.abs(), self.hi.abs());
        let m = if lo > hi { lo } else { hi };
        let span = self.hi - self.lo;
        relative * if span > m { span } else { m }
    }
}

/// `DCM2_g_misc::map_to_period(t, tol, hi, lo)` (0x5d5970): `fmod(t − lo, hi − lo)`, plus `hi − lo` unless the result
/// is more than −tol (`comisd` with `jb`, thus a NaN does not add), then plus `lo`. O(1).
#[must_use]
pub fn map_to_period(t: f64, tol: f64, hi: f64, lo: f64) -> f64 {
    let period = hi - lo;
    let mut v = d3u::maths::fmod(t - lo, period);
    if !crate::branch::jb(-tol, v) {
        v += period;
    }
    v + lo
}

/// A help parameter: `DCM2_help_parameter`.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct HelpParameter {
    /// The base parameter (+120)
    pub base: f64,
    /// The parameter of the transform slot k (+80 + 8·k)
    pub slots: [f64; 5],
    /// The reset state (+72): 3 after the constructor, 2 after `set_value`
    pub reset_state: i32,
    /// The dword +28. The value 1 marks a parameter that the dimension end must not change.
    pub dword_28: i32,
    /// The dword +32. `set_locked_help_parameter` (0x389970) writes 1.
    pub dword_32: i32,
    /// The parametric end (+76): `set_parametric_end` (slot 14, 0x619d20) writes it
    pub parametric_end: i32,
    /// The byte +128 (`unmapped`, slot 11): `true` for the end of a CURVE_LENGTH (the type 25)
    pub unmapped: bool,
}

impl HelpParameter {
    /// Make the help parameter of `DCM2_new_help_point(g, unmapped)` (0x61c610) for a type of the mask 0x3C0078: all
    /// parameters 0.0, +72 = 3, and the byte +128 from the argument. O(1).
    #[must_use]
    pub const fn new(unmapped: bool) -> Self {
        Self {
            base: 0.0,
            slots: [0.0; 5],
            reset_state: 3,
            dword_28: 0,
            dword_32: 0,
            parametric_end: 0,
            unmapped,
        }
    }

    /// `true` if the dimension end must not change the parameter: +28 or +32 is 1.
    #[must_use]
    pub const fn locked(&self) -> bool {
        self.dword_28 == 1 || self.dword_32 == 1
    }

    /// `map_to_parametric_limits(t)` (slot 15, 0x61a2c0): clamp `t` into the limits of a geometry with limits
    /// (`maxsd(lo, minsd(hi, t))` at 0x61a2ef, thus a NaN gives the second operand). Else an unmapped parameter stays,
    /// and the other parameters go into the period with [`map_to_period`] and the tolerance `tol` (manager globals
    /// +104). O(1).
    #[must_use]
    pub fn map_to_parametric_limits(&self, t: f64, limits: ParametricLimits, tol: f64) -> f64 {
        if limits.limited {
            let m = if limits.hi < t { limits.hi } else { t };
            return if limits.lo > m { limits.lo } else { m };
        }
        if self.unmapped {
            t
        } else {
            map_to_period(t, tol, limits.hi, limits.lo)
        }
    }

    /// `new_parameter(t)` (slot 8, 0x61b500): the base parameter gets [`Self::map_to_parametric_limits`]. O(1).
    pub fn new_parameter(&mut self, t: f64, limits: ParametricLimits, tol: f64) {
        self.base = self.map_to_parametric_limits(t, limits, tol);
    }

    /// `parameter(transformed)` (slot 4, 0x61b340) in the apply-transforms state `state`. O(1).
    ///
    /// The state 0, or `transformed` = `false`, gives the base. Else the base plus the parameter of the slot of the
    /// state. The states 6 and 9 then subtract the parameter of slot 0, and the states 4, 5, 8, and 13 add the
    /// parameter of slot 1.
    #[must_use]
    pub fn parameter(&self, state: ApplyState, transformed: bool) -> f64 {
        if state.0 == 0 || !transformed {
            return self.base;
        }
        let t = self.base + self.slots[state.slot()];
        if matches!(state.0, 6 | 9) {
            t - self.slots[0]
        } else if state.composes_with_slot_1() {
            t + self.slots[1]
        } else {
            t
        }
    }

    /// `set_value(t)` (slot 30, 0x61a7e0) in the apply-transforms state `state`: the slot of the state gets
    /// `t − base`, minus the parameter of slot 1 for the states 4, 5, 8, and 13. +72 becomes 2. O(1).
    pub fn set_value(&mut self, state: ApplyState, t: f64) {
        let k = state.slot();
        let v = t - self.base;
        self.slots[k] = if state.composes_with_slot_1() {
            v - self.slots[1]
        } else {
            v
        };
        self.reset_state = 2;
    }

    /// `initialise(globals)` (slot 22, 0x619c20): each slot parameter becomes 0.0 and +72 becomes 3. Slot 3 keeps its
    /// value only if the byte +23 of the manager globals is set, which the port takes as 0 (as
    /// `System::variable_reset` does). O(1).
    pub fn initialise(&mut self) {
        self.slots = [0.0; 5];
        self.reset_state = 3;
    }

    /// `reset_for_compute()` (slot 23, 0x61bcf0) for a parameter that no compute changed: +72 = 3 returns at once.
    ///
    /// # Panics
    ///
    /// For each other value of +72 (the resets of the slots of a solve, task B.3).
    pub fn reset_for_compute(&mut self) {
        assert!(
            self.reset_state == 3,
            "reset_for_compute (0x61bcf0) of a help parameter with the state {} comes with task B.3",
            self.reset_state
        );
    }
}

/// A dimension end with a help parameter: `DCM2_dim_end` (constructor 0x3892a0) with a `DCM2_help_parameter` at +24.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ParameterEnd {
    /// The help parameter (+24)
    pub help: HelpParameter,
    /// The dword +32: the status of the last `set_help_parameter` (2, 1, or 0)
    pub status: i32,
    /// The flag word +36. Bit 0: a solve wrote the parameter. Bit 3: the cache refresh does not read the parameter.
    pub mask: u32,
}

impl ParameterEnd {
    /// Make the end of `DCM2_dim_end(g, data, true)` for a geometry of the mask 0x3C0078. `unmapped` is `true` for a
    /// CURVE_LENGTH (the type 25 of the data). O(1).
    #[must_use]
    pub const fn new(unmapped: bool) -> Self {
        Self {
            help: HelpParameter::new(unmapped),
            status: 0,
            mask: 0,
        }
    }

    /// `DCM2_dim_end::initialise()` (0x3892f0): slot 22 of the help object ([`HelpParameter::initialise`]), then
    /// +32 = 0, bit 2 of +36 gets bit 0, and bit 1 of +36 gets bit 0. O(1).
    pub fn initialise(&mut self) {
        self.help.initialise();
        self.status = 0;
        let on = self.mask & 1 != 0;
        let m = if on { self.mask | 4 } else { self.mask & !4 };
        self.mask = if on { m | 2 } else { m & !2 };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn map_to_period_puts_a_parameter_into_the_period_of_an_ellipse() {
        let tau = core::f64::consts::TAU;
        assert_eq!(map_to_period(0.5, 1.0e-15, tau, 0.0), 0.5);
        assert_eq!(map_to_period(-0.5, 1.0e-15, tau, 0.0), (-0.5 + tau) + 0.0);
        assert_eq!(
            map_to_period(tau + 0.25, 1.0e-15, tau, 0.0),
            d3u::maths::fmod(tau + 0.25, tau)
        );
        // A value more than −tol stays below 0.
        assert_eq!(map_to_period(-1.0e-17, 1.0e-15, tau, 0.0), -1.0e-17);
        assert!(map_to_period(f64::NAN, 1.0e-15, tau, 0.0).is_nan());
    }

    #[test]
    fn a_new_parameter_maps_into_the_limits() {
        let mut h = HelpParameter::new(false);
        h.new_parameter(-0.5, ParametricLimits::ELLIPSE, 1.0e-15);
        assert_eq!(h.base, -0.5 + core::f64::consts::TAU);
        let mut unmapped = HelpParameter::new(true);
        unmapped.new_parameter(-0.5, ParametricLimits::ELLIPSE, 1.0e-15);
        assert_eq!(unmapped.base, -0.5);
        let limited = ParametricLimits {
            limited: true,
            hi: 1.0,
            lo: 0.0,
        };
        assert_eq!(h.map_to_parametric_limits(1.5, limited, 1.0e-15), 1.0);
        assert_eq!(h.map_to_parametric_limits(-1.5, limited, 1.0e-15), 0.0);
    }

    #[test]
    fn set_value_and_parameter_use_the_slot_of_the_state() {
        let mut h = HelpParameter::new(false);
        h.base = 0.5;
        h.set_value(ApplyState(2), 0.75);
        assert_eq!(h.slots[2], 0.25);
        assert_eq!(h.reset_state, 2);
        assert_eq!(h.parameter(ApplyState(2), true), 0.75);
        assert_eq!(h.parameter(ApplyState(2), false), 0.5);
        assert_eq!(h.parameter(ApplyState(0), true), 0.5);
        h.set_value(ApplyState(3), 1.0);
        assert_eq!(h.slots[1], 0.5);
        // The state 5 uses slot 2 and adds slot 1: set_value subtracts it.
        h.set_value(ApplyState(5), 2.0);
        assert_eq!(h.slots[2], 1.5 - 0.5);
        assert_eq!(h.parameter(ApplyState(5), true), 2.0);
        // The state 0 writes slot 0, not the base.
        h.set_value(ApplyState(0), 0.0);
        assert_eq!((h.base, h.slots[0]), (0.5, -0.5));
        assert_eq!(h.parameter(ApplyState(6), true), 0.5 + 1.0 + 0.5);
    }

    #[test]
    fn a_new_help_parameter_needs_no_reset_and_initialise_copies_bit_0() {
        let mut end = ParameterEnd::new(false);
        assert!(!end.help.locked());
        end.help.reset_for_compute();
        end.mask = 1;
        end.status = 2;
        end.initialise();
        assert_eq!((end.status, end.mask), (0, 7));
        end.mask = 6;
        end.initialise();
        assert_eq!(end.mask, 0);
    }

    #[test]
    #[should_panic(expected = "reset_for_compute (0x61bcf0)")]
    fn the_reset_of_a_solved_parameter_stops() {
        let mut h = HelpParameter::new(false);
        h.set_value(ApplyState(0), 1.0);
        h.reset_for_compute();
    }
}
