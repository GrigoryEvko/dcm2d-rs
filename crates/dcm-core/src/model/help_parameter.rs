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
    /// The byte +24 of `DCM2_help_point`: `set_undo_for_dynamic` (0x61c450) writes it. The constructor writes 1
    /// (measured). The plain resolve of a node with `keep` false writes 0, and `clean_up_nodes` writes 1 again.
    pub undo_for_dynamic: bool,
    /// The entry of the help point positions cache of the PGM (+40 of `DCM2_help_point`): the index of the entry in
    /// `crate::pgm::positions::Caches::help`, or `None`
    pub cache: Option<u32>,
}

impl HelpParameter {
    /// Make the help parameter of `DCM2_new_help_point(g, unmapped)` (0x61c610) for a type of the mask 0x3C0078: all
    /// parameters 0.0, +72 = 3, the byte +24 = 1, and the byte +128 from the argument. O(1).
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
            undo_for_dynamic: true,
            cache: None,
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

    /// `new_value(h)` (slot 6, 0x619be0): the base parameter gets `h.parameter(true)` in the state `state`, with no
    /// map into the limits. O(1).
    pub fn new_value(&mut self, h: &Self, state: ApplyState) {
        self.base = h.parameter(state, true);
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

    /// The parameter of `vector(transformed)` (slot 3, 0x61c2d0) in the apply-transforms state `state`: as
    /// [`Self::parameter`], but the states 6 and 9 do not subtract the parameter of slot 0. O(1).
    #[must_use]
    pub fn vector_parameter(&self, state: ApplyState, transformed: bool) -> f64 {
        if state.0 == 0 || !transformed {
            return self.base;
        }
        let t = self.base + self.slots[state.slot()];
        if state.composes_with_slot_1() {
            t + self.slots[1]
        } else {
            t
        }
    }

    /// `set_value(t)` (slot 30, 0x61a7e0) in the apply-transforms state `state`: the slot of the state gets
    /// `t − base`, minus the parameter of slot 1 for the states 4, 5, 8, and 13. +72 becomes 2. O(1).
    pub fn set_value(&mut self, state: ApplyState, t: f64) {
        set_slot_value(&mut self.slots, self.base, state, t);
        self.reset_state = 2;
    }

    /// `initialise(globals)` (slot 22, 0x619c20): each slot parameter becomes 0.0 and +72 becomes 3. Slot 3 keeps its
    /// value only if the byte +23 of the manager globals is set, which the port takes as 0 (as
    /// `System::variable_reset` does). O(1).
    pub fn initialise(&mut self) {
        self.slots = [0.0; 5];
        self.reset_state = 3;
    }

    /// `reset_for_compute()` (slot 23, 0x61bcf0) in the apply-transforms state `state`: reset the slot of the state
    /// before a compute pass. This is the help parameter form of `DCM2_geometry::reset_for_compute` (0x5b4eb0), with
    /// [`Self::undo_for_dynamic`] in the function of `held`. O(1).
    ///
    /// The function returns at once in these conditions (+72 is an unsigned compare):
    ///
    /// - +72 is 3
    /// - +72 is 4 and the state is 7, 8, or 9
    /// - +72 is 1 and the state is a state of slot 2 (2, 5, 6, 12, or 13)
    /// - +72 is 0, and the state is not a state of slot 2 and not 7, 8, or 9.
    ///
    /// Else k is the slot of the state ([`ApplyState::slot`]). A state of slot 2 copies slot 0 into slot 2 and writes
    /// +72 = 1. The states 7, 8, and 9 copy slot 0 into slot 3 and write +72 = 4. All other states write +72 = 0. Then:
    ///
    /// - The state 1: slot 1 becomes slot k, and slot k becomes 0.0.
    /// - The states 4, 5, and 8: slot 1 becomes −slot k (`xorpd`). With the byte +24, slot k becomes 0.0.
    /// - The states 0, 6, 9, 12, and 13: no other change.
    /// - All other states: slot k becomes 0.0.
    ///
    /// `undone` is the g2 globals byte +136 (the decompiled LABEL_35 and the test before LABEL_25), as for the
    /// geometry. With it, the state 1
    /// negates slot 1, and the states 4, 5, and 8 write 0.0 into slot k.
    pub fn reset_for_compute(&mut self, state: ApplyState, undone: bool) {
        reset_slots_for_compute(
            &mut self.slots,
            &mut self.reset_state,
            self.undo_for_dynamic,
            undone,
            state,
        );
    }

    /// `reset_transform(a1)` (slot 24, 0x61a9d0) in the apply-transforms state `state`: in the states 4, 5, 8, and 13
    /// (the bit set 0x2130), with the g2 globals byte +136 (`undone`) clear, and with `a1` or with the byte +24 clear,
    /// the slot of the state gets the negative of slot 1. Else that slot becomes 0.0. +72 becomes 2. O(1).
    pub fn reset_transform(&mut self, state: ApplyState, a1: bool, undone: bool) {
        let k = state.slot();
        self.slots[k] = if state.composes_with_slot_1() && !undone && (a1 || !self.undo_for_dynamic) {
            -self.slots[1]
        } else {
            0.0
        };
        self.reset_state = 2;
    }

    /// `undo()` (slot 25, 0x61a6f0) in the apply-transforms state `state`: the parameter of the slot of the state
    /// becomes its negative. The states 4, 5, 8, and 13 then write 0.0 into slot 1 (the label 8 of the decompiled
    /// text). +72 becomes 2. O(1).
    pub fn undo(&mut self, state: ApplyState) {
        undo_slot(&mut self.slots, state);
        if state.composes_with_slot_1() {
            self.slots[1] = 0.0;
        }
        self.reset_state = 2;
    }

    /// `undo_to_last_step()` (slot 26, 0x61acb0) in the apply-transforms state `state`: in the states 4, 5, 8, and 13
    /// the slot of the state gets the negative of slot 1, and slot 1 gets the negative of that slot. +72 becomes 2 if
    /// the state acts. O(1).
    pub fn undo_to_last_step(&mut self, state: ApplyState) {
        if undo_slots_to_last_step(&mut self.slots, state) {
            self.reset_state = 2;
        }
    }
}

/// The slot write of `set_value` of a help point, for a help parameter (slot 30, 0x61a7e0) and for a help vector
/// (slot 29, 0x61a8c0). The slot of the state gets `v − base`, minus slot 1 for the states 4, 5, 8, and 13. The two
/// originals do the same operations in the same sequence. O(1).
pub(crate) fn set_slot_value<T>(slots: &mut [T; 5], base: T, state: ApplyState, v: T)
where
    T: Copy + core::ops::Sub<Output = T>,
{
    let k = state.slot();
    let v = v - base;
    slots[k] = if state.composes_with_slot_1() { v - slots[1] } else { v };
}

/// The slot change of `undo` of a help point, for a help parameter (slot 25, 0x61a6f0) and for a help vector (slot
/// 25, 0x61a610): the slot of the state becomes its negative (`xorpd`, `operator-(D3U_vec2 const&)`). O(1).
pub(crate) fn undo_slot<T>(slots: &mut [T; 5], state: ApplyState)
where
    T: Copy + core::ops::Neg<Output = T>,
{
    let k = state.slot();
    slots[k] = -slots[k];
}

/// The slot change of `undo_to_last_step` of a help point, for a help parameter (slot 26, 0x61acb0) and for a help
/// vector (slot 26, 0x61aeb0). Only the states 4, 5, 8, and 13 act: the two negatives come first, then slot k of the
/// state gets −slot 1 and slot 1 gets −slot k. Return `true` if the state acts. O(1).
pub(crate) fn undo_slots_to_last_step<T>(slots: &mut [T; 5], state: ApplyState) -> bool
where
    T: Copy + core::ops::Neg<Output = T>,
{
    if !state.composes_with_slot_1() {
        return false;
    }
    let k = state.slot();
    let (old_k, old_1) = (-slots[k], -slots[1]);
    slots[k] = old_1;
    slots[1] = old_k;
    true
}

/// `DCM2_dim_end::undo()` (0x389760) on the flag word +36 of an end with a help object: bit 0 and bit 2 change
/// places. O(1).
#[must_use]
pub const fn undo_end_mask(mask: u32) -> u32 {
    (mask & !0b101) | ((mask & 0b100) >> 2) | ((mask & 1) << 2)
}

/// `DCM2_dim_end::undo_to_last_step()` (0x3897a0) on the flag word +36 of an end with a help object: bit 0 and bit 1
/// change places. O(1).
#[must_use]
pub const fn undo_end_mask_last_step(mask: u32) -> u32 {
    (mask & !0b11) | ((mask & 0b10) >> 1) | ((mask & 1) << 1)
}

/// The slot reset of `reset_for_compute` of a help point, for a help parameter (slot 23, 0x61bcf0) and for a help
/// vector (slot 23, 0x61bf80). `reset_state` is the reset state (+72 of a help parameter, +160 of a help vector), and
/// `undo` is the byte +24, and `undone` the g2 globals byte +136. Refer to [`HelpParameter::reset_for_compute`] for
/// the table of the states. O(1).
///
/// The two originals have the same labels and the same branches. A help vector negates slot 1 with `xorpd`
/// (`operator-(D3U_vec2 const&)`, 0xb5f220), as a help parameter does.
pub(crate) fn reset_slots_for_compute<T>(
    slots: &mut [T; 5],
    reset_state: &mut i32,
    undo: bool,
    undone: bool,
    state: ApplyState,
) where
    T: Copy + Default + core::ops::Neg<Output = T>,
{
    let s = state.0;
    let slot_2 = state.slot() == 2;
    let seven_to_nine = matches!(s, 7..=9);
    let returns = match *reset_state {
        3 => true,
        4 => seven_to_nine,
        1 => slot_2,
        0 => !slot_2 && !seven_to_nine,
        _ => false,
    };
    if returns {
        return;
    }
    let k = state.slot();
    *reset_state = if slot_2 {
        slots[2] = slots[0];
        1
    } else if seven_to_nine {
        slots[3] = slots[0];
        4
    } else {
        0
    };
    match s {
        1 => {
            slots[1] = if undone { -slots[k] } else { slots[k] };
            slots[k] = T::default();
        }
        4 | 5 | 8 => {
            slots[1] = -slots[k];
            if undo || undone {
                slots[k] = T::default();
            }
        }
        0 | 6 | 9 | 12 | 13 => {}
        _ => slots[k] = T::default(),
    }
}

/// The flag word +36 after `DCM2_dim_end::initialise()` (0x3892f0): bit 2 gets bit 0, and bit 1 gets bit 0. O(1).
#[must_use]
pub(crate) const fn initialised_end_mask(mask: u32) -> u32 {
    if mask & 1 != 0 { mask | 6 } else { mask & !6 }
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
        self.mask = initialised_end_mask(self.mask);
    }

    /// `DCM2_dim_end::undo()` (0x389760): slot 25 of the help object ([`HelpParameter::undo`]), then
    /// [`undo_end_mask`]. O(1).
    pub fn undo(&mut self, state: ApplyState) {
        self.help.undo(state);
        self.mask = undo_end_mask(self.mask);
    }

    /// `DCM2_dim_end::undo_to_last_step()` (0x3897a0): slot 26 of the help object
    /// ([`HelpParameter::undo_to_last_step`]), then [`undo_end_mask_last_step`]. O(1).
    pub fn undo_to_last_step(&mut self, state: ApplyState) {
        self.help.undo_to_last_step(state);
        self.mask = undo_end_mask_last_step(self.mask);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_undo_of_an_end_exchanges_the_bits_of_the_mask() {
        assert_eq!(undo_end_mask(0b1001), 0b1100);
        assert_eq!(undo_end_mask(0b0100), 0b0001);
        assert_eq!(undo_end_mask(0b0101), 0b0101);
        assert_eq!(undo_end_mask_last_step(0b1001), 0b1010);
        assert_eq!(undo_end_mask_last_step(0b0110), 0b0101);
    }

    #[test]
    fn the_undo_of_a_help_parameter_negates_the_slot_of_the_state() {
        let mut h = HelpParameter::new(false);
        h.slots = [1.0, 2.0, 3.0, 4.0, 5.0];
        h.undo(ApplyState(1));
        assert_eq!(h.slots, [-1.0, 2.0, 3.0, 4.0, 5.0]);
        assert_eq!(h.reset_state, 2);
        h.undo(ApplyState(5));
        assert_eq!(h.slots, [-1.0, 0.0, -3.0, 4.0, 5.0]);
        h.slots = [1.0, 2.0, 3.0, 4.0, 5.0];
        h.reset_state = 3;
        h.undo_to_last_step(ApplyState(1));
        assert_eq!((h.slots, h.reset_state), ([1.0, 2.0, 3.0, 4.0, 5.0], 3));
        h.undo_to_last_step(ApplyState(4));
        assert_eq!((h.slots, h.reset_state), ([-2.0, -1.0, 3.0, 4.0, 5.0], 2));
    }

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
        assert!(end.help.undo_for_dynamic);
        let before = end.help;
        for state in [0, 1, 4, 5, 8, 11] {
            end.help.reset_for_compute(ApplyState(state), false);
            assert_eq!(end.help, before, "+72 = 3 returns in the state {state}");
        }
        end.mask = 1;
        end.status = 2;
        end.initialise();
        assert_eq!((end.status, end.mask), (0, 7));
        end.mask = 6;
        end.initialise();
        assert_eq!(end.mask, 0);
    }

    /// A help parameter with the slots 0, 1, and 2 in bits, +72 = 2, and the byte +24 clear.
    fn solved(base: u64, s0: u64, s1: u64, s2: u64) -> HelpParameter {
        let mut h = HelpParameter::new(false);
        h.base = f64::from_bits(base);
        h.slots[0] = f64::from_bits(s0);
        h.slots[1] = f64::from_bits(s1);
        h.slots[2] = f64::from_bits(s2);
        h.reset_state = 2;
        h.undo_for_dynamic = false;
        h
    }

    /// Return the slots 0, 1, and 2 in bits, and +72.
    fn bits(h: &HelpParameter) -> (u64, u64, u64, i32) {
        (
            h.slots[0].to_bits(),
            h.slots[1].to_bits(),
            h.slots[2].to_bits(),
            h.reset_state,
        )
    }

    #[test]
    fn the_resets_of_b3_point_ellipse_distance_give_the_bits_of_the_original() {
        // Measured with gdb at 0x61bcf0 and at its returns, in the two re_evaluate steps.
        let mut h = solved(0x3FF3_3333_3333_3333, 0, 0, 0xBFA4_DDEB_ACF9_8560);
        h.reset_for_compute(ApplyState(4), false);
        assert_eq!(bits(&h), (0, 0x8000_0000_0000_0000, 0xBFA4_DDEB_ACF9_8560, 0));
        let mut h = solved(
            0x3FF2_8EAD_A516_302B,
            0xBFA4_90B1_C3A0_6100,
            0x8000_0000_0000_0000,
            0xBFA4_DDEB_ACF9_8560,
        );
        h.reset_for_compute(ApplyState(5), false);
        assert_eq!(
            bits(&h),
            (0xBFA4_90B1_C3A0_6100, 0x3FA4_90B1_C3A0_6100, 0xBFA4_90B1_C3A0_6100, 1)
        );
        let mut h = solved(
            0x3FF2_8EAD_A516_302B,
            0xBFA4_90B1_C3A0_6100,
            0x3FA4_90B1_C3A0_6100,
            0xBFA4_DD5A_06D9_68E0,
        );
        h.reset_for_compute(ApplyState(4), false);
        assert_eq!(
            bits(&h),
            (0xBFA4_90B1_C3A0_6100, 0x3FA4_90B1_C3A0_6100, 0xBFA4_DD5A_06D9_68E0, 0)
        );
    }

    #[test]
    fn the_byte_24_writes_zero_into_the_slot_of_the_states_4_5_and_8() {
        for (state, k, r) in [(4, 0, 0), (5, 2, 1), (8, 3, 4)] {
            let mut h = solved(0, 1.0_f64.to_bits(), 0, 0);
            h.undo_for_dynamic = true;
            h.reset_for_compute(ApplyState(state), false);
            assert_eq!(
                (h.slots[1], h.slots[k], h.reset_state),
                (-1.0, 0.0, r),
                "the state {state}"
            );
        }
    }

    #[test]
    fn the_g2_byte_136_writes_zero_and_negates_slot_1_of_the_state_1() {
        for (state, k, r) in [(4, 0, 0), (5, 2, 1), (8, 3, 4)] {
            let mut h = solved(0, 1.0_f64.to_bits(), 0, 0);
            h.undo_for_dynamic = false;
            h.reset_for_compute(ApplyState(state), true);
            assert_eq!(
                (h.slots[1], h.slots[k], h.reset_state),
                (-1.0, 0.0, r),
                "the state {state}"
            );
        }
        let mut h = HelpParameter::new(false);
        h.slots = [1.0, 2.0, 3.0, 4.0, 5.0];
        h.reset_state = 2;
        h.reset_for_compute(ApplyState(1), true);
        assert_eq!((h.slots[0], h.slots[1]), (0.0, -1.0));
    }

    #[test]
    fn the_reset_follows_the_table_of_each_state() {
        let start = || {
            let mut h = HelpParameter::new(false);
            h.slots = [1.0, 2.0, 3.0, 4.0, 5.0];
            h.reset_state = 2;
            h.undo_for_dynamic = false;
            h
        };
        // The state 1 moves slot 0 into slot 1.
        let mut h = start();
        h.reset_for_compute(ApplyState(1), false);
        assert_eq!((h.slots, h.reset_state), ([0.0, 1.0, 3.0, 4.0, 5.0], 0));
        // The state 2 copies slot 0 into slot 2, then writes 0.0 into slot 2.
        let mut h = start();
        h.reset_for_compute(ApplyState(2), false);
        assert_eq!((h.slots, h.reset_state), ([1.0, 2.0, 0.0, 4.0, 5.0], 1));
        // The states 6, 9, 12, and 13 only copy.
        for (state, k, r) in [(6, 2, 1), (9, 3, 4), (12, 2, 1), (13, 2, 1)] {
            let mut h = start();
            h.reset_for_compute(ApplyState(state), false);
            assert_eq!((h.slots[k], h.reset_state), (1.0, r), "the state {state}");
        }
        // The states 3, 7, 10, and 11 write 0.0 into the slot of the state.
        for (state, k, r) in [(3, 1, 0), (7, 3, 4), (10, 3, 0), (11, 4, 0), (-1, 0, 0), (14, 0, 0)] {
            let mut h = start();
            h.reset_for_compute(ApplyState(state), false);
            assert_eq!((h.slots[k], h.reset_state), (0.0, r), "the state {state}");
        }
        // The state 0 only writes +72.
        let mut h = start();
        h.reset_for_compute(ApplyState(0), false);
        assert_eq!((h.slots, h.reset_state), ([1.0, 2.0, 3.0, 4.0, 5.0], 0));
        // The early returns.
        for (reset_state, state) in [(4, 7), (4, 9), (1, 5), (1, 13), (0, 0), (0, 4), (0, 11)] {
            let mut h = start();
            h.reset_state = reset_state;
            let before = h;
            h.reset_for_compute(ApplyState(state), false);
            assert_eq!(h, before, "+72 = {reset_state} in the state {state}");
        }
        // +72 = 0 acts in a state of slot 2 and in the states 7 to 9, and +72 = 4 acts in the other states.
        let mut h = start();
        h.reset_state = 0;
        h.reset_for_compute(ApplyState(8), false);
        assert_eq!((h.slots[1], h.slots[3], h.reset_state), (-1.0, 1.0, 4));
        let mut h = start();
        h.reset_state = 4;
        h.reset_for_compute(ApplyState(5), false);
        assert_eq!((h.slots[1], h.slots[2], h.reset_state), (-1.0, 1.0, 1));
    }
}
