//! The five transform slots of a geometry and the apply-transforms state (notes sections 24, 93.2, 94.4).
//!
//! A geometry keeps five transforms at +56 + 56·k. A global state (the dword at g2 globals +0) selects which
//! slot a read gives and which slot a construction writes. The view model modes set that state for a
//! measurement and put the old state back after it.

use super::transform::Transform2d;

/// The apply-transforms state: the dword at g2 globals +0 (`set_apply_transforms`, 0x5a6570).
#[repr(transparent)]
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug, Default)]
pub struct ApplyState(pub i32);

/// `CSWTCH_1670` at 0xb99ed0 (and the equal `CSWTCH_846` at 0xb99828): 1 marks the states 2 to 13 that use
/// slot 2.
const SLOT_2_STATES: [u8; 12] = [1, 0, 0, 1, 1, 0, 0, 0, 0, 0, 1, 1];

impl ApplyState {
    /// Return the transform slot of the state: S(state) at 0x5f54fd (notes section 93.2). O(1).
    ///
    /// S gives 2 for the states 2, 5, 6, 12, and 13, 3 for 7 to 10, 1 for 3, 4 for 11, and 0 for all other
    /// values, also negative ones.
    #[must_use]
    pub fn slot(self) -> usize {
        let state = self.0;
        let slot_2 = state
            .checked_sub(2)
            .and_then(|i| usize::try_from(i).ok())
            .and_then(|i| SLOT_2_STATES.get(i))
            .is_some_and(|&b| b != 0);
        if slot_2 {
            2
        } else if (7..=10).contains(&state) {
            // The original tests 7 to 9 and 10 in two steps.
            3
        } else if state == 3 {
            1
        } else if state == 11 {
            4
        } else {
            0
        }
    }

    /// Return `true` for the states 4, 5, 8, and 13 (the bit set 0x2130): the states whose read composes a
    /// slot with slot 1.
    #[must_use]
    pub const fn composes_with_slot_1(self) -> bool {
        matches!(self.0, 4 | 5 | 8 | 13)
    }
}

/// The five transform slots of a geometry (+56, +112, +168, +224, +280) and the rigid concatenation at +336.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct TransformSlots {
    /// The five slots
    pub slots: [Transform2d; 5],
    /// The rigid concatenation of the state 4 (+336). The original makes it at the first use.
    pub rigid: Option<Transform2d>,
}

impl TransformSlots {
    /// Return the transform of the present state: `DCM2_geometry::transform` (0x5b4480).
    ///
    /// "X ∘ Y" is `X.apply(Y, A, E, false)`, with A the angular resolution and E 10 epsilon of the manager
    /// globals. The inverse is `set_inverse(slot 0, E)`.
    #[must_use]
    pub fn read(&self, state: ApplyState, angular: f64, epsilon: f64) -> Transform2d {
        let s = &self.slots;
        let compose = |outer: &Transform2d, inner: &Transform2d| {
            let mut result = *inner;
            outer.compose_onto(&mut result, angular, epsilon, false);
            result
        };
        match state.0 {
            2 | 12 => s[2],
            3 => s[1],
            4 => compose(&s[0], &s[1]),
            5 | 13 => compose(&s[2], &s[1]),
            6 => compose(&s[2], &s[0].inverse(epsilon)),
            7 | 10 => s[3],
            8 => compose(&s[3], &s[1]),
            9 => compose(&s[3], &s[0].inverse(epsilon)),
            11 => s[4],
            _ => s[0],
        }
    }

    /// Apply a transform to the geometry: `DCM2_geometry::apply_transform(T, rigid)` (0x5b1990).
    ///
    /// In the state 4 with `rigid`, the rigid concatenation first becomes `T ∘ rigid` (`concatenate_rigid`,
    /// 0x5b1f80; interpretation: it starts as the identity). Then slot S(state) becomes `T ∘ slot`, with
    /// `renorm` from the byte at g2 globals +9.
    pub fn apply(&mut self, state: ApplyState, t: &Transform2d, rigid: bool, angular: f64, epsilon: f64, renorm: bool) {
        if state.0 == 4 && rigid {
            let concatenation = self.rigid.get_or_insert(Transform2d::IDENTITY);
            t.compose_onto(concatenation, angular, epsilon, renorm);
        }
        let k = state.slot();
        t.compose_onto(&mut self.slots[k], angular, epsilon, renorm);
    }
}

/// The view model mode: `DCM2_view_model_mode`.
#[repr(transparent)]
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub struct ViewModelMode(pub i32);

/// Return the state that `DCM2_temp_view_model_mode` (0xb848b0) sets for a mode, or the old state if the mode
/// changes nothing. The destructor of the original puts the old state back.
///
/// - `globals_byte_28`: the byte at manager globals +28.
/// - `g2_dword_108`: the dword at g2 globals +108.
#[must_use]
pub fn view_state(mode: ViewModelMode, old: ApplyState, globals_byte_28: bool, g2_dword_108: i32) -> ApplyState {
    let composed = old.composes_with_slot_1();
    match mode.0 {
        0 => ApplyState(if globals_byte_28 { 7 } else { 11 }),
        1 => ApplyState(1),
        2 | 6 => ApplyState(if composed { 5 } else { 2 }),
        3 => ApplyState(if composed { 8 } else { 7 }),
        5 => ApplyState(0),
        7 => ApplyState(if globals_byte_28 { 7 } else { 0 }),
        8 if g2_dword_108 == 3 => ApplyState(4),
        _ => old,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use d3u::geom::Vec2;

    #[test]
    fn the_slot_function_gives_the_test_vectors_of_the_notes() {
        let expected = [
            (0, 0),
            (1, 0),
            (2, 2),
            (3, 1),
            (4, 0),
            (5, 2),
            (6, 2),
            (7, 3),
            (8, 3),
            (9, 3),
            (10, 3),
        ];
        for (state, slot) in expected {
            assert_eq!(ApplyState(state).slot(), slot, "state {state}");
        }
        for (state, slot) in [(11, 4), (12, 2), (13, 2), (14, 0), (-1, 0)] {
            assert_eq!(ApplyState(state).slot(), slot, "state {state}");
        }
    }

    #[test]
    fn the_view_states() {
        let plain = ApplyState(1);
        let composed = ApplyState(4);
        assert_eq!(view_state(ViewModelMode(0), plain, false, 0), ApplyState(11));
        assert_eq!(view_state(ViewModelMode(0), plain, true, 0), ApplyState(7));
        assert_eq!(view_state(ViewModelMode(2), composed, false, 0), ApplyState(5));
        assert_eq!(view_state(ViewModelMode(6), plain, false, 0), ApplyState(2));
        assert_eq!(view_state(ViewModelMode(3), composed, false, 0), ApplyState(8));
        // State 9 is not in the set {4, 5, 8, 13}.
        assert_eq!(view_state(ViewModelMode(3), ApplyState(9), false, 0), ApplyState(7));
        assert_eq!(view_state(ViewModelMode(8), plain, false, 3), ApplyState(4));
        assert_eq!(view_state(ViewModelMode(8), plain, false, 2), plain);
        assert_eq!(view_state(ViewModelMode(4), composed, false, 0), composed);
    }

    #[test]
    fn a_write_goes_to_the_slot_of_the_state_and_a_read_composes() {
        let mut slots = TransformSlots::default();
        let mut shift = Transform2d::IDENTITY;
        shift.set_translation(Vec2::new(1.0, 0.0));
        slots.apply(ApplyState(3), &shift, false, 1.0e-11, 2.2e-15, false);
        assert_eq!(slots.slots[1].translation(), Vec2::new(1.0, 0.0));
        assert_eq!(slots.slots[0], Transform2d::IDENTITY);
        // State 4 reads slot 0 ∘ slot 1.
        slots.slots[0].set_translation(Vec2::new(0.0, 2.0));
        assert_eq!(
            slots.read(ApplyState(4), 1.0e-11, 2.2e-15).translation(),
            Vec2::new(1.0, 2.0)
        );
        // State 4 with a rigid write also builds the rigid concatenation.
        slots.apply(ApplyState(4), &shift, true, 1.0e-11, 2.2e-15, false);
        assert_eq!(slots.rigid.map(|t| t.translation()), Some(Vec2::new(1.0, 0.0)));
        assert_eq!(slots.slots[0].translation(), Vec2::new(1.0, 2.0));
    }
}
