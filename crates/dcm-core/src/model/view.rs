//! The five transform slots of a geometry and the apply-transforms state (notes sections 24, 93.2, 94.4).
//!
//! A geometry keeps five transforms at +56 + 56·k. A global state (the dword at g2 globals +0) selects which
//! slot a read gives and which slot a construction writes. The view model modes set that state for a
//! measurement and put the old state back after it.

use d3u::geom::Vec2;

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

/// The five transform slots of a geometry (+56, +112, +168, +224, +280), the rigid concatenation at +336, and its
/// copy at +344.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct TransformSlots {
    /// The five slots
    pub slots: [Transform2d; 5],
    /// The rigid concatenation of the state 4 (+336). The original makes it at the first use.
    pub rigid: Option<Transform2d>,
    /// The copy of the rigid concatenation (+344): `reset_for_compute` in the state 4 makes it at the first use and
    /// writes a copy of +336 into it. `transform_for_propagation_onto` (0x5bca70) reads it.
    pub rigid_copy: Option<Transform2d>,
}

/// The scale direction of a geometry for its directed identity: the geometry slot 77 (+0x268, type 8) or 78
/// (+0x270, type 9) with the arguments (0, 1), or `None` for each other type. The original calls the slot only at
/// the point of the directed identity, thus the function can ask the application.
pub type DirectionSource<'a> = &'a mut dyn FnMut() -> Option<Vec2>;

/// Set a transform of a geometry to the identity: `DCM2_geometry::set_trf_to_identity(T, ref)` (0x5b4de0).
///
/// The types other than 8 and 9 (`direction` gives `None`) call `set_identity`, which keeps the kind of the scale.
/// They do not read `ref`. The types 8 (`UNI_SCALABLE_SET`) and 9 (`BI_SCALABLE_SET`) call
/// `set_directed_identity(e)`, with e = ((s·dy) + (c·dx), (c·dy) + ((−s)·dx)). (c, s) is the rotation of `reference`,
/// and (dx, dy) is the direction.
fn set_trf_to_identity(t: &mut Transform2d, reference: (f64, f64), direction: DirectionSource<'_>) {
    match direction() {
        Some(d) => {
            let (c, s) = reference;
            t.set_directed_identity(Vec2::new((s * d.y) + (c * d.x), (c * d.y) + ((-s) * d.x)));
        }
        None => t.set_identity(),
    }
}

/// Set slot 0 in the state 1 (0x5b4fde thru 0x5b5018), or the rigid concatenation in the state 4 (0x5b50d4 thru
/// 0x5b5116), to the identity, in `DCM2_geometry::reset_for_compute` (0x5b4eb0).
///
/// The types other than 8 and 9 call `set_identity`. The types 8 and 9 call `set_directed_identity` with the
/// direction directly, with no rotation.
fn set_identity_or_directed(t: &mut Transform2d, direction: DirectionSource<'_>) {
    match direction() {
        Some(d) => t.set_directed_identity(d),
        None => t.set_identity(),
    }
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
        let inverse = |t: &Transform2d| {
            let mut result = Transform2d::IDENTITY;
            result.set_inverse(t, epsilon);
            result
        };
        match state.0 {
            2 | 12 => s[2],
            3 => s[1],
            4 => compose(&s[0], &s[1]),
            5 | 13 => compose(&s[2], &s[1]),
            6 => compose(&s[2], &inverse(&s[0])),
            7 | 10 => s[3],
            8 => compose(&s[3], &s[1]),
            9 => compose(&s[3], &inverse(&s[0])),
            11 => s[4],
            _ => s[0],
        }
    }

    /// The first scale factor of the transform of the present state: `DCM2_geometry::scale_transform1` (0x5b45f0).
    /// O(1).
    ///
    /// λ1 is slot 28 of a scale, or 1.0 for a kind 0. v is the slot S(state), and `tol` the manager globals +96.
    ///
    /// - The states 6 and 9: 1.0 if the scale of slot 0 is not invertible to `tol` (`am_i_zero_scale`, 0xb1a1e0).
    ///   Else λ1(slot v), divided by λ1(slot 0) if slot 0 has a scale object.
    /// - The states 4, 5, 8, and 13: λ1(slot 1) · λ1(slot v).
    /// - Each other state: λ1(slot v).
    #[must_use]
    pub fn scale_transform1(&self, state: ApplyState, tol: f64) -> f64 {
        let s = &self.slots;
        let v = state.slot();
        match state.0 {
            6 | 9 => {
                if s[0].scale.kind() != 0 && !s[0].scale.is_invertible(tol) {
                    return 1.0;
                }
                let lambda = s[v].scale.lambda1();
                if s[0].scale.kind() == 0 {
                    lambda
                } else {
                    lambda / s[0].scale.lambda1()
                }
            }
            4 | 5 | 8 | 13 => s[1].scale.lambda1() * s[v].scale.lambda1(),
            _ => s[v].scale.lambda1(),
        }
    }

    /// The second scale factor of the transform of the present state: `DCM2_geometry::scale_transform2` (0x5b4810).
    /// O(1).
    ///
    /// The steps of [`Self::scale_transform1`], with λ2 (slot 29 of a scale, or 1.0 for a kind 0) in place of λ1.
    #[must_use]
    pub fn scale_transform2(&self, state: ApplyState, tol: f64) -> f64 {
        let s = &self.slots;
        let v = state.slot();
        match state.0 {
            6 | 9 => {
                if s[0].scale.kind() != 0 && !s[0].scale.is_invertible(tol) {
                    return 1.0;
                }
                let lambda = s[v].scale.lambda2();
                if s[0].scale.kind() == 0 {
                    lambda
                } else {
                    lambda / s[0].scale.lambda2()
                }
            }
            4 | 5 | 8 | 13 => s[1].scale.lambda2() * s[v].scale.lambda2(),
            _ => s[v].scale.lambda2(),
        }
    }

    /// Apply a transform to the geometry: `DCM2_geometry::apply_transform(T, rigid)` (0x5b1990).
    ///
    /// In the state 4 with `rigid`, the rigid concatenation first becomes `T ∘ rigid` (slot 40,
    /// `concatenate_rigid`, 0x5b1f80). That function makes +336 at the first use as a new identity (the shared kind-0
    /// scale, c = 1.0, the other values 0), and composes with `renorm` = false (0x5b1fab). Then slot S(state) becomes
    /// `T ∘ slot`, with `renorm` from the byte at g2 globals +9.
    pub fn apply(&mut self, state: ApplyState, t: &Transform2d, rigid: bool, angular: f64, epsilon: f64, renorm: bool) {
        if state.0 == 4 && rigid {
            let concatenation = self.rigid.get_or_insert(Transform2d::IDENTITY);
            t.compose_onto(concatenation, angular, epsilon, false);
        }
        let k = state.slot();
        t.compose_onto(&mut self.slots[k], angular, epsilon, renorm);
    }

    /// Reset the slots before a compute pass: `DCM2_geometry::reset_for_compute` (slot 29, 0x5b4eb0). O(1).
    ///
    /// v is the slot S(state). `held` is bit 0 of the geometry byte +372, and `undone` is the g2 globals byte +136
    /// ([`crate::system::g2::G2Globals::prepare_undone`]). The manager globals byte +24 is 0 in the slice, thus the
    /// function has no parameter for it. "Inverse" of R is `inverse(E)`, slot 1 gets `set_inverse(slot, E)`
    /// ([`Transform2d::set_inverse`]), and "A ∘ B" is `A.apply(B, A, E, false)`. "The identity" is
    /// `set_trf_to_identity` with the rotation of the slot 4 (the states 2, 7, 10, and 11) or of slot 1 (the states 4,
    /// 5, and 8), which gives a directed identity to the types 8 and 9 (`direction`). The steps, from the disassembly:
    ///
    /// - 0, 3, and the states that are more than 13 (an unsigned compare): no change.
    /// - 1: slot 1 becomes a copy of slot 0 (the inverse with `undone`), and slot 0 becomes the identity (with the
    ///   direction not turned).
    /// - 2, 7, 10, and 11: slot v becomes the identity.
    /// - 6, 9, 12, and 13: slot v becomes a copy of slot 0.
    /// - 5 and 8: slot v becomes a copy of slot 0, and slot 1 the inverse of slot v. Then, with `held` or `undone`,
    ///   slot v becomes the identity. Else, with a rigid concatenation R (+336), slot v becomes `inverse(R) ∘ slot v`.
    ///   These states do not change +336 or +344.
    /// - 4: slot 1 becomes the inverse of slot 0. Then, with `held` or `undone`, slot 0 becomes the identity. Else,
    ///   with no R, the function stops, and with R, slot 0 becomes `inverse(R) ∘ slot 0`. Last, with R: +344 becomes a
    ///   copy of R (a new identity at the first use), and R becomes the identity (with the direction not turned).
    ///
    /// Measured with `gdb` in the api model 647: the `DCM_old_re_evaluate_sr` (`re_evaluate_compute` with
    /// `DCM_UNDO_TO_INITIAL`) of a solved bi-scalable set resets slot 0 of its members in the state 4 with the byte
    /// +136 set. With `held` or `undone`, the original also clears bit 2 of the geometry dword +376, which the port
    /// does not keep.
    pub fn reset_for_compute(
        &mut self,
        state: ApplyState,
        held: bool,
        undone: bool,
        angular: f64,
        epsilon: f64,
        direction: DirectionSource<'_>,
    ) {
        let v = state.slot();
        let rotation = |t: &Transform2d| (t.c, t.s);
        match state.0 {
            1 => {
                let slot_0 = self.slots[0];
                if undone {
                    self.slots[1].set_inverse(&slot_0, epsilon);
                } else {
                    self.slots[1].copy_from(&slot_0);
                }
                set_identity_or_directed(&mut self.slots[0], direction);
            }
            2 | 7 | 10 | 11 => {
                let reference = rotation(&self.slots[4]);
                set_trf_to_identity(&mut self.slots[v], reference, direction);
            }
            6 | 9 | 12 | 13 => {
                let slot_0 = self.slots[0];
                self.slots[v].copy_from(&slot_0);
            }
            5 | 8 => {
                let slot_0 = self.slots[0];
                self.slots[v].copy_from(&slot_0);
                let slot_v = self.slots[v];
                self.slots[1].set_inverse(&slot_v, epsilon);
                if held || undone {
                    let reference = rotation(&self.slots[1]);
                    set_trf_to_identity(&mut self.slots[v], reference, direction);
                } else if let Some(r) = self.rigid {
                    r.inverse(epsilon)
                        .compose_onto(&mut self.slots[v], angular, epsilon, false);
                }
            }
            4 => {
                let slot_0 = self.slots[0];
                self.slots[1].set_inverse(&slot_0, epsilon);
                if held || undone {
                    let reference = rotation(&self.slots[1]);
                    set_trf_to_identity(&mut self.slots[0], reference, direction);
                } else if let Some(r) = self.rigid {
                    r.inverse(epsilon)
                        .compose_onto(&mut self.slots[0], angular, epsilon, false);
                } else {
                    return;
                }
                if let Some(r) = self.rigid.as_mut() {
                    let mut copy = self.rigid_copy.unwrap_or(Transform2d::IDENTITY);
                    copy.copy_from(r);
                    self.rigid_copy = Some(copy);
                    set_identity_or_directed(r, direction);
                }
            }
            _ => {}
        }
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

    /// The direction source of a geometry that is not a uni- or a bi-scalable set.
    fn plain() -> Option<Vec2> {
        None
    }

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

    /// A translation transform with the identity scale.
    fn translation(x: f64, y: f64) -> Transform2d {
        let mut t = Transform2d::IDENTITY;
        t.set_translation(Vec2::new(x, y));
        t
    }

    #[test]
    fn the_reset_of_the_states_without_a_rigid_concatenation() {
        let (a, e) = (1.0e-11, 2.2e-15);
        let base = TransformSlots {
            slots: [
                translation(1.0, 2.0),
                translation(3.0, 0.0),
                translation(0.0, 4.0),
                translation(5.0, 5.0),
                translation(6.0, 6.0),
            ],
            ..TransformSlots::default()
        };
        let reset = |state: i32| {
            let mut s = base;
            s.reset_for_compute(ApplyState(state), false, false, a, e, &mut plain);
            s
        };
        for state in [0, 3, 14, -1] {
            assert_eq!(reset(state), base, "state {state}");
        }
        let s = reset(1);
        assert_eq!((s.slots[0], s.slots[1]), (Transform2d::IDENTITY, base.slots[0]));
        for (state, v) in [(2, 2), (7, 3), (10, 3), (11, 4)] {
            let s = reset(state);
            assert_eq!(s.slots[v], Transform2d::IDENTITY, "state {state}");
        }
        for (state, v) in [(6, 2), (9, 3), (12, 2), (13, 2)] {
            assert_eq!(reset(state).slots[v], base.slots[0], "state {state}");
        }
        for (state, v) in [(5, 2), (8, 3)] {
            let s = reset(state);
            assert_eq!(s.slots[v], base.slots[0], "state {state}");
            assert_eq!(s.slots[1].translation(), Vec2::new(-1.0, -2.0), "state {state}");
        }
        let s = reset(4);
        assert_eq!(
            (s.slots[0], s.slots[1].translation()),
            (base.slots[0], Vec2::new(-1.0, -2.0))
        );
        assert_eq!((s.rigid, s.rigid_copy), (None, None));
    }

    #[test]
    fn the_g2_byte_136_resets_the_slot_and_inverts_slot_1_of_the_state_1() {
        let (a, e) = (1.0e-11, 2.2e-15);
        let base = TransformSlots {
            slots: [translation(1.0, 2.0); 5],
            ..TransformSlots::default()
        };
        // The state 4 with no rigid concatenation: the slot 0 becomes the identity, not left as it is.
        let mut s = base;
        s.reset_for_compute(ApplyState(4), false, true, a, e, &mut plain);
        assert_eq!(s.slots[0], Transform2d::IDENTITY);
        assert_eq!(s.slots[1].translation(), Vec2::new(-1.0, -2.0));
        // The states 5 and 8: the slot v becomes the identity.
        let mut t = base;
        t.reset_for_compute(ApplyState(5), false, true, a, e, &mut plain);
        assert_eq!(t.slots[2], Transform2d::IDENTITY);
        // The state 1: slot 1 gets the inverse of slot 0, not a copy.
        let mut u = base;
        u.reset_for_compute(ApplyState(1), false, true, a, e, &mut plain);
        assert_eq!(u.slots[1].translation(), Vec2::new(-1.0, -2.0));
        assert_eq!(u.slots[0], Transform2d::IDENTITY);
    }

    #[test]
    fn the_reset_of_the_state_4_moves_the_rigid_concatenation_to_its_copy() {
        let (a, e) = (1.0e-11, 2.2e-15);
        let mut s = TransformSlots {
            slots: [translation(1.0, 2.0); 5],
            rigid: Some(translation(1.0, 0.0)),
            rigid_copy: None,
        };
        s.reset_for_compute(ApplyState(4), false, false, a, e, &mut plain);
        assert_eq!(s.slots[1].translation(), Vec2::new(-1.0, -2.0));
        assert_eq!(s.slots[0].translation(), Vec2::new(0.0, 2.0));
        assert_eq!(s.rigid_copy, Some(translation(1.0, 0.0)));
        assert_eq!(s.rigid, Some(Transform2d::IDENTITY));
        // The states 5 and 8 use the concatenation, but do not change +336 or +344.
        let mut t = TransformSlots {
            slots: [translation(1.0, 2.0); 5],
            rigid: Some(translation(1.0, 0.0)),
            rigid_copy: None,
        };
        t.reset_for_compute(ApplyState(5), false, false, a, e, &mut plain);
        assert_eq!(t.slots[2].translation(), Vec2::new(0.0, 2.0));
        assert_eq!(t.slots[1].translation(), Vec2::new(-1.0, -2.0));
        assert_eq!((t.rigid, t.rigid_copy), (Some(translation(1.0, 0.0)), None));
        // Bit 0 of +372 sets the slot to the identity in place of the concatenation.
        let mut h = TransformSlots {
            slots: [translation(1.0, 2.0); 5],
            rigid: Some(translation(1.0, 0.0)),
            rigid_copy: None,
        };
        h.reset_for_compute(ApplyState(4), true, false, a, e, &mut plain);
        assert_eq!(h.slots[0], Transform2d::IDENTITY);
        assert_eq!(h.rigid_copy, Some(translation(1.0, 0.0)));
    }

    #[test]
    fn a_scalable_set_gets_a_directed_identity_turned_by_the_reference() {
        let mut s = TransformSlots::default();
        s.slots[4].c = 0.0;
        s.slots[4].s = 1.0;
        let calls = std::cell::Cell::new(0);
        let mut direction = || {
            calls.set(calls.get() + 1);
            Some(Vec2::new(1.0, 0.0))
        };
        s.reset_for_compute(ApplyState(2), false, false, 1.0e-11, 2.2e-15, &mut direction);
        assert_eq!(calls.get(), 1);
        // e = ((s·dy) + (c·dx), (c·dy) + ((−s)·dx)) with (c, s) = (0, 1) of slot 4.
        assert_eq!(
            s.slots[2].scale,
            crate::model::transform::Scale::Orth {
                lambda1: 1.0,
                lambda2: 1.0,
                e: Vec2::new(0.0, -1.0)
            }
        );
        // The state 6 copies slot 0 and does not ask for the direction.
        s.reset_for_compute(ApplyState(6), false, false, 1.0e-11, 2.2e-15, &mut direction);
        assert_eq!(calls.get(), 1);
    }

    #[test]
    fn set_inverse_keeps_the_kind_of_the_scale_of_slot_1() {
        let mut s = TransformSlots::default();
        s.slots[0] = translation(1.0, 2.0);
        s.slots[1].scale = crate::model::transform::Scale::Iso(3.0);
        s.reset_for_compute(ApplyState(4), false, false, 1.0e-11, 2.2e-15, &mut plain);
        assert_eq!(s.slots[1].scale, crate::model::transform::Scale::Iso(1.0));
        assert_eq!(s.slots[1].translation(), Vec2::new(-1.0, -2.0));
    }
}
