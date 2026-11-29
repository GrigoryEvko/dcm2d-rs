//! The value and the transforms of a `DCM2_scalar_freedom` (constructor 0x59a3b0): the geometry of a variable g node
//! and of an equal size g node.
//!
//! A scalar freedom holds a start value (+56) and five transforms (+64 thru +96), one for each slot of the
//! apply-transforms state ([`ApplyState::slot`]). The value of a state is the start value plus the transform of its
//! slot, plus the transform of slot 1 in the states 4, 5, 8, and 13. The byte +128 (`undo_for_dynamic`) changes
//! [`reset_for_compute`]. The byte +129 is 0 in the port, because no path of the port writes it. Thus the steps of
//! +112 and +120 do not apply.
//!
//! The owners of a scalar freedom keep these fields: `system::variables::PublicVariable` and
//! `system::equal_distance::EqualSize`.

use super::view::ApplyState;

/// The bit set of the states whose `reset_for_compute` (0x599f50) reads the transform of the state: 306, the states
/// 1, 4, 5, and 8.
const RESET_READ_STATES: u32 = 306;

/// `DCM2_scalar_freedom::value(true)` (0x59a650) in the apply state `state`. O(1).
///
/// The state 0 gives the start value (+56). Each other state gives the start value plus the transform of its slot,
/// plus the transform of slot 1 in the states 4, 5, 8, and 13, in this sequence of the additions.
#[must_use]
pub fn value(start: f64, transforms: &[f64; 5], state: ApplyState) -> f64 {
    if state.0 == 0 {
        return start;
    }
    let value = start + transforms[state.slot()];
    if state.composes_with_slot_1() {
        value + transforms[1]
    } else {
        value
    }
}

/// `DCM2_scalar_freedom::transform()` (0x59a740) in the apply state `state`: the transform of the slot of the state,
/// plus the transform of slot 1 in the states 4, 5, 8, and 13. O(1).
#[must_use]
pub fn transform(transforms: &[f64; 5], state: ApplyState) -> f64 {
    let transform = transforms[state.slot()];
    if state.composes_with_slot_1() {
        transform + transforms[1]
    } else {
        transform
    }
}

/// `DCM2_scalar_freedom::set_value(x, rigid)` (0x59a410) in the apply state `state`: the state 0 changes nothing.
/// Else the transform of the slot of the state becomes x − start, minus the transform of slot 1 in the states 4, 5,
/// 8, and 13. O(1).
///
/// The second argument `rigid` changes the function only in the state 4 (0x59a500): before the same write of slot
/// 0, the rigid transform +112 becomes `(x − ((t0 + start) + t1)) + r`, with r = +112 if the byte +129 is set, else
/// 0. Only the constructor (0x59a3b0, the dword +128 = 1) and `wipe_rigid` (0x599490) write the byte +129, and they
/// write 0. Each read of +112 (`reset_for_compute`, `invert_transform_last_step`, `concatenate_rigid`) has the byte
/// +129 as its condition. Thus the port keeps no +112, and the two forms give the same state.
///
/// Measured with `gdb` in `cad_6077_30` (step 30, `restore_state_from_cache` from 0xaa1776, state 4, rigid 1): the
/// start 0x4004000000000000, the slots 0 and 1 are 0 and 0x8000000000000000 before and after, +112 changes from
/// uninitialised bits to 0, and the bytes +128 thru +131 are 1, 0, 0, 0.
pub fn set_value(start: f64, transforms: &mut [f64; 5], state: ApplyState, x: f64) {
    if state.0 == 0 {
        return;
    }
    let k = state.slot();
    transforms[k] = if state.composes_with_slot_1() {
        x - start - transforms[1]
    } else {
        x - start
    };
}

/// `DCM2_scalar_freedom::initialise_for_resolve()` (0x599450): the five transforms become 0. The transform of slot 3
/// keeps its value if the byte +23 of the globals at +16 is set, which the port takes as 0. O(1).
pub const fn initialise_for_resolve(transforms: &mut [f64; 5]) {
    *transforms = [0.0; 5];
}

/// `DCM2_scalar_freedom::reset_for_compute()` (0x599f50) in the apply state `state`, with the byte +128
/// `undo_for_dynamic` and the g2 globals byte +136 `undone`. O(1).
///
/// 1. The states 2, 5, 6, 12, and 13 copy the transform of slot 0 into slot 2. The states 7, 8, and 9 copy it into
///    slot 3.
/// 2. The states 1, 4, 5, and 8 read the transform t of the slot of the state. The state 1 writes t (−t with
///    `undone`) into slot 1. The states 4, 5, and 8 write −t into slot 1. Then the slot of the state becomes 0,
///    except in the states 4, 5, and 8 with the byte +128 clear and `undone` clear.
/// 3. The states 6, 9, 12, and 13 keep the copy. Each other state writes 0 into the slot of the state.
pub fn reset_for_compute(transforms: &mut [f64; 5], state: ApplyState, undo_for_dynamic: bool, undone: bool) {
    let s = state.0;
    let k = state.slot();
    if matches!(s, 2 | 5 | 6 | 12 | 13 | 7..=9) {
        transforms[k] = transforms[0];
    }
    let read = u32::try_from(s).is_ok_and(|bit| bit < 32 && (RESET_READ_STATES >> bit) & 1 != 0);
    if !read {
        if !matches!(s, 6 | 9 | 12 | 13) {
            transforms[k] = 0.0;
        }
        return;
    }
    let t = transforms[k];
    if s <= 3 {
        transforms[1] = if undone { -t } else { t };
        transforms[k] = 0.0;
        return;
    }
    transforms[1] = -t;
    if undo_for_dynamic || undone {
        transforms[k] = 0.0;
    }
}

/// `DCM2_scalar_freedom::reset_transform(a1)` (slot 27, 0x599a60) in the apply state `state`, with the byte +128
/// `undo_for_dynamic`, the g2 globals byte +136 `undone`, and the tolerance `epsilon` (manager globals +104). O(1).
///
/// In the states 4, 5, 8, and 13 (the bit set 0x2130) with `undone` clear, and with `a1` or the byte +128 clear: if
/// |t + u| > ε (`comisd` with `ja`: a NaN gives no change), with t the transform of the slot of the state and u the
/// transform of slot 1, the slot of the state becomes −u. Else it keeps t. Each other case writes 0 into the slot of
/// the state.
pub fn reset_transform(
    transforms: &mut [f64; 5],
    state: ApplyState,
    a1: bool,
    undo_for_dynamic: bool,
    undone: bool,
    epsilon: f64,
) {
    let k = state.slot();
    if !state.composes_with_slot_1() || undone || (!a1 && undo_for_dynamic) {
        transforms[k] = 0.0;
        return;
    }
    let u = transforms[1];
    if (transforms[k] + u).abs() > epsilon {
        transforms[k] = -u;
    }
}

/// `DCM2_scalar_freedom::invert_transform()` (slot 22, 0x5998d0) in the apply state `state`: the transform of the
/// slot of the state changes its sign. The states 4, 5, 8, and 13 (the bit set 0x2130, `bt` at the label of the
/// slots 0, 2, and 3) change nothing. O(1).
pub fn invert_transform(transforms: &mut [f64; 5], state: ApplyState) {
    if state.composes_with_slot_1() {
        return;
    }
    let k = state.slot();
    transforms[k] = -transforms[k];
}

/// `DCM2_scalar_freedom::invert_transform_last_step()` (slot 23, 0x599d10) in the apply state `state`: only in the
/// states 4, 5, 8, and 13 (the bit set 0x2130), the transform t of the slot of the state and the transform u of slot
/// 1 become −u and −t. The byte +129 is 0 in the port, thus the step of +112 and +120 does not apply. O(1).
pub fn invert_transform_last_step(transforms: &mut [f64; 5], state: ApplyState) {
    if !state.composes_with_slot_1() {
        return;
    }
    let k = state.slot();
    let t = transforms[k];
    transforms[k] = -transforms[1];
    transforms[1] = -t;
}

#[cfg(test)]
mod tests {
    use super::{
        initialise_for_resolve, invert_transform, invert_transform_last_step, reset_for_compute, set_value, transform,
        value,
    };

    #[test]
    fn the_inverts_change_the_signs_of_the_slot_of_the_state() {
        let mut t = [1.0, 2.0, 3.0, 4.0, 5.0];
        invert_transform(&mut t, ApplyState(1));
        assert_eq!(t, [-1.0, 2.0, 3.0, 4.0, 5.0]);
        invert_transform(&mut t, ApplyState(4));
        assert_eq!(t, [-1.0, 2.0, 3.0, 4.0, 5.0]);
        invert_transform_last_step(&mut t, ApplyState(4));
        assert_eq!(t, [-2.0, 1.0, 3.0, 4.0, 5.0]);
        invert_transform_last_step(&mut t, ApplyState(1));
        assert_eq!(t, [-2.0, 1.0, 3.0, 4.0, 5.0]);
    }
    use crate::model::view::ApplyState;

    #[test]
    fn the_value_of_a_state_adds_the_transform_of_its_slot_and_of_slot_1_in_the_composed_states() {
        let t = [0.5, 0.25, 2.0, 0.0, 0.0];
        assert_eq!(value(3.0, &t, ApplyState(0)), 3.0);
        assert_eq!(value(3.0, &t, ApplyState(4)), 3.75);
        assert_eq!(value(3.0, &t, ApplyState(12)), 5.0);
        assert_eq!(value(3.0, &t, ApplyState(13)), 5.25);
        assert_eq!(transform(&t, ApplyState(13)), 2.25);
    }

    #[test]
    fn set_value_writes_the_slot_of_the_state_and_the_state_0_changes_nothing() {
        let mut t = [0.0, -0.5, 0.0, 0.0, 0.0];
        set_value(3.0, &mut t, ApplyState(0), 9.0);
        assert_eq!(t, [0.0, -0.5, 0.0, 0.0, 0.0]);
        set_value(3.0, &mut t, ApplyState(4), 4.0);
        assert_eq!(t[0], 1.5);
        assert_eq!(value(3.0, &t, ApplyState(4)), 4.0);
        set_value(3.0, &mut t, ApplyState(12), 4.0);
        assert_eq!(t[2], 1.0);
    }

    #[test]
    fn the_reset_for_compute_of_the_state_4_moves_slot_0_into_slot_1() {
        let mut t = [0.75, 0.0, 0.0, 0.0, 0.0];
        reset_for_compute(&mut t, ApplyState(4), false, false);
        assert_eq!(t, [0.75, -0.75, 0.0, 0.0, 0.0]);
        reset_for_compute(&mut t, ApplyState(4), true, false);
        assert_eq!(t, [0.0, -0.75, 0.0, 0.0, 0.0]);
        let mut u = [0.75, 0.0, 0.0, 0.0, 0.0];
        reset_for_compute(&mut u, ApplyState(12), true, false);
        assert_eq!(u[2], 0.75);
        initialise_for_resolve(&mut u);
        assert_eq!(u, [0.0; 5]);
    }
}
