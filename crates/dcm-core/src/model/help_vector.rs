//! The help vector of a dimension end on a point, a line, or a circle: `DCM2_help_vector` (168 bytes, the constructor
//! 0x61c530, the vtable 0xDE2520) and the `DCM2_dim_end` that holds it at +24 (notes section 123.4).
//!
//! The vectors of the help object are a [`HelpVector`]: the base vector (+64) and one vector for each transform slot
//! (+80 + 16·k). [`VectorEnd`] adds the fields of the help object that the functions of the dimension end read, and
//! the two fields of the dimension end. The apply-transforms state selects the slot, as for a help parameter
//! (`crate::model::help_parameter`).
//!
//! The slots of the vtable 0xDE2520 that the port uses (measured from the relocations of `.data.rel.ro`):
//!
//! | Slot | Function |
//! |---|---|
//! | 3 | `vector(bool)` (0x61afc0) |
//! | 7 | `new_vector` (0x619b30) |
//! | 22 | `initialise` (0x619fc0) |
//! | 23 | `reset_for_compute` (0x61bf80) |
//! | 25 | `undo` (0x61a610) |
//! | 26 | `undo_to_last_step` (0x61aeb0) |
//! | 29 | `set_value(const DCM2_vec_2d&)` (0x61a8c0) |
//! | 31 | `jiggle` (0x619b60), which is empty |

use d3u::geom::Vec2;

use super::help_parameter::{
    initialised_end_mask, reset_slots_for_compute, set_slot_value, undo_end_mask, undo_end_mask_last_step, undo_slot,
    undo_slots_to_last_step,
};
use super::kinds::GeometryKind;
use super::view::ApplyState;
use crate::measure::dimension_points::HelpVector;

/// The types of `DCM2_new_help_point` (0x61c610) that get a help parameter: the mask 0x3C0078.
const HELP_PARAMETER_TYPES: u32 = 0x003C_0078;

/// The types of `DCM2_new_help_point` (0x61c610) that get a help vector: the mask 0x2031007 (the point, the line, the
/// circle, the fixed-radius circle, and the types 16, 17, and 25).
const HELP_VECTOR_TYPES: u32 = 0x0203_1007;

/// A dimension end with a help vector: `DCM2_dim_end` (constructor 0x3892a0) with a `DCM2_help_vector` at +24.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct VectorEnd {
    /// The base vector (+64) and the vectors of the five transform slots (+80 + 16·k) of the help object
    pub help: HelpVector,
    /// The reset state of the help object (+160): 3 after the constructor and after `initialise`, 2 after
    /// `set_value`
    pub reset_state: i32,
    /// The dword +28 of the help object. The value 1 marks a vector that the dimension end must not change.
    pub dword_28: i32,
    /// The dword +32 of the help object. The value 1 marks a locked vector.
    pub dword_32: i32,
    /// The byte +24 of the help object: `set_undo_for_dynamic` (0x61c450) writes it, and the constructor writes 1
    pub undo_for_dynamic: bool,
    /// The entry of the help point positions cache of the PGM (+40 of the help object): the index of the entry in
    /// `crate::pgm::positions::Caches::help`, or `None`
    pub cache: Option<u32>,
    /// The dword +32 of the dimension end
    pub status: i32,
    /// The flag word +36 of the dimension end. Bit 0: a solve wrote the vector. Bit 3: the cache refresh does not read
    /// the help point.
    pub mask: u32,
}

impl VectorEnd {
    /// Make the end of `DCM2_dim_end(g, data, true)` (0x3892a0) for a geometry of the type `kind`:
    /// `DCM2_new_help_point(g, unmapped)` (0x61c610) gives a help vector for a type of the mask 0x2031007 that is not
    /// a type of the mask 0x3C0078 of a help parameter. The other types give `None`. O(1).
    ///
    /// The constructor of the help vector (0x61c530) writes (0, 0) into each vector, 0 into +28 and +32, 1 into the
    /// byte +24, and 3 into +160. The dimension end writes 0 into its +32 and +36.
    #[must_use]
    pub fn new(kind: GeometryKind) -> Option<Self> {
        let bit = u32::try_from(kind.0).ok().filter(|&t| t <= 25).map(|t| 1_u32 << t)?;
        (bit & HELP_PARAMETER_TYPES == 0 && bit & HELP_VECTOR_TYPES != 0).then_some(Self {
            help: HelpVector::default(),
            reset_state: 3,
            dword_28: 0,
            dword_32: 0,
            undo_for_dynamic: true,
            cache: None,
            status: 0,
            mask: 0,
        })
    }

    /// `true` if the dimension end must not change the vector: +28 or +32 of the help object is 1.
    #[must_use]
    pub const fn locked(&self) -> bool {
        self.dword_28 == 1 || self.dword_32 == 1
    }

    /// `vector(transformed)` (slot 3, 0x61afc0) in the apply-transforms state `state`. O(1).
    #[must_use]
    pub fn vector(&self, state: ApplyState, transformed: bool) -> Vec2 {
        self.help.vector(state, transformed)
    }

    /// `new_vector(v)` (slot 7, 0x619b30): the base vector becomes `v`. O(1).
    pub fn new_vector(&mut self, v: Vec2) {
        self.help.new_vector(v);
    }

    /// `set_value(v)` (slot 29, 0x61a8c0) in the apply-transforms state `state`: the slot of the state gets `v − base`
    /// (`D3U_vec2::operator-`), and the states 4, 5, 8, and 13 then subtract the vector of slot 1 (`operator-=`).
    /// +160 becomes 2. O(1).
    pub fn set_value(&mut self, state: ApplyState, v: Vec2) {
        set_slot_value(&mut self.help.slots, self.help.base, state, v);
        self.reset_state = 2;
    }

    /// `reset_for_compute()` (slot 23, 0x61bf80) in the apply-transforms state `state`: the same table as
    /// [`crate::model::help_parameter::HelpParameter::reset_for_compute`], with the vectors of the slots, +160 as the
    /// reset state, the byte +24, and the g2 globals byte +136 (`undone`). O(1).
    pub fn reset_for_compute(&mut self, state: ApplyState, undone: bool) {
        reset_slots_for_compute(
            &mut self.help.slots,
            &mut self.reset_state,
            self.undo_for_dynamic,
            undone,
            state,
        );
    }

    /// `reset_transform(a1)` (slot 24, 0x61ad40) of the help object in the apply-transforms state `state`: in the
    /// states 4, 5, 8, and 13 (the bit set 0x2130), with the g2 globals byte +136 (`undone`) clear, and with `a1` or
    /// with the byte +24 clear, the vector of the slot of the state gets the negative of the vector of slot 1
    /// (`operator-`). Else that vector becomes (0, 0). +160 becomes 2. O(1).
    pub fn reset_transform(&mut self, state: ApplyState, a1: bool, undone: bool) {
        let k = state.slot();
        self.help.slots[k] = if state.composes_with_slot_1() && !undone && (a1 || !self.undo_for_dynamic) {
            -self.help.slots[1]
        } else {
            Vec2::ZERO
        };
        self.reset_state = 2;
    }

    /// `initialise(globals)` (slot 22, 0x619fc0) of the help object: (0, 0) goes into the vector of each slot and 3
    /// into +160. The vector of slot 3 stays only if the byte +23 of the manager globals is set, which the port takes
    /// as 0 (as `HelpParameter::initialise` does). The base vector does not change. O(1).
    pub fn initialise_help(&mut self) {
        self.help.slots = [Vec2::ZERO; 5];
        self.reset_state = 3;
    }

    /// `DCM2_dim_end::initialise()` (0x3892f0) of the end: slot 22 of the help object ([`Self::initialise_help`]),
    /// then +32 of the end = 0, and bit 2 and bit 1 of +36 get bit 0. O(1).
    pub fn initialise(&mut self) {
        self.initialise_help();
        self.status = 0;
        self.mask = initialised_end_mask(self.mask);
    }

    /// `DCM2_dim_end::undo()` (0x389760): slot 25 of the help object (`DCM2_help_vector::undo`, 0x61a610: the vector
    /// of the slot of the state becomes its negative, and +160 becomes 2), then [`undo_end_mask`]. O(1).
    pub fn undo(&mut self, state: ApplyState) {
        undo_slot(&mut self.help.slots, state);
        self.reset_state = 2;
        self.mask = undo_end_mask(self.mask);
    }

    /// `DCM2_dim_end::undo_to_last_step()` (0x3897a0): slot 26 of the help object
    /// (`DCM2_help_vector::undo_to_last_step`, 0x61aeb0: in the states 4, 5, 8, and 13 the slot of the state gets the
    /// negative of slot 1 and slot 1 gets the negative of that slot, and +160 becomes 2 if
    /// the state acts), then [`undo_end_mask_last_step`]. O(1).
    pub fn undo_to_last_step(&mut self, state: ApplyState) {
        if undo_slots_to_last_step(&mut self.help.slots, state) {
            self.reset_state = 2;
        }
        self.mask = undo_end_mask_last_step(self.mask);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A vector end with the vectors (k, −k) in the slots k, +160 = 2, and the byte +24 clear.
    fn solved() -> VectorEnd {
        let mut end = VectorEnd::new(GeometryKind::CIRCLE).expect("a help vector");
        for (k, slot) in end.help.slots.iter_mut().enumerate() {
            let k = f64::from(u8::try_from(k).expect("a slot index") + 1);
            *slot = Vec2::new(k, -k);
        }
        end.reset_state = 2;
        end.undo_for_dynamic = false;
        end
    }

    #[test]
    fn the_types_of_the_mask_get_a_help_vector_and_the_constructor_values() {
        for kind in [0, 1, 2, 12, 16, 17, 25] {
            let end = VectorEnd::new(GeometryKind(kind)).expect("a help vector");
            assert_eq!(
                (end.reset_state, end.undo_for_dynamic, end.locked()),
                (3, true, false),
                "the type {kind}"
            );
            assert_eq!(end.help, HelpVector::default());
        }
        for kind in [3, 4, 5, 6, 7, 18, 21, 26, -1] {
            assert_eq!(VectorEnd::new(GeometryKind(kind)), None, "the type {kind}");
        }
    }

    #[test]
    fn set_value_writes_the_slot_of_the_state_and_vector_reads_it() {
        let mut end = VectorEnd::new(GeometryKind::CIRCLE).expect("a help vector");
        end.new_vector(Vec2::new(1.0, 2.0));
        end.set_value(ApplyState(2), Vec2::new(1.5, 2.5));
        assert_eq!((end.help.slots[2], end.reset_state), (Vec2::new(0.5, 0.5), 2));
        assert_eq!(end.vector(ApplyState(2), true), Vec2::new(1.5, 2.5));
        assert_eq!(end.vector(ApplyState(2), false), Vec2::new(1.0, 2.0));
        // The state 3 writes slot 1. The state 5 uses slot 2 and subtracts slot 1.
        end.set_value(ApplyState(3), Vec2::new(2.0, 2.0));
        assert_eq!(end.help.slots[1], Vec2::new(1.0, 0.0));
        end.set_value(ApplyState(5), Vec2::new(4.0, 4.0));
        assert_eq!(end.help.slots[2], Vec2::new(3.0 - 1.0, 2.0));
        assert_eq!(end.vector(ApplyState(5), true), Vec2::new(4.0, 4.0));
        // The state 0 writes slot 0, not the base.
        end.set_value(ApplyState(0), Vec2::ZERO);
        assert_eq!(
            (end.help.base, end.help.slots[0]),
            (Vec2::new(1.0, 2.0), Vec2::new(-1.0, -2.0))
        );
    }

    #[test]
    fn reset_transform_negates_slot_1_only_in_the_composed_states() {
        // The state 5 uses slot 2 and composes with slot 1: slot 2 gets −(2, −2).
        let state = ApplyState(5);
        assert_eq!(state.slot(), 2);
        let mut end = solved();
        end.reset_transform(state, false, false);
        assert_eq!((end.help.slots[2], end.reset_state), (Vec2::new(-2.0, 2.0), 2));
        // The g2 globals byte +136 (`undone`) and the byte +24 without `a1` give (0, 0).
        let mut end = solved();
        end.reset_transform(state, false, true);
        assert_eq!(end.help.slots[2], Vec2::ZERO);
        let mut end = solved();
        end.undo_for_dynamic = true;
        end.reset_transform(state, false, false);
        assert_eq!(end.help.slots[2], Vec2::ZERO);
        end.reset_transform(state, true, false);
        assert_eq!(end.help.slots[2], Vec2::new(-2.0, 2.0));
        // The state 1 does not compose: its slot becomes (0, 0).
        let mut end = solved();
        end.reset_transform(ApplyState(1), true, false);
        assert_eq!(end.help.slots[ApplyState(1).slot()], Vec2::ZERO);
    }

    #[test]
    fn the_reset_follows_the_table_of_the_help_parameter() {
        // The state 1 moves slot 0 into slot 1.
        let mut end = solved();
        end.reset_for_compute(ApplyState(1), false);
        assert_eq!(
            (end.help.slots[0], end.help.slots[1], end.reset_state),
            (Vec2::ZERO, Vec2::new(1.0, -1.0), 0)
        );
        // The state 4 negates slot 0 into slot 1 with xorpd: a zero becomes −0.0.
        let mut end = solved();
        end.help.slots[0] = Vec2::ZERO;
        end.reset_for_compute(ApplyState(4), false);
        assert_eq!(end.help.slots[1].x.to_bits(), 0x8000_0000_0000_0000);
        assert_eq!(end.reset_state, 0);
        // The state 5 copies slot 0 into slot 2, and the byte +24 writes zero into slot 2.
        let mut end = solved();
        end.undo_for_dynamic = true;
        end.reset_for_compute(ApplyState(5), false);
        assert_eq!(
            (end.help.slots[1], end.help.slots[2], end.reset_state),
            (Vec2::new(-1.0, 1.0), Vec2::ZERO, 1)
        );
        // The early returns.
        for (reset_state, state) in [(3, 1), (4, 7), (1, 5), (0, 0), (0, 11)] {
            let mut end = solved();
            end.reset_state = reset_state;
            let before = end;
            end.reset_for_compute(ApplyState(state), false);
            assert_eq!(end, before, "+160 = {reset_state} in the state {state}");
        }
    }

    #[test]
    fn initialise_clears_the_slots_and_copies_bit_0_of_the_mask() {
        let mut end = solved();
        end.new_vector(Vec2::new(3.0, 4.0));
        end.status = 2;
        end.mask = 1 | 8;
        end.initialise();
        assert_eq!(end.help.slots, [Vec2::ZERO; 5]);
        assert_eq!(end.help.base, Vec2::new(3.0, 4.0));
        assert_eq!((end.reset_state, end.status, end.mask), (3, 0, 1 | 2 | 4 | 8));
        end.mask = 6;
        end.initialise();
        assert_eq!(end.mask, 0);
        end.dword_32 = 1;
        assert!(end.locked());
    }

    #[test]
    fn the_undo_negates_the_slot_of_the_state_and_the_last_step_exchanges_two_slots() {
        let mut end = solved();
        end.mask = 1;
        end.undo(ApplyState(1));
        assert_eq!(end.help.slots[0], Vec2::new(-1.0, 1.0));
        assert_eq!((end.reset_state, end.mask), (2, 4));
        let mut end = solved();
        end.mask = 2;
        end.undo_to_last_step(ApplyState(4));
        assert_eq!(end.help.slots[0], Vec2::new(-2.0, 2.0));
        assert_eq!(end.help.slots[1], Vec2::new(-1.0, 1.0));
        assert_eq!((end.reset_state, end.mask), (2, 1));
        let mut end = solved();
        end.reset_state = 3;
        end.undo_to_last_step(ApplyState(1));
        assert_eq!((end.help.slots, end.reset_state), (solved().help.slots, 3));
    }
}
