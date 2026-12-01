//! The value and the transforms of a `DCM2_vec_2d_freedom` (constructor 0x59ab60, vtable 0xdd9ad0): the geometry of
//! the equal size `DCM2_equal_der` of an EQUAL_FIRST_DERIVATIVE or an EQUAL_SECOND_DERIVATIVE.
//!
//! A vector freedom holds a start vector (+56) and five transform vectors (+72 thru +136), one for each slot of the
//! apply-transforms state. Each function of the class does with `D3U_vec2` operations what the function of the same
//! name of a `DCM2_scalar_freedom` does with a double: the decompiled `set_value` (0x59ad00), `value` (0x59ac40),
//! `transform` (0x59af60), `initialise_for_resolve` (0x5995c0), and `reset_for_compute` (0x59a120) use the same
//! slots, the same states, and the same sequence of the additions and the subtractions as their scalar functions.
//! Because the `D3U_vec2` operators act on each component, the port applies the scalar functions of
//! [`crate::model::scalar_freedom`] to each component. The bytes +200 (`undo_for_dynamic`, 1 after the constructor)
//! and +201 (0, as the byte +129 of a scalar freedom) have the same function as in a scalar freedom.

use d3u::geom::Vec2;

use super::scalar_freedom;
use super::view::ApplyState;

/// The start vector and the transforms of a `DCM2_vec_2d_freedom`, as one scalar freedom for each component.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VectorFreedom {
    /// The start vector (+56), one value for each component
    pub start: [f64; 2],
    /// The five transform vectors (+72 thru +136), the five slots for each component
    pub transforms: [[f64; 5]; 2],
    /// The byte +200: the constructor writes 1
    pub undo_for_dynamic: bool,
}

impl Default for VectorFreedom {
    /// The constructor (0x59ab60): the start vector and the transforms are (0, 0), and the byte +200 is 1.
    fn default() -> Self {
        Self {
            start: [0.0; 2],
            transforms: [[0.0; 5]; 2],
            undo_for_dynamic: true,
        }
    }
}

impl VectorFreedom {
    /// `DCM2_vec_2d_freedom::value(true)` (0x59ac40) in the apply state `state`. O(1).
    #[must_use]
    pub fn value(&self, state: ApplyState) -> Vec2 {
        let [x, y] = [0, 1].map(|i| scalar_freedom::value(self.start[i], &self.transforms[i], state));
        Vec2::new(x, y)
    }

    /// `DCM2_vec_2d_freedom::transform()` (0x59af60) in the apply state `state`. O(1).
    #[must_use]
    pub fn transform(&self, state: ApplyState) -> Vec2 {
        let [x, y] = [0, 1].map(|i| scalar_freedom::transform(&self.transforms[i], state));
        Vec2::new(x, y)
    }

    /// `DCM2_vec_2d_freedom::set_value(v, false)` (0x59ad00) in the apply state `state`. O(1).
    pub fn set_value(&mut self, state: ApplyState, v: Vec2) {
        for (i, x) in [v.x, v.y].into_iter().enumerate() {
            scalar_freedom::set_value(self.start[i], &mut self.transforms[i], state, x);
        }
    }

    /// The start vector (+56) as a `Vec2`. O(1).
    #[must_use]
    pub const fn start_vector(&self) -> Vec2 {
        Vec2::new(self.start[0], self.start[1])
    }

    /// `DCM2_vec_2d_freedom::initialise_for_resolve()` (0x5995c0): the five transforms become (0, 0). The transform of
    /// slot 3 keeps its value if the byte +23 of the globals at +16 is set, which the port takes as 0. O(1).
    pub const fn initialise_for_resolve(&mut self) {
        self.transforms = [[0.0; 5]; 2];
    }

    /// `DCM2_vec_2d_freedom::reset_for_compute()` (0x59a120) in the apply state `state`, with the g2 globals byte +136
    /// `undone`: [`scalar_freedom::reset_for_compute`] of each component. O(1).
    pub fn reset_for_compute(&mut self, state: ApplyState, undone: bool) {
        for t in &mut self.transforms {
            scalar_freedom::reset_for_compute(t, state, self.undo_for_dynamic, undone);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_components_follow_the_scalar_freedom() {
        let mut f = VectorFreedom {
            start: [1.0, -2.0],
            ..VectorFreedom::default()
        };
        f.set_value(ApplyState(4), Vec2::new(3.0, 5.0));
        assert_eq!(f.value(ApplyState(4)), Vec2::new(3.0, 5.0));
        assert_eq!(f.value(ApplyState(0)), Vec2::new(1.0, -2.0));
        assert_eq!(f.transform(ApplyState(4)), Vec2::new(2.0, 7.0));
        f.reset_for_compute(ApplyState(1), false);
        f.initialise_for_resolve();
        assert_eq!(f.transforms, [[0.0; 5]; 2]);
    }
}
