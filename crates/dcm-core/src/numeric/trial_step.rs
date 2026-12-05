//! The trial steps of `DCM2_subdiagram::solve_constraints` (0x765850, decompiled lines 809 to 859) with
//! `apply_inverse_step` (0x761960) (task N.3, part o).
//!
//! # The measurement (with `gdb`)
//!
//! In the drag of the step 85 of `c8_rectangle`, the first `solve_constraints` (n = 7, m = 7) rejects one trial
//! step of its first iteration and accepts the half step. A later iteration rejects 20 trial steps, one after the
//! other: then the loop stops, and a new `solve_constraints` with m = 4 follows.

use dcm_frustum::app::Application;

use super::subdiagram::Subdiagram;
use crate::branch;
use crate::system::System;

/// The number of trial steps before `solve_constraints` stops its loop (the counter `v106`).
const MAX_TRIALS: usize = 20;

impl<F: Application> System<F> {
    /// The trial steps of `solve_constraints` (0x765850) in the mode 0: the accepted sum of squares, or `None` after
    /// 20 rejected steps. O(trials · (n + m·k)).
    ///
    /// Each trial adds δ to the members ([`Self::modify_geometries`]) and writes the residuals r with their sum of
    /// squares q' ([`Self::residuals`]). The step is accepted if q' is not more than `0.99·q` (`comisd` with `jbe` at
    /// 0x766754: a NaN accepts the step). Else [`Self::apply_inverse_step`] removes δ, and δ becomes `0.5·δ`.
    ///
    /// The first trial can also be accepted if q > q' and a row (slot 336) gives a value that is not 0. Slot 336 of
    /// a `DCM2_dimension_row` gives 0, thus the port does not do this test. The step data of `modify_geometries`
    /// goes only to slot 2000 of a node, which is the base `corrected_increment_on_freedom`.
    ///
    /// After 20 rejected steps (LABEL_135), the mode 0 stops the loop of `solve_constraints`. Then r holds the
    /// residuals of the last rejected step.
    pub fn trial_steps(&mut self, s: &mut Subdiagram, delta: &mut [f64], r: &mut [f64], sum: f64) -> Option<f64> {
        for _ in 0..MAX_TRIALS {
            self.modify_geometries(s, delta);
            let trial = self.residuals(s, r);
            if branch::jbe(trial, super::solve::ACCEPT_FACTOR * sum) {
                return Some(trial);
            }
            self.apply_inverse_step(s, delta);
            for d in delta.iter_mut() {
                *d *= 0.5;
            }
        }
        None
    }

    /// `DCM2_subdiagram::apply_inverse_step(δ)` (0x761960): [`Self::modify_geometries_with`] with −δ. The step data has
    /// the type 0, and it goes only to slot 2000 of a node: the scale component of a scalable set gets the inverse of
    /// its scale step. O(n + m).
    pub fn apply_inverse_step(&mut self, s: &mut Subdiagram, delta: &[f64]) {
        let inverse: Vec<f64> = delta.iter().map(|&d| -d).collect();
        self.modify_geometries_with(s, &inverse, true);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::subdiagram::tests::free_angle_lines;
    use crate::system::nodes::GNode;
    use crate::system::test_app::TestApp;
    use d3u::geom::Vec2;

    /// The subdiagram of the line 2 of `free_angle_lines` after `process_for_resolve`, with its unknowns, and the
    /// point 3.
    fn model() -> (System<TestApp>, Subdiagram, crate::model::arena::Id<GNode>) {
        let (mut s, [_, l2, p3, _], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        sub.params_374 = true;
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        assert!(s.process_for_resolve(&mut sub, false));
        (s, sub, p3)
    }

    /// The value (slot 169) of a geometry in the present view.
    fn value(s: &System<TestApp>, g: crate::model::arena::Id<GNode>) -> Vec2 {
        let view = s.bond_globals().view;
        s.bond_geometry(g).value(&view)
    }

    /// `apply_inverse_step` moves the members back: the point 3 has its first position again.
    #[test]
    fn the_inverse_step_moves_the_members_back() {
        let (mut s, mut sub, p3) = model();
        let n = usize::try_from(sub.n).expect("n is not negative");
        assert!(n > 0);
        let before = value(&s, p3);
        let delta: Vec<f64> = (0..n)
            .map(|i| 0.25 * f64::from(u8::try_from(i + 1).unwrap_or(1)))
            .collect();
        s.modify_geometries(&mut sub, &delta);
        assert_ne!(value(&s, p3), before);
        s.apply_inverse_step(&mut sub, &delta);
        assert!((value(&s, p3) - before).length() < 1.0e-12);
    }

    /// A step that makes the sum larger is not accepted with the sum 0: after 20 trials the members are at their
    /// first position, δ is `2^−20` of its first value, and r holds the residuals of the last trial. With a large
    /// sum, the first trial is accepted.
    #[test]
    fn twenty_rejected_steps_give_none_and_halve_the_step() {
        let (mut s, mut sub, p3) = model();
        let (n, side) = (
            usize::try_from(sub.n).expect("n is not negative"),
            usize::try_from(sub.m.max(sub.n)).expect("the side is not negative"),
        );
        let before = value(&s, p3);
        let mut delta = vec![1.0; n];
        let mut r = vec![0.0; side];
        assert_eq!(s.trial_steps(&mut sub, &mut delta, &mut r, 0.0), None);
        // 2^−20 = 1 / 1048576, an exact value.
        assert!(delta.iter().all(|&d| d.to_bits() == (1.0 / 1_048_576.0_f64).to_bits()));
        assert!((value(&s, p3) - before).length() < 1.0e-9);
        assert!(r.iter().any(|&x| x != 0.0));
        let mut delta = vec![1.0; n];
        let accepted = s.trial_steps(&mut sub, &mut delta, &mut r, f64::MAX);
        assert!(accepted.is_some_and(|q| q < f64::MAX));
        assert!(delta.iter().all(|&d| d == 1.0));
    }
}
