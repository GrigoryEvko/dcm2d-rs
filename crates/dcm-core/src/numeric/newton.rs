//! The Newton class of the numeric node compute: `DCM2_subdiagram_nr` (vtable 0xd99e78) and the start of
//! `DCM2_subdiagram::solve_numerically` (0x75fe60, notes sections 62.2 and 63.2).
//!
//! `DCM2_subdiagram_nr::build` (0xad74a0) selects `DCM2_subdiagram_nr` for a subdiagram with no inequality row. The
//! numeric scenarios have no inequality row. `initialise_internal_data` (slot 0 of the vtable 0xd99e78, 0xad66c0)
//! calls `DCM2_subdiagram::initialise_accuracies` (0x75cae0) and makes the state of the loop.
//!
//! The trace of the original under `gdb` (task N.7) gives this path for each compute of the numeric node in the two
//! scenarios: five calls of `try_this_pass`, `process_for_compute(false)`, `solve_numerically(normal, true, false)`,
//! `initialise_internal_data`, `initialise_accuracies`, `skip_if_no_constraints`, then for each iteration
//! `update_equations`, `check_convergence(false)`, `pre_step`, `take_valid_step`, `take_step_that_improves_solution`,
//! and `start_next_step`. The last convergence test passes, then `post_process_result` and `compute_succeeded(false)`
//! run. No `process_failure`, no `jiggle_and_restart`, no `minimise`, and no homotopy occur.
//!
//! The pass that runs is the row 4 of `pass_configs` (1 1 1 1 0 0 1 0 0), but the third argument of
//! `solve_numerically` is 0, not f2. At `initialise_accuracies`, the byte "use best code" is 0, S_o is 1.0, +256 is
//! 3.0 (`process_for_compute` writes it), and the angle scale is 1/(2π).

use dcm_frustum::app::Application;

use super::subdiagram::Subdiagram;
use crate::system::System;

/// The iteration limit (+28 of the state) that `initialise_internal_data` (0xad66c0) writes: 40.
pub const ITERATION_LIMIT: i32 = 40;

/// The number of halving trials (+48 of the state) that `initialise_internal_data` (0xad66c0) writes: 40.
pub const HALVING_TRIALS: i32 = 40;

/// The state of the Newton loop: `DCM2_subdiagram_nr_state` (80 bytes, +32 of `DCM2_subdiagram_nr`). Each field
/// gives its offset. `initialise_internal_data` (0xad66c0) writes zeros into the bytes that have no field here.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct NewtonState {
    /// The iteration counter (+24). `start_next_step` (0xad1710) continues while it is less than [`Self::limit`].
    pub iteration: i32,
    /// The iteration limit (+28)
    pub limit: i32,
    /// The byte +46: `initialise_internal_data` writes 1
    pub byte_46: bool,
    /// The byte +47: a degenerate step sets it, and `pre_step` clears it. A pass of the convergence test gives the
    /// status 3 minus this byte.
    pub degenerate: bool,
    /// The number of halving trials (+48)
    pub trials: i32,
}

/// The internal data of a `DCM2_subdiagram_nr` after `initialise_internal_data` (0xad66c0): the state at +32, the
/// byte +16, and the sizes of the arrays at +24 (`DCM2_subdiagram_nr_arrays(s, n)`, 0x290 bytes).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct NewtonData {
    /// The state of the loop (+32)
    pub state: NewtonState,
    /// The byte +16: `initialise_internal_data` writes 1
    pub initialised: bool,
    /// The side s (subdiagram +164) of the arrays
    pub side: i32,
    /// The number of unknowns n (subdiagram +148) of the arrays
    pub n: i32,
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::initialise_accuracies()` (0x75cae0, notes section 62.2): the tolerances a_lin (+272) and a_ang
    /// (+280) of the Newton loop of `solve_numerically`. O(n) for [`Self::parameter_size`].
    ///
    /// The order of the disassembly, with ε10 = 10ε (manager globals +104), the angular resolution A (+96), the linear
    /// resolution L (+88), S_o (+248), and the angle scale S/(2π) (+400):
    ///
    /// 1. a_lin = ε10 × S_o. If `parameter_size` > S_o (`comisd` and `jbe`), a_lin = `parameter_size` × ε10.
    /// 2. With the byte "use best code" (+19), a_ang = ε10 × S/(2π). Else a_ang = a_lin.
    /// 3. Let v = S/(2π) × A. If a_ang > v, or a_lin > L (`comisd` and `ja`, and `jbe`), then a_ang = v. Then, if
    ///    ε10 > v, a_ang = ε10 and the angle scale becomes 1.0 (`set_angle_scale_factor`, 0x3612b0). Then a_lin = L.
    ///
    /// The inline copy at the start of `solve_constraints` ([`Self::initialise_accuracies_inline`]) is different: it
    /// reads no "use best code" and has no test of ε10 against v. The byte "use best code" is 0 in the numeric
    /// scenarios, thus the test of `dcm-oracle` does not compare the branch of step 2 with the byte.
    ///
    /// # Panics
    ///
    /// Before `estimate_size`, and for the panics of [`Self::parameter_size`].
    pub fn subdiagram_initialise_accuracies(&self, s: &mut Subdiagram) {
        let r = &self.globals.resolutions;
        let size_origin = s
            .size
            .expect("estimate_size runs before initialise_accuracies")
            .size_origin;
        s.a_lin = r.relative * size_origin;
        let p = self.parameter_size(s);
        if !crate::branch::jbe(p, size_origin) {
            s.a_lin = p * r.relative;
        }
        let scale = s.scales.scales[0];
        let a_ang = if self.globals.use_best_code {
            r.relative * scale
        } else {
            s.a_lin
        };
        let v = scale * r.angular;
        s.a_ang = a_ang;
        // 0x75cb41 and 0x75cb4f: `ja` and `jbe`, thus a NaN gives no change. 0x75cb63: `ja`.
        if a_ang > v || s.a_lin > r.linear {
            s.a_ang = v;
            if r.relative > v {
                s.a_ang = r.relative;
                s.scales.scales[0] = 1.0;
            }
            s.a_lin = r.linear;
        }
    }

    /// `DCM2_subdiagram_nr::initialise_internal_data()` (slot 0, 0xad66c0): [`Self::subdiagram_initialise_accuracies`], then
    /// the arrays for s (+164) and n (+148), and the state of the loop with the iteration limit 40 and 40 halving
    /// trials. O(n) for the accuracies.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::subdiagram_initialise_accuracies`].
    pub fn initialise_internal_data(&self, s: &mut Subdiagram) -> NewtonData {
        self.subdiagram_initialise_accuracies(s);
        NewtonData {
            state: NewtonState {
                iteration: 0,
                limit: ITERATION_LIMIT,
                byte_46: true,
                degenerate: false,
                trials: HALVING_TRIALS,
            },
            initialised: true,
            side: s.side,
            n: s.n,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::params::SubResolvabilityParameters;
    use crate::numeric::subdiagram::tests::free_angle_lines;

    /// The subdiagram of the line 2 after `resolvable`.
    fn resolved() -> (System<crate::system::test_app::TestApp>, Subdiagram) {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        let mut params = SubResolvabilityParameters::global(true, false, false);
        assert_eq!(s.subdiagram_resolvable(&mut sub, &mut params, true, None), 1);
        (s, sub)
    }

    #[test]
    fn the_accuracies_are_ten_epsilon_times_the_size() {
        let (s, mut sub) = resolved();
        sub.a_lin = 0.0;
        sub.a_ang = 0.0;
        s.subdiagram_initialise_accuracies(&mut sub);
        let size_origin = sub.size.expect("a size").size_origin;
        let expected = s.globals.resolutions.relative * size_origin;
        assert_eq!(sub.a_lin.to_bits(), expected.to_bits());
        assert_eq!(sub.a_ang.to_bits(), expected.to_bits());
    }

    #[test]
    fn a_large_size_gives_the_resolutions() {
        let (s, mut sub) = resolved();
        let r = s.globals.resolutions;
        let mut size = sub.size.expect("a size");
        size.size_origin = 1.0e20;
        sub.size = Some(size);
        s.subdiagram_initialise_accuracies(&mut sub);
        assert_eq!(sub.a_lin.to_bits(), r.linear.to_bits());
        assert_eq!(sub.a_ang.to_bits(), (sub.scales.scales[0] * r.angular).to_bits());
        // A very small angle scale: a_ang is 10ε, and the angle scale becomes 1.0.
        sub.scales.scales[0] = 1.0e-30;
        s.subdiagram_initialise_accuracies(&mut sub);
        assert_eq!(sub.a_ang.to_bits(), r.relative.to_bits());
        assert_eq!(sub.scales.scales[0].to_bits(), 1.0_f64.to_bits());
    }

    #[test]
    fn the_internal_data_has_the_limits_40() {
        let (s, mut sub) = resolved();
        let data = s.initialise_internal_data(&mut sub);
        assert_eq!((data.state.iteration, data.state.limit, data.state.trials), (0, 40, 40));
        assert!(data.initialised && data.state.byte_46 && !data.state.degenerate);
        assert_eq!((data.side, data.n), (4, 4));
    }
}
