//! `DCM2_subdiagram_pre_solve` (64 bytes): the pre-solve of the trial path of `DCM2_subdiagram::resolvable`
//! (0xaca400).
//!
//! The probe `the_original_pre_solve_steps` of `dcm-oracle` measures the steps of `full_pre_solve` (0x871240) in the
//! two numeric scenarios. `solve_external_equal_dists` changes nothing. `jiggle_dimension_values` (0x86dc80) changes
//! the three dimension values 3.0, 2.0, and 0.5 by a small amount. The pre-solve cases 1 to 5 give 0 and change
//! nothing. `solve_constraints(0, true)` gives 1 and moves the two members. `matrix_rank` then gives the estimate of
//! `resolvable`.

use dcm_frustum::app::Application;

use super::cache::{RESTORE_DETAIL_1, StateCache};
use super::subdiagram::Subdiagram;
use crate::system::System;

/// The key of option 1038100 (`FX2D_BEHAVIOUR`): with the option on and no object at partition +3280, the mode is 2.
const X2D_BEHAVIOUR: i32 = 1_038_100;

/// The mode 0 (+40): `execute` calls `full_pre_solve`.
pub const MODE_FULL: i32 = 0;

/// The mode 1 (+40): `execute` calls `solve_constraints(0, true)`. The constructor does not write it.
pub const MODE_SOLVE: i32 = 1;

/// The mode 2 (+40): `execute` does nothing and gives 0.
pub const MODE_NONE: i32 = 2;

/// A `DCM2_subdiagram_pre_solve`. The g2 globals (+0), the manager globals (+8), the system (+16), and the
/// subdiagram (+24) are the arguments of the functions of the port. The cache of the caller (+48) is an argument of
/// [`System::execute_pre_solve`].
#[derive(Clone, PartialEq, Debug)]
pub struct PreSolve {
    /// The mode (+40): [`MODE_FULL`], [`MODE_SOLVE`], or [`MODE_NONE`]
    pub mode: i32,
    /// The own cache (+32): the constructor makes it after the jiggle, if the mode is not 2
    pub cache: Option<StateCache>,
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram_pre_solve(subdiagram, cache, with_cache)` (0x86d7c0). O(n + m).
    ///
    /// The mode is 2 if one of these conditions is true, else 0:
    ///
    /// - The subdiagram has a PGM loop dimension row (`contains_a_pgm_loop_dimension_row`). The rows of the slice
    ///   are `DCM2_dimension_row` objects.
    /// - The object at partition +3280 asks for it (slots 80 and 208). The port has no such object.
    /// - Option 1038100 is on (with no object at +3280).
    /// - A member is a regenerated parametric (the types 4 to 6), or `contains_pp_symmetry` (slot 104, 0xaa34b0,
    ///   which always gives 0) is true.
    /// - `with_cache` (the parameter byte 4) is clear.
    ///
    /// With the mode 0, the pre-solve makes its own [`StateCache`] of the present state.
    #[must_use]
    pub fn pre_solve(&self, s: &Subdiagram, with_cache: bool) -> PreSolve {
        let regenerated = s.g.iter().any(|r| (4..=6).contains(&self.geometry(r.node).kind.0));
        let blocked = self.globals.options.get(X2D_BEHAVIOUR) != 0 || regenerated;
        if blocked || !with_cache {
            return PreSolve {
                mode: MODE_NONE,
                cache: None,
            };
        }
        PreSolve {
            mode: MODE_FULL,
            cache: Some(self.state_cache(s, false)),
        }
    }

    /// `DCM2_subdiagram_pre_solve::execute()` (0x871360): the result is the strategy of `matrix_rank`. O(n + m) and
    /// the cost of the solve.
    ///
    /// 1. `solve_external_equal_dists` (0x86d980) runs only if the dword +212 of the types tables of the partition
    ///    (+2400) is not 0. The slice has no equal distance, and the probe measures no change.
    /// 2. The mode 1 calls `solve_constraints(0, true)`, the mode 2 gives 0, and the mode 0 calls `full_pre_solve`.
    /// 3. If the result is 0 (not for the mode 2): the restore of the own cache with the detail 1, the regeneration
    ///    of the members with active dependees (the types 4 to 6), and the delete of the own cache.
    ///
    /// `main` is the cache of `resolvable` (+48), which `full_pre_solve` restores on its path with
    /// `try_second_pre_solve`.
    ///
    /// # Panics
    ///
    /// For the modes 0 and 1: `full_pre_solve` (0x871240) and `solve_constraints` (0x765850) come with task N.3.
    pub fn execute_pre_solve(&mut self, pre: &mut PreSolve, s: &mut Subdiagram, main: &StateCache) -> bool {
        let _ = main;
        let result = match pre.mode {
            MODE_NONE => return false,
            MODE_SOLVE => panic!("solve_constraints (0x765850) of the pre-solve mode 1 comes with task N.3"),
            _ => self.full_pre_solve(pre, s),
        };
        if !result {
            if let Some(cache) = pre.cache.take() {
                self.restore_state_from_cache(&cache, s, RESTORE_DETAIL_1);
            }
            assert!(
                s.g.iter().all(|r| !(4..=6).contains(&self.geometry(r.node).kind.0)),
                "regenerate_during_compute (execute, 0x871360) is not in the slice"
            );
        }
        result
    }

    /// `DCM2_subdiagram_pre_solve::full_pre_solve()` (0x871240).
    ///
    /// 1. `jiggle_dimension_values` (0x86dc80), then the pre-solve cases 1 to 4 until one gives a value that is not
    ///    0, and else the case 5.
    /// 2. `solve_constraints(0, true)` with the byte +373 set. A result that is not 0 gives 1.
    /// 3. Else `presolve_without_dimensions` with the own cache, and `try_second_pre_solve` (a restore of the cache
    ///    of `resolvable`, a jiggle of 0.1, and `presolve_without_dimensions` again).
    ///
    /// # Panics
    ///
    /// Always: `jiggle_dimension_values`, the pre-solve cases, and the Newton loop of `solve_constraints` come with
    /// task N.3.
    pub fn full_pre_solve(&mut self, pre: &mut PreSolve, s: &mut Subdiagram) -> bool {
        let _ = (pre, s);
        panic!(
            "full_pre_solve (0x871240): jiggle_dimension_values (0x86dc80), the pre-solve cases, and \
             solve_constraints (0x765850) come with task N.3"
        )
    }

    /// `DCM2_subdiagram_pre_solve::restore_from_cache()` (0x86dac0): the restore of the own cache with the detail 1,
    /// and the delete of the cache. O(n + m).
    pub fn restore_pre_solve(&mut self, pre: &mut PreSolve, s: &Subdiagram) {
        if let Some(cache) = pre.cache.take() {
            self.restore_state_from_cache(&cache, s, RESTORE_DETAIL_1);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::subdiagram::tests::free_angle_lines;

    /// The parameter byte 4 gives the mode 0 and a cache. Without it the mode is 2, and `execute` gives 0.
    #[test]
    fn the_parameter_byte_4_selects_the_mode() {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        let pre = s.pre_solve(&sub, true);
        assert_eq!(pre.mode, MODE_FULL);
        assert_eq!(pre.cache, Some(s.state_cache(&sub, false)));
        let mut none = s.pre_solve(&sub, false);
        assert_eq!((none.mode, none.cache.is_none()), (MODE_NONE, true));
        let main = s.state_cache(&sub, false);
        assert!(!s.execute_pre_solve(&mut none, &mut sub, &main));
    }

    /// The restore of the pre-solve writes back the state of its cache and deletes the cache.
    #[test]
    fn the_restore_of_the_pre_solve_deletes_the_cache() {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        let mut pre = s.pre_solve(&sub, true);
        let k = s.globals.apply_state.slot();
        let before = s.geometry(l2).slots.slots[k];
        s.geometry_mut(l2).slots.slots[k].tx += 1.0;
        s.restore_pre_solve(&mut pre, &sub);
        assert_eq!(s.geometry(l2).slots.slots[k], before);
        assert!(pre.cache.is_none());
    }

    #[test]
    #[should_panic(expected = "0x871240")]
    fn the_full_pre_solve_is_open() {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        let mut pre = s.pre_solve(&sub, true);
        let main = s.state_cache(&sub, false);
        let _ = s.execute_pre_solve(&mut pre, &mut sub, &main);
    }
}
