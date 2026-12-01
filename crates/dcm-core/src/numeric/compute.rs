//! `DCM2_subdiagram::compute(normal, propagate, restore_first, limited)` (0x762f50, notes section 60): the pass
//! loop of the numeric node compute.
//!
//! The trace of the original under `gdb` (task N.7) gives this path in the two numeric scenarios: no minimisation, no
//! limited-dof pass, no fixed help-point pass, five calls of `try_this_pass`, and the pass 4 (1 1 1 1 0 0 1 0 0) with
//! `process_for_compute` and `solve_numerically`. No failure, no homotopy, and no restore of a state cache occur.
//!
//! The census of the failed passes with `gdb` (task N.7, part h) in the generated CAD models of the seeds 17877, 1914,
//! 2082, and 6093 and the COMSOL model of the seed 19564: the pass 4 fails with the result 0. Its f3 = 1 saves the
//! failed state (`save_state_to_cache`), and the first cache gives back the start state with the detail 0. The pass
//! 5 and the pass 6 do not apply. The pass 7 applies, and `attempt_old_near_pt_pass` gives 0. The passes 8 and 9 do
//! not apply. A last chance (the flags 1 1 1 1) gets no homotopy. A numeric node (the flags x 1 0 1) gets the
//! homotopy, which also gives 0. Then the tail restores the first cache (`restore_first`) or the second cache.

use dcm_frustum::app::Application;

use super::cache::{RESTORE_DETAIL_0, StateCache};
use super::last_chance::LcModify;
use super::newton::{NewtonParameters, SOLVED_LOOSE, SOLVED_TIGHT};
use super::subdiagram::Subdiagram;
use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::model::transform::Transform2d;
use crate::options::keys::LARGE_CHANGE_SOLVING;
use crate::system::nodes::{GNode, VNode};
use crate::system::{Partition, System};

/// The type bits that are not a geometry (0xA703800).
const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;

/// The type bits of a set (0x4000380).
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// `pass_configs` (0xBA1840): the 10 rows of 9 ints of the pass loop (notes section 60.3).
pub const PASS_CONFIGS: [[i32; 9]; 10] = [
    [0, 0, 0, 0, 0, 0, 1, 0, 0],
    [0, 1, 0, 0, 0, 0, 1, 0, 0],
    [1, 0, 0, 0, 0, 0, 1, 0, 0],
    [1, 1, 1, 1, 0, 0, 0, 0, 0],
    [1, 1, 1, 1, 0, 0, 1, 0, 0],
    [1, 1, 1, 0, 0, 1, 1, 0, 0],
    [1, 2, 0, 0, 0, 0, 1, 0, 0],
    [1, 1, 1, 0, 1, 0, 1, 0, 0],
    [1, 1, 1, 0, 1, 0, 1, 1, 0],
    [1, 1, 1, 1, 0, 0, 1, 0, 1],
];

/// The degenerate attempts of the parameters of `solve_numerically` (the dword 7 at `rsp+0x18` of 0x75fe60).
const DEGENERATE_ATTEMPTS: i32 = 7;

/// `DCubed_dcm2_num_solv_helpers::compute_status` (the locals v99 to v105 of the decompiled 0x762f50). Each field
/// gives its offset.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ComputeStatus {
    /// The result (+0)
    pub result: i32,
    /// The residual (+8)
    pub residual: f64,
    /// The done flag (+16)
    pub done: bool,
    /// The byte +17: `scaling_centre_fixed` (slot 8 of the subdiagram vtable)
    pub scaling_fixed: bool,
    /// The byte +18: no member has a linear pattern node with values, or the values are not 2D with inequalities
    pub pattern: bool,
    /// The byte +19: the limited-dof pass applies (`attempt_limited_dof_pass`)
    pub limited: bool,
    /// The byte +20: the fixed help-point pass applies (`attempt_fixed_hp_pass`)
    pub fixed_hp: bool,
    /// The byte +21: the byte +366 of the subdiagram
    pub quick: bool,
}

impl ComputeStatus {
    /// `compute_status::try_this_pass(subdiagram, configuration)` (0x75bf00): `true` if the pass applies. O(1).
    ///
    /// The pass does not apply if f0 is 0 without the limited-dof pass, or if f1 is 0 without the fixed help-point
    /// pass. With f5 = 1, the pass needs the byte +364 and no byte +21. With f1 = 2, `move_help_points` must succeed.
    /// With f6 = 0, the pass needs the byte +18. With f7 = 1, `contains_pp_symmetry` (0xaa34b0) must be true, and it
    /// always gives 0. With f8 = 1, the result is the byte +378 (`flag_378`). `move_help_points` is the call of
    /// `DCM2_subdiagram::move_help_points(s, false)` (0x75bca0).
    #[must_use]
    pub fn try_this_pass(&self, f: &[i32; 9], flag_378: bool, move_help_points: impl FnOnce() -> bool) -> bool {
        if (!self.limited && f[0] == 0) || (!self.fixed_hp && f[1] == 0) {
            return false;
        }
        if f[5] == 1 {
            // The byte +364 of the subdiagram: `compute` writes 0 there at its start.
            return false;
        }
        if f[1] == 2 && !move_help_points() {
            return false;
        }
        if (f[6] == 0 && !self.pattern) || f[7] == 1 {
            return false;
        }
        f[8] != 1 || flag_378
    }
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::compute(normal, propagate, restore_first, limited)` (0x762f50): the result is 3, 2, 1, or 0.
    /// O(passes · (n + m) and the cost of the solves).
    ///
    /// 1. `scaling_centre_fixed` (slot 8) is the base function, thus the byte +17 is 0. +364 becomes 0.
    /// 2. [`Self::store_transform_substitutions`], and `regenerate_scalable_parametrics` (0xab8e50) acts only for the
    ///    members of the types 7 to 9. The two state caches and the size cache (S_o) are made. A restore of the
    ///    caches occurs only after a failed pass.
    /// 3. Slot 6 (+48, `lc_modify_transforms`): the base function does nothing. A last-chance subdiagram calls
    ///    `lc_modify_transforms` (0x679c70) with `modify`, the data of the last chance. No member has a linear pattern
    ///    node (slot 1096 is the base function), thus the byte +18 is 0.
    /// 4. No v record is a linear inequality. A subdiagram with a minimum (+356) and no linear inequality (+372)
    ///    gets +373 = 1 and [`Self::minimise`], and the pass loop does not run. A result of 1 or less with the byte
    ///    +378 calls `minimise` again with +377 = 1. Then the step 8.
    /// 5. With `limited`, [`Self::attempt_limited_dof_pass`]. Then [`Self::attempt_fixed_hp_pass`].
    /// 6. The pass loop: [`ComputeStatus::try_this_pass`] for each row of [`PASS_CONFIGS`]. The first pass that
    ///    applies gets the setup: +178 = 0, the restore of S_o, `propagate_support_transforms` with `propagate`,
    ///    +369 = (f7 = 0), the word +448 = (f1 = 0, f1 = 2), and +377 = +378 for f8 = 1, else 0
    ///    ([`Subdiagram::flag_377`]). A pass with f4 = 1 that
    ///    [`Self::attempt_old_near_pt_pass`] rejects goes to the next pass. Then [`Self::process_for_compute`]: a
    ///    failure gives the result 0 and ends the loop. Then [`Self::solve_numerically`] with the parameters of the
    ///    pass. A limited-dof pass (0 or 1) whose `limit_dofs` gives `false` solves with the parameters of the pass 2
    ///    or 4, and the loop continues after that pass.
    /// 7. After the solve: [`Self::try_again_with_safe_equations`] can set +373 and do the pass again. `tidy_up`
    ///    (0x75bd90) deletes the rows, and `tidy_up_after_fixed_hp_pass` (0x75a4c0) changes nothing. With a conic in
    ///    the global data, a failed pass gets [`Self::fix_conic_rho_values`] one time. A result 2 or 3 with
    ///    [`Self::numerical_occs_solved`] ends the loop. Else a record whose removed rows are not satisfied and whose
    ///    correction is more than 0 marks its rows as broken, and the pass runs again after the restore. A result 2
    ///    or 3 with no such correction is a failed pass. After a failed pass, a pass with f3 = 1 saves its state into
    ///    the second cache, and the first cache gives back the start state (the detail 0).
    /// 8. After all the passes fail, [`Self::try_homotopy_solving`].
    /// 9. The tail ([`Self::compute_tail`]).
    ///
    /// # Panics
    ///
    /// For linear inequalities (+372), for `propagate`
    /// (`propagate_support_transforms`, 0x75ef90), for the homotopy (`solve_numerically_using_homotopy`, 0x760300),
    /// for a last-chance subdiagram with no `modify`, and for the panics of the steps.
    #[allow(
        clippy::too_many_arguments,
        reason = "the four flags of the original and the data of the last chance"
    )]
    pub fn subdiagram_compute(
        &mut self,
        p: Id<Partition>,
        s: &mut Subdiagram,
        normal: bool,
        propagate: bool,
        restore_first: bool,
        limited: bool,
        modify: Option<&LcModify>,
    ) -> i32 {
        let mut status = ComputeStatus {
            result: 0,
            residual: 0.0,
            done: false,
            scaling_fixed: false,
            pattern: false,
            limited,
            fixed_hp: true,
            quick: s.quick,
        };
        self.store_transform_substitutions(s);
        // `regenerate_scalable_parametrics` (0xab8e50): slot 226 of each member of the types 7 to 9. Slot 226 of a
        // bi-scalable set is `DCM2_set_g_node::regenerate_parametrics` (0x95ccd0), which walks only the members of
        // the set.
        assert!(
            s.g.iter().all(|r| {
                let kind = self.geometry(r.node).kind.0;
                !(7..=9).contains(&kind) || (kind == 9 && self.set_members(r.node).is_empty())
            }),
            "regenerate_scalable_parametrics (compute, 0x762f50) is not in the slice"
        );
        // v93 and v110: two caches of the same state. A pass with f3 = 1 saves its failed state into the second.
        let first = self.try_state_cache(s, false);
        let mut saved = first.clone();
        let size_origin = s.size.map(|x| x.size_origin);
        // Slot 6 (+48): the base function (0x687be0) does nothing. A last-chance subdiagram has
        // `DCM2_last_chance_subdiag::lc_modify_transforms` (0x679c70).
        if s.last_chance {
            let lc = modify.expect("the compute of a last-chance subdiagram has the data of the last chance");
            self.lc_modify_transforms(lc);
        }
        assert!(
            !s.linear_inequalities,
            "the linear inequalities (+372) of compute (0x762f50) are not in the slice"
        );
        if s.minimum {
            // Measured with `gdb` in the step 85 of `c8_rectangle`: three computes (n = 7, m = 6), each with +356 set
            // and +372 clear, call `minimise` one time, and each `minimise` gives 3.
            s.flag_373 = true;
            let mut result = self.minimise(p, s);
            // Decompiled lines 189 thru 193: a result of 1 or less with the byte +378 calls `minimise` again with
            // +377 = 1 (the residual of a minimum-distance root for a help-point root). Measured with `gdb` in the
            // CAD model 11573: the first `minimise` gets to the limit of 60 iterations with +378 set, and the second
            // one also gives 0 at the limit. The result and the bits of the residual of each of the 5 calls agree
            // with the original. A last chance keeps its subdiagram for its next compute, thus +377 stays 1 for the
            // first `minimise` of that compute (measured in the CAD model 14665: 28 calls agree in bits).
            if result.status <= 1 && s.flag_378.get() {
                s.flag_377 = true;
                result = self.minimise(p, s);
            }
            status.result = result.status;
            status.residual = result.residual;
            status.done = result.done;
            return self.compute_tail(s, &status, restore_first, &first, &saved);
        }
        if limited {
            status.limited = self.attempt_limited_dof_pass(s);
        }
        status.fixed_hp = self.attempt_fixed_hp_pass(s);
        let mut conics = self.partitions[p].global_data.conics > 0;
        // v22 (the pass) and v91 (the pass of the last solve, for the homotopy)
        let mut pass = 0_usize;
        let mut solved_pass = 0_usize;
        while pass < PASS_CONFIGS.len() {
            let mut f = &PASS_CONFIGS[pass];
            if !status.try_this_pass(f, s.flag_378.get(), || self.move_help_points(s, false)) {
                pass += 1;
                continue;
            }
            assert!(
                f[1] != 2,
                "the pass 6 of compute (0x762f50) after move_help_points is not in the slice"
            );
            s.modified = false;
            if let (Some(size), Some(origin)) = (s.size.as_mut(), size_origin) {
                size.size_origin = origin;
            }
            if propagate {
                self.propagate_support_transforms(s);
            }
            s.flag_369 = f[7] == 0;
            // +377 gets the byte +378 for f8 = 1 (the pass 9, which `try_this_pass` gives only with +378), else 0.
            s.flag_377 = f[8] == 1 && s.flag_378.get();
            // +448 gets (f1 = 0, f1 = 2): `try_this_pass` gives the pass 0 or 2 only with the fixed help-point pass,
            // and it stops at f1 = 2. The g2 globals byte +137 becomes 0, and 1 for a pass of the old near point.
            if f[4] == 1 && !self.attempt_old_near_pt_pass(s) {
                pass += 1;
                continue;
            }
            let (processed, flag) = self.process_for_compute(p, s, f[0] == 0, f[1] == 0, f[6] == 0);
            if !processed {
                status.result = 0;
                self.delete_rows(s);
                break;
            }
            // Decompiled lines 274 thru 278 and LABEL_38 and LABEL_99: `scaling_centre_fixed` gives 0, thus a
            // limited-dof pass (f0 = 0) whose `limit_dofs` gives `false` solves with the configuration of the pass 2
            // (after the pass 0) or of the pass 4 (after the pass 1), and the loop continues after that pass. The rows
            // stay, and the translations (f6) stay those of the first pass.
            let translations = f[6] == 0;
            if f[0] == 0 && !flag {
                pass = if pass == 0 { 2 } else { 4 };
                f = &PASS_CONFIGS[pass];
            }
            solved_pass = pass;
            s.flag_363 = f[5] == 1;
            let params = NewtonParameters {
                process_flag: flag,
                translations,
                normal,
                degenerate_attempts: DEGENERATE_ATTEMPTS,
                degenerate: f[2] == 1,
            };
            // Measured with `gdb` (0x75fe60 and 0x762f50) in the CAD models 6077 and 8466: the pass 4 and the pass 9
            // give 0, also in the port. In each generated model that gets to the pass 9, the pass 9 fails. In the CAD
            // model 8466, the `not_consistent` walk of `set_failing_statuses_post_evaluate` (0x638890) after the
            // failure goes from a circle to its resolved set (`computing_object_hit`, 0x269d00).
            let result = self.solve_numerically(s, &params);
            status.result = result.status;
            status.residual = result.residual;
            status.done = true;
            if !s.flag_373 && self.try_again_with_safe_equations(s, &mut status) {
                s.flag_373 = true;
                // The same pass again (`--v22`).
                pass = pass.wrapping_sub(1);
            }
            // LABEL_44: `tidy_up` (0x75bd90) and `tidy_up_after_fixed_hp_pass` (0x75a4c0), which changes nothing
            // without the fixed help-point pass.
            self.delete_rows(s);
            let solved = matches!(status.result, SOLVED_LOOSE | SOLVED_TIGHT);
            if conics && !solved {
                // `fix_conic_rho_values` (0x75c510) adds e nodes for the conic members with a fixed rho. A count
                // that is not 0 does the same pass again, one time.
                assert!(
                    self.fix_conic_rho_values(s) == 0,
                    "the e nodes of fix_conic_rho_values (compute, 0x75c510) are not in the slice"
                );
                conics = false;
            }
            if solved {
                // LABEL_47: the port makes no occurrence row (+312), thus LABEL_108.
                let Some(v) = self.numerical_occ_not_solved(s) else {
                    break;
                };
                // LABEL_108: a record whose removed rows are not satisfied, with a correction more than 0, marks its
                // rows as broken, and the same pass runs again (`--v22`). The constraints of the dimension system
                // (+2452) get the change of `n_constraints_correction`. A record with no correction changes nothing.
                // Then the failed pass continues at LABEL_95 or LABEL_52.
                if s.v[v].constraint_correction > 0 {
                    let before = self.n_constraints_correction(s);
                    s.v[v].mark_occ_rows_as_broken();
                    pass = pass.wrapping_sub(1);
                    let after = self.n_constraints_correction(s);
                    let counts = &mut self.partitions[p].balance_counts;
                    counts[1] = counts[1].wrapping_add(before.wrapping_sub(after));
                }
            }
            // LABEL_95 and LABEL_52: a pass with f3 = 1 saves its failed state into the second cache. Then the first
            // cache gives back the state of the start.
            if f[3] == 1 {
                // `save_state_to_cache` (0xaa1a10): `release_cache` and the saves of the constructor.
                saved = Ok(self.state_cache(s, false));
            }
            self.restore_state_from_cache(Self::cache_of(&first), s, RESTORE_DETAIL_0);
            pass = pass.wrapping_add(1);
        }
        if !matches!(status.result, SOLVED_LOOSE | SOLVED_TIGHT) && self.try_homotopy_solving(p, s) {
            // v114: a cache with the supports. A failed homotopy gives back this state with the detail 0.
            let start = self.state_cache(s, true);
            let f = &PASS_CONFIGS[solved_pass];
            let result =
                self.solve_numerically_using_homotopy(p, s, normal, propagate, size_origin, f, &mut status.residual);
            if matches!(result, SOLVED_LOOSE | SOLVED_TIGHT) {
                status.result = result;
            } else {
                self.restore_state_from_cache(&start, s, RESTORE_DETAIL_0);
            }
        }
        self.compute_tail(s, &status, restore_first, &first, &saved)
    }

    /// The cache of a `Result` of [`Self::try_state_cache`]: the stop of a save that the port does not have is a
    /// panic at the first use. O(1).
    fn cache_of(cache: &Result<StateCache, String>) -> &StateCache {
        match cache {
            Ok(cache) => cache,
            Err(stop) => panic!("{stop}"),
        }
    }

    /// The tail of `compute` (0x762f50, LABEL_73). O(n + m).
    ///
    /// 1. `clear_transform_substitutions` (0xab97e0) has no substitution to clear. The g2 globals byte +137 becomes 0.
    /// 2. After a result of 1 or less, the restore of a cache with the detail 0: the first cache (the state of the
    ///    start) with `restore_first`, else the second cache (the last failed state of a pass with f3 = 1, or the
    ///    state of the start).
    /// 3. With a new `DCM2_auto_reset_flag`, each member with active dependees (`active_dependees`, 0x795e50), in the
    ///    order of the records, gets [`Self::safe_regenerate`]`(g, false, flag, null)`. A failed regeneration gives the
    ///    result 0. Then slot 76 of each member (`unacceptable_geometry_solution`, offset 608, 0x5e8160) is `false`
    ///    for a g node with no conic node data. A `true` gives the result 0.
    /// 4. `tidy_up_after_fixed_hp_pass` (0x75a4c0) changes nothing. After the result 2, +370 becomes 1 if +371 is
    ///    clear.
    ///
    /// The result is the result of the status, or 0 after step 3.
    ///
    /// # Panics
    ///
    /// For a restore of a cache that the port could not make ([`Self::try_state_cache`]), for a member that is a conic
    /// or a set (slot 76), and for the panics of [`Self::restore_state_from_cache`] and [`Self::safe_regenerate`].
    pub fn compute_tail(
        &mut self,
        s: &mut Subdiagram,
        status: &ComputeStatus,
        restore_first: bool,
        first: &Result<StateCache, String>,
        saved: &Result<StateCache, String>,
    ) -> i32 {
        if !status.scaling_fixed && status.result <= 1 {
            let cache = Self::cache_of(if restore_first { first } else { saved });
            self.restore_state_from_cache(cache, s, RESTORE_DETAIL_0);
        }
        let mut result = status.result;
        // A new `DCM2_auto_reset_flag` for all the members.
        let members: Vec<Id<GNode>> = s.g.iter().map(|r| r.node).collect();
        let mut flagged = Vec::new();
        let mut regenerated = true;
        for &g in &members {
            if self.active_dependees(g) && !self.safe_regenerate(s, g, false, &mut flagged) {
                regenerated = false;
            }
        }
        if !regenerated {
            result = 0;
        }
        // Slot 76 of a set (`DCM2_set_g_node::unacceptable_geometry_solution`, 0x95cf70) walks the members, thus a set
        // with no member gives `false`.
        for &g in &members {
            let geometry = self.geometry(g);
            assert!(
                geometry.kind.0 != 6 && (geometry.type_bit & 0x0400_0380 == 0 || self.set_members(g).is_empty()),
                "unacceptable_geometry_solution (slot 76, 0x5e8160) of a conic or a set with members in compute \
                 (0x762f50) comes with task B.3"
            );
        }
        if result == SOLVED_LOOSE && !s.flag_371 {
            s.flag_370 = true;
        }
        result
    }

    /// `DCM2_subdiagram_compute_helpers::try_again_with_safe_equations(s, status)` (0x75c480, inline in `compute`):
    /// `true` if the pass must run again with the safe equations (+373). O(r) in the rows.
    ///
    /// After a result other than 2 and 3, the result is the byte +383, which only the change to the safe equation of
    /// `pre_iteration_check` writes, and the port stops there. After a result 2 or 3, each row from the head of the
    /// list +304 gets slot 57: `preferred_occ_row` (1) for each class other than a `DCM2_singular_tangent_row`, and
    /// `original_constraints_satisfied` (0x6d01d0, slot 107 of the d node of its COINCIDENT) for that class. A row
    /// with the result `false` writes the result 0 into the status. Then, if slot 58 (`safe_equations_possible`) of
    /// the row is not 0, the result is `true`. Else the walk continues.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::d_node_satisfied`] and [`Self::safe_equations_possible`].
    pub fn try_again_with_safe_equations(&self, s: &Subdiagram, status: &mut ComputeStatus) -> bool {
        if !matches!(status.result, SOLVED_LOOSE | SOLVED_TIGHT) {
            return false;
        }
        for row in s.rows.iter().rev() {
            let Some(st) = &row.singular else {
                continue;
            };
            let h = st.data.coincident.expect("the data of a row has a COINCIDENT (+48)");
            if self.d_node_satisfied(self.bonds[h].d_node) {
                continue;
            }
            status.result = 0;
            if self.safe_equations_possible(st) != 0 {
                return true;
            }
        }
        false
    }

    /// `DCM2_subdiagram::fix_conic_rho_values(stack)` (0x75c510): the number of e nodes that the function adds for
    /// the conic members (the type 6). O(n).
    ///
    /// With no more unknowns than rows (n − m ≤ 0), the result is 0. A conic member with a rho variable of the
    /// conditions of the function gets a linear equation and an e node.
    ///
    /// # Panics
    ///
    /// For a conic member with more unknowns than rows: the variables of a conic are not in the port.
    #[must_use]
    pub fn fix_conic_rho_values(&self, s: &Subdiagram) -> i32 {
        if s.n - s.m <= 0 {
            return 0;
        }
        assert!(
            s.g.iter().all(|r| self.geometry(r.node).kind.0 != 6),
            "the rho variable of a conic member in fix_conic_rho_values (0x75c510) comes with task N.7 (part h)"
        );
        0
    }

    /// `DCM2_subdiagram::attempt_old_near_pt_pass()` (0xac30d0): `true` if the near point of an ellipse moves the help
    /// point of the TANGENT of a circle. O(b) in the bonds of the member.
    ///
    /// The subdiagram must have one member, a circle (the types 2 and 12) with three bonds. A bond of a TANGENT (the
    /// type 7) to an ellipse that is a fixed neighbour then needs `help_point_available` and two
    /// `DCM2_ellipse_near_point`. With no such bond, the result is `false`.
    ///
    /// # Panics
    ///
    /// For the TANGENT to a fixed ellipse.
    #[must_use]
    pub fn attempt_old_near_pt_pass(&self, s: &Subdiagram) -> bool {
        let [member] = s.g.as_slice() else {
            return false;
        };
        let g = member.node;
        if !matches!(self.geometry(g).kind.0, 2 | 12) {
            return false;
        }
        let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds);
        if bonds.len() != 3 {
            return false;
        }
        for h in bonds {
            let d = self.bonds[h].d_node;
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let other = self.bonds[pair].g_node;
            let tangent = self.d_nodes[d].kind.0 == 7 && self.geometry(other).kind.0 == 3;
            assert!(
                !(tangent && s.fixed.iter().any(|r| r.node == other)),
                "help_point_available and DCM2_ellipse_near_point of attempt_old_near_pt_pass (0xac30d0) come with \
                 task N.7 (part h)"
            );
        }
        false
    }

    /// `DCM2_subdiagram::try_homotopy_solving()` (0x75cc10): `true` if the compute can try a homotopy after the
    /// failed passes. O(m).
    ///
    /// The conditions, in this order:
    ///
    /// 1. No user abort (`DCM2_user_abort` with option 10040).
    /// 2. Option 10260 (`FLARGE_CHANGE_SOLVING`) is on.
    /// 3. `should_use_homotopy` (slot 16): the base function gives `true` with no call, and a last chance and a
    ///    scalable set subdiagram (0x9569f0) give 0.
    /// 4. The dword +384 is −1: the constructor writes −1, and the port has no writer.
    /// 5. No regenerated parametric (`contains_a_regenerated_parametric`, 0xaaffd0).
    /// 6. The dimension system byte +2753 (`compute_in_steps`) is clear, or +2754 (`try_harder_steps`, the try-harder
    ///    distance step mode) is set.
    /// 7. No v record is a linear inequality (`compute` stops at them before the passes).
    #[must_use]
    pub fn try_homotopy_solving(&mut self, p: Id<Partition>, s: &Subdiagram) -> bool {
        if self.user_abort(false) || !self.globals.options.flag(LARGE_CHANGE_SOLVING) || s.last_chance || s.scalable_set
        {
            return false;
        }
        let partition = &self.partitions[p];
        !self.contains_a_regenerated_parametric(s) && (!partition.compute_in_steps || partition.try_harder_steps)
    }

    /// `DCM2_subdiagram::contains_a_regenerated_parametric()` (0xaaffd0): `true` if an end of a d node record is a
    /// regenerated parametric (`a_regenerated_parametric(false)`) that is a member, or whose set (`my_set`) is a
    /// member. O(m · n).
    #[must_use]
    pub fn contains_a_regenerated_parametric(&self, s: &Subdiagram) -> bool {
        let member = |g: Id<GNode>| {
            s.g.iter()
                .any(|r| r.node == g || self.my_set(g).is_some_and(|set| set == r.node))
        };
        s.v.iter().any(|r| {
            let VNode::D(d) = r.node else {
                return false;
            };
            self.d_ends(d)
                .into_iter()
                .any(|g| self.a_regenerated_parametric(g, false) && member(g))
        })
    }

    /// `DCM2_subdiagram::propagate_support_transforms()` (0x75ef90): move the members by the mean transform of the
    /// fixed neighbours. O(n).
    ///
    /// 1. The base is the geometry of the first member with none of the type bits 0xA703800.
    /// 2. For each fixed neighbour with none of these bits: T = `transform_for_propagation_onto(neighbour, base)`
    ///    (0x5bca70). While each T so far is not the identity (`am_i_identity(10ε, Lg)`), the flag stays set. The
    ///    mean becomes `set_average(mean, T, L, A, 10ε, Lg)` (0xb180b0), from the identity.
    /// 3. If the mean is not the identity and the flag is set, +178 becomes 1, and each member with none of the type
    ///    bits gets `transform_geometry(mean, false)` (slot 236).
    ///
    /// # Panics
    ///
    /// For a member that is a set (the type bits 0x4000380), which gets a copy of the mean with a zero offset.
    pub fn propagate_support_transforms(&mut self, s: &mut Subdiagram) {
        let Some(base) =
            s.g.iter()
                .map(|r| r.node)
                .find(|&g| self.geometry(g).type_bit & NOT_GEOMETRY_BITS == 0)
        else {
            return;
        };
        let r = self.globals.resolutions;
        let accuracy = self.globals.linear_accuracy;
        let mut mean = Transform2d::IDENTITY;
        let mut moved = true;
        for f in &s.fixed {
            if self.geometry(f.node).type_bit & NOT_GEOMETRY_BITS != 0 {
                continue;
            }
            let mut t = Transform2d::IDENTITY;
            self.transform_for_propagation_onto(f.node, base, &mut t);
            if moved {
                moved = !t.am_i_identity(r.relative, accuracy);
            }
            let last = mean;
            mean.set_average(&last, &t, r.linear, r.relative, accuracy);
        }
        if mean.am_i_identity(r.relative, accuracy) || !moved {
            return;
        }
        s.modified = true;
        for i in 0..s.g.len() {
            let g = s.g[i].node;
            let type_bit = self.geometry(g).type_bit;
            if type_bit & NOT_GEOMETRY_BITS != 0 {
                continue;
            }
            assert!(
                type_bit & SET_TYPE_BITS == 0,
                "the set of propagate_support_transforms (0x75ef90) is not in the slice"
            );
            self.transform_geometry(g, &mean);
        }
    }

    /// `DCM2_subdiagram::attempt_limited_dof_pass(&g)` (0xaafd30): `true` if all members share one offset tree.
    /// O(n).
    ///
    /// The first member is the result if it is not an offset (geometry slot 96 is 0). With one member, the result is
    /// `true` for that case. With more members, `shares_offset_tree` (0x76a180) of the first member and each other
    /// member must be true. Two members that are not offsets do not share an offset tree, thus the result is `false`.
    ///
    /// Only `DCM2_offset_g_node_data` (slot 12 is 0x76af20) is an offset. The base constructor of a g node (0x5e3ac0)
    /// makes it for an offset or a copy with a base node, and `add_g` does not use that constructor. The port makes
    /// no such node data (`DCM_add_offset_g` is a stub of `dcm-capi`), thus slot 12 of each member gives `false`.
    /// Measured with `gdb` in `x2_comsol_polygon` (step 633, the four last chances): the 22 members, also the two
    /// equal sizes of the type 13, have slot 12 0x2813e0 (`DCM2_g_node_data::offset_node`), and the result is 0.
    ///
    /// # Panics
    ///
    /// For a subdiagram with no member.
    #[must_use]
    pub fn attempt_limited_dof_pass(&self, s: &Subdiagram) -> bool {
        assert!(!s.g.is_empty(), "attempt_limited_dof_pass (0xaafd30) needs a member");
        s.g.len() == 1
    }

    /// `DCM2_subdiagram::attempt_fixed_hp_pass()` (0xacb220): `true` if a d node of a required v record has a help
    /// point that the pass can fix. O(m).
    ///
    /// The function collects the ends of each required d node that is not a system dimension (slot 129): with no t
    /// node (+80 of the bond) and a geometry end (none of the type bits 0xA703800), the help object of the end
    /// (`DCM2_dimension_data::enquire_help_point`, 0x407620) must give slot 13 (`parametric_end`) and be on the base
    /// geometry (slot 62). `DCM2_help_parameter::parametric_end` (0x619d10) gives the dword +76 if +28 is 0, and a help
    /// vector gives 0 (0x619b70). With no such end, the result is `false`. `set_parametric_ends` (0x4098d0) acts only
    /// for an end of the types 4 to 6. An r node record is not a d node (slot 3), thus the loop skips it.
    ///
    /// # Panics
    ///
    /// For a help parameter at a parametric end (`DCM2_fixed_hp::initialise_p` and the fixed help point pass, task
    /// N.3).
    ///
    /// The port has no `set_parametric_ends`. Its 1D Newton solves (`DCM2_dm_relax_parameter` and
    /// `DCM2_dm_relax_parameters`) only write the solve statuses, thus the port marks them as not done
    /// (`mark_parametric_ends`).
    #[must_use]
    pub fn attempt_fixed_hp_pass(&self, s: &Subdiagram) -> bool {
        self.mark_parametric_ends(s);
        for v in &s.v {
            let crate::system::nodes::VNode::D(d) = v.node else {
                continue;
            };
            let data = &self.d_nodes[d].data;
            assert!(
                data.parameters
                    .iter()
                    .flatten()
                    .all(|e| e.help.dword_28 != 0 || e.help.parametric_end == 0),
                "the help parameter at a parametric end of attempt_fixed_hp_pass (0xacb220) comes with task N.3"
            );
        }
        false
    }

    /// The calls of `DCM2_d_node::set_parametric_ends()` (0x4098d0) in `attempt_fixed_hp_pass` (0xacb220) that solve.
    /// O(m) in the v records.
    ///
    /// `attempt_fixed_hp_pass` returns at once in the apply states 2, 5, 6, 12, and 13 (`CSWTCH_2835` at 0xba7e90)
    /// and 7 thru 9. Else each required d record (`DCM2_numeric_v::required(false)`) that is not a system d node (slot
    /// 129) gets `set_parametric_ends`. That function solves for a d node of the types 0, 6, 7, 19 thru 22, 25, and 36
    /// (the mask 0x10027800C1) when the offset base (slot 13 of the node data) of one end has a geometry of the
    /// types 4 thru 6, the two bases have different geometries, and the dimension data has a help object
    /// (`n_help_points`). The solves (`DCM2_dm_relax_parameter`, `DCM2_dm_relax_parameters`, and
    /// `set_parametric_end` 0x409820) have no port: the statuses of the subdiagram get the mark of
    /// [`crate::system::solve_statuses::SolveStatuses::mark_unported`].
    fn mark_parametric_ends(&self, s: &Subdiagram) {
        const KINDS: [i32; 9] = [0, 6, 7, 19, 20, 21, 22, 25, 36];
        if matches!(self.globals.apply_state.0, 2 | 5..=9 | 12 | 13) {
            return;
        }
        let solves = s.v.iter().any(|v| {
            let VNode::D(d) = v.node else {
                return false;
            };
            if !super::process::required(v) || self.d_system(d) {
                return false;
            }
            let node = &self.d_nodes[d];
            if !KINDS.contains(&node.kind.0) {
                return false;
            }
            let [b1, b2] = node.bonds.map(|h| self.offset_base(self.bonds[h].g_node));
            let parametric = |g: Id<GNode>| (4..=6).contains(&self.geometry(g).kind.0);
            let helped = (0..2).any(|i| node.data.parameters[i].is_some() || node.data.vectors[i].is_some());
            (parametric(b1) || parametric(b2)) && self.g_nodes[b1].geometry != self.g_nodes[b2].geometry && helped
        });
        if solves {
            self.subdiagram_statuses(s)
                .mark_unported("DCM2_d_node::set_parametric_ends (0x4098d0)");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::params::SubResolvabilityParameters;
    use crate::numeric::subdiagram::tests::free_angle_lines;

    /// The status of the two scenarios: no limited-dof pass, no fixed help-point pass, and no pattern.
    const STATUS: ComputeStatus = ComputeStatus {
        result: 0,
        residual: 0.0,
        done: false,
        scaling_fixed: false,
        pattern: false,
        limited: false,
        fixed_hp: false,
        quick: false,
    };

    /// No help point moves (`move_help_points` gives `false`).
    fn applies(status: &ComputeStatus, f: &[i32; 9]) -> bool {
        status.try_this_pass(f, false, || false)
    }

    #[test]
    fn the_first_pass_that_applies_is_the_pass_4() {
        let passes: Vec<bool> = PASS_CONFIGS.iter().take(5).map(|f| applies(&STATUS, f)).collect();
        assert_eq!(passes, [false, false, false, false, true]);
        let pattern = ComputeStatus {
            pattern: true,
            ..STATUS
        };
        assert!(applies(&pattern, &PASS_CONFIGS[3]));
        let limited = ComputeStatus {
            limited: true,
            fixed_hp: true,
            ..STATUS
        };
        assert!(applies(&limited, &PASS_CONFIGS[0]));
        assert!(!applies(&STATUS, &PASS_CONFIGS[5]));
    }

    /// The passes after a failed pass 4 in the census of `gdb` (seed 17877 of the CAD profile): the pass 5 needs the
    /// byte +364, the pass 6 needs a moved help point, the pass 7 applies (and `attempt_old_near_pt_pass` decides),
    /// the pass 8 needs `contains_pp_symmetry`, and the pass 9 needs the byte +378.
    #[test]
    fn the_passes_after_the_pass_4() {
        let passes: Vec<bool> = PASS_CONFIGS[5..].iter().map(|f| applies(&STATUS, f)).collect();
        assert_eq!(passes, [false, false, true, false, false]);
        assert!(STATUS.try_this_pass(&PASS_CONFIGS[6], false, || true));
        assert!(STATUS.try_this_pass(&PASS_CONFIGS[9], true, || false));
    }

    #[test]
    fn the_compute_of_the_free_angle_lines_converges() {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        let mut params = SubResolvabilityParameters::global(true, false, false);
        assert_eq!(s.subdiagram_resolvable(&mut sub, &mut params, true, None), 1);
        assert!(!s.attempt_limited_dof_pass(&sub));
        assert!(!s.attempt_fixed_hp_pass(&sub));
        let main = s.main;
        let result = s.subdiagram_compute(main, &mut sub, true, false, false, true, None);
        assert_eq!(result, crate::numeric::newton::SOLVED_TIGHT);
        assert!(sub.rows.is_empty() && !sub.flag_370 && sub.flag_369);
        assert_eq!((sub.n, sub.m), (4, 4));
    }
}
