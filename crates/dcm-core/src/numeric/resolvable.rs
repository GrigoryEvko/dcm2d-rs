//! `DCM2_subdiagram::resolvable(&estimate, params, collect)` (0xaca400) and its steps: the decision if a subdiagram
//! can go to the numeric solver.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::cache::StateCache;
use super::params::SubResolvabilityParameters;
use super::subdiagram::Subdiagram;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::edit::status_slot;
use crate::system::nodes::{DNode, GNode, VNode};

/// The chain of step 1 of `quick_resolvable_case_2` (0x768480).
struct QuickChain {
    /// The circle c, the concentric point p, the line, the point q, and the point r of the minimum
    nodes: [Id<GNode>; 5],
    /// The CONCENTRIC, the two COINCIDENT d nodes, the minimum DISTANCE, and the d node of `coincident_to(q, c)`
    d_nodes: [Id<DNode>; 5],
}

/// The internal status 2 of a node (`DCM2_s_node::status`): `not_resolvable` stops at a member or a v record with it.
const STATUS_2: i32 = 2;

/// The smaller value of `get_large_system_n_dof_threshold` (0x75f950): 210. The other value is
/// [`LARGE_SYSTEM_N_DOF_THRESHOLD_17803`].
const LARGE_SYSTEM_N_DOF_THRESHOLD: i32 = 210;

/// The value of `get_large_system_n_dof_threshold` (0x75f950) with option 17803 on and without "use best code".
const LARGE_SYSTEM_N_DOF_THRESHOLD_17803: i32 = 215;

/// The key of option 17803, which `get_large_system_n_dof_threshold` (0x75f950) reads (slot 96 of the option).
const OPTION_17803: i32 = 17_803;

/// The type bits that are not a geometry (0xA703800).
const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;

/// The type bits of a set (0x4000380).
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// The bit 4 of the flag word +488 of a g node: `numerically_singular` (0x5e69d0) is true.
const NUMERICALLY_SINGULAR_FLAG: u32 = 0x10;

/// The geometry type 3 (an ellipse): `numerically_singular` compares its radii.
const ELLIPSE: GeometryKind = GeometryKind(3);

/// The factor of the near-equal radii of `numerically_singular` (`dbl_B90E08`)
const ELLIPSE_EQUAL_RADII: f64 = 0.9;

/// The factor of the size of a small radius of `numerically_singular` (`qword_B9A0B8`)
const ELLIPSE_SMALL_RADIUS: f64 = 0.004;

/// The key of option 1000530: `check_derivatives` (0x2d9f80) compares the derivatives with finite differences.
const CHECK_DERIVATIVES: i32 = 1_000_530;

/// The geometry type 12: `not_resolvable` asks `has_non_rigid_rnode` (0xab3f80) for a coincident with an end of this
/// type.
const TYPE_12: GeometryKind = GeometryKind(12);

/// The key of option 10240 (`FAUTODIM_V56`).
const AUTODIM_V56: i32 = 10_240;

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::get_large_system_n_dof_threshold()` (0x75f950): 210 with "use best code" (manager globals
    /// +19) or with option 17803 off, else 215. O(1).
    #[must_use]
    pub fn large_system_n_dof_threshold(&self) -> i32 {
        if !self.globals.use_best_code && self.globals.options.flag(OPTION_17803) {
            LARGE_SYSTEM_N_DOF_THRESHOLD_17803
        } else {
            LARGE_SYSTEM_N_DOF_THRESHOLD
        }
    }

    /// The internal status of a d node: `DCM2_s_node::status` (0x9d6f90) in the present state.
    fn v_status(&self, d: Id<DNode>) -> i32 {
        self.d_nodes[d].s_status[status_slot(self.globals.apply_state.0)]
    }

    /// `DCM2_subdiagram::resolvable(&estimate, params, collect)` (0xaca400). The result is the state of the
    /// subdiagram (+196), or 0 if the subdiagram cannot go to the numeric solver.
    ///
    /// 1. Set the diagnostic mode (+177), and copy the parameter bytes 2 and 0 to +374 and +375.
    /// 2. If `collect` is set: `collect_members` (slot 96) and `process_members`.
    /// 3. Clear +357. Set +372 if a v record is a linear inequality (`contains_linear_inequalities_in_v_array`,
    ///    0xab0190). Else +372 keeps its value (the constructor writes the byte +388 of
    ///    `DCM2_toggle_simplex_for_inequalities`).
    /// 4. If `not_resolvable` is true, or the abort test of the application (option 10040) is true, the result is 0.
    /// 5. `regenerate_required_parametrics`, `estimate_size`, `re_order_nodes`, and `store_transform_substitutions`.
    /// 6. Set +144 if a member is `numerically_singular`. Write 0 into the state (+196). `move_help_points(true)` and
    ///    `always_solve`.
    ///
    /// The function writes `estimate` and the parameter byte 3 on the trial path. The caller `seek_numerical` gives a
    /// local double as `estimate`. `None` is the null pointer of the original.
    ///
    /// The measured path of the two numeric scenarios continues: `process_for_resolve`, and with n = m = 4 and +374
    /// set, `quick_resolvable` is false. Then the trial path (a state cache, `jiggle_and_restart(1.0)`, the pre-solve,
    /// and `matrix_rank`) adds m to the counter at +2368 of the manager ([`System::trial_rows`]). The replay of that
    /// path (`the_original_trial_path` of `dcm-oracle`) measures each step. In the two scenarios, `solve_constraints`
    /// (0x765850) runs one time, from `full_pre_solve` in
    /// `DCM2_subdiagram_pre_solve::execute` (0x871360). Its start (0x76587b) is an inline copy of
    /// `initialise_accuracies` (0x75cae0), which writes a_lin and a_ang. The function `initialise_accuracies` itself
    /// does not run. The trial branch of `resolvable` does not call `solve_constraints`, because the rank and the
    /// count of `matrix_rank` add to m. The estimate is the estimate of `matrix_rank`, 4.943646008441448e-3.
    ///
    /// After `matrix_rank`, the restore of the own cache of the pre-solve, and the abort test, the rank and the count
    /// give m. Thus the state becomes 1 (LABEL_147 and LABEL_149), and [`Self::resolvable_end`] gives the result.
    ///
    /// The measured path of `o4_tangent_circles` (task N.3, with `gdb`). The manager globals byte +233 is 1. The
    /// three calls of `seek_numerical` give the parameters 00 01 00 00 01 00 01, 00 01 00 00 01 01 01, and
    /// 01 01 01 00 01 01 00. Each call gives the state 0 (refer to the table of `numeric/process.rs` for n and m):
    ///
    /// 1. Call 1 (n = 1, m = 2, byte 5 clear): the test of more rows than unknowns goes to LABEL_55, then LABEL_26
    ///    with v21 = 1. Thus `reset_geometry_transform` of each member and `reset_flags` run.
    /// 2. Call 2 (n = 1, m = 2): byte +233 is set, thus the test goes to LABEL_73 and LABEL_75. Then
    ///    `get_large_system_n_dof_threshold`, `quick_resolvable`, the state cache, `jiggle_and_restart` (0xacacda),
    ///    the pre-solve (0xacaad1), `matrix_rank` (0xacab1a), `restore_from_cache` (0xacad04), `solve_constraints`
    ///    (0xacabe6), `re_init` and the second `matrix_rank` (0xacad2d), `check_derivatives`, and LABEL_26 with
    ///    `reset_flags`.
    /// 3. Call 3 (n = 3, m = 4): the steps of the call 2, and `store_part_od_set` (0xacad6b) after the second
    ///    `matrix_rank`.
    ///
    /// # Panics
    ///
    /// For "use best code" (`use_large_system_diagnostics`), for each other path after `process_for_resolve` that
    /// the two scenarios do not take, and for the panics of the steps.
    pub fn subdiagram_resolvable(
        &mut self,
        s: &mut Subdiagram,
        params: &mut SubResolvabilityParameters,
        collect: bool,
        estimate: Option<&mut f64>,
    ) -> i32 {
        s.diagnostic = true;
        s.params_374 = params.0[2];
        s.params_375 = params.0[0];
        if collect {
            self.collect_members(s);
            s.flag_357 = self.process_members(s);
        }
        s.flag_357 = false;
        if self.contains_linear_inequalities_in_v_array(s) {
            s.linear_inequalities = true;
        }
        if self.not_resolvable(s) || self.user_abort(false) {
            s.diagnostic = false;
            return 0;
        }
        self.regenerate_required_parametrics(s);
        self.estimate_size_in_view_mode(s);
        self.re_order_nodes(s);
        self.store_transform_substitutions(s);
        // Slot 226 (+1808, `regenerate_parametrics`) of each member of the types 7 to 9: `DCM2_set_g_node::
        // regenerate_parametrics` (0x95ccd0), and for a uni-scalable set also `update_scale_direction_from_set`
        // (0x73a350, through 0x73a550). The two functions act only on a set member that is not fixed (+140) and is a
        // regenerated parametric (`a_regenerated_parametric(false)`).
        for r in &s.g {
            if !(7..=9).contains(&self.geometry(r.node).kind.0) {
                continue;
            }
            assert!(
                self.set_members(r.node)
                    .iter()
                    .all(|&m| self.g_nodes[m].fixed.0 == 0 || !self.a_regenerated_parametric(m, false)),
                "regenerate_parametrics (slot 226, 0x95ccd0) of a set with a regenerated parametric member in \
                 DCM2_subdiagram::resolvable (0xaca400) comes with task C.1jd"
            );
        }
        if s.g.iter().any(|r| self.numerically_singular(r.node, s)) {
            s.numerically_singular = true;
        }
        // Slot 1960 (`jiggle_for_subdiagram(i)`) of each frozen fixed neighbour (+140 = 1). The base function
        // (0x5919a0) is empty. Only `DCM2_scalar_value_g_node` (0x9531b0) and `DCM2_vec_2d_value_g_node` (0xb80d20)
        // override the slot, and the port has no such node. Thus the loop changes nothing.
        s.state = 0;
        self.move_help_points(s, true);
        let always = self.always_solve(s);
        if !always && !params.0[1] {
            // The decompiled lines 135 thru 230: with no `always_solve` and the parameter byte 1 clear, v21 is 0 and
            // the code goes to LABEL_26 (with members) or to LABEL_31 (with no member) with no `process_for_resolve`.
            // The steps are those of `resolvable_end` without `reset_flags` (LABEL_33), and the state stays 0.
            return self.resolvable_end_with(s, false);
        }
        assert!(
            self.process_for_resolve(s, params.0[6]),
            "the end of resolvable (0xaca400, LABEL_26) after a failed process_for_resolve comes with task N.3"
        );
        // `a_localised_solving_mode` is false in the slice, thus n above 3000 does not go to LABEL_96.
        // A subdiagram with unknowns and no row (the decompiled lines 269 to 284). Measured with `gdb` in the CAD
        // model of the seed 1458 (step 45) and the COMSOL model of the seed 839 (step 144): lines with PARALLELs and
        // PERPENDICULARs give the same n and m in the port and in the original after the fixes of
        // `component_constrained` (the active bonds) and of `equivalence_path_between` (a renormalised d node).
        if s.n != 0 && s.m == 0 {
            // The decompiled lines 269 to 284: no row. The state becomes 1 unless `just_angles`, the estimate is 1.0,
            // and a subdiagram with members goes to LABEL_56 (v21 = 1).
            if !self.just_angles(s) {
                s.state = 1;
            }
            if let Some(estimate) = estimate {
                *estimate = 1.0;
            }
            assert!(
                !s.g.is_empty(),
                "LABEL_87 of resolvable (0xaca400) without members is not in the slice"
            );
            return self.resolvable_end(s);
        }
        let more_rows = !s.minimum && (!params.0[5] || s.side > 5000) && s.m > s.n;
        if s.n == 0 || more_rows || (!always && !s.params_374 && s.m > s.n && !self.globals.allow_num_occ) {
            // LABEL_55, then LABEL_56 with v21 = 1.
            assert!(
                !s.g.is_empty(),
                "LABEL_87 of resolvable (0xaca400) without members is not in the slice"
            );
            return self.resolvable_end(s);
        }
        if !s.params_374 {
            // Without `always_solve`, the test of `globally_overconstrained` comes before LABEL_73. With it, the code
            // goes to LABEL_73 at once (decompiled line 517).
            // LABEL_96 with a member: LABEL_56 (v21 = 1) and LABEL_26 with the state 0.
            let label_96 = (!always
                && s.fixed_components == 0
                && s.flag_192
                && s.m + 2 >= s.n
                && self.subdiagram_globally_overconstrained(s))
                // LABEL_73: with +176, `renormalised_angle_loop` (0xab88b0).
                || (s.single && self.renormalised_angle_loop(s));
            if label_96 {
                assert!(
                    !s.g.is_empty(),
                    "LABEL_81 of resolvable (0xaca400) without members is not in the slice"
                );
                return self.resolvable_end(s);
            }
        }
        // LABEL_75: with n < m, n above `get_large_system_n_dof_threshold` goes to LABEL_55, then LABEL_56 with
        // v21 = 1.
        if s.n < s.m && s.n > self.large_system_n_dof_threshold() {
            assert!(
                !s.g.is_empty(),
                "LABEL_87 of resolvable (0xaca400) without members is not in the slice"
            );
            return self.resolvable_end(s);
        }
        assert!(
            !self.quick_resolvable(s),
            "the end of resolvable (0xaca400) after quick_resolvable comes with task N.3"
        );
        let trial_cache = self.state_cache(s, false);
        self.trial_rows = self.trial_rows.wrapping_add_signed(i64::from(s.m));
        // `use_large_system_diagnostics` (0x75f9a0) runs only with "use best code" (manager globals +19). The g2
        // globals byte +104 (the first-order analysis) is clear in the port, thus the function gives n > 210. A true
        // result sets the byte 3 of the parameters, and the jiggle does not run.
        let large = self.globals.use_best_code && s.n > LARGE_SYSTEM_N_DOF_THRESHOLD;
        if large || !self.jiggle_and_restart(s, 1.0, false) {
            params.0[3] = true;
        }
        let mut pre = self.pre_solve(s, params.0[4]);
        let executed = self.execute_pre_solve(&mut pre, s, &trial_cache);
        self.relax_dimensions(s);
        let rank = self.subdiagram_matrix_rank(s, s.numerically_singular, i32::from(executed));
        if executed {
            self.restore_pre_solve(&mut pre, s);
        }
        // The modes 4 and 5 (manager globals +132) write 1 at +264, the sticky abort flag. These modes set "use
        // best code", which stops the port above.
        assert!(
            !self.user_abort(false),
            "tidy_up_for_abort (resolvable, 0xaca400) is not in the slice"
        );
        // `DCM2_matrix_rank` (0x6812f0) gives 0 or the index plus 1, and `DCM2_subdiagram::matrix_rank` (0x765090)
        // gives its result. Thus the tests of the rank −1 (the decompiled lines 390 and 400) are always false.
        if rank.rank + rank.count != s.m {
            return self.resolvable_after_solve(s, params, rank, executed, estimate, &trial_cache);
        }
        if s.fixed_components == 0
            && s.flag_192
            && rank.rank + rank.count + 2 >= s.n
            && self.subdiagram_globally_overconstrained(s)
        {
            // LABEL_118 with v48 = 0 (the result of the user abort test): the state 1 goes to LABEL_150, another
            // state to LABEL_119.
            if s.state == 1 {
                self.calculate_if_internally_well_defined(s);
            }
            if params.0[3] {
                return self.resolvable_label_137(s, &trial_cache, false);
            }
            // LABEL_120: the state 2 goes to LABEL_122, another state to LABEL_121.
            if s.state != 2 {
                self.check_derivatives(s);
            }
            return self.resolvable_end(s);
        }
        // LABEL_147 and LABEL_149.
        if let Some(estimate) = estimate {
            *estimate = rank.estimate;
        }
        s.state = 1;
        self.calculate_if_internally_well_defined(s);
        // LABEL_119: the user abort of the decompiled line 384 gave v48 = 0.
        if params.0[3] {
            return self.resolvable_label_137(s, &trial_cache, false);
        }
        self.check_derivatives(s);
        // LABEL_122, then LABEL_56 with a member.
        self.resolvable_end(s)
    }

    /// LABEL_137 of `resolvable` (0xaca400) with the parameter byte 3: the singularity analysis and the end. `v48`
    /// is the local v48 of the original: `true` only after the solve result 3 (the result of `process_for_resolve`).
    /// The result is the state (+196). O(n + m) and the cost of the analysis.
    ///
    /// 1. [`Self::start_point_singularity_analysis`] with the trial cache.
    /// 2. With a singular count (+2608) above 0 and the state 1, the state becomes 3. Then, with the byte +176 clear
    ///    and v48, LABEL_121.
    /// 3. Else, with the byte +176 clear and v48: a state other than 3 writes the message "Solve constraints says
    ///    singular and singular diagnoser says not singular" (slot 14 of the manager +2696), then LABEL_120.
    /// 4. LABEL_120: the state 2 goes to LABEL_122. Else LABEL_121: [`Self::check_derivatives`], then LABEL_122 and
    ///    [`Self::resolvable_end`].
    ///
    /// # Panics
    ///
    /// For the message of step 3, and for the panics of the steps.
    fn resolvable_label_137(&mut self, s: &mut Subdiagram, trial: &StateCache, v48: bool) -> i32 {
        self.start_point_singularity_analysis(s, trial);
        if s.singular_count > 0 && s.state == 1 {
            s.state = 3;
        } else if !s.single && v48 {
            assert!(
                s.state == 3,
                "the message of resolvable (0xaca400) after a singular solve (slot 14 of the manager +2696) is not in \
                 the slice"
            );
        }
        if s.state != 2 {
            self.check_derivatives(s);
        }
        self.resolvable_end(s)
    }

    /// The trial path of `resolvable` (0xaca400) after a rank r and a count c of `matrix_rank` with `r + c ≠ m`.
    /// The result is the state (+196). O(m) and the cost of the solve.
    ///
    /// 1. With m = 1 the solve result v is 0. Else, with c ≠ 0 or "allow numerical occurrences" (manager globals
    ///    +233), v is [`Self::solve_constraints_with_rank`] with the parameter byte 0. Else v is 0.
    /// 2. The abort test of the application (option 10040). The mode 5 (+132) writes the sticky abort flag, and that
    ///    mode sets "use best code", which `resolvable` stops at.
    /// 3. For v = 0: `re_init` of the row dependence (+200), `matrix_rank(+200, null, null, false, 0)`, and
    ///    `n_independent`. If m is more than the count k of independent rows, k > 0, and the bytes +375 and +374 are
    ///    set, a result `true` of [`Self::store_part_od_set`] gives the state 2, and without the parameter byte 3
    ///    the end goes to LABEL_122 and [`Self::resolvable_end`].
    /// 4. LABEL_118: the state is 0, thus LABEL_119. Without the parameter byte 3, LABEL_120 and LABEL_121:
    ///    [`Self::check_derivatives`], then LABEL_122 and [`Self::resolvable_end`]. A result v other than 0, 2, and 3
    ///    also goes to LABEL_118.
    /// 5. For v = 2: if n is not more than `get_large_system_n_dof_threshold` (210), or the pre-solve executed (v50),
    ///    `matrix_rank(null, &estimate, null, false, 0)` gives the estimate of the solved rows. Else the estimate of
    ///    the first `matrix_rank` stays. Then LABEL_147: `estimate` gets it, and LABEL_149.
    /// 6. For v = 3: `estimate` gets 0.0. The g2 byte +104 (`solving_for_foa`) and the partition object +3280 (null
    ///    in the port) set the parameter byte 3. Then LABEL_149.
    /// 7. LABEL_149: the state is 1, and [`Self::calculate_if_internally_well_defined`] (LABEL_150). Without the
    ///    parameter byte 3, LABEL_120 and LABEL_121: [`Self::check_derivatives`], then [`Self::resolvable_end`].
    ///
    /// The calls 2 and 3 of `o4_tangent_circles` take this path with v = 0. The count k is 0 in the call 2 and 1
    /// in the call 3 ([`Self::subdiagram_n_independent`], measured with `gdb`). In the call 3, `store_part_od_set`
    /// runs and gives 0.
    ///
    /// The measured steps of `store_part_od_set` (0xaca180) in the call 3: `jiggle_and_restart(0.1)`, `matrix_rank`
    /// with a second dependence, `set_status(10)`, slot 408 (`set_overdefined`) of the radius row and of the two
    /// dimension rows (the status 3 for the ends and the v nodes), `propagate_overdef(1)` with one walk from the
    /// circle 2 through the concentric 15 to the point 4, `propagate_overdef(3)`, `mark_dependent` of the rows 0 to
    /// 3, and `set_status(1)`. Before and after the call, the internal statuses of the circle 2, d 10, d 15, and r 11
    /// are 1, and their public statuses are 2, 0, 0, and 0. The fixed line 1 and point 4 keep the status 3.
    ///
    /// # Panics
    ///
    /// For the abort, and for the panics of `store_part_od_set` and of LABEL_137 with the parameter byte 3
    /// (`resolvable_label_137` with the trial cache `trial`).
    pub fn resolvable_after_solve(
        &mut self,
        s: &mut Subdiagram,
        params: &mut SubResolvabilityParameters,
        rank: dcm_matrix::MatrixRank,
        executed: bool,
        estimate: Option<&mut f64>,
        trial: &StateCache,
    ) -> i32 {
        let solved = if s.m == 1 {
            0
        } else if rank.count != 0 || self.globals.allow_num_occ {
            self.solve_constraints_with_rank(s, params.0[0], rank.rank, rank.count)
        } else {
            0
        };
        assert!(
            !self.user_abort(false),
            "tidy_up_for_abort after the solve (resolvable, 0xaca400) is not in the slice"
        );
        if solved == 2 || solved == 3 {
            let value = if solved == 3 {
                0.0
            } else if s.n <= self.large_system_n_dof_threshold() || executed {
                self.subdiagram_matrix_rank(s, false, 0).estimate
            } else {
                rank.estimate
            };
            if let Some(estimate) = estimate {
                *estimate = value;
            }
            // The g2 byte +104 (`solving_for_foa`) sets the parameter byte 3 of the caller for the result 3.
            if solved == 3 && self.subdiagram_solving_for_foa(s) {
                params.0[3] = true;
            }
            // LABEL_149 and LABEL_150.
            s.state = 1;
            self.calculate_if_internally_well_defined(s);
            // LABEL_119. The result 3 writes v48 = v21, the result of `process_for_resolve`, which is `true`.
            if params.0[3] {
                return self.resolvable_label_137(s, trial, solved == 3);
            }
            // LABEL_120: the state is not 2, thus LABEL_121.
            self.check_derivatives(s);
            return self.resolvable_end(s);
        }
        if solved != 0 {
            // LABEL_118: the state is 0, thus LABEL_119.
            if params.0[3] {
                return self.resolvable_label_137(s, trial, false);
            }
            self.check_derivatives(s);
            return self.resolvable_end(s);
        }
        let independent = self.subdiagram_n_independent(s);
        if s.m > independent && independent > 0 && s.params_375 && s.params_374 && self.store_part_od_set(s) {
            s.state = 2;
            if params.0[3] {
                // v48 = 0, then LABEL_137.
                return self.resolvable_label_137(s, trial, false);
            }
            // LABEL_122, then LABEL_56 with a member.
            return self.resolvable_end(s);
        }
        // LABEL_118: the state is 0, thus LABEL_119.
        if params.0[3] {
            return self.resolvable_label_137(s, trial, false);
        }
        // LABEL_120: the state is not 2, thus LABEL_121.
        self.check_derivatives(s);
        self.resolvable_end(s)
    }

    /// The end of `resolvable` (0xaca400) from LABEL_26 to LABEL_52, with v21 = 1. The result is the state (+196).
    /// O(n + m).
    ///
    /// 1. Each member gets slot 1928 (`reset_geometry_transform(false)`, 0x591810). A geometry also gets
    ///    `apply_pgm_pre_transform` (0x845640), which needs the pre-transform at +352 of the geometry. The port has no
    ///    such pre-transform.
    /// 2. Each row from the head of the list +304 calls the vtable offset 400 and the offset 368. The offset 400 is
    ///    empty, except `reset_variables` of a parametric row ([`Self::parametric_reset_variables`]) and of an equal
    ///    derivative row ([`Self::parameter_reset_variables`] of its help parameter). The offset 368 is `update_bonds`
    ///    (the dynamic root update of its d node) for a dimension row, a parametric row, and an equal derivative row. The other
    ///    row classes have the empty `lock_parameters` there (refer to `update_bonds_d_node`).
    /// 3. `reset_flags` (0xabb690) clears the record pointers of the nodes (g node +296, v node +136). The port keeps
    ///    the records only in the subdiagram.
    /// 4. `clear_transform_substitutions` (0xab97e0): `store_transform_substitutions` stored none.
    /// 5. Each frozen fixed neighbour (+140 = 1) gets slot 1968, `unjiggle_for_subdiagram` (0x5919b0), which is empty.
    /// 6. Each member with active dependees gets `safe_regenerate(g, true)` ([`Self::safe_regenerate`]).
    /// 7. In the states 1 and 3, each v record with the representative status 0 (the largest row status) gets bit 1
    ///    of +228 ([`DNode::no_status`]). The other records call `partially_occ`, which changes nothing.
    /// 8. `regenerate_required_parametrics` in the state 0 of `DCM2_apply_transforms`, and +177 becomes 0.
    ///
    /// # Panics
    ///
    /// For a member that reads the byte +372 in `reset_transform(false)` (a state of the bit set 0x2130 with the
    /// g2 byte +136 clear), and for the panics of [`Self::safe_regenerate`].
    pub fn resolvable_end(&mut self, s: &mut Subdiagram) -> i32 {
        self.resolvable_end_with(s, true)
    }

    /// [`Self::resolvable_end`] with v21 = `reset`: v21 = 0 (no `process_for_resolve`) skips `reset_flags` (step 3,
    /// LABEL_33). O(n + m).
    ///
    /// # Panics
    ///
    /// As [`Self::resolvable_end`].
    pub fn resolvable_end_with(&mut self, s: &mut Subdiagram, reset: bool) -> i32 {
        let state = self.globals.apply_state;
        assert!(
            !state.composes_with_slot_1() || self.globals.prepare_undone,
            "the byte +372 of reset_transform(false) (0x5b3300) is not in the slice"
        );
        for r in &s.g {
            self.reset_geometry_transform(r.node);
        }
        for row in s.rows.iter().rev() {
            if let Some(p) = &row.parametric {
                self.parametric_reset_variables(s, p);
            }
            // `DCM2_equal_derivative_row::reset_variables` (0x6cf850): slot 11 of its help parameter.
            if let Some(e) = &row.equal_derivative {
                self.parameter_reset_variables(s, &e.parameter);
            }
            if let Some(c) = &row.curve_length {
                self.curve_length_reset_variables(c);
            }
            if let Some(d) = super::jiggle::update_bonds_d_node(row) {
                self.d_dynamic_root_update(d);
            }
        }
        // `reset_flags` (0xabb690): the pointers +136 of the v nodes become null, and the member records go.
        if reset {
            s.numerics = false;
            s.set_members.clear();
        }
        // A new `DCM2_auto_reset_flag` (the decompiled lines 189 to 232), and `safe_regenerate(g, true, flag, null)`
        // of each member with active dependees, in the order of the records.
        let members: Vec<_> =
            s.g.iter()
                .map(|r| r.node)
                .filter(|&g| self.active_dependees(g))
                .collect();
        let mut flagged = Vec::new();
        for g in members {
            let _ = self.safe_regenerate(s, g, true, &mut flagged);
        }
        if s.state & !2 == 1 {
            for v in &s.v {
                // The bit 1 of the flag word +228 of the v node. A renormalise r node with no row
                // (`r_allocate_matrix_row`) also gets it: the port keeps no flag word of an r node, and no step of the
                // port reads the bit.
                if v.statuses.iter().copied().max().unwrap_or(0) == 0
                    && let VNode::D(d) = v.node
                {
                    self.d_nodes[d].no_status = true;
                }
            }
        }
        self.regenerate_required_parametrics(s);
        s.diagnostic = false;
        s.state
    }

    /// `DCM2_subdiagram::renormalised_angle_loop()` (0xab88b0): `true` if a loop of angle bonds goes through the first
    /// renormalised d record. O(m + n + b) in the records, the nodes, and the bonds of the walk.
    ///
    /// The first d record (slot 3) whose slot 82 (`renormalised`, [`Self::d_renormalised`]) is true gives the d node
    /// D. With no such record the result is `false`. The g node G of the first bond of D gets the flag of a new
    /// `DCM2_flagged_nodes`. Then each active bond of G (the count +16 of the list +168, from the head) whose d node
    /// is not D and has the property bit 3 (+284, the value 8) gives `equivalence_angle_loop(other, d, flag)`
    /// (0xaa4b80) of its other g node (a walk in depth). A loop gives `true`.
    ///
    /// Measured with `gdb` in the generated CAD model of the seed 1952 (size 30): in the drag of the step 155, the
    /// second subdiagram of `seek_numerical` (n = m = 29) gets 1 here, thus `resolvable` gives 0 and the next
    /// subdiagram follows.
    #[must_use]
    pub fn renormalised_angle_loop(&self, s: &Subdiagram) -> bool {
        let Some(d) = s.v.iter().find_map(|r| match r.node {
            VNode::D(d) if self.d_renormalised(d) => Some(d),
            _ => None,
        }) else {
            return false;
        };
        let start = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        let mut flagged = std::collections::HashSet::from([start]);
        self.active_bonds(start).into_iter().any(|h| {
            let e = self.bonds[h].d_node;
            e != d
                && self.d_nodes[e].properties & 8 != 0
                && self.equivalence_angle_loop(self.other_node(h), e, &mut flagged)
        })
    }

    /// The static `equivalence_angle_loop(g, d, flag)` (0xaa4b80), a walk in depth: a node with the flag gives `true`
    /// (a loop). Else `g` gets the flag, and each active bond of `g` whose d node is not `d` and has the property bit 3
    /// (+284) gives the walk of its other g node with its d node. A `true` of a walk gives `true`. O(n + b) in the
    /// nodes and the bonds of the walk.
    fn equivalence_angle_loop(
        &self,
        g: Id<GNode>,
        d: Id<DNode>,
        flagged: &mut std::collections::HashSet<Id<GNode>>,
    ) -> bool {
        if !flagged.insert(g) {
            return true;
        }
        self.active_bonds(g).into_iter().any(|h| {
            let e = self.bonds[h].d_node;
            e != d && self.d_nodes[e].properties & 8 != 0 && self.equivalence_angle_loop(self.other_node(h), e, flagged)
        })
    }

    /// `DCM2_subdiagram::just_angles()` (0xab8a00): `true` if each v record is a d node (slot 24, `a_d_node`) whose
    /// slot 204 (`angle(false)`, refer to `slot_204_angle`) is true or whose flag word +296 has bit 0. A subdiagram
    /// with no v record gives `true`. An r node record gives `false`, because its slot 24 is the base
    /// `DCM2_node::a_d_node` (0x277030). An e record ([`Subdiagram::equations`]) also gives `false`: the v array of the
    /// original (+64, +72) holds it with the d and r records. O(m) in the v records.
    #[must_use]
    pub fn just_angles(&self, s: &Subdiagram) -> bool {
        s.equations.is_empty()
            && s.v.iter().all(|r| match r.node {
                VNode::D(d) => self.slot_204_angle(d) || self.d_nodes[d].flags & 1 != 0,
                _ => false,
            })
    }

    /// `DCM2_subdiagram::calculate_if_internally_well_defined()` (0xaa8810): +361 becomes 1 if n plus the member
    /// components of the fixed types 2 and 3 is m minus the rows of the type 22. O(n + m).
    ///
    /// `DCM2_dimension_row::type` (0x6cedb0) gives 1. The function does not clear +361.
    pub fn calculate_if_internally_well_defined(&self, s: &mut Subdiagram) {
        let free = s.g.iter().flat_map(|r| &r.fixed).filter(|&&t| t == 3 || t == 2).count();
        let free = i32::try_from(free).unwrap_or(i32::MAX);
        if s.n + free == s.m {
            s.well_defined = true;
        }
    }

    /// `DCM2_subdiagram::check_derivatives()` (0x2d9f80): the test of the derivatives with finite differences. O(1)
    /// without option 1000530.
    ///
    /// # Panics
    ///
    /// With option 1000530 on: the test is not in the slice.
    pub fn check_derivatives(&self, s: &Subdiagram) {
        let _ = s;
        assert!(
            self.globals.options.get(CHECK_DERIVATIVES) == 0,
            "check_derivatives (0x2d9f80) with option 1000530 is not in the slice"
        );
    }

    /// `DCM2_subdiagram::quick_resolvable()` (0x769230): `quick_resolvable_parametric_offset_tree` (0x764070), else
    /// `quick_resolvable_case_2` (0x768480). O(n).
    ///
    /// The first test looks for a member of the type 4 (a parametric curve) and gives 0 without one. The second test
    /// is [`Self::quick_resolvable_case_2`].
    ///
    /// # Panics
    ///
    /// For a member of the type 4, and for the panics of [`Self::quick_resolvable_case_2`].
    #[must_use]
    pub fn quick_resolvable(&self, s: &Subdiagram) -> bool {
        assert!(
            s.g.iter().all(|r| self.geometry(r.node).kind.0 != 4),
            "quick_resolvable_parametric_offset_tree (0x764070) of a parametric member is not in the slice"
        );
        self.quick_resolvable_case_2(s)
    }

    /// `DCM2_subdiagram::quick_resolvable_case_2()` (0x768480): `false` without a minimum (+356), or without 5
    /// members (+48) and 9 v records (+64). O(n · b⁴) in the members and their bonds.
    ///
    /// The search uses three auto-reset flags: A on the members with their identical nodes (`set_flag_on_gnodes(A,
    /// false, true, true)`, the private `subdiagram_identicals`) and on the v records (`set_flag_on_vnodes`), B on the
    /// fixed neighbours with their identical nodes (`set_flag_on_gnodes(B, true, false, true)`), and C for the result.
    /// Each stack of `store_all_active` is read from the top.
    ///
    /// 1. The chain (the private `quick_resolvable_chain`): a circle member c (the types 2 and 12), an active CONCENTRIC
    ///    to a point p, an active COINCIDENT of p to a line, an active COINCIDENT of the line to a point q that is not
    ///    identical to p, the d node of `coincident_to(q, c)` (0x5f2150), and an active DISTANCE (the type 0) of q to
    ///    a point r with B whose d node is a minimum d node (slot 122, `is_a_minimum`). Each node and each d node of
    ///    the chain must have A. With no chain, the result is `false`. Else c, p, the line, q, r, the four d nodes,
    ///    and the d node of `coincident_to` get C.
    /// 2. The first fixed neighbour f (the records +88) that is a point with an A d node of `coincident_to(f, c)`,
    ///    and with an active symmetry star d node (the type 40) whose star partner of the bond has B, and whose axis
    ///    (slot 287) has A and the identity class (+144, more than 0) of the line. Then the star (slot 288), the d
    ///    node of `coincident_to`, and the three star d nodes (+528, +536, +544) get C. With no such neighbour, the
    ///    result is `false`.
    /// 3. The result is `true` if each member and each v record has C.
    ///
    /// Measured with `gdb` in the CAD seeds 700, 9926, 19470, 4699, 8571, 12073, 13036, 14054, 14595, 16916, 18800,
    /// and 3527: the 98 calls give 0. Also in the CAD seeds 3794 (26 calls), 16448 (38), 24505 (14), and 28036 (3),
    /// which reach the chain of step 1: each call gives 0.
    #[must_use]
    pub fn quick_resolvable_case_2(&self, s: &Subdiagram) -> bool {
        if !s.minimum || s.g.len() != 5 || s.v.len() != 9 {
            return false;
        }
        let a_nodes = self.subdiagram_identicals(s.g.iter().map(|r| r.node));
        let b_nodes = self.subdiagram_identicals(s.fixed.iter().map(|r| r.node));
        let a_record = |d: Id<DNode>| s.v.iter().any(|v| v.node == VNode::D(d));
        let Some(chain) = self.quick_resolvable_chain(s, &a_nodes, &b_nodes) else {
            return false;
        };
        let mut c_nodes: HashSet<Id<GNode>> = chain.nodes.into_iter().collect();
        let mut c_records: HashSet<Id<DNode>> = chain.d_nodes.into_iter().collect();
        let [circle, _, line, ..] = chain.nodes;
        let line_class = self.g_nodes[line].identity_class;
        let star = s.fixed.iter().find_map(|f| {
            let n = f.node;
            if self.geometry(n).kind != GeometryKind::POINT {
                return None;
            }
            let coincident = self.coincident_d_node(n, circle).filter(|&d| a_record(d))?;
            let mut stars = Vec::new();
            self.store_active_bonds_of_kind(n, ConstraintKind(40), None, &mut stars);
            stars.into_iter().rev().find_map(|h| {
                if !b_nodes.contains(&self.star_partner(h)) {
                    return None;
                }
                let d = self.bonds[h].d_node;
                let axis = self.symmetry_axis(d)?;
                let class = self.g_nodes[axis].identity_class;
                (class > 0 && class == line_class && a_nodes.contains(&axis))
                    .then(|| (self.symmetry_star_of_d(d), coincident))
            })
        });
        let Some((star, coincident)) = star else {
            return false;
        };
        let star = star.expect("a symmetry star d node has its star (slot 288)");
        c_nodes.insert(star);
        c_records.insert(coincident);
        c_records.extend(self.star_d_nodes(star));
        s.g.iter().all(|r| c_nodes.contains(&r.node))
            && s.v
                .iter()
                .all(|v| matches!(v.node, VNode::D(d) if c_records.contains(&d)))
    }

    /// The chain of step 1 of [`Self::quick_resolvable_case_2`] with the flags A (`a_nodes` and the v records) and B
    /// (`b_nodes`): the first chain in the sequence of the loops, or `None`. O(n · b⁴).
    fn quick_resolvable_chain(
        &self,
        s: &Subdiagram,
        a_nodes: &HashSet<Id<GNode>>,
        b_nodes: &HashSet<Id<GNode>>,
    ) -> Option<QuickChain> {
        let a_record = |d: Id<DNode>| s.v.iter().any(|v| v.node == VNode::D(d));
        // The active bonds of `g` of the type `kind`, from the top of the stack, to a node of the geometry type
        // `other`, with the bond and the other node.
        let bonds_to = |g: Id<GNode>, kind: ConstraintKind, other: GeometryKind| {
            let mut bonds = Vec::new();
            self.store_active_bonds_of_kind(g, kind, None, &mut bonds);
            bonds
                .into_iter()
                .rev()
                .map(|h| (self.bonds[h].d_node, self.other_node(h)))
                .filter(move |&(_, x)| self.geometry(x).kind == other)
                .collect::<Vec<_>>()
        };
        for r in &s.g {
            let c = r.node;
            if !matches!(self.geometry(c).kind.0, 2 | 12) {
                continue;
            }
            for (d1, p) in bonds_to(c, ConstraintKind::CONCENTRIC, GeometryKind::POINT) {
                if !a_nodes.contains(&p) || !a_record(d1) {
                    continue;
                }
                for (d2, line) in bonds_to(p, ConstraintKind::COINCIDENT, GeometryKind::LINE) {
                    if !a_nodes.contains(&line) || !a_record(d2) {
                        continue;
                    }
                    let class = self.g_nodes[p].identity_class;
                    for (d3, q) in bonds_to(line, ConstraintKind::COINCIDENT, GeometryKind::POINT) {
                        let identical = class > 0 && self.g_nodes[q].identity_class == class;
                        if identical || !a_nodes.contains(&q) || !a_record(d3) {
                            continue;
                        }
                        let Some(d4) = self.coincident_d_node(q, c).filter(|&d| a_record(d)) else {
                            continue;
                        };
                        let minimum = bonds_to(q, ConstraintKind(0), GeometryKind::POINT)
                            .into_iter()
                            .find(|&(d5, x)| b_nodes.contains(&x) && a_record(d5) && self.is_a_minimum(d5));
                        if let Some((d5, x)) = minimum {
                            return Some(QuickChain {
                                nodes: [c, p, line, q, x],
                                d_nodes: [d1, d2, d3, d5, d4],
                            });
                        }
                    }
                }
            }
        }
        None
    }

    /// `flag_identicals(g, flag, false, null)` (0xaa4630) of each node of `nodes`, as `set_flag_on_gnodes` (0xaaf760)
    /// with `a4` calls it: the node, and through each identity d node (bit 0 of +296) of each bond of its list (the
    /// passive bonds also, but not a d node whose two bonds are passive) the node at the other end, without the bond of
    /// the call. Only the membership of the flag changes the results, thus the port keeps a set. O(n + b).
    fn subdiagram_identicals(&self, nodes: impl Iterator<Item = Id<GNode>>) -> HashSet<Id<GNode>> {
        let mut flagged = HashSet::new();
        let mut stack: Vec<Id<GNode>> = nodes.collect();
        while let Some(g) = stack.pop() {
            if !flagged.insert(g) {
                continue;
            }
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                let d = self.bonds[h].d_node;
                let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
                if self.d_nodes[d].flags & 1 != 0 && !(self.bonds[h].passive && self.bonds[pair].passive) {
                    stack.push(self.bonds[pair].g_node);
                }
            }
        }
        flagged
    }

    /// `DCM2_subdiagram::regenerate_required_parametrics()` (0xab8ec0): each fixed neighbour (the records +88, the
    /// count +80) that is a regenerated parametric (`a_regenerated_parametric(false)`, the types 4 to 6) gets
    /// `regenerate_during_compute(true, false)` if one of its dependees is dragged directly
    /// (`being_dragged_directly(false)`, 0x42ecb0). O(n·b·s) in the fixed neighbours, their bonds, and the dependees.
    ///
    /// The dependees come from `DCM2_g_node::stack_all_dependees(stack, false)` (0x5f6590): the walk of
    /// `stack_all_unmarked_dependees` on the active bonds, which goes into each dependee of the type 4. The result
    /// holds the dependees that are not of the type 4. The test of each one has no side effect, thus the sequence of
    /// the test does not change the result.
    ///
    /// # Panics
    ///
    /// For the stops of `regenerate_during_compute`.
    pub fn regenerate_required_parametrics(&mut self, s: &Subdiagram) {
        for k in 0..s.fixed.len() {
            let g = s.fixed[k].node;
            if !self.a_regenerated_parametric(g, false) {
                continue;
            }
            let mut dependees = Vec::new();
            self.stack_all_unmarked_dependees(g, &mut dependees, false);
            let dragged = dependees
                .into_iter()
                .filter(|&n| self.geometry(n).kind != crate::model::kinds::GeometryKind::PARAMETRIC)
                .any(|n| self.being_dragged_directly(n, false));
            if dragged {
                let _ = self.regenerate_during_compute(g, true, false);
            }
        }
    }

    /// `DCM2_subdiagram::store_transform_substitutions()` (0xab9630). O(n) in the records.
    ///
    /// 1. A member with an active constraint frame (`n_active_cf` > 0) that is not its own original (slot 496) goes to
    ///    `add_transform_substitution`. The slice has no constraint frame.
    /// 2. Each v record that is an e node (slot 32) gets `verify_transform_substitutions`.
    /// 3. `create_pcf_nodes` (0xab8ff0) makes the pcf nodes of the e nodes.
    ///
    /// Slot 32 of each d node of the slice is `DCM2_v_node::an_e_node` (0xb85870). It is false, because slot 560 of
    /// the d node is the base `actual_d_node` (0xb85430). Thus the steps 2 and 3 do nothing.
    pub fn store_transform_substitutions(&self, s: &Subdiagram) {
        let _ = s;
    }

    /// `DCM2_g_node::numerically_singular(subdiagram)` (0x5e69d0): the bit 4 of the flag word +488 is set, or the
    /// node is an ellipse (type 3) with near-equal radii or a radius below 0.004 S. O(1).
    ///
    /// The radii are slots 57 and 58 with `true` (the present view): a and b. The radii are near-equal if
    /// a > 0.9·b and b/0.9 > a. S is the size (+240) of `estimate_size`. Each `comisd` gives `false` for a NaN.
    ///
    /// # Panics
    ///
    /// For an ellipse in a subdiagram with no size, and for a scale of the kind other than 0 (task B.3).
    #[must_use]
    pub fn numerically_singular(&self, g: Id<GNode>, s: &Subdiagram) -> bool {
        if self.g_nodes[g].flags & NUMERICALLY_SINGULAR_FLAG != 0 {
            return true;
        }
        if self.geometry(g).kind != ELLIPSE {
            return false;
        }
        let bond = self.bond_geometry(g);
        let view = self.bond_globals().view;
        let a = bond.ellipse_major_radius(&view, true);
        let b = bond.ellipse_minor_radius(&view, true);
        if a > b * ELLIPSE_EQUAL_RADII && b / ELLIPSE_EQUAL_RADII > a {
            return true;
        }
        let size = s
            .size
            .expect("numerically_singular (0x5e69d0) reads the size of estimate_size")
            .size;
        let small = ELLIPSE_SMALL_RADIUS * size;
        small > a || small > b
    }

    /// `DCM2_subdiagram::move_help_points(flag)` (0x75bca0): each member and each fixed neighbour of the type 4 goes
    /// to `move_help_points(g, flag)` (0x75bbc0). The result is the result of the last such call that is true, else
    /// `false`. O(n) in the records.
    ///
    /// # Panics
    ///
    /// For a record of the type 4, which the slice does not have.
    pub fn move_help_points(&self, s: &Subdiagram, flag: bool) -> bool {
        let _ = flag;
        assert!(
            s.g.iter().chain(&s.fixed).all(|r| self.geometry(r.node).kind.0 != 4),
            "move_help_points (0x75bbc0) of a geometry of the type 4 is not in the slice"
        );
        false
    }

    /// `DCM2_subdiagram::always_solve()` (0xab83a0): `true` if the subdiagram must go to the solver. O(n) in the v
    /// records.
    ///
    /// For each v record: an e node (slot 32) makes the result `true`. For a d node (slot 24), the types 40 to 42 and
    /// 48 make the result `true`. A distance (type 0) that is an internal equal dimension (+288) or a minimum also
    /// makes it `true`. So does an end of the d node that is an alias parametric, or a dragged first end with the
    /// second end as its drag partner. Last, a row with the status 0 makes the result `true`.
    ///
    /// The port keeps the e records apart from the v records ([`Subdiagram::equations`]). Each test gives `true` or
    /// goes to the next record, thus the sequence of the records has no effect: an e record makes the result `true`.
    /// Measured with `gdb` in the API model of seed 3351 (the third `re_evaluate`): the local subdiagram of a circle
    /// with n = m = 4 and three e records calls `renormalised_angle_loop` and the trial path, and not
    /// `globally_overconstrained`, because `always_solve` is `true`.
    ///
    /// A minimum d node (slot 976, `is_a_minimum`, 0xab8525) has the type 0. The drag test is
    /// [`Self::being_dragged_directly`] of the first end with `false`, and the second end is its drag partner.
    ///
    /// An internal equal distance (the type 0 with a handler at +288, `an_internal_equal_dimension` at 0xab8437) makes
    /// the result `true` before the test of a minimum. Measured with `gdb` in `b4_equal_distance` (the first
    /// `re_evaluate`): the local subdiagram of the point 2 calls `always_solve` after `locally_numerical_resolvable`
    /// gives 23.
    #[must_use]
    pub fn always_solve(&self, s: &Subdiagram) -> bool {
        if !s.equations.is_empty() {
            return true;
        }
        for r in &s.v {
            // An r node record is not an e node and not a d node (refer to `not_resolvable`): only its rows count.
            if let VNode::D(d) = r.node {
                let kind = self.d_nodes[d].kind.0;
                let internal_or_minimum = kind == 0 && (self.an_internal_equal_distance(d) || self.is_a_minimum(d));
                if kind == 48 || (40..=42).contains(&kind) || internal_or_minimum {
                    return true;
                }
                let [first, second] = self.d_ends(d);
                if self.an_alias_parametric(first) || self.an_alias_parametric(second) {
                    return true;
                }
                if self.being_dragged_directly(first, false) && self.drag_partner(first) == Some(second) {
                    return true;
                }
            }
            if r.any_status_equal(0) {
                return true;
            }
        }
        false
    }

    /// The test of an internal equal curvature d node `d` (the type 51 with an equal derivative handler) in
    /// `not_resolvable` (0xab9bb0, decompiled lines 363 thru 398). O(h) in the hes nodes.
    ///
    /// With g1 (the g node of the bond +120) a circle or an ellipse (the types 2, 3, and 12), the other internal d
    /// node (`DCM2_equal_derivative_handler::other`, 0x471150: the d node of the next hes node of the circular list)
    /// gives its g1. Only a g1 that is an alias parametric and not an ellipse goes on to the test of the fixed shape
    /// (`fixed_shape_in_subdiagram`), and then of the p node of g1 and the other d node (`DCM2_g_node::parameter_node`).
    /// With no p node, the test changes nothing, thus the port does not read the fixed shape.
    ///
    /// # Panics
    ///
    /// For a p node at that end (the curvature at the parameter of the p node, task C.1fc).
    fn internal_equal_curvature_not_resolvable(&self, d: Id<DNode>) {
        let g1 = self.d_ends(d)[0];
        if !matches!(self.geometry(g1).kind.0, 2 | 3 | 12) {
            return;
        }
        let other = self.equal_derivative_other(d);
        let g = self.d_ends(other)[0];
        if self.geometry(g).kind == GeometryKind::ELLIPSE || !self.an_alias_parametric(g) {
            return;
        }
        assert!(
            self.parameter_node_of_bond(g, self.d_nodes[other].bonds[0]).is_none(),
            "the p node of an internal equal curvature in not_resolvable (0xab9bb0) comes with task C.1fc"
        );
    }

    /// `DCM2_subdiagram::not_resolvable()` (0xab9bb0): `true` if the subdiagram cannot go to the numeric solver. O(n)
    /// in the records.
    ///
    /// 1. A subdiagram with no member is not resolvable.
    /// 2. For each v record: a d node with the status 2 makes the result `true`. The dependences (the types 15 and
    ///    24, the decompiled lines 413 to 493), the rigid copies (66), a coincident (6) with an end of the type 12, and
    ///    an internal equal curvature (51) have their own tests. A minimum d node (slot 976, `is_a_minimum`, 0xab9edd)
    ///    sets +356. The loop skips an r node record: its vtable offset 24 is the base `DCM2_node::a_d_node`
    ///    (0x277030), which is false. The later
    ///    loop of the e nodes (vtable offset 32, `an_e_node`, 0xb85870) is false for an r node too, because its vtable
    ///    offset 560 is the base `actual_d_node` (0xb85430).
    /// 3. One member that is a set, with no v record, is not resolvable.
    /// 4. For each fixed neighbour: a node that the application drags directly (`being_dragged_directly(true)`) stops
    ///    the loop and starts the test of the step 5. Else `resolvable_in_subdiagram` (slot 1440) must be true. For a
    ///    plain g node it is 1 (0x8fed10), thus the stop of the loop changes no result.
    /// 5. With no linear inequality (+372), and with a minimum (+356) or a dragged neighbour, each v record that is an
    ///    e node (slot 32) asks slot 160 (+1280, the inequality test) of its e node (slot 69, LABEL_49). An inequality
    ///    makes the result `true`. Measured with `gdb` in the ineq session 534 (a drag of the command 5): the
    ///    variables of a DISTANCE to the fixed dragged point and an inequality give the result `true`. Then
    ///    `unfix_and_resolve` unfixes the point, and the point becomes a member of the next subdiagram.
    /// 6. For each member: `resolvable_in_subdiagram` must be true, and the status must not be 2. An alias parametric
    ///    member has its own test.
    /// 7. For each member: `linear_pattern_not_resolvable` (0xaa8900) and `regenerated_parametric_not_resolvable`
    ///    (0xaa8d60). The first returns 0 when slot 1096 is the base `linear_pattern_node` (0x270bc0). The second
    ///    returns 0 when `a_regenerated_parametric` (0x590f40) is false, for example for a type outside 4 to 6.
    /// 8. For each fixed neighbour, `t_node()` (slot 2232, 0x2775c0) of a plain g node is null. A t node neighbour is a
    ///    named stop.
    /// 9. The test of the application-fixed neighbours runs only with t nodes (+376, `use_t_nodes` in the constructor)
    ///    in a subdiagram that is not local, and it needs two fixed neighbours: such a subdiagram is a named stop.
    ///
    /// # Panics
    ///
    /// For each path of the original that the slice does not have: the type 66, a coincident with an end of the type
    /// 12, a dependent of the type 6 with an angle (`DCM2_g_node::rotating_line_bond`), an alias parametric member that
    /// is an offset curve, a split parent in `has_angle` or in `regenerated_parametric_not_resolvable`, and the panics
    /// of `internal_equal_curvature_not_resolvable` (a p node of an internal equal curvature). For the t node steps 8
    /// and 9.
    pub fn not_resolvable(&self, s: &mut Subdiagram) -> bool {
        if s.g.is_empty() {
            return true;
        }
        for r in &s.v {
            // Slot 24 (`a_d_node`) is true for a d node, and slot 520 (`actual_d_node`, 0x287640) returns the d node
            // itself.
            let VNode::D(d) = r.node else {
                continue;
            };
            if self.v_status(d) == STATUS_2 {
                return true;
            }
            let kind = self.d_nodes[d].kind;
            if matches!(kind.0, 15 | 24) && self.dependence_not_resolvable(s, d) {
                return true;
            }
            assert!(
                kind.0 != 66,
                "the rigid copy path of not_resolvable (0xab9bb0) is not in the slice"
            );
            if kind.0 == 51 && self.an_internal_equal_derivative(d) {
                self.internal_equal_curvature_not_resolvable(d);
            }
            if kind == ConstraintKind::COINCIDENT {
                assert!(
                    self.d_ends(d).iter().all(|&g| self.geometry(g).kind != TYPE_12),
                    "has_non_rigid_rnode (0xab3f80) of not_resolvable (0xab9bb0) is not in the slice"
                );
            }
            if self.is_a_minimum(d) {
                s.minimum = true;
            }
        }
        if s.g.len() == 1 && self.geometry(s.g[0].node).type_bit & SET_TYPE_BITS != 0 && s.v.is_empty() {
            return true;
        }
        // The step 4: slot 1440 (`resolvable_in_subdiagram`) of a plain g node is 1, thus only the dragged neighbour
        // has an effect.
        let dragged = s.fixed.iter().any(|r| self.being_dragged_directly(r.node, true));
        if !s.linear_inequalities
            && (dragged || s.minimum)
            && s.equations.iter().any(|&e| self.e_nodes[e].class.inequality())
        {
            return true;
        }
        for r in &s.g {
            if self.s_status(r.node) == STATUS_2 {
                return true;
            }
            // An alias parametric member (an ellipse, the types 4 to 6, and 18 to 21) with slot 12 of its node data
            // false (the base `offset_node`, thus not an offset node) gathers its offset tree
            // (`gather_offset_tree(stack, true, false)`, 0x76aa90, with no copies): the offsets of the list +192 first
            // (with recursion), then the member at the top. The first node off the stack is the member, and a later
            // node with the fixed state (+140) 1 or less makes the result `true`.
            if self.an_alias_parametric(r.node)
                && self.g_nodes[r.node].offset_parent.is_none()
                && self
                    .offset_tree(r.node)
                    .into_iter()
                    .any(|o| self.g_nodes[o].fixed.0 <= crate::system::nodes::FixedState::FROZEN.0)
            {
                return true;
            }
        }
        if s.g
            .iter()
            .any(|r| self.regenerated_parametric_not_resolvable(s, r.node))
        {
            return true;
        }
        // The step 8 with a t node as a fixed neighbour (slot 279), and the step 9 (the byte +376 with two fixed
        // neighbours) read the classes and the bonds of the t nodes.
        assert!(
            !s.fixed.iter().any(|r| self.g_nodes[r.node].t_node.is_some()),
            "a fixed t node neighbour in not_resolvable (0xab9bb0) comes with task {}",
            crate::system::value_nodes::TASK
        );
        assert!(
            !(self.subdiagram_t_nodes(s) && !s.local && s.fixed.len() > 1),
            "the test of the application-fixed neighbours with t nodes in not_resolvable (0xab9bb0) comes with task {}",
            crate::system::value_nodes::TASK
        );
        false
    }

    /// `DCM2_subdiagram::regenerated_parametric_not_resolvable(g)` (0xaa8d60). O(m + f) in the members and the fixed
    /// neighbours.
    ///
    /// With `a_regenerated_parametric(g, false)` ([`Self::a_regenerated_parametric`]), each node of
    /// `stack_family_tree` of the original of `g` (slot 62: the original and its split children), from the top, that
    /// is not resolved (`DCM2_s_node::resolved`, the status 6 thru 15) must be a member of `s` (or its set must be) or
    /// a fixed neighbour. Else the result is `true`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::a_regenerated_parametric`].
    fn regenerated_parametric_not_resolvable(&self, s: &Subdiagram, g: Id<GNode>) -> bool {
        if !self.a_regenerated_parametric(g, false) {
            return false;
        }
        self.stack_family_tree(self.split_original(g))
            .into_iter()
            .rev()
            .any(|x| {
                let resolved = (6..=15).contains(&self.s_status(x));
                !resolved && !self.subdiagram_member(s, x) && !s.fixed.iter().any(|r| r.node == x)
            })
    }

    /// `true` if `g` or its set (`DCM2_g_node::my_set(false)`) is a member of `s`. The port has no set, thus the test
    /// is the node itself. O(m) in the members.
    fn subdiagram_member(&self, s: &Subdiagram, g: Id<GNode>) -> bool {
        let set = self.my_set(g);
        s.g.iter().any(|r| r.node == g || set == Some(r.node))
    }

    /// The dependence path of [`Self::not_resolvable`] (0xab9bb0, decompiled lines 413 to 493) for the d node `d` of
    /// the type 15 (DEPENDENCE) or 24 (SIMPLE_DEPENDENCE). `true` gives the result `true` of `not_resolvable`, and
    /// `false` continues with the other tests of `d`. O(m + b) in the members and the bonds of the dependent.
    ///
    /// G is the dependent (`DCM2_d_node::dependent`, 0x795270: the g node of the first bond +120), and c the last
    /// command of the system (+2800).
    ///
    /// 1. With c = 8, option 10240 (`FAUTODIM_V56`), a G that is not a spline (the type 5), and G a member: `true`.
    /// 2. With `has_angle(G)` ([`Self::subdiagram_has_angle`]) and c 5, 6, 8, or 9 (the object at the system +3280 is
    ///    null in the port): for a G that is not of the type 6, `true` if G is not dragged directly
    ///    (`being_dragged_directly(false)`) or has no bond. Else the walk of the bonds of G finds no star partner with
    ///    a set (the port has no set), and the result is `true`. For a G of the type 6, c 8 or 9 gives `true`.
    /// 3. A fixed state (+140) of G that is 0 or 1 (`jbe`), or a set of G: `true`.
    ///
    /// Each `true` result of steps 2 and 3 also writes 1 into the system byte +2534 (LABEL_85 and LABEL_81 of 0xab9bb0,
    /// [`Partition::dependence_unresolvable`](crate::system::Partition::dependence_unresolvable)).
    /// `DCM2_autodim_applier::apply_one_at_a_time` (0x2a8980) and `overdefined_due_to_angled_dependent_parametric`
    /// (0x2a6df0) read it.
    ///
    /// # Panics
    ///
    /// For a G of the type 6 with `has_angle` and c 5 or 6: `DCM2_g_node::rotating_line_bond` (0x42fea0) and
    /// `trans_only_line_bond` come with task G.7.
    fn dependence_not_resolvable(&self, s: &Subdiagram, d: Id<DNode>) -> bool {
        let dependent = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        let last = self.partitions[self.subdiagram_partition(s)].last_command;
        let kind = self.geometry(dependent).kind;
        if last == 8
            && self.globals.options.flag(AUTODIM_V56)
            && kind != GeometryKind::SPLINE
            && self.subdiagram_member(s, dependent)
        {
            return true;
        }
        if self.subdiagram_has_angle(s, dependent) && matches!(last, 5 | 6 | 8 | 9) {
            assert!(
                kind.0 != 6 || matches!(last, 8 | 9),
                "DCM2_g_node::rotating_line_bond (0x42fea0) of a dependent of the type 6 in not_resolvable (0xab9bb0) \
                 comes with task G.7"
            );
            // LABEL_85 of 0xab9bb0: the system byte +2534, which `apply_one_at_a_time` (0x2a8980) reads.
            let p = self.subdiagram_partition(s);
            self.partitions[p].dependence_unresolvable.set(true);
            return true;
        }
        let fixed = u32::from_ne_bytes(self.g_nodes[dependent].fixed.0.to_ne_bytes());
        let unresolvable = fixed <= 1 || self.my_set(dependent).is_some();
        if unresolvable {
            // LABEL_81 of 0xab9bb0 (0xaba238): the same write of the system byte +2534.
            let p = self.subdiagram_partition(s);
            self.partitions[p].dependence_unresolvable.set(true);
        }
        unresolvable
    }

    /// `DCM2_subdiagram::has_angle(g) const` (0xab9880): `true` if a node of `stack_children` of the original of `g`
    /// (slot 62, [`Self::stack_children`], from the top: the original first) is a member of `s` (or its set is), and
    /// one of its active bonds (the first active count, +16, of the list +168 from the head) has a d node that is not
    /// of the type 73 and is an angle (slot 204, `angle(false)`). O(n·(m + b)) in the descendants.
    ///
    /// `gdb` measured the results of 0xab9880 in the `wide` model of the seed 6973 (138 calls, each 0), and the CAD
    /// model of the seed 23174 (an original with split children) agrees with the original.
    fn subdiagram_has_angle(&self, s: &Subdiagram, g: Id<GNode>) -> bool {
        let original = self.split_original(g);
        self.stack_children(original).into_iter().rev().any(|x| {
            self.subdiagram_member(s, x)
                && self.active_bonds(x).into_iter().any(|h| {
                    let d = self.bonds[h].d_node;
                    self.d_nodes[d].kind.0 != 73 && matches!(self.d_nodes[d].kind.0, 1 | 4 | 5 | 63)
                })
        })
    }

    /// The g nodes of the two bonds of a d node: the first bond (+120) and its pair (+64). O(1).
    pub(crate) fn d_ends(&self, d: Id<DNode>) -> [Id<GNode>; 2] {
        let first = self.d_nodes[d].bonds[0];
        let pair = self.bonds[first].pair.expect("a bond of a d node has a pair");
        [self.bonds[first].g_node, self.bonds[pair].g_node]
    }

    /// `DCM2_g_node::an_alias_parametric()` (0x591380): the geometry is a geometry (none of the bits 0xA703800), and
    /// `alias()` (slot 24, 0x5b03c0) is 3. `alias` gives 0 for the types 2 and 12, 3 for the types 4 to 6 and 18 to
    /// 21, and the type for the other types. O(1).
    pub(crate) fn an_alias_parametric(&self, g: Id<GNode>) -> bool {
        let geometry = self.geometry(g);
        let alias = match geometry.kind.0 {
            2 | 12 => 0,
            4..=6 | 18..=21 => 3,
            other => other,
        };
        geometry.type_bit & NOT_GEOMETRY_BITS == 0 && alias == 3
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::subdiagram::tests::{free_angle_lines, tangent_circles};

    #[test]
    fn the_free_angle_lines_are_resolvable() {
        let (s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        assert!(!s.not_resolvable(&mut sub));
        assert!(!sub.minimum);
    }

    /// A dependent that is fixed or frozen makes the dependence path true (LABEL_81 of 0xab9bb0), and the path also
    /// writes the system byte +2534. A free dependent with no set gives false and writes nothing.
    #[test]
    fn a_frozen_dependent_is_not_resolvable_and_sets_the_byte_2534() {
        let (mut s, [_, l2, p3, _], d) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        let distance = d[2];
        assert_eq!(s.bonds[s.d_nodes[distance].bonds[0]].g_node, p3);
        let main = s.main;
        assert!(!s.dependence_not_resolvable(&sub, distance));
        assert!(!s.partitions[main].dependence_unresolvable.get());
        s.g_nodes[p3].fixed = crate::system::nodes::FixedState::FROZEN;
        assert!(s.dependence_not_resolvable(&sub, distance));
        assert!(s.partitions[main].dependence_unresolvable.get());
    }

    /// An r node record with the status 2 does not stop the test: the loop of `not_resolvable` skips it. Its rows
    /// count only in `always_solve`.
    #[test]
    fn not_resolvable_and_always_solve_read_only_the_rows_of_an_r_record() {
        let (mut s, [_, c2, ..], _, [r11, _]) = tangent_circles();
        let mut sub = Subdiagram::new(c2, true);
        s.collect_members(&mut sub);
        let k = status_slot(s.globals.apply_state.0);
        s.r_nodes[r11].s_status[k] = STATUS_2;
        assert!(!s.not_resolvable(&mut sub));
        assert!(!s.always_solve(&sub));
        let i = sub
            .v
            .iter()
            .position(|r| r.node == VNode::R(r11))
            .expect("the r record");
        sub.v[i].statuses = vec![0];
        assert!(s.always_solve(&sub));
    }

    /// A minimum d node record sets +356 in `not_resolvable` and in `init_numerics`, and makes `always_solve` true.
    /// `quick_resolvable` gives 0 with a minimum and fewer than 5 members.
    #[test]
    fn a_minimum_d_node_sets_the_minimum_and_always_solves() {
        let (mut s, [_, l2, ..], d) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        assert!(!s.not_resolvable(&mut sub) && !sub.minimum && !s.always_solve(&sub));
        let distance = d
            .iter()
            .copied()
            .find(|&x| s.d_nodes[x].kind == ConstraintKind::DISTANCE)
            .expect("a distance");
        s.minimum_d_nodes.insert(distance);
        assert!(!s.not_resolvable(&mut sub) && sub.minimum && s.always_solve(&sub));
        assert!(!s.quick_resolvable(&sub));
        let mut other = Subdiagram::new(l2, false);
        s.collect_members(&mut other);
        s.estimate_size(&mut other);
        s.init_numerics(&mut other);
        assert!(other.minimum);
    }

    /// A d node from a dragged first end to its drag partner makes `always_solve` true.
    #[test]
    fn a_d_node_to_the_drag_partner_always_solves() {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        assert!(!s.always_solve(&sub));
        let VNode::D(d) = sub
            .v
            .iter()
            .find(|r| matches!(r.node, VNode::D(_)))
            .expect("a d record")
            .node
        else {
            unreachable!("the record is a d record")
        };
        let [first, second] = s.d_ends(d);
        s.init_drag(first, 1);
        s.set_drag_status(first, 3);
        assert!(!s.always_solve(&sub));
        s.set_partner(first, Some(second));
        assert!(s.always_solve(&sub));
    }

    /// `just_angles` needs an angle (or bit 0 of +296) in each d record. The free angle lines have a DISTANCE, and no
    /// v record gives `true`.
    #[test]
    fn just_angles_needs_an_angle_in_each_d_record() {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        assert!(!s.just_angles(&sub));
        for r in &sub.v {
            if let VNode::D(d) = r.node {
                s.d_nodes[d].flags |= 1;
            }
        }
        assert!(s.just_angles(&sub));
        sub.v.clear();
        assert!(s.just_angles(&sub));
    }

    #[test]
    fn a_subdiagram_with_no_member_is_not_resolvable() {
        let (s, [l1, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l1, false);
        assert!(s.not_resolvable(&mut sub));
    }

    #[test]
    fn a_member_or_a_v_record_with_the_status_2_is_not_resolvable() {
        let (mut s, [_, l2, p3, _], d) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        let k = status_slot(s.globals.apply_state.0);
        let before = s.g_nodes[p3].s_status[k];
        s.g_nodes[p3].s_status[k] = STATUS_2;
        assert!(s.not_resolvable(&mut sub));
        s.g_nodes[p3].s_status[k] = before;
        s.d_nodes[d[3]].s_status[k] = STATUS_2;
        assert!(s.not_resolvable(&mut sub));
    }

    #[test]
    fn the_alias_of_a_parametric_type_is_3() {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        assert!(!s.an_alias_parametric(l2));
        s.geometry_mut(l2).kind = GeometryKind(5);
        s.geometry_mut(l2).type_bit = 0;
        assert!(s.an_alias_parametric(l2));
    }

    /// After `not_resolvable` and the abort test, `resolvable` estimates the size, does the steps,
    /// `process_for_resolve`, and the trial path. The rank of the solved state is 4 = m, thus the state is 1. The
    /// end resets the transforms of the members, and the restore gives back the dimension values.
    #[test]
    fn resolvable_does_the_trial_path_and_gives_the_state_1() {
        let (mut s, [_, l2, ..], d) = free_angle_lines();
        let values: Vec<f64> = d.iter().map(|&x| s.d_nodes[x].data.value).collect();
        let mut sub = Subdiagram::new(l2, false);
        sub.state = 7;
        let mut params = SubResolvabilityParameters::global(true, false, false);
        let mut estimate = f64::NAN;
        assert_eq!(
            s.subdiagram_resolvable(&mut sub, &mut params, true, Some(&mut estimate)),
            1
        );
        assert!(estimate > 0.0 && estimate < 1.0, "{estimate}");
        assert!(sub.modified && !params.0[3]);
        assert_eq!(s.trial_rows, 4);
        assert!(!sub.diagnostic && !sub.flag_357 && sub.well_defined);
        assert_eq!((sub.n, sub.m, sub.side, sub.fixed_components), (4, 4, 4, 4));
        assert!(!s.quick_resolvable(&sub));
        assert_eq!((sub.params_374, sub.params_375), (params.0[2], params.0[0]));
        assert_eq!((sub.g.len(), sub.v.len(), sub.fixed.len()), (2, 4, 2));
        assert_eq!(sub.size.map(|size| size.size), Some(1.0));
        assert!(!sub.numerically_singular);
        assert_eq!(sub.state, 1);
        let k = s.globals.apply_state.slot();
        for r in &sub.g {
            let mut identity = s.geometry(r.node).slots.slots[k];
            identity.set_identity();
            assert_eq!(s.geometry(r.node).slots.slots[k], identity);
        }
        let after: Vec<f64> = d.iter().map(|&x| s.d_nodes[x].data.value).collect();
        assert_eq!(after, values);
        assert!(d.iter().all(|&x| !s.d_nodes[x].no_status));
    }

    /// In the states 1 and 3, the end of `resolvable` sets bit 1 of +228 for a v record with the representative
    /// status 0. The well-defined test counts the components of the fixed types 2 and 3.
    #[test]
    fn the_end_of_resolvable_marks_the_records_with_the_status_0() {
        let (mut s, [_, l2, ..], d) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        sub.params_374 = true;
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        assert!(s.process_for_resolve(&mut sub, false));
        sub.v[0].statuses = vec![0];
        sub.state = 3;
        sub.diagnostic = true;
        assert_eq!(s.resolvable_end(&mut sub), 3);
        assert!(!sub.diagnostic && s.d_nodes[sub.v[0].d_node("the test")].no_status);
        assert_eq!(d.iter().filter(|&&x| s.d_nodes[x].no_status).count(), 1);
        sub.m = 5;
        sub.g[0].fixed[0] = 3;
        s.calculate_if_internally_well_defined(&mut sub);
        assert!(sub.well_defined);
        s.check_derivatives(&sub);
    }

    /// An ellipse is numerically singular with near-equal radii (a > 0.9·b and b/0.9 > a), or with a radius less
    /// than 0.004·S.
    #[test]
    fn an_ellipse_with_near_equal_or_small_radii_is_numerically_singular() {
        use crate::system::test_app::{Shape, TestApp};
        let cases = [
            (3.0, 2.0, 1.0, false),
            (3.0, 2.8, 1.0, true),
            (3.0, 2.0, 1000.0, true),
            (3.0, 0.003, 1.0, true),
        ];
        for (a, b, size, singular) in cases {
            let mut app = TestApp::default();
            app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], a, b));
            let mut s = System::new(app, 1.0e-8, 1000.0);
            let e = s.add_g(dcm_types::AppPtr::from_addr(1)).expect("an ellipse");
            let mut sub = Subdiagram::new(e, true);
            sub.size = Some(crate::numeric::scales::SubdiagramSize {
                size,
                size_origin: size,
                box_side: size,
                centre: d3u::geom::Vec2::ZERO,
            });
            assert_eq!(s.numerically_singular(e, &sub), singular, "{a} {b} {size}");
        }
    }

    #[test]
    fn the_flag_0x10_makes_a_node_numerically_singular() {
        let (mut s, [_, l2, p3, _], _) = free_angle_lines();
        let sub = Subdiagram::new(l2, false);
        assert!(!s.numerically_singular(p3, &sub));
        s.g_nodes[p3].flags |= NUMERICALLY_SINGULAR_FLAG;
        assert!(s.numerically_singular(p3, &sub));
    }

    #[test]
    fn the_free_angle_lines_do_not_always_solve() {
        let (s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        assert!(!s.move_help_points(&sub, true));
        assert!(!s.always_solve(&sub));
        // A row with the status 0 makes the subdiagram always solve.
        sub.v[2].statuses.push(0);
        assert!(s.always_solve(&sub));
    }

    #[test]
    fn a_fixed_neighbour_that_is_not_regenerated_does_not_regenerate() {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        s.app.take_log();
        s.regenerate_required_parametrics(&sub);
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    #[should_panic(expected = "0x75bbc0")]
    fn a_help_point_geometry_of_the_type_4_is_not_in_the_slice() {
        let (mut s, [_, l2, p3, _], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        s.geometry_mut(p3).kind = GeometryKind(4);
        let _ = s.move_help_points(&sub, true);
    }

    #[test]
    fn the_types_40_to_42_and_48_always_solve() {
        let (mut s, [_, l2, ..], d) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        for (kind, expected) in [(39, false), (40, true), (42, true), (43, false), (48, true)] {
            s.d_nodes[d[1]].kind = ConstraintKind(kind);
            assert_eq!(s.always_solve(&sub), expected, "{kind}");
        }
    }

    /// The call 1 of `o4_tangent_circles` (the parameters 00 01 00 00 01 00 01): n = 1 and m = 2 with the byte 5
    /// clear go to LABEL_55. The state stays 0, the trial path does not run, and the end resets the transform of the
    /// circle, which the concentric moved.
    #[test]
    fn more_rows_than_unknowns_go_to_label_55() {
        let (mut s, mut sub, _) = crate::numeric::subdiagram::tests::circle_2_alone();
        let mut params = SubResolvabilityParameters([false, true, false, false, true, false, true]);
        assert_eq!(s.subdiagram_resolvable(&mut sub, &mut params, false, None), 0);
        assert_eq!((sub.n, sub.m, sub.state, s.trial_rows), (1, 2, 0, 0));
        assert!(sub.modified && !sub.diagnostic);
        let k = s.globals.apply_state.slot();
        let mut identity = s.geometry(sub.g[0].node).slots.slots[k];
        identity.set_identity();
        assert_eq!(s.geometry(sub.g[0].node).slots.slots[k], identity);
        // Without "allow numerical occurrences" (+233), the byte 5 does not keep the subdiagram either.
        let (mut s, mut sub, _) = crate::numeric::subdiagram::tests::circle_2_alone();
        s.globals.allow_num_occ = false;
        params.0[5] = true;
        assert_eq!(s.subdiagram_resolvable(&mut sub, &mut params, false, None), 0);
        assert_eq!(s.trial_rows, 0);
        assert!(!s.renormalised_angle_loop(&sub));
    }

    /// The trial path of the calls 2 and 3 of `o4_tangent_circles` until the restore of the pre-solve, against the
    /// bits that `gdb` measures on the original: the slot 0 of the circle (offset 1, tx, ty) and the value of the
    /// radius 11 after `execute` (0xacaad1), the rank, the count, and the estimate of `matrix_rank` (0xacab1a), and
    /// the state after `restore_from_cache` (0xacad04). The solve of all the rows fails, and
    /// `presolve_without_dimensions` solves the rows without the radius.
    #[test]
    fn the_trial_path_of_the_circle_agrees_with_the_original() {
        let cases = [
            (
                true,
                [0, 0, 0xbfc9_9999_9999_9998],
                (1, 0, 0x3ff0_0000_0000_0000_u64),
                0x3f70_624d_d2f1_aa00,
            ),
            (
                false,
                [0, 0, 0xbfc9_9999_9999_9997],
                (3, 0, 0x3fe2_79a7_4590_331d),
                0x3f82_15b4_69a0_fb00,
            ),
        ];
        for (anti_coi, executed, (rank, count, estimate), jiggled) in cases {
            let (mut s, mut sub, _) = crate::numeric::subdiagram::tests::circle_2_alone();
            sub.params_374 = !anti_coi;
            assert!(s.process_for_resolve(&mut sub, anti_coi));
            let r11 = sub.v[2].node;
            let main = s.state_cache(&sub, false);
            assert!(s.jiggle_and_restart(&mut sub, 1.0, false));
            let mut pre = s.pre_solve(&sub, true);
            assert!(s.execute_pre_solve(&mut pre, &mut sub, &main), "{anti_coi}");
            let k = s.globals.apply_state.slot();
            let t = s.geometry(sub.g[0].node).slots.slots[k];
            assert_eq!([t.offset_1, t.tx, t.ty].map(f64::to_bits), executed, "{anti_coi}");
            assert_eq!(s.data(r11).value.to_bits(), 0x3ff0_0839_9305_23fc);
            s.relax_dimensions(&mut sub);
            let r = s.subdiagram_matrix_rank(&sub, sub.numerically_singular, 1);
            assert_eq!(
                (r.rank, r.count, r.estimate.to_bits()),
                (rank, count, estimate),
                "{anti_coi}"
            );
            s.restore_pre_solve(&mut pre, &mut sub);
            let t = s.geometry(sub.g[0].node).slots.slots[k];
            assert_eq!(t.offset_1.to_bits(), jiggled, "{anti_coi}");
            assert_eq!(s.data(r11).value.to_bits(), 1.0_f64.to_bits());
        }
    }

    /// The first solve of `full_pre_solve` (0x871273) with all the rows gives 0 in the calls 2 and 3, and does not
    /// move the circle: the slot 0 keeps the bits of the jiggle (measured with `gdb`).
    #[test]
    fn the_first_pre_solve_of_the_circle_fails_with_no_move() {
        let cases = [
            (true, [0x3f70_624d_d2f1_aa00_u64, 0, 0xbfc9_9999_9999_9998]),
            (
                false,
                [0x3f82_15b4_69a0_fb00, 0x3f70_624d_d2f1_a9fc, 0xbfc8_a10f_f11f_f97f],
            ),
        ];
        for (anti_coi, jiggled) in cases {
            let (mut s, mut sub, _) = crate::numeric::subdiagram::tests::circle_2_alone();
            sub.params_374 = !anti_coi;
            assert!(s.process_for_resolve(&mut sub, anti_coi));
            assert!(s.jiggle_and_restart(&mut sub, 1.0, false));
            s.jiggle_dimension_values(&sub);
            sub.flag_373 = true;
            assert!(!s.solve_constraints(&mut sub, 0, true), "{anti_coi}");
            let k = s.globals.apply_state.slot();
            let t = s.geometry(sub.g[0].node).slots.slots[k];
            assert_eq!([t.offset_1, t.tx, t.ty].map(f64::to_bits), jiggled, "{anti_coi}");
        }
    }

    /// The outer solve of the calls 2 and 3 (`solve_constraints(check, 1, 0)` and `(check, 3, 0)`, 0xacabe6) gives
    /// 0, as on the original. `remove_dimensions` removes the radius row, the solve converges, and the rank of all
    /// the rows is less than m. The rows get back their numbers.
    #[test]
    fn the_outer_solve_of_the_circle_gives_0() {
        for (anti_coi, n, m, rank) in [(true, 1, 2, 1), (false, 3, 4, 3)] {
            let (mut s, mut sub, _) = crate::numeric::subdiagram::tests::circle_2_alone();
            sub.params_374 = !anti_coi;
            assert!(s.process_for_resolve(&mut sub, anti_coi));
            assert_eq!((sub.n, sub.m), (n, m));
            assert!(s.jiggle_and_restart(&mut sub, 1.0, false));
            let numbers: Vec<Vec<i32>> = sub.rows.iter().map(|r| r.numbers.clone()).collect();
            assert_eq!(s.remove_dimensions(&mut sub, 0), (false, 1));
            assert_eq!(sub.m, m - 1);
            sub.restore_rows();
            assert_eq!(sub.rows.iter().map(|r| r.numbers.clone()).collect::<Vec<_>>(), numbers);
            assert_eq!(s.solve_constraints_with_rank(&mut sub, !anti_coi, rank, 0), 0);
            assert_eq!((sub.m, sub.side), (m, m.max(n)));
            assert!(!sub.flag_450);
            // `n_independent` after the second `matrix_rank` (0xacad35): 0 in the call 2 (the tangent and the
            // radius are dependent), 1 in the call 3 (only the x row of the concentric is independent).
            assert_eq!(s.subdiagram_n_independent(&mut sub), if anti_coi { 0 } else { 1 });
            assert_eq!(sub.dependence.counter, m);
            assert!(sub.dependence.marks.is_none());
            if !anti_coi {
                // The values of the dependence (+200, +24) before `store_part_od_set` (0xacad6b).
                let d = s.subdiagram_row_dependence(&sub);
                let expected = [
                    0x3fe2_79a7_4590_331c_u64,
                    0,
                    0x3fe2_79a7_4590_331d,
                    0x3fe2_79a7_4590_331c,
                ];
                assert_eq!(d.iter().map(|x| x.to_bits()).collect::<Vec<_>>(), expected);
            }
        }
    }

    /// The call 2 of `o4_tangent_circles` (the parameters 00 01 00 00 01 01 01) through the full trial path: the
    /// state stays 0, m goes to the counter, and the end resets the transform of the circle.
    #[test]
    fn the_call_2_of_the_tangent_circles_gives_0() {
        let (mut s, mut sub, _) = crate::numeric::subdiagram::tests::circle_2_alone();
        let mut params = SubResolvabilityParameters([false, true, false, false, true, true, true]);
        let mut estimate = f64::NAN;
        assert_eq!(
            s.subdiagram_resolvable(&mut sub, &mut params, false, Some(&mut estimate)),
            0
        );
        assert!(estimate.is_nan());
        assert_eq!((sub.n, sub.m, sub.state, s.trial_rows), (1, 2, 0, 2));
        let k = s.globals.apply_state.slot();
        let mut identity = s.geometry(sub.g[0].node).slots.slots[k];
        identity.set_identity();
        assert_eq!(s.geometry(sub.g[0].node).slots.slots[k], identity);
    }

    /// A subdiagram with no member gives 0 and clears the diagnostic mode.
    #[test]
    fn resolvable_of_a_fixed_seed_without_the_backdoor_is_0() {
        let (mut s, [l1, ..], _) = free_angle_lines();
        s.globals.all_numerical = false;
        let mut sub = Subdiagram::new(l1, false);
        let mut params = SubResolvabilityParameters::global(true, false, false);
        assert_eq!(s.subdiagram_resolvable(&mut sub, &mut params, true, None), 0);
        assert!(!sub.diagnostic);
    }
}
