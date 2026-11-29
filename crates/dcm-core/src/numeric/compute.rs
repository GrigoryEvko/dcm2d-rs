//! `DCM2_subdiagram::compute(normal, propagate, restore_first, limited)` (0x762f50, notes section 60): the pass
//! loop of the numeric node compute.
//!
//! The trace of the original under `gdb` (task N.7) gives this path in the two numeric scenarios: no minimisation, no
//! limited-dof pass, no fixed help-point pass, five calls of `try_this_pass`, and the pass 4 (1 1 1 1 0 0 1 0 0) with
//! `process_for_compute` and `solve_numerically`. No failure, no homotopy, and no restore of a state cache occur.

use dcm_frustum::app::Application;

use super::last_chance::LcModify;
use super::newton::{NewtonParameters, SOLVED_LOOSE, SOLVED_TIGHT};
use super::subdiagram::Subdiagram;
use crate::model::arena::Id;
use crate::model::transform::Transform2d;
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
    /// always gives 0. With f8 = 1, the result is the byte +378.
    ///
    /// # Panics
    ///
    /// For f1 = 2 (`move_help_points`) and for f8 = 1 (the byte +378).
    #[must_use]
    pub fn try_this_pass(&self, f: &[i32; 9]) -> bool {
        if (!self.limited && f[0] == 0) || (!self.fixed_hp && f[1] == 0) {
            return false;
        }
        if f[5] == 1 {
            // The byte +364 of the subdiagram: `compute` writes 0 there at its start.
            return false;
        }
        assert!(
            f[1] != 2,
            "move_help_points of try_this_pass (0x75bf00) is not in the slice"
        );
        if (f[6] == 0 && !self.pattern) || f[7] == 1 {
            return false;
        }
        assert!(
            f[8] != 1,
            "the byte +378 of try_this_pass (0x75bf00) is not in the slice"
        );
        true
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
    ///    +369 = (f7 = 0), the word +448 = (f1 = 0, f1 = 2), and +377 = 0. Then
    ///    [`Self::process_for_compute`] and [`Self::solve_numerically`] with the parameters of the pass. A limited-dof
    ///    pass (0 or 1) whose `limit_dofs` gives `false` solves with the parameters of the pass 2 or 4.
    /// 7. After the solve: `tidy_up` (0x75bd90) deletes the rows, `tidy_up_after_fixed_hp_pass` (0x75a4c0) changes
    ///    nothing, and [`Self::numerical_occs_solved`] ends the loop.
    /// 8. `clear_transform_substitutions` (0xab97e0) has no substitution to clear. No member has active dependees,
    ///    and `unacceptable_geometry_solution` (slot 608, 0x5e8160) is false for a point and a line. After the
    ///    result 2, +370 becomes 1 if +371 is clear.
    ///
    /// # Panics
    ///
    /// For linear inequalities (+372), for a second `minimise`, for `propagate`
    /// (`propagate_support_transforms`, 0x75ef90), for a failed pass, for the homotopy, for a last-chance subdiagram
    /// with no `modify`, and for the panics of the steps.
    pub fn subdiagram_compute(
        &mut self,
        p: Id<Partition>,
        s: &mut Subdiagram,
        normal: bool,
        propagate: bool,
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
        assert!(
            s.g.iter().all(|r| !(7..=9).contains(&self.geometry(r.node).kind.0)),
            "regenerate_scalable_parametrics (compute, 0x762f50) is not in the slice"
        );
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
            assert!(
                !s.last_chance,
                "minimise (0x6f3730) of a last chance (is_last_chance, is_last_chance_with_created_min_dist, and \
                 update_last_chance_cost) comes with task N.6 (part b)"
            );
            // Measured with `gdb` in the step 85 of `c8_rectangle`: three computes (n = 7, m = 6), each with +356 set
            // and +372 clear, call `minimise` one time, and each `minimise` gives 3.
            s.flag_373 = true;
            let result = self.minimise(p, s);
            assert!(
                result.status > 1,
                "the second minimise of compute (0x762f50) with the byte +378 is not in the slice"
            );
            status.result = result.status;
            status.residual = result.residual;
            status.done = result.done;
            return Self::compute_tail(s, &status);
        }
        if limited {
            status.limited = self.attempt_limited_dof_pass(s);
        }
        status.fixed_hp = self.attempt_fixed_hp_pass(s);
        for (pass, f) in PASS_CONFIGS.iter().enumerate() {
            if !status.try_this_pass(f) {
                continue;
            }
            s.modified = false;
            if let (Some(size), Some(origin)) = (s.size.as_mut(), size_origin) {
                size.size_origin = origin;
            }
            if propagate {
                self.propagate_support_transforms(s);
            }
            s.flag_369 = f[7] == 0;
            assert!(
                f[4] != 1,
                "attempt_old_near_pt_pass (compute, 0x762f50) is not in the slice"
            );
            let (processed, flag) = self.process_for_compute(p, s, f[0] == 0, f[1] == 0, f[6] == 0);
            assert!(
                processed,
                "the pass {pass} of compute (0x762f50) after a failed process_for_compute is not in the slice"
            );
            // Decompiled lines 274 thru 278 and LABEL_38 and LABEL_99: a limited-dof pass (f0 = 0) whose `limit_dofs`
            // gives `false` solves with the configuration of the pass 2 (after the pass 0) or of the pass 4 (after the
            // pass 1). The rows stay, and the translations (f6) stay those of the first pass.
            let translations = f[6] == 0;
            let f = match (f[0] == 0 && !flag, pass) {
                (true, 0) => &PASS_CONFIGS[2],
                (true, _) => &PASS_CONFIGS[4],
                (false, _) => f,
            };
            s.flag_363 = f[5] == 1;
            let params = NewtonParameters {
                process_flag: flag,
                translations,
                normal,
                degenerate_attempts: DEGENERATE_ATTEMPTS,
                degenerate: f[2] == 1,
            };
            let result = self.solve_numerically(s, &params);
            status.result = result.status;
            status.residual = result.residual;
            status.done = true;
            self.delete_rows(s);
            assert!(
                matches!(status.result, SOLVED_LOOSE | SOLVED_TIGHT),
                "a failed pass of compute (0x762f50) is not in the slice"
            );
            assert!(
                self.numerical_occs_solved(s),
                "the broken occurrence rows of compute (0x762f50) are not in the slice"
            );
            break;
        }
        assert!(
            matches!(status.result, SOLVED_LOOSE | SOLVED_TIGHT),
            "try_homotopy_solving (compute, 0x762f50) is not in the slice"
        );
        Self::compute_tail(s, &status)
    }

    /// The tail of `compute` (0x762f50, LABEL_73) after a result 2 or 3: `clear_transform_substitutions` (0xab97e0) has
    /// no substitution to clear, no member has active dependees, and `unacceptable_geometry_solution` (slot 608) is
    /// false for a point and a line. After the result 2, +370 becomes 1 if +371 is clear. The result is the result of
    /// the status. O(1).
    ///
    /// # Panics
    ///
    /// For a result of 1 or less, which restores the state cache.
    fn compute_tail(s: &mut Subdiagram, status: &ComputeStatus) -> i32 {
        assert!(
            status.result > 1,
            "the restore of the state cache of compute (0x762f50) is not in the slice"
        );
        if status.result == SOLVED_LOOSE && !s.flag_371 {
            s.flag_370 = true;
        }
        status.result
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
    #[must_use]
    pub fn attempt_fixed_hp_pass(&self, s: &Subdiagram) -> bool {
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

    #[test]
    fn the_first_pass_that_applies_is_the_pass_4() {
        let passes: Vec<bool> = PASS_CONFIGS.iter().take(5).map(|f| STATUS.try_this_pass(f)).collect();
        assert_eq!(passes, [false, false, false, false, true]);
        let pattern = ComputeStatus {
            pattern: true,
            ..STATUS
        };
        assert!(pattern.try_this_pass(&PASS_CONFIGS[3]));
        let limited = ComputeStatus {
            limited: true,
            fixed_hp: true,
            ..STATUS
        };
        assert!(limited.try_this_pass(&PASS_CONFIGS[0]));
        assert!(!STATUS.try_this_pass(&PASS_CONFIGS[5]));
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
        let result = s.subdiagram_compute(main, &mut sub, true, false, true, None);
        assert_eq!(result, crate::numeric::newton::SOLVED_TIGHT);
        assert!(sub.rows.is_empty() && !sub.flag_370 && sub.flag_369);
        assert_eq!((sub.n, sub.m), (4, 4));
    }
}
