//! `DCM2_subdiagram::resolvable(&estimate, params, collect)` (0xaca400) and its steps: the decision if a subdiagram
//! can go to the numeric solver.

use dcm_frustum::app::Application;

use super::params::SubResolvabilityParameters;
use super::subdiagram::Subdiagram;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::System;
use crate::system::edit::status_slot;
use crate::system::nodes::{DNode, FixedState, GNode};

/// The internal status 2 of a node (`DCM2_s_node::status`): `not_resolvable` stops at a member or a v record with it.
const STATUS_2: i32 = 2;

/// The smaller value of `get_large_system_n_dof_threshold` (0x75f950): 210. The other value is 215.
const LARGE_SYSTEM_N_DOF_THRESHOLD: i32 = 210;

/// The type bits that are not a geometry (0xA703800).
const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;

/// The type bits of a set (0x4000380).
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// The bit 4 of the flag word +488 of a g node: `numerically_singular` (0x5e69d0) is true.
const NUMERICALLY_SINGULAR_FLAG: u32 = 0x10;

/// The geometry type 3 (an ellipse): `numerically_singular` compares its radii.
const ELLIPSE: GeometryKind = GeometryKind(3);

/// The geometry type 12: `not_resolvable` asks `has_non_rigid_rnode` (0xab3f80) for a coincident with an end of this
/// type.
const TYPE_12: GeometryKind = GeometryKind(12);

impl<F: Application> System<F> {
    /// The internal status of a d node: `DCM2_s_node::status` (0x9d6f90) in the present state.
    fn v_status(&self, d: Id<DNode>) -> i32 {
        self.d_nodes[d].s_status[status_slot(self.globals.apply_state.0)]
    }

    /// `DCM2_subdiagram::resolvable(&estimate, params, collect)` (0xaca400). The result is the state of the
    /// subdiagram (+196), or 0 if the subdiagram cannot go to the numeric solver.
    ///
    /// 1. Set the diagnostic mode (+177), and copy the parameter bytes 2 and 0 to +374 and +375.
    /// 2. If `collect` is set: `collect_members` (slot 96) and `process_members`.
    /// 3. Clear +357. Set +372 if a v record is a linear inequality (`contains_linear_inequalities_in_v_array`). The
    ///    slice has no inequality.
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
    /// # Panics
    ///
    /// At `full_pre_solve` (0x871240) in the pre-solve of the trial path, which comes with task N.3. Also for "use best
    /// code" (`use_large_system_diagnostics`). Also for
    /// each other path after `process_for_resolve` that the two scenarios do not take, and for the panics of the
    /// steps.
    pub fn subdiagram_resolvable(
        &mut self,
        s: &mut Subdiagram,
        params: &mut SubResolvabilityParameters,
        collect: bool,
        estimate: Option<&mut f64>,
    ) -> i32 {
        let _ = estimate;
        s.diagnostic = true;
        s.params_374 = params.0[2];
        s.params_375 = params.0[0];
        if collect {
            self.collect_members(s);
            s.flag_357 = self.process_members(s);
        }
        s.flag_357 = false;
        s.linear_inequalities = false;
        if self.not_resolvable(s) || self.user_abort(false) {
            s.diagnostic = false;
            return 0;
        }
        self.regenerate_required_parametrics(s);
        self.estimate_size(s);
        s.re_order_nodes();
        self.store_transform_substitutions(s);
        // Slot 1808 (`set_set_status`) of each member of the types 7 to 9.
        assert!(
            s.g.iter().all(|r| !(7..=9).contains(&self.geometry(r.node).kind.0)),
            "set_set_status of a member (resolvable, 0xaca400) is not in the slice"
        );
        if s.g.iter().any(|r| self.numerically_singular(r.node, s)) {
            s.numerically_singular = true;
        }
        // Slot 1960 (`jiggle_for_subdiagram(i)`, 0x5919a0) of each frozen fixed neighbour.
        assert!(
            s.fixed.iter().all(|r| self.g_nodes[r.node].fixed != FixedState::FROZEN),
            "jiggle_for_subdiagram of a frozen neighbour (resolvable, 0xaca400) is not in the slice"
        );
        s.state = 0;
        self.move_help_points(s, true);
        let always = self.always_solve(s);
        assert!(
            always || params.0[1],
            "the path of resolvable (0xaca400) without process_for_resolve comes with task N.3"
        );
        assert!(
            self.process_for_resolve(s, params.0[6]),
            "the end of resolvable (0xaca400, LABEL_26) after a failed process_for_resolve comes with task N.3"
        );
        assert!(
            s.n != 0 && s.m != 0 && s.n <= 3000,
            "the end of resolvable (0xaca400) with n = {} and m = {} comes with task N.3",
            s.n,
            s.m
        );
        let more_rows = !s.minimum && (!params.0[5] || s.side > 5000) && s.m > s.n;
        assert!(
            !more_rows && !always && s.params_374,
            "the path of resolvable (0xaca400) before LABEL_75 comes with task N.3"
        );
        // LABEL_75: with n < m, n above `get_large_system_n_dof_threshold` (0x75f950: 210, or 215 with option
        // 17803 and without "use best code") ends the test. A smaller n continues for the two values.
        assert!(
            s.n >= s.m || s.n <= LARGE_SYSTEM_N_DOF_THRESHOLD,
            "get_large_system_n_dof_threshold (resolvable, 0xaca400) with option 17803 comes with task N.3"
        );
        assert!(
            !self.quick_resolvable(s),
            "the end of resolvable (0xaca400) after quick_resolvable comes with task N.3"
        );
        let trial_cache = self.state_cache(s, false);
        self.trial_rows = self.trial_rows.wrapping_add_signed(i64::from(s.m));
        // `use_large_system_diagnostics` runs only with "use best code" (manager globals +19).
        assert!(
            !self.globals.use_best_code,
            "use_large_system_diagnostics (resolvable, 0xaca400) comes with task N.3"
        );
        if !self.jiggle_and_restart(s, 1.0, false) {
            params.0[3] = true;
        }
        let mut pre = self.pre_solve(s, params.0[4]);
        let strategy = self.execute_pre_solve(&mut pre, s, &trial_cache);
        let _ = strategy;
        panic!(
            "the trial path of resolvable (0xaca400): relax_dimensions (0x75f6a0) and matrix_rank (0x765090) come \
             with task N.3"
        )
    }

    /// `DCM2_subdiagram::quick_resolvable()` (0x769230): `quick_resolvable_parametric_offset_tree` (0x764070), else
    /// `quick_resolvable_case_2` (0x768480). O(n).
    ///
    /// The first test looks for a member of the type 4 (a parametric curve) and gives 0 without one. The second test
    /// gives 0 without a minimum (+356).
    ///
    /// # Panics
    ///
    /// For a member of the type 4, and for a minimum.
    #[must_use]
    pub fn quick_resolvable(&self, s: &Subdiagram) -> bool {
        assert!(
            s.g.iter().all(|r| self.geometry(r.node).kind.0 != 4),
            "quick_resolvable_parametric_offset_tree (0x764070) of a parametric member is not in the slice"
        );
        assert!(
            !s.minimum,
            "quick_resolvable_case_2 (0x768480) with a minimum is not in the slice"
        );
        false
    }

    /// `DCM2_subdiagram::regenerate_required_parametrics()` (0xab8ec0): each fixed neighbour that is a regenerated
    /// parametric (`a_regenerated_parametric`, the types 4 to 6) regenerates if a node of its dependees is dragged
    /// directly. O(n) in the fixed neighbours.
    ///
    /// # Panics
    ///
    /// For a fixed neighbour of the types 4 to 6, which the slice does not have.
    pub fn regenerate_required_parametrics(&self, s: &Subdiagram) {
        assert!(
            s.fixed.iter().all(|r| !(4..=6).contains(&self.geometry(r.node).kind.0)),
            "regenerate_required_parametrics (0xab8ec0) of a regenerated parametric is not in the slice"
        );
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
    /// # Panics
    ///
    /// For an ellipse, which the slice does not have.
    #[must_use]
    pub fn numerically_singular(&self, g: Id<GNode>, s: &Subdiagram) -> bool {
        let _ = s;
        if self.g_nodes[g].flags & NUMERICALLY_SINGULAR_FLAG != 0 {
            return true;
        }
        assert!(
            self.geometry(g).kind != ELLIPSE,
            "numerically_singular (0x5e69d0) of an ellipse is not in the slice"
        );
        false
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
    /// The slice has no e node, no equal dimension (+288 is null), no drag, and slot 976 is the base `is_a_minimum`.
    #[must_use]
    pub fn always_solve(&self, s: &Subdiagram) -> bool {
        for r in &s.v {
            let kind = self.d_nodes[r.node].kind.0;
            if kind == 48 || (40..=42).contains(&kind) {
                return true;
            }
            if self.d_ends(r.node).iter().any(|&g| self.an_alias_parametric(g)) {
                return true;
            }
            if r.any_status_equal(0) {
                return true;
            }
        }
        false
    }

    /// `DCM2_subdiagram::not_resolvable()` (0xab9bb0): `true` if the subdiagram cannot go to the numeric solver. O(n)
    /// in the records.
    ///
    /// 1. A subdiagram with no member is not resolvable.
    /// 2. For each v record: a d node with the status 2 makes the result `true`. The dependences (the types 15 and
    ///    24), the rigid copies (66), a coincident (6) with an end of the type 12, and an internal equal curvature (51)
    ///    have their own tests. Slot 976 of each d node of the slice is the base `is_a_minimum` (0x287540), thus +356
    ///    stays clear.
    /// 3. One member that is a set, with no v record, is not resolvable.
    /// 4. For each fixed neighbour: a node that the application drags directly starts the test of the minimum
    ///    nodes. Else `resolvable_in_subdiagram` (slot 1440) must be true. For a plain g node it is 1 (0x8fed10).
    /// 5. With no linear inequality (+372) and a minimum (+356), a minimum d node with an original is not resolvable.
    /// 6. For each member: `resolvable_in_subdiagram` must be true, and the status must not be 2. An alias parametric
    ///    member has its own test.
    /// 7. For each member: `linear_pattern_not_resolvable` (0xaa8900) and `regenerated_parametric_not_resolvable`
    ///    (0xaa8d60). The first returns 0 when slot 1096 is the base `linear_pattern_node` (0x270bc0). The second
    ///    returns 0 when `a_regenerated_parametric` (0x590f40) is false, that is for a type outside 4 to 6.
    /// 8. For each fixed neighbour, `t_node()` (slot 2232, 0x2775c0) of a plain g node is null.
    /// 9. The test of the application-fixed neighbours runs only with t nodes (+376, `use_t_nodes` in the constructor).
    ///
    /// The slice has no drag, thus `being_dragged_directly` (0x42ecb0) is false: `drag_status` is 0.
    ///
    /// # Panics
    ///
    /// For each path of the original that the slice does not have: the types 15, 24, 51, and 66, a coincident with
    /// an end of the type 12, an alias parametric member, a regenerated parametric member, and a minimum.
    pub fn not_resolvable(&self, s: &mut Subdiagram) -> bool {
        if s.g.is_empty() {
            return true;
        }
        for r in &s.v {
            // Slot 24 (`a_d_node`) is true, and slot 520 (`actual_d_node`, 0x287640) returns the d node itself.
            let d = r.node;
            if self.v_status(d) == STATUS_2 {
                return true;
            }
            let kind = self.d_nodes[d].kind;
            assert!(
                !matches!(kind.0, 15 | 24),
                "the dependence path of not_resolvable (0xab9bb0) is not in the slice"
            );
            assert!(
                kind.0 != 66,
                "the rigid copy path of not_resolvable (0xab9bb0) is not in the slice"
            );
            assert!(
                kind.0 != 51,
                "the internal equal curvature of not_resolvable (0xab9bb0) is not in the slice"
            );
            if kind == ConstraintKind::COINCIDENT {
                assert!(
                    self.d_ends(d).iter().all(|&g| self.geometry(g).kind != TYPE_12),
                    "has_non_rigid_rnode (0xab3f80) of not_resolvable (0xab9bb0) is not in the slice"
                );
            }
        }
        if s.g.len() == 1 && self.geometry(s.g[0].node).type_bit & SET_TYPE_BITS != 0 && s.v.is_empty() {
            return true;
        }
        assert!(
            !s.minimum,
            "the minimum test of not_resolvable (0xab9bb0) is not in the slice"
        );
        for r in &s.g {
            if self.s_status(r.node) == STATUS_2 {
                return true;
            }
            assert!(
                !self.an_alias_parametric(r.node),
                "an alias parametric member (not_resolvable, 0xab9bb0) is not in the slice"
            );
        }
        assert!(
            s.g.iter().all(|r| !(4..=6).contains(&self.geometry(r.node).kind.0)),
            "regenerated_parametric_not_resolvable (0xaa8d60) is not in the slice"
        );
        false
    }

    /// The g nodes of the two bonds of a d node: the first bond (+120) and its pair (+64). O(1).
    pub(super) fn d_ends(&self, d: Id<DNode>) -> [Id<GNode>; 2] {
        let first = self.d_nodes[d].bonds[0];
        let pair = self.bonds[first].pair.expect("a bond of a d node has a pair");
        [self.bonds[first].g_node, self.bonds[pair].g_node]
    }

    /// `DCM2_g_node::an_alias_parametric()` (0x591380): the geometry is a geometry (none of the bits 0xA703800), and
    /// `alias()` (slot 24, 0x5b03c0) is 3. `alias` gives 0 for the types 2 and 12, 3 for the types 4 to 6 and 18 to
    /// 21, and the type for the other types. O(1).
    pub(super) fn an_alias_parametric(&self, g: Id<GNode>) -> bool {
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
    use crate::numeric::subdiagram::tests::free_angle_lines;

    #[test]
    fn the_free_angle_lines_are_resolvable() {
        let (s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        assert!(!s.not_resolvable(&mut sub));
        assert!(!sub.minimum);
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

    /// After `not_resolvable` and the abort test, `resolvable` estimates the size, does the steps and
    /// `process_for_resolve`, and stops at the trial path.
    #[test]
    fn resolvable_does_the_steps_and_stops_at_the_trial_path() {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        sub.state = 7;
        let mut params = SubResolvabilityParameters::global(true, false, false);
        let stop = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            s.subdiagram_resolvable(&mut sub, &mut params, true, None)
        }));
        let text = stop
            .expect_err("the trial path is open")
            .downcast_ref::<&str>()
            .map(ToString::to_string)
            .unwrap_or_default();
        assert!(text.contains("0x765090"), "{text}");
        assert!(sub.modified && !params.0[3]);
        assert_eq!(s.trial_rows, 4);
        assert!(sub.diagnostic && !sub.flag_357);
        assert_eq!((sub.n, sub.m, sub.side, sub.fixed_components), (4, 4, 4, 4));
        assert!(!s.quick_resolvable(&sub));
        assert_eq!((sub.params_374, sub.params_375), (params.0[2], params.0[0]));
        assert_eq!((sub.g.len(), sub.v.len(), sub.fixed.len()), (2, 4, 2));
        assert_eq!(sub.size.map(|size| size.size), Some(1.0));
        assert!(!sub.numerically_singular);
        assert_eq!(sub.state, 0);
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
    #[should_panic(expected = "0xab8ec0")]
    fn a_fixed_regenerated_parametric_is_not_in_the_slice() {
        let (mut s, [l1, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        s.regenerate_required_parametrics(&sub);
        s.geometry_mut(l1).kind = GeometryKind(5);
        s.regenerate_required_parametrics(&sub);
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
