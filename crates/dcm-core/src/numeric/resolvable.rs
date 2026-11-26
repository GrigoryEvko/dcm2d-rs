//! `DCM2_subdiagram::resolvable(&estimate, params, collect)` (0xaca400) and its steps: the decision if a subdiagram
//! can go to the numeric solver.

use dcm_frustum::app::Application;

use super::params::SubResolvabilityParameters;
use super::subdiagram::Subdiagram;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::System;
use crate::system::edit::status_slot;
use crate::system::nodes::{DNode, GNode};

/// The internal status 2 of a node (`DCM2_s_node::status`): `not_resolvable` stops at a member or a v record with it.
const STATUS_2: i32 = 2;

/// The type bits that are not a geometry (0xA703800).
const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;

/// The type bits of a set (0x4000380).
const SET_TYPE_BITS: u32 = 0x0400_0380;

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
    ///
    /// The function writes `estimate` and the parameter byte 3 on the trial path. The caller `seek_numerical` gives a
    /// local double as `estimate`. `None` is the null pointer of the original.
    ///
    /// The measured path of the two numeric scenarios continues: `estimate_size`, `re_order_nodes`,
    /// `process_for_resolve`, and with n = m = 4 and +374 set, `quick_resolvable` is false. Then the trial path (a state
    /// cache, `jiggle_and_restart(1.0)`, the pre-solve, and `matrix_rank`) adds m to the counter at +2368 of the object
    /// at +2696 of the system (`tests/subdiagram.rs` of `dcm-oracle`).
    ///
    /// # Panics
    ///
    /// At `DCM2_subdiagram::regenerate_required_parametrics` (0xab8ec0), which comes with task N.3, and for the panics
    /// of `collect_members`, `process_members`, and `not_resolvable`.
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
        panic!("DCM2_subdiagram::regenerate_required_parametrics (0xab8ec0) comes with task N.3")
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
                    self.d_ends(d).iter().all(|&g| self.g_nodes[g].geometry.kind != TYPE_12),
                    "has_non_rigid_rnode (0xab3f80) of not_resolvable (0xab9bb0) is not in the slice"
                );
            }
        }
        if s.g.len() == 1 && self.g_nodes[s.g[0].node].geometry.type_bit & SET_TYPE_BITS != 0 && s.v.is_empty() {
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
            s.g.iter()
                .all(|r| !(4..=6).contains(&self.g_nodes[r.node].geometry.kind.0)),
            "regenerated_parametric_not_resolvable (0xaa8d60) is not in the slice"
        );
        false
    }

    /// The g nodes of the two bonds of a d node: the first bond (+120) and its pair (+64). O(1).
    fn d_ends(&self, d: Id<DNode>) -> [Id<GNode>; 2] {
        let first = self.d_nodes[d].bonds[0];
        let pair = self.bonds[first].pair.expect("a bond of a d node has a pair");
        [self.bonds[first].g_node, self.bonds[pair].g_node]
    }

    /// `DCM2_g_node::an_alias_parametric()` (0x591380): the geometry is a geometry (none of the bits 0xA703800), and
    /// `alias()` (slot 24, 0x5b03c0) is 3. `alias` gives 0 for the types 2 and 12, 3 for the types 4 to 6 and 18 to
    /// 21, and the type for the other types. O(1).
    fn an_alias_parametric(&self, g: Id<GNode>) -> bool {
        let geometry = &self.g_nodes[g].geometry;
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
        s.g_nodes[l2].geometry.kind = GeometryKind(5);
        s.g_nodes[l2].geometry.type_bit = 0;
        assert!(s.an_alias_parametric(l2));
    }

    /// The abort test runs after `not_resolvable`. Then `resolvable` stops at `regenerate_required_parametrics`.
    #[test]
    fn resolvable_collects_the_members_and_stops_at_regenerate_required_parametrics() {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        let mut params = SubResolvabilityParameters::global(true, false, false);
        let stop = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            s.subdiagram_resolvable(&mut sub, &mut params, true, None)
        }));
        let text = stop
            .expect_err("regenerate_required_parametrics is open")
            .downcast_ref::<&str>()
            .map(ToString::to_string)
            .unwrap_or_default();
        assert!(text.contains("0xab8ec0"), "{text}");
        assert!(sub.diagnostic && !sub.flag_357);
        assert_eq!((sub.params_374, sub.params_375), (params.0[2], params.0[0]));
        assert_eq!((sub.g.len(), sub.v.len(), sub.fixed.len()), (2, 4, 2));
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
