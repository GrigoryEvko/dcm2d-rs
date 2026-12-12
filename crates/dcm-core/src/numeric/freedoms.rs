//! `DCM2_subdiagram::fix_translational_freedom(translations)` (0xac6b40) and `DCM2_subdiagram::fix_rotational_freedom()`
//! (0xab6a70, with its part 0xab6640): the steps of `process_for_compute` (0xac8e20) that fix the rigid motions of a
//! subdiagram with no fixed neighbour.
//!
//! The scenario `k2_over_defined_point` measures the two steps with `gdb` on the subdiagram of the points 6 and 5, which
//! has no fixed neighbour. `fix_translational_freedom(false)` gives the fixed type 2 to the two components of the
//! record 0 (the point 6). `fix_rotational_freedom` gives 0 and changes no record, because a point has no angular
//! freedom. Then `process_for_compute` gives the columns −1 and −2 to the point 6, and n = 2.

use dcm_frustum::app::Application;

use super::equivalence::a_concentric_type;
use super::process::angle_component;
use super::subdiagram::{NumericG, Subdiagram};
use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::{GNode, VNode};

/// The type bits of a set (0x4000380).
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// The fixed type 2 (`DCM2_sub_fixed_type`) that the two steps give: a component that the subdiagram fixes to remove a
/// rigid motion.
const RIGID_MOTION: i32 = 2;

/// The geometry types with angular freedoms (`DCM2_g_node::angular_freedoms`, 0x591280): bit t of 0x40107FA gives 1,
/// and the type 25 gives 2.
const ANGULAR_FREEDOM_TYPES: u64 = 0x401_07FA;

/// The d node types for which `DCM2_d_node::angle(true)` (0x3fe120) is true: 1, 4, 5, 49, 63, and 73.
const ANGLE_TYPES: [i32; 6] = [1, 4, 5, 49, 63, 73];

/// The geometry type 26 (a relative transform node), which the t node tests of the two steps take as fixed in
/// position and in direction.
const RELATIVE_TRANSFORM_TYPE: i32 = 26;

/// `DCM2_g_node::global_positional_freedoms()` (0x5912c0) of a geometry type: the types 0 thru 21 of the mask
/// 0x3E17FF. O(1).
#[must_use]
pub const fn global_positional_freedoms(kind: i32) -> bool {
    matches!(kind, 0..=21) && (0x3E_17FF_u64 >> kind) & 1 != 0
}

/// `DCM2_g_node::global_angular_freedoms()` (0x5912f0) of a geometry type: the types 0 thru 25 of the mask 0x23D47FA.
/// O(1).
#[must_use]
pub const fn global_angular_freedoms(kind: i32) -> bool {
    matches!(kind, 0..=25) && (0x23D_47FA_u64 >> kind) & 1 != 0
}

/// `DCM2_numeric_g::set_fixed(k, type)` (0x74d4b0): component `k` gets the fixed type if `k` is a component of the
/// record. O(1).
pub fn set_fixed(r: &mut NumericG, k: i32, fixed: i32) {
    if let Some(slot) = usize::try_from(k).ok().and_then(|k| r.fixed.get_mut(k)) {
        *slot = fixed;
    }
}

/// `DCM2_g_node::angular_freedoms()` (0x591280) for a geometry type: 1 for the bits of 0x40107FA, 2 for the type 25,
/// else 0. O(1).
#[must_use]
pub fn angular_freedoms(kind: i32) -> i32 {
    match u32::try_from(kind) {
        Ok(t) if t <= 26 && (ANGULAR_FREEDOM_TYPES >> t) & 1 != 0 => 1,
        Ok(25) => 2,
        _ => 0,
    }
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::fix_translational_freedom(translations)` (0xac6b40). O(n + m) in the records.
    ///
    /// With fixed neighbours (+80) and `translations` clear, the function returns at once if +376 (`use_t_nodes`,
    /// [`Self::subdiagram_t_nodes`]) is clear. With +376, it returns if a fixed neighbour is of the type 26 or has
    /// global positional freedoms (`global_positional_freedoms`), else it goes on as with no fixed neighbour. Then
    /// it returns if `contains_pp_symmetry` (slot 13) is true, if the record 0 has no node, or with `solving_for_foa`
    /// of the system of the subdiagram (+32). The base `contains_pp_symmetry` (0xaa34b0) gives 0, and slot 104 of a
    /// local subdiagram gives 1.
    ///
    /// With `translations` clear, the loop of the v records (LABEL_15) looks for an e record (slot 4, `an_e_node`)
    /// whose e node (slot 69, `actual_e_node`) is an inequality (slot 160). With such a record, the first member that
    /// is dragged directly (`being_dragged_directly(false)`) and is a concentric geometry (`a_concentric_geometry`) or
    /// a set is the candidate. The last member before it that is concentric with it (`DCM2_g_node::concentric`) gets
    /// the fixed type 2 in its components 0 and 1, else the candidate gets them (LABEL_28). With no such record or no
    /// such member, the first member that is a concentric geometry or a set gets them. A subdiagram with no such member
    /// stays as it is. A set record gets the same two fixed types (LABEL_28 does not test the type).
    ///
    /// Measured with `gdb` in the ineq session 322 (the eighth drag): the subdiagram of the dragged point has two
    /// inequality e records, and the dragged point (not the first point member) loses its two columns, thus n = 7.
    ///
    /// # Panics
    ///
    /// For `translations` (the flags of the linear patterns, task N.3).
    pub fn fix_translational_freedom(&self, s: &mut Subdiagram, translations: bool) {
        // With fixed neighbours and `translations` clear, the function returns, unless the byte +376 (t nodes) is set
        // and no fixed neighbour is of the type 26 or has global positional freedoms: then the steps of a subdiagram
        // with no fixed neighbour follow.
        if !translations && !s.fixed.is_empty() {
            let positions = |r: &NumericG| {
                let kind = self.geometry(r.node).kind.0;
                kind == RELATIVE_TRANSFORM_TYPE || global_positional_freedoms(kind)
            };
            if !self.subdiagram_t_nodes(s) || s.fixed.iter().any(positions) {
                return;
            }
        }
        // `contains_pp_symmetry` (a local subdiagram), no member, and `solving_for_foa` of the system (+32) return.
        if self.subdiagram_solving_for_foa(s) {
            return;
        }
        assert!(
            !translations,
            "fix_translational_freedom (0xac6b40) with translations comes with task N.3"
        );
        if s.local || s.g.is_empty() {
            return;
        }
        let candidate = |g: Id<GNode>| {
            let geometry = self.geometry(g);
            a_concentric_type(geometry.kind.0) || geometry.type_bit & SET_TYPE_BITS != 0
        };
        // LABEL_15: an e record (slot 4, `an_e_node`) whose e node (slot 69, `actual_e_node`) is an inequality (slot
        // 160) selects the search of LABEL_20 for a dragged member first.
        let inequality = s.equations.iter().any(|&e| self.e_nodes[e].class.inequality());
        let dragged = if inequality {
            s.g.iter()
                .position(|r| self.being_dragged_directly(r.node, false) && candidate(r.node))
        } else {
            None
        };
        let found = match dragged {
            // The last member before the dragged member that is concentric with it (`DCM2_g_node::concentric`,
            // 0x48d0f0), else the dragged member.
            Some(i) => Some(
                (0..i)
                    .rev()
                    .find(|&j| self.concentric_classes(s.g[i].node, s.g[j].node))
                    .unwrap_or(i),
            ),
            None => s.g.iter().position(|r| candidate(r.node)),
        };
        let Some(i) = found else {
            return;
        };
        set_fixed(&mut s.g[i], 0, RIGID_MOTION);
        set_fixed(&mut s.g[i], 1, RIGID_MOTION);
    }

    /// `DCM2_subdiagram::fix_rotational_freedom()` (0xab6a70): `false` with `solving_for_foa` of the system of the
    /// subdiagram, else with a null +184 the part 0xab6640. The result is `true` if the rotation is fixed. The callers
    /// ignore it. O(n + m).
    ///
    /// 1. With fixed neighbours and +376 (`use_t_nodes`, [`Self::subdiagram_t_nodes`]) clear, the result is `true`.
    ///    With +376, a fixed neighbour of the type 26 or with global angular freedoms
    ///    (`global_angular_freedoms`), or a second fixed neighbour with global positional freedoms, gives `true`.
    /// 2. Slot 104 of a local subdiagram (`local_subdiagram`, 0x683300) gives 1, thus the result is `true`. Slot 104
    ///    of the other subdiagrams is the base `contains_pp_symmetry` (0xaa34b0), which the code does not call.
    /// 3. With +376 clear, a member of the type 5 reads its ic nodes.
    /// 4. For each v record with a d node for which `DCM2_d_node::angle(true)` (slot 204) is true, slot 279
    ///    (`star_node`) gives null for a d node that is not a star d node (measured in `c8_over_defined_rectangle`).
    ///    Then the star step does not run.
    /// 5. The first member with angular freedoms (slot 83, `angular_freedoms`) that is not of the types 13 and 14 and
    ///    has no active dependees gets the fixed type 2 in its angle component. `g_has_active_dependees` (0xab3420)
    ///    gives `false` for the types other than 4 to 6. The result is `false`, also for a subdiagram with no such
    ///    member.
    ///
    /// # Panics
    ///
    /// For a member of the type 5, for an angle d record of a star, and for a member of the types 4 to 6 with
    /// angular freedoms (task N.3).
    pub fn fix_rotational_freedom(&self, s: &mut Subdiagram) -> bool {
        if self.subdiagram_solving_for_foa(s) {
            return false;
        }
        let t_nodes = self.subdiagram_t_nodes(s);
        if !s.fixed.is_empty() {
            if !t_nodes {
                return true;
            }
            // The byte +376: a fixed neighbour of the type 26 or with global angular freedoms, or a second one with
            // global positional freedoms, fixes the rotation.
            let mut positions = false;
            for r in &s.fixed {
                let kind = self.geometry(r.node).kind.0;
                if kind == RELATIVE_TRANSFORM_TYPE || global_angular_freedoms(kind) {
                    return true;
                }
                if global_positional_freedoms(kind) {
                    if positions {
                        return true;
                    }
                    positions = true;
                }
            }
        }
        if s.local {
            return true;
        }
        if !t_nodes && s.g.iter().any(|r| self.spline_conditions_fix_rotation(r.node)) {
            return true;
        }
        for r in &s.v {
            if let VNode::D(d) = r.node {
                assert!(
                    !ANGLE_TYPES.contains(&self.d_nodes[d].kind.0) || self.star_of_d(d).is_none(),
                    "the star step of fix_rotational_freedom (0xab6640) comes with task N.3"
                );
            }
        }
        let found = s.g.iter().position(|r| {
            let kind = self.geometry(r.node).kind.0;
            angular_freedoms(kind) > 0 && kind != 13 && kind != 14 && !self.g_has_active_dependees(s, r.node)
        });
        if let Some(i) = found {
            let component = self.subdiagram_angle_component(s, s.g[i].node);
            set_fixed(&mut s.g[i], component, RIGID_MOTION);
        }
        false
    }

    /// The ic node loop of `fix_rotational_freedom` (0xab6640, decompiled lines 70 to 95) for a member `g`: `true`
    /// for a spline (type 5) with an interpolation condition (slots 54 and 55 of the node data) that is of the type 2
    /// (`DERIV1`) or 5 (`DERIV1_DIR`) and has the duration 1 or 3 (`always_duration`, 0x620cf0) or an active
    /// variable (`active_variable`, 0x625870). A condition of the port has no variable (+112, +120). O(c) for c
    /// conditions.
    ///
    /// # Panics
    ///
    /// For such a condition of the type 3 (`DERIV2`): the byte +217 comes with task N.3.
    fn spline_conditions_fix_rotation(&self, g: Id<GNode>) -> bool {
        if self.geometry(g).kind.0 != 5 {
            return false;
        }
        self.spline(g).conditions.iter().any(|c| {
            if c.duration & !2 != 1 {
                return false;
            }
            assert!(
                c.kind != 3,
                "the byte +217 of a DERIV2 condition in fix_rotational_freedom (0xab6640) comes with task N.3"
            );
            matches!(c.kind, 2 | 5)
        })
    }

    /// `DCM2_subdiagram::angle_component(g)` (0xab3c80), and `DCM2_numeric_g::angle_component()` (0x74d520) of the
    /// record of `g`: 2 for the types of the mask 0x4080788, 1 for the mask 0x10002, and −1 for the other types
    /// ([`angle_component`]). A type of the mask 0x340070 (the parametrics) gives −1 if its offset base (slot 13 of
    /// the node data) is a member (`contains(base, false, true)`, 0xaafea0) with active dependees
    /// ([`Self::g_has_active_dependees`]), else 2 (0xab3be0). O(n).
    ///
    /// The two functions are the same for a record of `s`: the subdiagram of a `DCM2_numeric_g` (+0) is `s`, and
    /// `contains(base, false, true)` is the member loop of 0xab3be0.
    ///
    /// # Panics
    ///
    /// For an offset curve (the types 18, 20, and 21, which have their own `offset_base`).
    #[must_use]
    pub fn subdiagram_angle_component(&self, s: &Subdiagram, g: Id<GNode>) -> i32 {
        let kind = self.geometry(g).kind;
        let parametric = u32::try_from(kind.0).is_ok_and(|k| k <= 26 && (0x34_0070_u64 >> k) & 1 != 0);
        if !parametric {
            return angle_component(kind);
        }
        let base = self.offset_base(g);
        let set = self.my_set(base);
        let member = s.g.iter().any(|r| r.node == base || Some(r.node) == set);
        if member && self.g_has_active_dependees(s, base) {
            -1
        } else {
            2
        }
    }

    /// `solving_for_foa` of the system of the subdiagram `s` (+32, refer to [`Self::solving_for_foa`]): the partition
    /// of the subdiagram, or the partition of its seed if the maker of the subdiagram gave none. O(1).
    pub(crate) fn subdiagram_solving_for_foa(&self, s: &Subdiagram) -> bool {
        let p = s.partition.unwrap_or_else(|| self.partition_of(s.seed));
        self.solving_for_foa(p)
    }

    /// The step of `process_for_resolve` (0xac7e40, decompiled lines 115 to 147): with +374 clear,
    /// [`Self::fix_translational_freedom`] with `false`, then [`Self::fix_rotational_freedom`]. The block of
    /// `solving_for_foa` reads +184, which is null. O(n + m).
    pub fn fix_rigid_motions_for_resolve(&self, s: &mut Subdiagram) {
        if s.params_374 {
            return;
        }
        self.fix_translational_freedom(s, false);
        let _ = self.fix_rotational_freedom(s);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use crate::numeric::order::tests::points;
    use crate::numeric::subdiagram::tests::free_angle_lines;

    /// The subdiagram of the free points after `init_numerics`.
    fn initialised(at: &[[f64; 2]]) -> (System<crate::system::test_app::TestApp>, Subdiagram) {
        let (s, g) = points(at, &[]);
        let mut sub = Subdiagram::new(g[0], false);
        sub.diagnostic = true;
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        s.init_numerics(&mut sub);
        (s, sub)
    }

    #[test]
    fn set_fixed_writes_only_a_component_of_the_record() {
        let (_, sub) = initialised(&[[10.0, 0.0], [11.0, 0.0]]);
        let mut r = sub.g[0].clone();
        set_fixed(&mut r, 1, 7);
        set_fixed(&mut r, 2, 7);
        set_fixed(&mut r, -1, 7);
        assert_eq!(r.fixed, [0, 7]);
    }

    #[test]
    fn the_angular_freedoms_of_the_types() {
        let freedoms: Vec<i32> = (-1..=27).map(angular_freedoms).collect();
        let mut expected = vec![0; 29];
        for t in [1, 3, 4, 5, 6, 7, 8, 9, 10, 16, 26] {
            expected[t + 1] = 1;
        }
        expected[26] = 2;
        assert_eq!(freedoms, expected);
    }

    /// The measured result of `k2_over_defined_point`: the record 0 (the first concentric member) gets the fixed type
    /// 2 in its two components, and the rotation stays free.
    #[test]
    fn the_first_concentric_member_fixes_the_translation() {
        let (s, mut sub) = initialised(&[[10.0, 0.0], [11.0, 0.0]]);
        s.fix_translational_freedom(&mut sub, false);
        assert_eq!(sub.g[0].fixed, [2, 2]);
        assert_eq!(sub.g[1].fixed, [0, 0]);
        assert!(!s.fix_rotational_freedom(&mut sub));
    }

    /// `process_for_compute(false)` of the subdiagram of the points 6 and 5 gives the values that `gdb` measures in
    /// `k2_over_defined_point`: n = 2, m = 1, +156 = 1, +160 = 0, s = 2, and +256 = 2. The point 6 (record 0) gets
    /// the columns −1 and −2 with the fixed type 2, and the point 5 gets the unknowns 0 and 1.
    #[test]
    fn process_for_compute_with_no_fixed_neighbour() {
        let (mut s, g) = points(&[[11.0, 0.0], [10.0, 0.0]], &[]);
        let mut sub = Subdiagram::new(g[1], false);
        sub.diagnostic = true;
        s.collect_members(&mut sub);
        assert_eq!(sub.g[0].node, g[0]);
        s.estimate_size(&mut sub);
        let main = s.main;
        assert_eq!(
            s.process_for_compute(main, &mut sub, false, false, false),
            (true, false)
        );
        let counts = [sub.n, sub.m, sub.m_156, sub.m_160, sub.side];
        assert_eq!((counts, sub.size_256), ([2, 1, 1, 0, 2], 2.0));
        let records: Vec<(&[i32], &[i32])> = sub.g.iter().map(|r| (&r.columns[..], &r.fixed[..])).collect();
        assert_eq!(records, [(&[-1, -2][..], &[2, 2][..]), (&[0, 1][..], &[0, 0][..])]);
    }

    /// With fixed neighbours, the two steps change nothing, and the rotation is fixed.
    #[test]
    fn fixed_neighbours_fix_the_rigid_motions() {
        let (s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        let before = sub.clone();
        s.fix_translational_freedom(&mut sub, false);
        assert!(s.fix_rotational_freedom(&mut sub));
        assert_eq!(sub, before);
    }

    /// A subdiagram with no concentric member keeps its fixed types.
    #[test]
    fn no_concentric_member_keeps_the_fixed_types() {
        let (mut s, mut sub) = initialised(&[[10.0, 0.0], [11.0, 0.0]]);
        for r in &sub.g {
            s.geometry_mut(r.node).kind = GeometryKind(14);
        }
        let before = sub.clone();
        s.fix_translational_freedom(&mut sub, false);
        assert_eq!(sub, before);
    }

    /// An angle d record that is not a star changes nothing. The first member with angular freedoms (the record 1 as
    /// a line) gets the fixed type 2 in its angle component, as the line 5 of `c8_over_defined_rectangle`. A local
    /// subdiagram changes nothing.
    #[test]
    fn the_first_member_with_angular_freedoms_fixes_the_rotation() {
        let (mut s, mut sub) = initialised(&[[10.0, 0.0], [11.0, 0.0]]);
        let d = sub.v[0].d_node("the test");
        s.d_nodes[d].kind = ConstraintKind::ANGLE;
        assert!(!s.fix_rotational_freedom(&mut sub));
        assert!(sub.g.iter().all(|r| r.fixed == [0, 0]));
        let line = sub.g[1].node;
        s.geometry_mut(line).kind = GeometryKind::LINE;
        sub.g[1].fixed = vec![0; 2];
        let before = sub.clone();
        sub.local = true;
        assert!(s.fix_rotational_freedom(&mut sub));
        sub.local = false;
        assert_eq!(sub, before);
        assert!(!s.fix_rotational_freedom(&mut sub));
        assert_eq!(
            (sub.g[0].fixed.clone(), sub.g[1].fixed.clone()),
            (vec![0, 0], vec![0, 2])
        );
    }

    /// With +374 clear and no fixed neighbour, the step of `process_for_resolve` fixes the translation of the record
    /// 0. With +374 set, nothing changes.
    #[test]
    fn the_resolve_step_needs_the_byte_374_clear() {
        let (s, mut sub) = initialised(&[[10.0, 0.0], [11.0, 0.0]]);
        sub.params_374 = true;
        let before = sub.clone();
        s.fix_rigid_motions_for_resolve(&mut sub);
        assert_eq!(sub, before);
        sub.params_374 = false;
        s.fix_rigid_motions_for_resolve(&mut sub);
        assert_eq!(
            (sub.g[0].fixed.clone(), sub.g[1].fixed.clone()),
            (vec![2, 2], vec![0, 0])
        );
    }

    #[test]
    #[should_panic(expected = "fix_translational_freedom (0xac6b40) with translations comes with task N.3")]
    fn translations_stop() {
        let (s, mut sub) = initialised(&[[10.0, 0.0], [11.0, 0.0]]);
        s.fix_translational_freedom(&mut sub, true);
    }
}
