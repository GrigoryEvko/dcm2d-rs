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
use super::subdiagram::{NumericG, Subdiagram};
use crate::system::System;
use crate::system::nodes::VNode;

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
    /// With fixed neighbours (+80) and `translations` clear, the function returns at once, because +376
    /// (`use_t_nodes`) is clear in the port. Else it returns if `contains_pp_symmetry` (slot 13) is true, if the
    /// record 0 has no node, or with `solving_for_foa`. The base `contains_pp_symmetry` (0xaa34b0) gives 0, and the port
    /// has no first-order analysis.
    ///
    /// With `translations` clear, the loop of the v records (LABEL_15) looks for an e node (slot 4) that is dragged.
    /// No v record of the port is an e node. Thus the first member that is a concentric geometry
    /// (`a_concentric_geometry`) or a set gets the fixed type 2 in its components 0 and 1 (LABEL_28). A subdiagram with
    /// no such member stays as it is.
    ///
    /// # Panics
    ///
    /// For `translations` (the flags of the linear patterns, task N.3), and for a set member.
    pub fn fix_translational_freedom(&self, s: &mut Subdiagram, translations: bool) {
        assert!(
            !translations,
            "fix_translational_freedom (0xac6b40) with translations comes with task N.3"
        );
        if !s.fixed.is_empty() || s.g.is_empty() {
            return;
        }
        let found = s.g.iter().position(|r| {
            let geometry = self.geometry(r.node);
            a_concentric_type(geometry.kind.0) || geometry.type_bit & SET_TYPE_BITS != 0
        });
        let Some(i) = found else {
            return;
        };
        assert!(
            self.geometry(s.g[i].node).type_bit & SET_TYPE_BITS == 0,
            "a set member in fix_translational_freedom (0xac6b40) comes with task N.3"
        );
        set_fixed(&mut s.g[i], 0, RIGID_MOTION);
        set_fixed(&mut s.g[i], 1, RIGID_MOTION);
    }

    /// `DCM2_subdiagram::fix_rotational_freedom()` (0xab6a70): with no first-order analysis and a null +184, the part
    /// 0xab6640. The result is `true` if the rotation is fixed. `process_for_compute` ignores it. O(n + m).
    ///
    /// 1. With fixed neighbours and +376 (`use_t_nodes`) clear, the result is `true`.
    /// 2. `contains_pp_symmetry` (slot 13) is the base (0xaa34b0), which gives 0.
    /// 3. With +376 clear, a member of the type 5 reads its ic nodes.
    /// 4. Each v record with a d node for which `DCM2_d_node::angle(true)` (slot 204) is true reads slot 279.
    /// 5. The first member with angular freedoms (slot 83, `angular_freedoms`) that is not of the types 13 and 14 and
    ///    has no active dependees gets the fixed type 2 in its angle component. The result is then `false`. A
    ///    subdiagram with no such member gives `false` and stays as it is.
    ///
    /// # Panics
    ///
    /// For a member of the type 5, for an angle d record, and for a member with angular freedoms (task N.3).
    pub fn fix_rotational_freedom(&self, s: &Subdiagram) -> bool {
        if !s.fixed.is_empty() {
            return true;
        }
        assert!(
            s.g.iter().all(|r| self.geometry(r.node).kind.0 != 5),
            "the ic nodes of a member of the type 5 in fix_rotational_freedom (0xab6640) come with task N.3"
        );
        for r in &s.v {
            if let VNode::D(d) = r.node {
                assert!(
                    !ANGLE_TYPES.contains(&self.d_nodes[d].kind.0),
                    "an angle d record in fix_rotational_freedom (0xab6640) comes with task N.3"
                );
            }
        }
        assert!(
            s.g.iter().all(|r| angular_freedoms(self.geometry(r.node).kind.0) <= 0),
            "the angle component of a member in fix_rotational_freedom (0xab6640) comes with task N.3"
        );
        false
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
        assert!(!s.fix_rotational_freedom(&sub));
    }

    /// `process_for_compute(false)` of the subdiagram of the points 6 and 5 gives the values that `gdb` measures in
    /// `k2_over_defined_point`: n = 2, m = 1, +156 = 1, +160 = 0, s = 2, and +256 = 2. The point 6 (record 0) gets
    /// the columns −1 and −2 with the fixed type 2, and the point 5 gets the unknowns 0 and 1.
    #[test]
    fn process_for_compute_with_no_fixed_neighbour() {
        let (s, g) = points(&[[11.0, 0.0], [10.0, 0.0]], &[]);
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
        assert_eq!(sub, before);
        assert!(s.fix_rotational_freedom(&sub));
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

    #[test]
    #[should_panic(expected = "an angle d record in fix_rotational_freedom (0xab6640) comes with task N.3")]
    fn an_angle_record_stops_the_rotation() {
        let (mut s, sub) = initialised(&[[10.0, 0.0], [11.0, 0.0]]);
        let d = sub.v[0].d_node("the test");
        s.d_nodes[d].kind = ConstraintKind::ANGLE;
        let _ = s.fix_rotational_freedom(&sub);
    }

    #[test]
    #[should_panic(expected = "the angle component of a member in fix_rotational_freedom (0xab6640)")]
    fn a_line_member_stops_the_rotation() {
        let (mut s, sub) = initialised(&[[10.0, 0.0], [11.0, 0.0]]);
        s.geometry_mut(sub.g[1].node).kind = GeometryKind::LINE;
        let _ = s.fix_rotational_freedom(&sub);
    }

    #[test]
    #[should_panic(expected = "fix_translational_freedom (0xac6b40) with translations comes with task N.3")]
    fn translations_stop() {
        let (s, mut sub) = initialised(&[[10.0, 0.0], [11.0, 0.0]]);
        s.fix_translational_freedom(&mut sub, true);
    }
}
