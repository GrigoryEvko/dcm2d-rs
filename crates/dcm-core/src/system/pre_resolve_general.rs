//! The body of `DCM2_pre_resolve_general(sys)` (0x861a20, task B.4, part v).
//!
//! The function pre-resolves the stars of the SYMMETRIC, PATTERNED, and EQUAL_RELATIVE_TRANSFORM d nodes before the
//! plan. The entry test is in `System::pre_resolve` (`plan.rs`). The port does the steps of the measured path, and
//! each step that it does not have stops with a panic that names the original address.
//!
//! # The measured path (`gdb` in `p4_relative_transform`)
//!
//! Only the first call of the first solve runs the body. Each other call (after the solve, in the second solve, and in
//! `DCM_constraint_balance`) returns at the entry test, after the read of option 10280. The body makes no abort test:
//! the abort count is 14 at the entry and 14 at `prune_overconstrained`.
//!
//! The call sites that the first call hit, in their sequence (the address of the call instruction):
//!
//! 1. 0x861a6c and 0x861a78: option 10280 and `conv_pre_resolving_level` (the level 3).
//! 2. 0x861ab6 `prune_identity`, 0x861ad3 `prune_equivalent(unknown, &c1, &c2, false)`, 0x861adc
//!    `prune_pre_pre_resolve_case_1(unknown)`.
//! 3. 0x861b10 `DCM2_auto_reset_flag` (A, on the flag controller of the d nodes: global data +256, then +140), 0x861b28
//!    `prune_pre_resolve_case_2(system_dimension_list, A)` (the level 3).
//! 4. 0x861e49 the flag B, 0x861e8e and 0x861e9a option 10280. Then the loop on `system_dimension_list` (+144): 9 calls
//!    of `prg_pre_res_support` (0x861ef0). For 6 of them: slot 135 (`pattern_node`, 0x861f13), slot 152
//!    (`relative_transform_node`, 0x861f25), `stack_all_identicals` (0x861f6f), `store_all_active(6)` (0x864335),
//!    and `notify_flagged_node` (0x862042).
//! 5. 0x862125 the flag C on the head of `unknown_list`. Then 6 times: slot 28 (0x862161), option 10280 (0x862187,
//!    0x862193), and `prg_g_node_suitable_pre_resolve` (0x8621b5). Then `notify_flagged_node` (0x86221d).
//! 6. 0x862291 `reserve_ints`. Then 10 times: `DCM2_shared_h_node_stack` (0x8622c9), `prg_propagate_keep`
//!    (0x8622dd), and its destructor (0x8622e5). Then `reset_int` (0x862340) and `release_ints` (0x86234c).
//! 7. 0x86236b and 0x862386: two flags on g nodes. 0x862419 `DCM2_s_node::status`, slot 28 (0x862468), option 10280
//!    (0x86249c, 0x8624a8), `store_all_active` with three types (0x86252e), slot 279 (`star_node`, 0x862994), and
//!    `prg_prune_type` (0x8629b1).
//! 8. 0x86463c thru 0x8646f3: a `DCM2_bond_data`, slot 326 (0x864653, `load_into_bond`), a `DCM2_geometry_solver`,
//!    `s_index(false)`, `DCM2_s_index_data::resolvable`, `prg_pre_resolvable_d_node`, and the destructors.
//! 9. 0x862f05 the flag D, 0x862fb9 `DCM2_do_pre_resolve(g, b)`, 0x862fd2 slot 185 of a star d node
//!    (`pre_resolve_and_passify`, 0x861720), and 2 calls of `prg_pre_res_support` (0x86301c).
//! 10. 0x861b87 the destructor of a flag. Then slot 28 (0x8632bc), option 10280 (0x8632e6, 0x8632f2), and
//!     `prg_g_node_suitable_pre_resolve` (0x86330a).
//! 11. 0x861cfb and 0x861d04: `reset_equivalence_classes` two times, then the destructors of the flags (0x861d10 thru
//!     0x861d74).
//!
//! The module text of `relative_transform.rs` gives the other functions of the measured path: two
//! `DCM2_do_pre_resolve(g)` (from 0x862fbe and 0x861756) and three `DCM2_do_pre_resolve(d)` (from
//! `pre_resolve_and_passify`).

use dcm_frustum::app::Application;

use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

/// The type of a bond of a pattern star that `prune_pre_pre_resolve_case_1` (0x861220) looks for.
const PATTERN_STAR_BOND: ConstraintKind = ConstraintKind(42);

impl<F: Application> System<F> {
    /// The body of `DCM2_pre_resolve_general` (0x861a20) after its entry test, with the converted `level` (option
    /// 10280). O(n) in the nodes of the partition for the steps that the port has.
    ///
    /// 1. `prune_identity` and `prune_equivalent(unknown_list, &c1, &c2, false)`. The function ignores c1 and c2.
    /// 2. `prune_pre_pre_resolve_case_1(unknown_list)`: refer to [`Self::prune_pre_pre_resolve_case_1`].
    /// 3. The flag A, then for the level 3 `prune_pre_resolve_case_2`: refer to [`Self::prune_pre_resolve_case_2`].
    /// 4. The flag B and the loop of the measured step 4 of the module text.
    ///
    /// # Panics
    ///
    /// At the step 4: the loop of the flag B (0x861e49) and the steps after it come with task B.4. For a level that
    /// is not 1 to 3: the branch at 0x861a83 comes with task B.4.
    pub(crate) fn pre_resolve_general_body(&mut self, p: Id<Partition>, level: i32) {
        assert!(
            (1..=3).contains(&level),
            "the branch of DCM2_pre_resolve_general (0x861a83) for the level {level} comes with task B.4"
        );
        let _ = self.prune_identity(p);
        let _ = self.prune_equivalent(p, false);
        let unknown = self.partitions[p].unknown;
        self.prune_pre_pre_resolve_case_1(unknown);
        if level == 3 {
            self.prune_pre_resolve_case_2(p, level);
        }
        panic!(
            "the loop of the flag B (0x861e49) and the steps after it in DCM2_pre_resolve_general (0x861a20, the level \
             {level}) come with task B.4"
        );
    }

    /// `prg_pre_res_support(d)` (0x85faf0): `true` for the star d nodes that the pre-resolve uses. With the converted
    /// level 1 to 3 (option 10280), the types 40, 42, and 64. Else only the type 64. O(1).
    #[must_use]
    pub fn prg_pre_res_support(&self, d: Id<super::nodes::DNode>, level: i32) -> bool {
        let kind = self.d_nodes[d].kind.0;
        if (1..=3).contains(&level) {
            kind == 64 || kind & !2 == 40
        } else {
            kind == 64
        }
    }

    /// `prune_pre_resolve_case_2(system_dimension_list, A)` (0x860d70): the duplicate stars. O(d·b) in the d nodes and
    /// the bonds.
    ///
    /// For each d node of `system_dimension_list` (+144) with [`Self::prg_pre_res_support`], a star with no flag A, and
    /// a bond that is not passive: G is the g node of the first bond and P its star partner. The types of G must be 2 or
    /// less (3 or less at the level 3). Two nodes with the same identity class (+144, more than 0) go to the next d
    /// node. Of G and P, the node with the smaller number of bonds (P if they are equal) is N. A circle or an ellipse N
    /// needs an equal radius to the other node M (`constrained_directly_to`). Then `store_all_active(N, 40, 42, 64)`
    /// gives the star bonds of N. A bond of a different d node, with a star that has no flag A, and with a star partner
    /// Q that is not M and has the identity class of M (more than 0), is a candidate. If its star has the same third
    /// node, and if `prg_multiplier` gives the same value for the two d nodes, its star gets the flag A.
    ///
    /// The port stops at each candidate: thus no star gets the flag A, and the loop makes no change.
    ///
    /// # Panics
    ///
    /// For a circle or an ellipse N, and for a candidate (the third node and `prg_multiplier`, task B.4).
    pub fn prune_pre_resolve_case_2(&self, p: Id<Partition>, level: i32) {
        let list = self.partitions[p].system_dimensions;
        let max_kind = if level == 3 { 3 } else { 2 };
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            if !self.prg_pre_res_support(d, level) {
                continue;
            }
            let [h1, h2] = self.d_nodes[d].bonds;
            if self.bonds[h1].passive && self.bonds[h2].passive {
                continue;
            }
            let g = self.bonds[h1].g_node;
            if self.geometry(g).kind.0 > max_kind {
                continue;
            }
            let star = self
                .star_of_d(d)
                .expect("a supported d node of the pre-resolve is a star d node");
            let partner = self
                .star_partner_of(star, g)
                .expect("an end of a star has a star partner (DCM2_h_node::star_partner)");
            let class = self.g_nodes[partner].identity_class;
            if class > 0 && self.g_nodes[g].identity_class == class {
                continue;
            }
            let count = |x| nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[x].bonds).len();
            let (n, m) = if count(partner) <= count(g) {
                (partner, g)
            } else {
                (g, partner)
            };
            assert!(
                !matches!(self.geometry(n).kind.0, 2 | 3 | 12),
                "constrained_directly_to of a circle or an ellipse in prune_pre_resolve_case_2 (0x860d70) comes with \
                 task B.4"
            );
            let class = self.g_nodes[m].identity_class;
            let other = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[n].bonds)
                .into_iter()
                .any(|h| {
                    let x = self.bonds[h].d_node;
                    if x == d || self.bonds[h].passive || !matches!(self.d_nodes[x].kind.0, 40 | 42 | 64) {
                        return false;
                    }
                    let Some(other_star) = self.star_of_d(x) else {
                        return false;
                    };
                    let other_partner = self.star_partner_of(other_star, n);
                    other_partner.is_some_and(|q| {
                        let c = self.g_nodes[q].identity_class;
                        c > 0 && c == class && q != m
                    })
                });
            assert!(
                !other,
                "the duplicate stars of prune_pre_resolve_case_2 (0x860d70) come with task B.4"
            );
        }
    }

    /// `prune_pre_pre_resolve_case_1(list)` (0x861220). O(n·b) in the nodes and their bonds.
    ///
    /// The function acts only on a point (the type 0) with exactly one bond of the type 42 (a pattern star) to a
    /// circular pattern (17), and with a partner that has two or more bonds of the type 42 to the same pattern node.
    /// Then it calls `DCM2_d_node_util::pattern_multiplier` (0x418280) and reads the COINCIDENT (6) bonds. A point
    /// with no bond of the type 42 does not change.
    ///
    /// # Panics
    ///
    /// If a point of the list has a bond of the type 42: that path comes with task B.4.
    pub fn prune_pre_pre_resolve_case_1(&self, list: Id<crate::model::list::NodeList<super::nodes::GNode>>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if self.geometry(g).kind != GeometryKind::POINT {
                continue;
            }
            let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds);
            let pattern = bonds
                .iter()
                .any(|&h| self.d_nodes[self.bonds[h].d_node].kind == PATTERN_STAR_BOND);
            assert!(
                !pattern,
                "prune_pre_pre_resolve_case_1 (0x861220) of a point with a bond of a pattern star comes with task B.4"
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the points 1 and 2, the relative transform 10, the EQUAL_RELATIVE_TRANSFORM d node 20, and its
    /// star. The result is the system and the nodes g1, g2, and the relative transform node.
    fn system() -> (
        System<TestApp>,
        [crate::model::arena::Id<crate::system::nodes::GNode>; 3],
    ) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([1.0, 2.0]));
        s.app
            .relative_transforms
            .insert(10, [[1.0, 0.0, 0.5], [0.0, 1.0, 1.5], [0.0, 0.0, 1.0]]);
        s.app.dimensions.insert(20, (DType::EqualRelativeTransform, 0.0));
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let node = s.add_relative_transform(AppPtr::from_addr(10)).expect("a node");
        let d = s.add_d3(AppPtr::from_addr(20), g1, g2, node).expect("a d node");
        s.activate(d);
        (s, [g1, g2, node])
    }

    #[test]
    fn the_case_1_does_not_change_the_points_of_an_equal_relative_transform_star() {
        let (s, _) = system();
        let unknown = s.partitions[s.main].unknown;
        s.prune_pre_pre_resolve_case_1(unknown);
    }

    #[test]
    fn the_support_is_the_type_64_and_at_the_levels_1_to_3_also_the_types_40_and_42() {
        let (s, _) = system();
        let list = s.partitions[s.main].system_dimensions;
        let ds = crate::model::list::nodes_of(&s.d_nodes, &s.d_lists, list);
        let kinds = |level| -> Vec<i32> {
            ds.iter()
                .filter(|&&d| s.prg_pre_res_support(d, level))
                .map(|&d| s.d_nodes[d].kind.0)
                .collect()
        };
        assert_eq!(kinds(3), [64, 64]);
        assert_eq!(kinds(0), [64, 64]);
    }

    #[test]
    #[should_panic(expected = "the duplicate stars of prune_pre_resolve_case_2 (0x860d70)")]
    fn the_case_2_passes_the_stars_of_one_pair_and_stops_at_a_star_to_an_equivalent_point() {
        let (mut s, [g1, g2, node]) = system();
        s.app.dimensions.insert(21, (DType::EqualRelativeTransform, 0.0));
        let d = s
            .add_d3(AppPtr::from_addr(21), g1, g2, node)
            .expect("a second d node on the same pair");
        s.activate(d);
        s.prune_pre_resolve_case_2(s.main, 3);
        s.app.shapes.insert(3, Shape::Point([3.0, 0.0]));
        let g3 = s.add_g(AppPtr::from_addr(3)).expect("a point");
        for (a, (x, y)) in [(22, (g1, g3)), (23, (g2, g3))] {
            s.app.dimensions.insert(a, (DType::EqualRelativeTransform, 0.0));
            let d = s.add_d3(AppPtr::from_addr(a), x, y, node).expect("a d node");
            s.activate(d);
        }
        s.g_nodes[g1].identity_class = 5;
        s.g_nodes[g3].identity_class = 5;
        s.prune_pre_resolve_case_2(s.main, 3);
    }

    #[test]
    #[should_panic(expected = "the loop of the flag B (0x861e49)")]
    fn the_body_stops_at_the_loop_of_the_flag_b() {
        let (mut s, _) = system();
        let main = s.main;
        s.pre_resolve_general_body(main, 3);
    }

    #[test]
    #[should_panic(expected = "the branch of DCM2_pre_resolve_general (0x861a83) for the level 0")]
    fn the_body_stops_for_the_level_0() {
        let (mut s, _) = system();
        let main = s.main;
        s.pre_resolve_general_body(main, 0);
    }
}
