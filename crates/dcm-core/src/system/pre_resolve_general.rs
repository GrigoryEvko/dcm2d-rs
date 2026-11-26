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
    /// 3. The flag A, then for the level 3 `prune_pre_resolve_case_2` (0x860d70).
    ///
    /// # Panics
    ///
    /// At the step 3: `prune_pre_resolve_case_2` (0x860d70) and the steps after it come with task B.4.
    pub(crate) fn pre_resolve_general_body(&mut self, p: Id<Partition>, level: i32) {
        let _ = self.prune_identity(p);
        let _ = self.prune_equivalent(p, false);
        let unknown = self.partitions[p].unknown;
        self.prune_pre_pre_resolve_case_1(unknown);
        panic!(
            "prune_pre_resolve_case_2 (0x860d70) and the steps after it in DCM2_pre_resolve_general (0x861a20, the \
             level {level}) come with task B.4"
        );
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
    /// star.
    fn system() -> System<TestApp> {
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
        s
    }

    #[test]
    fn the_case_1_does_not_change_the_points_of_an_equal_relative_transform_star() {
        let s = system();
        let unknown = s.partitions[s.main].unknown;
        s.prune_pre_pre_resolve_case_1(unknown);
    }

    #[test]
    #[should_panic(expected = "prune_pre_resolve_case_2 (0x860d70)")]
    fn the_body_stops_at_the_case_2() {
        let mut s = system();
        let main = s.main;
        s.pre_resolve_general_body(main, 3);
    }
}
