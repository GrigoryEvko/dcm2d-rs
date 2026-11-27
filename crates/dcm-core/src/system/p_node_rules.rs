//! The p node rules of `DCM2_idimension_system::prune_overconstrained` (0x644410). The decompiled lines of the calls:
//!
//! | Line | Function | Port |
//! |---|---|---|
//! | 396 | `DCM2_equal_para_imply` (0x469780): the constructor keeps the unknown list and the system dimension list | no state |
//! | 1003 | `DCM2_equal_para_imply::imply` (0x46a320) | [`System::equal_para_imply`] |
//! | 1477, 2106 | `DCM2_add_offset_equal_parameters` (0x46b680) | [`System::add_offset_equal_parameters`] |
//! | 1915 | `DCM2_prune_part_symmetries` (0xa9b8d0), which calls `prune_fixed_p_node_symmetries` (0xa90120) | a stop |
//! | 2095 | `DCM2_equal_para_imply::prune_redundant_equal_d_nodes` (0x469840) | not read |
//! | 2110 | `mark_effectively_fixed_p_nodes` (0x855c00) | not ported |
//! | 2115 | `DCM2_process_equal_parameters` (0x46c5d0) | not read |
//! | 2168 | `DCM2_process_equal_para_fixed_norm` (0x46c510) | not read |
//!
//! `gdb` measured each call of the table in the solve of `e2_p_node_term` (step 23), in the sequence of the table.
//! The calls after the line 1915 need the p node symmetries first, thus the port stops at the line 1915 for a
//! partition with p nodes (`stop_at_p_node_symmetries`).
//!
//! The reads of `mark_effectively_fixed_p_nodes` for the next task: each g node of the unknown list with
//! `an_alias_parametric` (0x591380) gets `mark_effectively_fixed_p_nodes_case_1` (0x8550a0) and `case_2`
//! (0x8555d0). The two cases first collect the active COINCIDENT (6) and TANGENT (7) bonds with `store_all_active`.
//! Case 1 returns for a node that is not fixed (+140 of its offset base) and for no TANGENT or no COINCIDENT bond.
//! Case 2 returns for no COINCIDENT or no TANGENT bond.

use dcm_frustum::app::Application;

use super::p_node::not_ported;
use super::{Partition, System};
use crate::model::arena::Id;

impl<F: Application> System<F> {
    /// `DCM2_equal_para_imply::imply(global_data)` (0x46a320) of the partition `p` (decompiled line 1003 of
    /// `prune_overconstrained`): the result is `false` with no other step if the global data count +68 (the
    /// EQUAL_PARAMETER d nodes) is 0. O(1).
    ///
    /// # Panics
    ///
    /// If the count +68 is not 0: the walk of the internal equal parameter values of the system dimension list has no
    /// port.
    pub fn equal_para_imply(&self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.equal_parameters != 0 {
            not_ported(
                "DCM2_equal_para_imply::imply of a partition with EQUAL_PARAMETER d nodes",
                0x46_a320,
            );
        }
        false
    }

    /// `DCM2_add_offset_equal_parameters(unknown_list, system_dimension_list, global_data)` (0x46b680) of the
    /// partition `p` (decompiled lines 1477 and 2106 of `prune_overconstrained`): the result is `false` with no other
    /// step if the global data count +36 (the offset curves) is 0. O(1).
    ///
    /// # Panics
    ///
    /// If the count +36 is not 0: `add_offset_equal_para_case_1` and `add_offset_equal_para_case_2` have no port.
    pub fn add_offset_equal_parameters(&self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.offsets != 0 {
            not_ported(
                "DCM2_add_offset_equal_parameters of a partition with offset curves",
                0x46_b680,
            );
        }
        false
    }

    /// Stop at `DCM2_prune_part_symmetries` (0xa9b8d0, decompiled line 1915 of `prune_overconstrained`) for a
    /// partition with p nodes. `gdb` measured its call of `prune_fixed_p_node_symmetries` (0xa90120) in
    /// `e2_p_node_term`. That function returns 0 only if the global data counts +16, +20, and +28 (the ellipses, the
    /// parametric curves, and the splines) are all 0, and a p node is only on such a curve. O(q) in the p nodes.
    ///
    /// # Panics
    ///
    /// If a p node is in the partition `p`.
    #[track_caller]
    pub(crate) fn stop_at_p_node_symmetries(&self, p: Id<Partition>) {
        self.stop_at_p_nodes_in(
            p,
            "prune_fixed_p_node_symmetries in DCM2_prune_part_symmetries (0xa9b8d0)",
            0xa9_0120,
        );
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    /// A fixed ellipse 1 with the point 2 on it (the coincident 10) and the p node 20 of the coincident.
    fn system() -> (System<TestApp>, crate::model::arena::Id<crate::system::Partition>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
        app.shapes.insert(2, Shape::Point([2.9, 0.6]));
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        app.help_parameters.borrow_mut().insert((10, 1), 0.2);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let ellipse = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        let point = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(10), point, ellipse).expect("a coincident");
        let _ = s.parameter_node(AppPtr::from_addr(20), ellipse, d).expect("a p node");
        let p = s.partition_of(ellipse);
        (s, p)
    }

    #[test]
    fn the_rules_with_a_count_of_0_give_false() {
        let (s, p) = system();
        assert!(!s.equal_para_imply(p));
        assert!(!s.add_offset_equal_parameters(p));
    }

    #[test]
    #[should_panic(expected = "DCM2_equal_para_imply::imply of a partition with EQUAL_PARAMETER d nodes")]
    fn an_equal_parameter_count_stops_the_imply() {
        let (mut s, p) = system();
        s.partitions[p].global_data.equal_parameters = 1;
        let _ = s.equal_para_imply(p);
    }

    #[test]
    #[should_panic(expected = "DCM2_add_offset_equal_parameters of a partition with offset curves")]
    fn an_offset_count_stops_the_offset_rule() {
        let (mut s, p) = system();
        s.partitions[p].global_data.offsets = 1;
        let _ = s.add_offset_equal_parameters(p);
    }

    #[test]
    #[should_panic(expected = "prune_fixed_p_node_symmetries in DCM2_prune_part_symmetries")]
    fn a_partition_with_a_p_node_stops_at_the_symmetries() {
        let (s, p) = system();
        s.stop_at_p_node_symmetries(p);
    }
}
