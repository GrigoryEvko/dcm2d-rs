//! The p nodes in the steps of a solve after the prune. The module has `DCM2_artificially_fixed::fix_p_nodes`
//! (0xb41320) of `do_fix` (0xb43ef0) in `resolve_geometries` (0x64f210).
//!
//! `gdb` measured the callers of the next p node steps in the solve of `e2_p_node_term` (step 23) and of
//! `b3_comsol_spline` (step 19). These steps have no port:
//!
//! - `DCM2_g_node::set_p_node_compute_statuses` (0x8563d0) in `DCM2_g_node::compute` (from `compute_node`). The port
//!   stops for a g node with p nodes in `restore_graph` (the module `compute`).
//! - `set_p_node_solved_status` (0xb476e0) in `set_solved_statuses` (0xb4ca80), with `DCM2_p_node::values_differ`
//!   (0x8534c0) for each p node of the node. The port stops for a partition with p nodes (the module `statuses`).
//! - `DCM2_d_node::find_pnodes` (0x8564b0) and `DCM2_p_node::check_solved_status` (0xb4b560) in
//!   `set_solved_statuses`.
//! - `set_p_node_statuses` (0x62e1e0) in `process_g_node_statuses` and in `process_statuses` (from `tidy_up`), with
//!   `DCM2_g_node::set_p_node_statuses` (0x8561d0) for each node.
//! - `DCM2_p_node_list::output_status` (0x8546e0) in `DCM2_g_node_data::output_status` of `output_all_g_statuses`.
//!
//! `e2_p_node_term` has two calls of `fix_p_nodes` in each solve, both from `do_fix`.

use dcm_frustum::app::Application;

use super::p_node::not_ported;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;

/// The option key 10290: `DCM_OP_NORMAL_ROTATION` gives it the value 1, and `DCM_OP_NORMAL_TRANSLATION` the value 0.
const NORMAL_OPTION: i32 = 10290;

impl<F: Application> System<F> {
    /// `DCM2_artificially_fixed::fix_p_nodes()` (0xb41320) in `do_fix` (0xb43ef0) of the partition `p`. The result is
    /// the result of `do_fix` for the p nodes. O(d) in the d nodes of `system_dimension_list`.
    ///
    /// The function acts only if the option 10290 is 1. Then each TANGENT d node of `system_dimension_list` with a
    /// normal d node (slot 212) and `normal_rotation` gets a fix of the free p node on each of its two bonds:
    /// `DCM2_p_node::fix(2)`, `make_parameter_bond`, the bit 0x4000 of the d node of the parameter bond, the bit 0x20
    /// of the TANGENT, and a push of the p node onto the stack +2080 of the object. The result is then `true`.
    ///
    /// Slot 212 is `DCM2_d_node::my_normal_d_node` (0x287660), which gives null. Only
    /// `DCM2_normal_support_d_node::my_normal_d_node` (0x416e00) overrides it (measured in the relocations), and only
    /// a NORMAL constraint makes such a d node. `gdb` measured two calls in each solve of `e2_p_node_term`, and one in
    /// `b3_comsol_spline`, with no TANGENT d node in `system_dimension_list`.
    ///
    /// # Panics
    ///
    /// For the option 10290 with the value 1, a NORMAL constraint in the partition (the global data count of the
    /// normals), and a TANGENT d node in `system_dimension_list`: the normal d nodes have no port.
    pub fn fix_p_nodes(&self, p: Id<Partition>) -> bool {
        if self.globals.options.get(NORMAL_OPTION) != 1 || self.partitions[p].global_data.normals == 0 {
            return false;
        }
        let list = self.partitions[p].system_dimensions;
        let tangent = nodes_of(&self.d_nodes, &self.d_lists, list)
            .into_iter()
            .any(|d| self.d_nodes[d].kind == ConstraintKind::TANGENT);
        if tangent {
            not_ported(
                "DCM2_artificially_fixed::fix_p_nodes of a TANGENT with the normal rotation",
                0xb4_1320,
            );
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::kinds::ConstraintKind;
    use crate::model::list::move_to_list;
    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    /// Two points 1 and 2 with the distance 10 in the system dimension list of their partition, as a TANGENT.
    fn system() -> (System<TestApp>, crate::model::arena::Id<crate::system::Partition>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        app.dimensions.insert(10, (DType::Distance, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let a = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let b = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(10), a, b).expect("a distance");
        let p = s.partition_of(a);
        let list = s.partitions[p].system_dimensions;
        move_to_list(&mut s.d_nodes, &mut s.d_lists, d, Some(list), None);
        s.d_nodes[d].kind = ConstraintKind::TANGENT;
        (s, p)
    }

    #[test]
    fn fix_p_nodes_does_nothing_without_a_normal() {
        let (mut s, p) = system();
        assert_eq!(s.globals.options.get(super::NORMAL_OPTION), 1, "the preset value");
        assert!(!s.fix_p_nodes(p), "no NORMAL constraint");
        s.partitions[p].global_data.normals = 1;
        let _ = s.globals.options.set_key(super::NORMAL_OPTION, 0, || false);
        assert!(!s.fix_p_nodes(p), "the normal translation");
    }

    #[test]
    #[should_panic(expected = "DCM2_artificially_fixed::fix_p_nodes of a TANGENT with the normal rotation")]
    fn the_normal_rotation_with_a_normal_and_a_tangent_stops_fix_p_nodes() {
        let (mut s, p) = system();
        s.partitions[p].global_data.normals = 1;
        let _ = s.fix_p_nodes(p);
    }
}
