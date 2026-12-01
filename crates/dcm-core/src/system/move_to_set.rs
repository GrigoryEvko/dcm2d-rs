//! `DCM_move_to_set(ds, g, set)` (0x39a8c0): the move of a geometry into a set of the application, or out of its set
//! (task C.1ek).
//!
//! The C++ method (0x3a15d0) writes only the journal lines, and calls the manager (0x690260). The port makes no
//! member of a set (refer to [`System::my_set`]): each g node has no original set, and the move into a set stops by
//! name.

use dcm_frustum::app::Application;

use super::nodes::GNode;
use super::{Partition, System};
use crate::model::arena::Id;

/// The type bits of a geometry that can go into a set (the test `& 0xF047F` of 0x6410e0): the types 0 thru 6 (the
/// curves), 12, and 18 thru 21.
pub(crate) const MOVABLE_TYPES: u32 = 0xf_047f;
/// The type bits of a set geometry (`DCM_SCALABLE_SET`, `DCM_UNI_SCALABLE_SET`, `DCM_BI_SCALABLE_SET`, and `DCM_SET`).
const SET_TYPES: u32 = 0x400_0380;

impl<F: Application> System<F> {
    /// `DCM2_idim_sys_manager::move_to_set(g, set)` (0x690260). The result is 1 for a move, else 0. O(n) in the nodes
    /// of the merges.
    ///
    /// Slot 8 of the manager (`allowed_to_move_to_set`) is the base function: the move goes on.
    ///
    /// - With a set: `merge` (0x6a6ed0) puts the partitions of `g` and of `set` together, then the partition of `g`
    ///   and of each part child of `g` (`DCM2_g_node::part_child`), in their sequence. Then the partition function
    ///   on the result P (refer to the private function `partition_move_to_set`). A result 0 puts P on the
    ///   repartition stack (`set_requires_partitioning`).
    /// - With no set: the partition function on the partition of `g`. The original set of `g` (+240, its +8) is null
    ///   in the port, thus no partition goes on the repartition stack.
    ///
    /// Then the manager deletes the re-evaluate checker and the dynamic checker, and slot 32 (`moved_to_set`) is the
    /// base function. The C function gives 0 for a null g node, with no other step.
    ///
    /// # Panics
    ///
    /// For a set geometry `set` that accepts `g`: the move of a member into a set comes with task B.5.
    pub fn move_to_set(&mut self, g: Id<GNode>, set: Option<Id<GNode>>) -> i32 {
        let result = match set {
            Some(s) => {
                let mut p = self.merge(self.partition_of(g), self.partition_of(s));
                for child in self.g_nodes[g].part_children.clone() {
                    let q = self.partition_of(child);
                    p = self.merge(self.partition_of(g), q);
                }
                let result = self.partition_move_to_set(p, g, Some(s));
                if result == 0 {
                    self.set_requires_partitioning(p);
                }
                result
            }
            None => {
                let p = self.partition_of(g);
                self.partition_move_to_set(p, g, None)
            }
        };
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        result
    }

    /// `DCM2_idimension_system::move_to_set(g, set)` (0x6410e0) on the partition `p`. O(1).
    ///
    /// - With no set: the result is 1. If `g` has an original set (`my_original_set`, 0x5e3d20), the partition gets
    ///   `reset(1)` first and `g` leaves the set: the port makes no member of a set.
    /// - With a set: the result is 0 if the type bit of `g` is not in 0xF047F, if the node data of `g` is an offset
    ///   node data (slot 12, the port has none), if `set` is an anisotropically scalable set (slot 117) and the type
    ///   of `g` is more than 1, or if the type bit of `set` is not a bit of a set (0x4000380). Else the move: refer to
    ///   the panic.
    ///
    /// # Panics
    ///
    /// For a set geometry `set` that accepts `g` (`DCM2_g_node::move_to_set`, 0x5fc060, task B.5).
    fn partition_move_to_set(&mut self, p: Id<Partition>, g: Id<GNode>, set: Option<Id<GNode>>) -> i32 {
        let _ = p;
        let Some(s) = set else {
            return 1;
        };
        if self.geometry(g).type_bit & MOVABLE_TYPES == 0 {
            return 0;
        }
        // Slot 117 of a node that is not a set (`any_kind_of_anisotropically_scalable_set`, 0x263c40) gives false.
        if self.geometry(s).type_bit & SET_TYPES == 0 {
            return 0;
        }
        panic!(
            "the move of a geometry into a set (DCM2_idimension_system::move_to_set, 0x6410e0, and \
             DCM2_g_node::move_to_set, 0x5fc060) comes with task B.5"
        )
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    #[test]
    fn a_move_into_a_geometry_that_is_not_a_set_gives_0_and_a_move_out_gives_1() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a line");
        s.app.take_log();
        assert_eq!(s.move_to_set(g1, Some(g2)), 0);
        assert_eq!(s.move_to_set(g1, None), 1);
        assert!(s.app.take_log().is_empty(), "no callback");
    }
}
