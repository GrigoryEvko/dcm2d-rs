//! `DCM_move_to_set(ds, g, set)` (0x39a8c0): the move of a geometry into a set of the application, or out of its set
//! (task C.1ek).
//!
//! The C++ method (0x3a15d0) writes only the journal lines, and calls the manager (0x690260). A member of a set is
//! in the member list of the set ([`System::my_set`]), and its original set is [`GNode::original_set`] (task C.1ez).

use dcm_frustum::app::Application;

use super::nodes::GNode;
use super::type_classes::GComp;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::list::move_to_list;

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
    /// - With no set: the partition function on the partition P of `g`. If `g` had an original set (+240, its +8)
    ///   and the manager byte +32 is set, P and the partition of each part child go on the repartition stack.
    ///
    /// Then the manager deletes the re-evaluate checker and the dynamic checker, and slot 32 (`moved_to_set`) is the
    /// base function. The C function gives 0 for a null g node, with no other step.
    ///
    /// # Panics
    ///
    /// If the set has a type class: the excitations and `add_to_local_type_classes` of
    /// `define_type_classes_from_set` (0x5fbca0) come with task C.1ez.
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
                let original = self.g_nodes[g].original_set;
                let result = self.partition_move_to_set(p, g, None);
                if original.is_some() && self.partitioned {
                    self.set_requires_partitioning(p);
                    for child in self.g_nodes[g].part_children.clone() {
                        let q = self.partition_of(child);
                        self.set_requires_partitioning(q);
                    }
                }
                result
            }
        };
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        result
    }

    /// `DCM2_idimension_system::move_to_set(g, set)` (0x6410e0) on the partition `p`. O(n) in the nodes of the reset.
    ///
    /// - With no set: the result is 1. If `g` has an original set (`my_original_set`, 0x5e3d20), the partition gets
    ///   `reset(1)` first (slot 9 of the manager is the base `reset_on_move_to_set`), and `g` leaves the set
    ///   ([`Self::g_move_to_set`]).
    /// - With a set: the result is 0 if the type bit of `g` is not in 0xF047F, if the node data of `g` is an offset
    ///   node data (slot 12, the port has none), if `set` is an anisotropically scalable set (slot 117) and the type
    ///   of `g` is more than 1, or if the type bit of `set` is not a bit of a set (0x4000380). The result is 1 with no
    ///   change if `set` is the original set of `g`. Else `reset(1)`, then [`Self::g_move_to_set`] with slot 228 of
    ///   the set (`set_gnode`, the set itself), and the result 1.
    fn partition_move_to_set(&mut self, p: Id<Partition>, g: Id<GNode>, set: Option<Id<GNode>>) -> i32 {
        let Some(s) = set else {
            if self.g_nodes[g].original_set.is_some() {
                self.reset(p, true);
                self.g_move_to_set(g, None);
            }
            return 1;
        };
        let anisotropic = self.g_nodes[s].app_set.as_deref().is_some_and(|d| d.kind.anisotropic());
        if self.geometry(g).type_bit & MOVABLE_TYPES == 0
            || (anisotropic && self.geometry(g).kind.0 > 1)
            || self.geometry(s).type_bit & SET_TYPES == 0
        {
            return 0;
        }
        if self.g_nodes[g].original_set == Some(s) {
            return 1;
        }
        self.reset(p, true);
        self.g_move_to_set(g, Some(s));
        1
    }

    /// `DCM2_g_node::move_to_set(set)` (0x5fc060). O(m) in the application members of the sets.
    ///
    /// - With a set: the node leaves its original set first (`DCM2_g_node_origins::remove_set`, 0x2795e0, which calls
    ///   slot 155 of the old set, `remove_application_g_node`). Then slot 20 (`move_to_list`) puts the node at the
    ///   head of the member list of the set, the origins get the set (`add_set`, 0x2795b0, which calls slot 154,
    ///   `add_application_g_node`), and the node data +24 gets the set. The manager globals byte +31 is 0, thus the
    ///   last step is `define_type_classes_from_set` (0x5fbca0) with the status of the active types tables kept.
    /// - With no set: slot 20 puts the node at the head of the unknown list (+56) of its partition, and the node
    ///   leaves its original set.
    ///
    /// `update_globals` (after a move to a list of a different global data) has no effect in the port: the global
    /// data is the data of the partition.
    ///
    /// # Panics
    ///
    /// If the set has a type class: the excitations and `add_to_local_type_classes` of
    /// `define_type_classes_from_set` come with task C.1ez.
    pub(crate) fn g_move_to_set(&mut self, g: Id<GNode>, set: Option<Id<GNode>>) {
        let Some(s) = set else {
            let p = self.partition_of(g);
            let unknown = self.partitions[p].unknown;
            move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(unknown), None);
            self.leave_original_set(g);
            return;
        };
        self.leave_original_set(g);
        let members = self.set_members_list(s);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(members), None);
        let data = self.app_set_data_mut(s);
        if !data.app_members.contains(&g) {
            data.app_members.push(g);
        }
        self.g_nodes[g].original_set = Some(s);
        // `define_type_classes_from_set` (0x5fbca0): no work if the set has no type class.
        let p = self.partition_of(s);
        let tt = self.active_tt(p);
        let comp = GComp::of_kind(self.geometry(s).kind);
        assert!(
            self.type_classes.type_class_unchecked(s, comp, tt).is_none(),
            "define_type_classes_from_set (0x5fbca0) of a set with a type class comes with task C.1ez"
        );
    }

    /// `DCM2_g_node_origins::remove_set` (0x2795e0) and the write of null into the node data +24: the node leaves the
    /// application members of its original set. O(m).
    fn leave_original_set(&mut self, g: Id<GNode>) {
        if let Some(old) = self.g_nodes[g].original_set.take() {
            self.app_set_data_mut(old).app_members.retain(|&m| m != g);
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::GType;

    use crate::model::list::nodes_of;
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

    #[test]
    fn a_point_goes_into_the_member_list_of_a_set_and_back_to_the_unknown_list() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Set(GType::Set));
        let point = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let set = s.add_g(AppPtr::from_addr(2)).expect("a set");
        assert_eq!(s.move_to_set(point, Some(set)), 1);
        assert_eq!(s.set_members(set), [point]);
        assert_eq!(s.g_nodes[point].original_set, Some(set));
        assert_eq!(s.app_set_data(set).app_members, [point]);
        assert_eq!(s.my_set(point), Some(set));
        assert_eq!(s.partition_of(point), s.main);
        // The same set again changes nothing.
        assert_eq!(s.move_to_set(point, Some(set)), 1);
        assert_eq!(s.app_set_data(set).app_members, [point]);
        assert_eq!(s.move_to_set(point, None), 1);
        assert!(s.set_members(set).is_empty());
        assert!(s.app_set_data(set).app_members.is_empty());
        assert_eq!(s.g_nodes[point].original_set, None);
        let unknown = s.partitions[s.main].unknown;
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, unknown)[0], point);
    }

    /// `DCM_get_g_of_g` of a set (`DCM2_set_g_node::get_g`, 0x288da0) gives the application members in their
    /// sequence, with no d node walk, and the count of all the members.
    #[test]
    fn the_g_nodes_of_a_set_are_its_application_members() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        s.app.shapes.insert(3, Shape::Set(GType::Set));
        let p1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let p2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let set = s.add_g(AppPtr::from_addr(3)).expect("a set");
        assert_eq!(s.move_to_set(p2, Some(set)), 1);
        assert_eq!(s.move_to_set(p1, Some(set)), 1);
        let walk = s.get_g_of_g(set, 1);
        assert_eq!(walk.count, 2);
        assert_eq!(walk.written.len(), 1, "the original writes the first n entries");
        assert_eq!(walk.written[0].2, AppPtr::from_addr(2));
    }
}
