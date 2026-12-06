//! The e node list (+184) of a partition in the partition functions: the partition of a new variable or equation
//! (`next_idim_sys`, 0x6ac520), the partition of an e node (slot 28), and the moves of the e nodes in `move_nodes`
//! (0x63c0d0), `safe_delete` (0x68b700), and `move_partitioned` (`DCM2_e_node_list::move_partitioned`, 0x72f570).

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::list::{NodeList, move_to_list, move_to_tail, nodes_of};
use crate::system::e_node::ENode;
use crate::system::{Partition, System};

impl<F: Application> System<F> {
    /// `DCM2_idim_sys_manager::next_idim_sys()` (0x6ac520): the partition of a new free variable (`add_v`, 0x68f6c0)
    /// and of a new equation (`add_e`, 0x68f8c0). O(1) amortized.
    ///
    /// Without the manager byte +32 ([`Self::partitioned`]), the result is main. Else the result is a new partition
    /// (constructor 0x63ed40) at the position of main in the manager list, as [`Self::new_partition`] does. The
    /// constructor writes the state 1 into its g2 globals, then `set_apply_transforms(0)` (the argument is `xor esi,
    /// esi` at 0x6ac571) writes the state 0. Measured with `gdb` in the ineq session 4180: `DCM_value` of the variable
    /// of the new partition then reads the state 0.
    pub(crate) fn next_idim_sys(&mut self) -> Id<Partition> {
        if !self.partitioned {
            return self.main;
        }
        let p = self.new_partition();
        self.set_partition_apply_state(p, crate::model::view::ApplyState(0));
        p
    }

    /// Return the system e node list of a partition (+200), and make it at the first use. O(1).
    pub(crate) fn system_equation_list(&mut self, p: Id<Partition>) -> Id<NodeList<ENode>> {
        if let Some(list) = self.partitions[p].system_equations {
            return list;
        }
        let list = self.e_lists.insert(NodeList::new());
        self.partitions[p].system_equations = Some(list);
        self.e_owner.insert(list, p);
        list
    }

    /// The e nodes of the system e node list (+200) of `p`, from the head. O(e).
    #[must_use]
    pub fn system_e_nodes(&self, p: Id<Partition>) -> Vec<Id<ENode>> {
        self.partitions[p]
            .system_equations
            .map_or_else(Vec::new, |list| nodes_of(&self.e_nodes, &self.e_lists, list))
    }

    /// Return the e node list of a partition (+184), and make it at the first use. O(1).
    pub(crate) fn equation_list(&mut self, p: Id<Partition>) -> Id<NodeList<ENode>> {
        if let Some(list) = self.partitions[p].equations {
            return list;
        }
        let list = self.e_lists.insert(NodeList::new());
        self.partitions[p].equations = Some(list);
        self.e_owner.insert(list, p);
        list
    }

    /// Return the partition of an e node: slot 28 through the owner of its list ([`Self::e_owner`]). O(1).
    ///
    /// # Panics
    ///
    /// If the e node is in no list of a partition.
    #[must_use]
    pub fn partition_of_e(&self, e: Id<ENode>) -> Id<Partition> {
        let list = self.e_nodes[e].links.list().expect("an e node is in a list");
        *self
            .e_owner
            .get(&list)
            .expect("each e node list belongs to a partition")
    }

    /// The e node part of `move_nodes(P, T)` (0x63c0d0, the fourth list call, `DCM2_node_list::move_nodes`): each e
    /// node of P goes to the tail of the e node list of T, in the order of P. O(e).
    pub(super) fn move_e_nodes(&mut self, from: Id<Partition>, to: Id<Partition>) {
        let Some(source) = self.partitions[from].equations else {
            return;
        };
        let nodes = nodes_of(&self.e_nodes, &self.e_lists, source);
        if nodes.is_empty() {
            return;
        }
        let target = self.equation_list(to);
        for e in nodes {
            move_to_list(&mut self.e_nodes, &mut self.e_lists, e, Some(target), None);
            move_to_tail(&mut self.e_nodes, &mut self.e_lists, e);
        }
    }

    /// `DCM2_e_node_list::move_partitioned(array, flag, false)` (0x72f570) on the e node list of main: from the head
    /// to the tail that the walk read at its start, each e node gets the number 0 and loses the walk flag, then it
    /// goes to the tail of the e node list of `array[n − 1]`. Thus each new list keeps the order of main. O(e).
    ///
    /// # Panics
    ///
    /// If an e node has no number in `1..=array.len()`. The original reads `array[n − 1]` with no test.
    pub(super) fn move_partitioned_e(&mut self, array: &[Id<Partition>]) {
        let Some(list) = self.partitions[self.main].equations else {
            return;
        };
        for e in nodes_of(&self.e_nodes, &self.e_lists, list) {
            let node = &mut self.e_nodes[e];
            let n = std::mem::take(&mut node.number);
            node.walk = false;
            let index = usize::try_from(n)
                .ok()
                .filter(|&n| (1..=array.len()).contains(&n))
                .unwrap_or_else(|| panic!("an e node of main has the number {n}, which no partition has"));
            let target = self.equation_list(array[index - 1]);
            move_to_list(&mut self.e_nodes, &mut self.e_lists, e, Some(target), None);
            move_to_tail(&mut self.e_nodes, &mut self.e_lists, e);
        }
    }

    /// The e node list in `safe_delete(P)` (0x68b700): the list goes with its owner. O(1).
    ///
    /// # Panics
    ///
    /// If the list holds an e node: the callers move all nodes first.
    pub(super) fn delete_e_list(&mut self, list: Option<Id<NodeList<ENode>>>) {
        let Some(list) = list else {
            return;
        };
        assert!(self.e_lists[list].is_empty(), "safe_delete of a partition with e nodes");
        self.e_owner.remove(&list);
        self.e_lists.remove(list);
    }

    /// Return `true` if the e node list of a partition (+184) is empty: one test of
    /// `DCM2_idimension_system::empty` (0x63c270). O(1).
    pub(super) fn no_e_nodes(&self, p: Id<Partition>) -> bool {
        self.partitions[p]
            .equations
            .is_none_or(|list| self.e_lists[list].is_empty())
    }

    /// `DCM2_e_node_list::worst_changed_status(status)` (0x72f4b0) on the e node list (+184) of `p`, from the head: the
    /// fold of [`crate::system::changes::worst_changed`] over the marks (`DCM2_v_node` +144). The code is the code of
    /// the d list (0x72e090). O(e).
    #[must_use]
    pub fn e_list_worst_changed(&self, p: Id<Partition>, status: i32) -> i32 {
        self.partitions[p].equations.map_or(status, |list| {
            nodes_of(&self.e_nodes, &self.e_lists, list)
                .into_iter()
                .fold(status, |s, e| {
                    crate::system::changes::worst_changed(s, self.e_nodes[e].changed)
                })
        })
    }

    /// `DCM2_e_node_list::reset_changed(a)` (0x72f470) on the e node list (+184) of `p`:
    /// `DCM2_v_node::reset_changed(a)` (0xb863a0) on each e node, from the head. O(e).
    pub fn reset_e_changed(&mut self, p: Id<Partition>, a: bool) {
        let Some(list) = self.partitions[p].equations else {
            return;
        };
        for e in nodes_of(&self.e_nodes, &self.e_lists, list) {
            let node = &mut self.e_nodes[e];
            node.changed = crate::system::changes::reset_mark(node.changed, a);
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use crate::model::list::nodes_of;
    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::enums::DType;

    /// The model of `e2_linear_two_variables`: the fixed point 1, the point 9, the distance 20 with the variable 3,
    /// the free variable 2, and the equations 4 (v2 − 2·v3) and 7 (v3 − 3).
    fn system() -> System<TestApp> {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(9, Shape::Point([3.0, 4.0]));
        app.dimensions.insert(20, (DType::Distance, 5.0));
        app.variables.borrow_mut().extend([(2, 1.0), (3, 5.0)]);
        app.equations.insert(4, (0, 0.0));
        app.equations.insert(7, (0, -3.0));
        app.coefficients.extend([(5, 1.0), (6, -2.0), (8, 1.0)]);
        System::new(app, 1.0e-8, 1000.0)
    }

    #[test]
    fn each_new_variable_and_equation_gets_a_new_partition_and_each_term_merges_them() {
        let mut s = system();
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("point 1");
        let g9 = s.add_g(AppPtr::from_addr(9)).expect("point 9");
        let d = s.add_d(AppPtr::from_addr(20), g1, g9).expect("the distance");
        s.fix(g1);
        let v2 = s.add_free_variable(AppPtr::from_addr(2));
        let main = s.main;
        let p2 = s.partition_of(v2);
        assert_ne!(p2, main);
        assert_eq!(s.partition_list, vec![p2, main]);
        let v3 = s.add_dimension_variable(AppPtr::from_addr(3), d);
        assert_eq!(s.partition_of(v3), main);
        let e4 = s.add_equation(AppPtr::from_addr(4)).expect("equation 4");
        let p4 = s.partition_of_e(e4);
        assert_eq!(s.partition_list, vec![p2, p4, main]);
        // The merge of the partition of e4 (A) and of v2 (B) keeps A, and pushes it on the repartition stack.
        assert_eq!(s.add_term(AppPtr::from_addr(5), e4, v2), 1);
        assert_eq!(s.partition_list, vec![p4, main]);
        assert_eq!((s.partition_of(v2), s.repartition.clone()), (p4, vec![p4]));
        // The merge with main keeps main: the nodes of A go to the tail of each list of main.
        assert_eq!(s.add_term(AppPtr::from_addr(6), e4, v3), 1);
        let e7 = s.add_equation(AppPtr::from_addr(7)).expect("equation 7");
        assert_eq!(s.add_term(AppPtr::from_addr(8), e7, v3), 1);
        assert_eq!(s.partition_list, vec![main]);
        assert!(s.repartition.is_empty());
        let q = &s.partitions[main];
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, q.unknown), vec![v3, g9, g1, v2]);
        let list = q.equations.expect("the e node list of main");
        assert_eq!(nodes_of(&s.e_nodes, &s.e_lists, list), vec![e4, e7]);
        // `partition()` puts the fixed point first and keeps the sequence of the other nodes and of the e nodes.
        assert!(s.partition());
        assert_eq!(s.partition_list.len(), 2);
        let p = s.partition_list[0];
        let q = &s.partitions[p];
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, q.unknown), vec![g1, v3, g9, v2]);
        let list = q.equations.expect("the e node list of the new partition");
        assert_eq!(nodes_of(&s.e_nodes, &s.e_lists, list), vec![e4, e7]);
        assert_eq!(s.partition_of_e(e7), p);
        assert!(s.no_e_nodes(main));
        assert!(s.e_nodes.iter().all(|(_, e)| e.number == 0 && !e.walk));
    }

    #[test]
    fn an_equation_with_no_term_in_main_gets_the_open_number() {
        let mut s = system();
        s.add_g(AppPtr::from_addr(9)).expect("point 9");
        s.partitioned = false;
        let e = s.add_equation(AppPtr::from_addr(7)).expect("equation 7");
        assert_eq!(s.partition_of_e(e), s.main);
        s.partitioned = true;
        assert!(s.partition());
        // The point opens number 1. The e node has no g node (m = 0), thus it does not open a number.
        assert_eq!(s.partition_list.len(), 2);
        assert_eq!(s.partition_of_e(e), s.partition_list[0]);
    }
}
