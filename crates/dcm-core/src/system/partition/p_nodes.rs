//! The p nodes in the walk of `DCM2_idim_sys_manager::partition()` (0x6ac5a0): the edges of the flood fill from a
//! g node to its p nodes, from a p node to its nodes, and from an e node to its p node terms.
//!
//! A p node is not in a list of a partition. It is in the p node list of its g node (g node +184), thus it moves with
//! its g node. The walk only adds the nodes that a p node connects to the group of its g node. The count m of the
//! number rule reads only the g nodes of the group.

use dcm_frustum::app::Application;

use super::{Group, Walk, found};
use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::nodes::GNode;
use crate::system::p_node::PNode;

impl<F: Application> System<F> {
    /// The p node loop of `DCM2_g_node_data::associated` (0x6a8cc0, decompiled lines 103 to 139) on the g node `g`:
    /// slot 40 of the walk (`DCM2_all_associated::add(p)`, 0x6a36a0) on each p node of the list +184, from the
    /// head. O(n) in the p nodes of `g`, plus the walk of each new p node.
    pub(super) fn fill_p_nodes_of_g(&mut self, g: Id<GNode>, walk: &mut Walk) {
        let Some(&list) = self.p_nodes.by_g.get(&g) else {
            return;
        };
        for p in nodes_of(&self.p_nodes.nodes, &self.p_nodes.lists, list) {
            self.fill_p_node(p, walk);
        }
    }

    /// `DCM2_all_associated::add(p)` (0x6a36a0) for the p node `p`: a p node with no walk flag gets it and goes on the
    /// p stack. O(1).
    pub(super) fn fill_p_node(&mut self, p: Id<PNode>, walk: &mut Walk) {
        let node = &mut self.p_nodes.nodes[p];
        if node.walk {
            return;
        }
        node.walk = true;
        walk.p.push(p);
    }

    /// The inline copy of `DCM2_p_node::associated` (0x6a2a50) in the stack loop of `partition()` (decompiled lines
    /// 969 to 1225) for the p node `p` of the p stack. The walk adds these nodes, in this sequence. O(e + t) in the d
    /// nodes of the array +168 and the terms.
    ///
    /// 1. The g node of slot 62 (`original`, 0x5eef90) of the parametric g node ([`System::split_original`]), on the
    ///    g stack.
    /// 2. The d node of the bond (h node +56), on the v stack.
    /// 3. The EQUAL_PARAMETER d nodes of the array +168, from the start, on the v stack.
    /// 4. The e node of each term of the list +136 (pncf node +56), from the head, on the v stack.
    pub(super) fn p_associated(&mut self, p: Id<PNode>, group: &mut Group, walk: &mut Walk) {
        let original = self.split_original(self.parametric(p));
        found(&mut self.g_nodes, original, &mut walk.g);
        let node = &self.p_nodes.nodes[p];
        let d = self.bonds[node.bond].d_node;
        let equal_parameters = node.equal_parameters.clone();
        let equations: Vec<_> = node.terms.iter().map(|term| term.equation).collect();
        self.fill_d_node(d, group, walk);
        for d in equal_parameters {
            self.fill_d_node(d, group, walk);
        }
        for e in equations {
            self.fill_equation(e, group, walk);
        }
    }

    /// The p node terms in `DCM2_e_node::associated` (0x6a94f0, decompiled lines 30 to 44): slot 40 of the walk on
    /// each p node of the stack +248 of the e node `e`, the newest first. O(t) in the terms of `e`.
    pub(super) fn fill_p_terms_of_e(&mut self, e: Id<crate::system::e_node::ENode>, walk: &mut Walk) {
        let Some(terms) = self.p_nodes.e_terms.get(&e) else {
            return;
        };
        for p in terms.clone() {
            self.fill_p_node(p, walk);
        }
    }

    /// The end of the walk flags of the p nodes. The original uses a flag of `DCM2_flag_controller`, which the
    /// destructor of `DCM2_all_associated` (decompiled line 2005) releases. The port clears the flag of each p node,
    /// and the flag of the d nodes of each p node that `move_partitioned` does not see (for example, a d node of the
    /// system dimension list). O(p + e) in the p nodes and their EQUAL_PARAMETER d nodes.
    pub(super) fn end_p_node_walk(&mut self) {
        let walked: Vec<_> = self
            .p_nodes
            .nodes
            .iter()
            .filter(|(_, node)| node.walk)
            .map(|(p, _)| p)
            .collect();
        let mut d_nodes = Vec::new();
        for p in walked {
            let node = &mut self.p_nodes.nodes[p];
            node.walk = false;
            d_nodes.push(self.bonds[node.bond].d_node);
            d_nodes.extend(node.equal_parameters.iter().copied());
        }
        for d in d_nodes {
            if let Some(node) = self.d_nodes.get_mut(d) {
                node.walk = false;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    #[test]
    fn an_equation_with_only_a_p_node_term_goes_into_the_partition_of_the_curve() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
        app.shapes.insert(2, Shape::Point([2.9, 0.6]));
        app.shapes.insert(5, Shape::Point([9.0, 9.0]));
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        app.help_parameters.borrow_mut().insert((10, 1), 0.2);
        app.equations.insert(30, (1, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let ellipse = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        let point = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let other = s.add_g(AppPtr::from_addr(5)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(10), point, ellipse).expect("a coincident");
        let p = s.parameter_node(AppPtr::from_addr(20), ellipse, d).expect("a p node");
        let e = s.add_e(AppPtr::from_addr(30)).expect("an equation");
        assert_eq!(s.add_p_term(AppPtr::from_addr(31), e, p), 1);
        assert!(s.partition());
        let curve = s.partition_of(ellipse);
        assert_eq!(s.partition_of_e(e), curve);
        assert_eq!(s.partition_of(point), curve);
        assert_ne!(s.partition_of(other), curve);
        // The walk flags go at the end of the walk.
        assert!(!s.p_nodes.nodes[p].walk);
        assert!(!s.d_nodes[d].walk);
    }
}
