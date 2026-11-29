//! The delete of a system: `DCM_delete_dimension_system` (0x39a650) and the `erased_node` callback of each node.
//!
//! The destructor of `dimension_system` (0x39c6f0) calls slot 2 of the manager, `re_initialise(true)` (0x689a90).
//! That function merges all partitions into the main partition (`merge_all`, 0x6a7540) and deletes the main
//! partition. The destructor of the partition (0x641d90) resets it with `reset(1, 0, 1, 0)` and then erases its
//! nodes with `erase_all` (0x630fb0). Each erase sends `erased_node`. The other steps of the two destructors free
//! memory and send no callback.
//!
//! The order of the callbacks is the order of the lists of `erase_all`: the dimension list (+104), the radius list
//! (+160), and then the unknown list (+56), each from its head. The reset first moves the resolved and the
//! unresolved nodes into the unknown list (`clean_up_nodes`), each node to the head. Thus the g nodes go in the
//! reverse order of the resolved list.
//!
//! The evidence: a read of the lists of the original before the delete (the hook of the C runner) gives the
//! resolved list [1, 2] in the partition of `r5b_line_angle` and of `two_points`. The records of the two scenarios
//! give the d node, then the g node 2, then the g node 1. Each record of the oracle gives the d nodes, then the r
//! nodes, then the g nodes.

use dcm_frustum::app::Application;
use dcm_types::enums::NodeType;
use dcm_types::handles::{self, AnyNode};

use super::System;
use super::nodes::{DNode, GNode, RNode};
use crate::model::arena::Id;
use crate::model::list::move_to_list;

/// Return the arena index of a node: its slot plus 1. The public handles of [`dcm_types::handles`] hold this index.
/// The generation of the id does not go into the handle. O(1).
fn handle_index<T>(id: Id<T>) -> u32 {
    u32::try_from(id.slot() + 1).expect("an arena holds less than u32::MAX slots")
}

/// Return the public handle of a g node: the node argument of `erased_node` for the node type 0. O(1).
#[must_use]
pub fn g_handle(g: Id<GNode>) -> AnyNode {
    AnyNode::G(handles::GNode::new(handle_index(g)).expect("an arena index is not 0"))
}

/// Return the public handle of a d node: the node argument of `erased_node` for the node type 1. O(1).
#[must_use]
pub fn d_handle(d: Id<DNode>) -> AnyNode {
    AnyNode::D(handles::DNode::new(handle_index(d)).expect("an arena index is not 0"))
}

/// Return the public handle of an r node: the node argument of `erased_node` for the node type 2. O(1).
#[must_use]
pub fn r_handle(r: Id<RNode>) -> AnyNode {
    AnyNode::R(handles::RNode::new(handle_index(r)).expect("an arena index is not 0"))
}

/// Return the public handle of an e node: the node argument of `erased_node` for the node type 3. O(1).
#[must_use]
pub fn e_handle(e: Id<super::e_node::ENode>) -> AnyNode {
    AnyNode::E(handles::ENode::new(handle_index(e)).expect("an arena index is not 0"))
}

/// Return the public handle of a variable (a v node): the node argument of `erased_node` for the node type 4. The
/// variable is a g node of the arena of the g nodes. O(1).
#[must_use]
pub fn v_handle(v: Id<GNode>) -> AnyNode {
    AnyNode::V(handles::VNode::new(handle_index(v)).expect("an arena index is not 0"))
}

/// Return the public handle of a p node: the node argument of `erased_node` for the node type 5. O(1).
#[must_use]
pub fn p_handle(p: Id<super::p_node::PNode>) -> AnyNode {
    AnyNode::P(handles::PNode::new(handle_index(p)).expect("an arena index is not 0"))
}

impl<F: Application> System<F> {
    /// `DCM_delete_dimension_system(ds)` (0x39a650): erase each node with its `erased_node` callback, delete the
    /// system, and give the application back.
    ///
    /// The steps of `re_initialise(true)` (0x689a90): `merge_all` (0x6a7540), `remove_from_stack` of the main
    /// partition, slot 20 of the main partition with (null, null) (`DCM2_node::move_to_list` 0x730010, which takes
    /// it out of the manager list), and the destructor of the main partition (0x641d90): `reset(1, 0, 1, 0)`
    /// (0x641bd0) and then `erase_all` (0x630fb0). O(n) in the nodes and the partitions.
    ///
    /// The reset of a solved partition removes each split child with no callback (refer to `clean_up_nodes`). Thus
    /// `erase_all` finds only application nodes.
    ///
    /// # Panics
    ///
    /// If the reset of a solved partition finds an internal application g node (refer to `clean_up_nodes`).
    pub fn delete(mut self) -> F {
        self.merge_all();
        let main = self.main;
        self.repartition.retain(|&p| p != main);
        self.reset_with(main, true, false, true, false);
        self.erase_all();
        self.app.into_inner()
    }

    /// `DCM2_idim_sys_manager::merge_all(null)` (0x6a7540): with two or more partitions, each partition that is not
    /// the main partition goes into the main partition, from the head of the manager list.
    ///
    /// Before the first move, the main partition gets `reset(0, 0, 1, 0)`. Each other partition gets the same
    /// reset, then `move_nodes` into the main partition (each node to the tail of its list), and then
    /// `safe_delete`. At the end, `undo_splits(main)` (0x6a64a0) gives the references of each part child back to its
    /// parent and erases the child with no callback. O(n) in the nodes and the partitions.
    ///
    /// The between-fixed d nodes (`system_dimension_list`, +144) do not move: `move_nodes` of the original does not
    /// move that list, and step 17 of `partition()` erases these nodes with no `erased_node` callback.
    pub(crate) fn merge_all(&mut self) {
        if self.partition_list.len() <= 1 {
            return;
        }
        let main = self.main;
        let mut main_reset = false;
        // The walk of the original follows the circular manager list from its head. It stops when only main stays,
        // thus it visits each other partition one time, in the order of the list.
        for p in self.partition_list.clone() {
            if p == main {
                continue;
            }
            if !main_reset {
                self.reset_with(main, false, false, true, false);
                main_reset = true;
            }
            self.reset_with(p, false, false, true, false);
            self.move_nodes(p, main);
            self.safe_delete(p);
        }
        self.undo_splits(main);
    }

    /// `DCM2_idimension_system::erase_all()` (0x630fb0) on the main partition: erase the head of each list until
    /// the list is empty. O(n) in the nodes.
    ///
    /// The lists of the original, in this order: the dimension list (+104), the list +112, the PGM d list (+2392),
    /// the radius list (+160), the list +168, the e list (+184), the list +192, the unknown list (+56), and the list
    /// +96. The port has no node in the lists +112, +2392, +168, +184, +192, and +96. The original calls slot 21
    /// (`erase`) of each head:
    ///
    /// - `DCM2_d_node::erase` (0x414e70) erases the two bonds, and then slot 55 (`DCM2_d_node::erased_node`,
    ///   0x402950) sends `erased_node(1, d, ad)` through `DCM2_high_frustum_wrapper::erased_node` (0x61d6e0).
    /// - `DCM2_r_node::erase` (0x9437e0) erases the radius bond, and then sends `erased_node(2, r, ar)` (0x61d940).
    /// - `DCM2_g_node::erase` (0x5fb5b0) first erases the d nodes of its bonds and the r nodes of its radius bonds.
    ///   Here these lists are empty, because the d nodes and the r nodes go first. `DCM2_g_node::erased_node`
    ///   (0x5e5400) then sends `erased_node(0, g, ag)` (0x61d530) if the geometry uses the application frustum
    ///   (geometry +32 bit 0, that is not internal).
    ///
    /// The PGM paths of the three wrappers do not occur: the slice has no PGM. The types 9, 13, and 14 have their
    /// own slot 21: for the type 9, the reset before erased the star, and the types 13 and 14 take their links first.
    pub(crate) fn erase_all(&mut self) {
        let main = self.main;
        let dimensions = self.partitions[main].dimensions;
        while let Some(d) = self.d_lists[dimensions].head() {
            match self.d_nodes[d].kind {
                crate::model::kinds::ConstraintKind::MIDPOINT => self.erase_midpoint_links(d),
                crate::model::kinds::ConstraintKind::EQUAL_DISTANCE => self.erase_equal_distance_links(d),
                // `DCM2_symmetric_d_node::erase` (0x415110) writes null into +328 of the object at +344, if that
                // object is not null, before the base erase. Only the rule `DCM2_replace_midpoints_with_symmetry`
                // (0x6ef160) writes +344, and its port stops by name before it writes. The reset before erased the
                // star.
                crate::model::kinds::ConstraintKind::SYMMETRIC => {
                    assert!(
                        self.d_nodes[d].star.is_none() && !self.symmetric_equal_radii.contains_key(&d),
                        "the erase of a SYMMETRIC d node with its star or its equal radii (0x415110) is not in the slice"
                    );
                }
                _ => self.stop_at_override(d, 21),
            }
            self.erase_dimension_variable(d);
            self.erase_p_nodes_of_bonds(d);
            move_to_list(&mut self.d_nodes, &mut self.d_lists, d, None, None);
            let node = self.d_nodes.remove(d).expect("a d node of the dimension list");
            self.app.erased_node(NodeType::DNode, d_handle(d), node.app);
        }
        if let Some(radii) = self.partitions[main].radii {
            while let Some(r) = self.r_lists[radii].head() {
                move_to_list(&mut self.r_nodes, &mut self.r_lists, r, None, None);
                let node = self.r_nodes.remove(r).expect("an r node of the radius list");
                self.app.erased_node(NodeType::RNode, r_handle(r), node.app);
            }
        }
        self.erase_equations(main);
        let unknown = self.partitions[main].unknown;
        while let Some(g) = self.g_lists[unknown].head() {
            // The origins step of `DCM2_g_node::erase` (0x5fb6e8 thru 0x5fb718): slot 44 (`on_erase`) of a spline that
            // links the node, or of a pattern node of a reference, erases that node before the node (measured with
            // `gdb` in the CAD models of the seeds 16303 and 3014). A spline or a pattern node that went before gave
            // its links up, thus only a live one counts. The erase of a spline removes its own links first.
            let origins = self.geometry(g).spline.is_none()
                && self.g_nodes[g].app_g_nodes.iter().any(|&a| {
                    self.g_nodes.contains(a) && (self.geometry(a).spline.is_some() || self.g_nodes[a].pattern.is_some())
                });
            assert!(
                !origins,
                "DCM2_spline_g_node_data::on_erase (0x98cd00) or DCM2_pattern_node::on_erase (0x79f630) of a linked node \
                 in erase_all (0x630fb0) comes with task B.3"
            );
            move_to_list(&mut self.g_nodes, &mut self.g_lists, g, None, None);
            let node = self.g_nodes.remove(g).expect("a g node of the unknown list");
            // `DCM2_g_node::erase` deletes the geometry at +208 (0x5fb9bc thru 0x5fb9fb). Each node here is an
            // application node with its own geometry.
            let geometry = self.geometries.remove(node.geometry).expect("the geometry of a g node");
            if node.public_variable.is_some() {
                // Slot 43 of a variable (`DCM2_variable_g_node::erased_node`) sends the node type 4.
                self.app.erased_node(NodeType::VNode, v_handle(g), geometry.app);
            } else if !geometry.internal {
                self.app.erased_node(NodeType::GNode, g_handle(g), geometry.app);
            }
        }
    }

    /// The variable of a d node in `erase_all`: the erase of the d node (slot 21) first erases its variable (the cf
    /// node +128), which sends `erased_node(4, v, av)` before the callback of the d node. Measured in the records of
    /// `e2_variable_distance` and `e2_linear_two_variables`: the variable of the distance comes immediately before the
    /// distance. Refer to `erase_variable_g_node`. O(t) in the terms of the variable.
    fn erase_dimension_variable(&mut self, d: Id<DNode>) {
        if let Some(v) = self.dimension_variables.remove(&d) {
            self.erase_variable_g_node(v);
        }
    }

    /// The e node list (+184) in `erase_all`, after the radius list: the erase of the head (slot 21) until the list is
    /// empty. Each e node sends `erased_node(3, e, ae)`, and its terms go with it. O(e + t).
    fn erase_equations(&mut self, p: Id<super::Partition>) {
        let Some(list) = self.partitions[p].equations else {
            return;
        };
        while let Some(e) = self.e_lists[list].head() {
            move_to_list(&mut self.e_nodes, &mut self.e_lists, e, None, None);
            let node = self.e_nodes.remove(e).expect("an e node of the e node list");
            for term in &node.terms {
                if let Some(data) = self
                    .g_nodes
                    .get_mut(term.variable)
                    .and_then(|g| g.public_variable.as_mut())
                {
                    data.equations.retain(|&other| other != e);
                }
            }
            self.app.erased_node(NodeType::ENode, e_handle(e), node.app());
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::{DType, SolvingMode};

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// Make a system with two points (1 and 2), a circle (3), a distance (10) between the points, and a radius (11)
    /// on the circle.
    fn system() -> System<TestApp> {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Point([0.0, 0.0])),
            (2, Shape::Point([3.0, 4.0])),
            (3, Shape::Circle([5.0, 5.0], 1.5)),
        ]);
        app.dimensions.insert(10, (DType::Distance, 5.0));
        app.dimensions.insert(11, (DType::Radius, 2.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a distance");
        s.add_r(AppPtr::from_addr(11), g[2]).expect("a radius");
        s
    }

    #[test]
    fn the_delete_erases_the_d_nodes_then_the_r_nodes_then_the_g_nodes() {
        let s = system();
        s.app.take_log();
        let app = s.delete();
        // The unknown list holds the last g node first (the head insertion of add_g).
        assert_eq!(
            app.take_log(),
            [
                "erased_node(1, 10)",
                "erased_node(2, 11)",
                "erased_node(0, 3)",
                "erased_node(0, 2)",
                "erased_node(0, 1)"
            ]
        );
    }

    #[test]
    fn each_g_node_has_its_own_geometry_and_the_erase_frees_it() {
        let mut s = system();
        let ids: Vec<_> = s.g_nodes.iter().map(|(_, g)| g.geometry).collect();
        assert_eq!(s.geometries.len(), 3);
        assert!(ids.iter().all(|&id| s.geometries.contains(id)));
        assert_eq!(ids.iter().collect::<std::collections::HashSet<_>>().len(), 3);
        s.erase_all();
        assert!(s.g_nodes.is_empty());
        assert!(s.geometries.is_empty());
    }

    #[test]
    fn the_handles_hold_the_arena_index() {
        let s = system();
        let head = s.g_lists[s.partitions[s.main].unknown].head().expect("a g node");
        assert_eq!(g_handle(head), AnyNode::G(handles::GNode::new(3).expect("index 3")));
        let d = s.d_lists[s.partitions[s.main].dimensions].head().expect("a d node");
        assert_eq!(d_handle(d), AnyNode::D(handles::DNode::new(1).expect("index 1")));
    }

    #[test]
    fn the_delete_after_a_solve_agrees_with_the_record_of_two_points() {
        let mut app = TestApp::default();
        app.shapes
            .extend([(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([3.0, 4.0]))]);
        app.dimensions.insert(3, (DType::Distance, 10.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        s.add_d(AppPtr::from_addr(3), g1, g2).expect("a distance");
        s.fix(g1);
        s.re_evaluate(true, SolvingMode::StandardSolve);
        s.app.take_log();
        // The record `two_points` of the original: the d node 3, then the point 2, then the point 1.
        assert_eq!(
            s.delete().take_log(),
            ["erased_node(1, 3)", "erased_node(0, 2)", "erased_node(0, 1)"]
        );
    }
}
