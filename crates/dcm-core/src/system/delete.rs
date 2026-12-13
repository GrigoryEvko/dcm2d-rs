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
//! The order of the g node callbacks is not always the order of the unknown list. The erase of a g node first erases
//! each pattern node of which it is the reference, and each spline of which it is a control point or a condition
//! point (the origins step of `DCM2_g_node::erase`, 0x5fb5b0). `gdb` measured this in the CAD seed 233: the unknown
//! list at the entry of `erase_all` is [1, 2, 6, 12, 9, 3] by creation number (after the erase of the variable 5),
//! and the callbacks give 1, 6 (the pattern node of the line 2), 2, 12, 9, 3.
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
use crate::model::list::{move_to_list, nodes_of};

/// Return the arena index of a node: its slot plus 1. The public handles of [`dcm_types::handles`] hold this index.
/// The generation of the id does not go into the handle. O(1).
fn handle_index<T>(id: Id<T>) -> u32 {
    u32::try_from(id.slot() + 1).expect("an arena holds less than u32::MAX slots")
}

/// Return the public handle of a g node: the node argument of `erased_node` for the node type 0. O(1).
#[must_use]
pub fn g_handle(g: Id<GNode>) -> AnyNode {
    AnyNode::G(g_node_handle(g))
}

/// Return the public g node handle of a g node: the node arguments of the callbacks of the auto-dimension. O(1).
#[must_use]
pub fn g_node_handle(g: Id<GNode>) -> handles::GNode {
    handles::GNode::new(handle_index(g)).expect("an arena index is not 0")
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

/// Return the public handle of a high-level PGM d node: the node argument of `erased_node` for the node type 1 of a
/// loop dimension. O(1).
#[must_use]
pub fn l_handle(h: Id<crate::pgm::loops::HighLevelD>) -> AnyNode {
    AnyNode::L(handles::LoopDNode::new(handle_index(h)).expect("an arena index is not 0"))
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
        // The destructor of the manager (0x689b20) first calls slot 2 of the profile manager.
        if let Some(manager) = self.pgm.shared_manager() {
            self.app.send_frustum_reads();
            manager.manager_deleted();
        }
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
    ///
    /// The result is the out-parameter of `merge_all(&merged)`: `true` if the manager had two or more partitions.
    pub(crate) fn merge_all(&mut self) -> bool {
        if self.partition_list.len() <= 1 {
            return false;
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
        true
    }

    /// `DCM2_idimension_system::erase_all()` (0x630fb0) on the main partition: erase the head of each list until
    /// the list is empty. O(n) in the nodes.
    ///
    /// The lists of the original, in this order: the dimension list (+104), the list +112, the PGM d list (+2392),
    /// the radius list (+160), the list +168, the e list (+184), the list +192, the unknown list (+56), and the list
    /// +96. The port has no node in the lists +112, +168, +184, +192, and +96, and the PGM d list +2392 is
    /// [`crate::pgm::Pgm::order`] (refer to `erase_all_high_level`). The original calls slot 21
    /// (`erase`) of each head:
    ///
    /// - `DCM2_d_node::erase` (0x414e70) erases the two bonds, and then slot 55 (`DCM2_d_node::erased_node`,
    ///   0x402950) sends `erased_node(1, d, ad)` through `DCM2_high_frustum_wrapper::erased_node` (0x61d6e0).
    /// - `DCM2_r_node::erase` (0x9437e0) erases the variable of the r node (`erased_node(4, v, av)`) and the radius
    ///   bond, and then sends `erased_node(2, r, ar)` (0x61d940).
    /// - `DCM2_g_node::erase` (0x5fb5b0) first erases the d nodes of its bonds and the r nodes of its radius bonds.
    ///   Here these lists are empty, because the d nodes and the r nodes go first. `DCM2_g_node::erased_node`
    ///   (0x5e5400) then sends `erased_node(0, g, ag)` (0x61d530) if the geometry uses the application frustum
    ///   (geometry +32 bit 0, that is not internal).
    ///
    /// With a profile manager, a d node of the PGM frustum (the flag 0x20 of its data) sends slot 25 of the profile
    /// manager in place of `erased_node`, and the PGM d list has its own walk. The types 9, 13, and 14 have their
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
                // `DCM2_normal_d_node::erase` (0x7403f0) runs its slot 37 (`clean_up`, 0x7403c0) and then the base
                // erase. The reset before cleaned up the node: it has no support array, and its bonds are on their
                // initial g nodes.
                crate::model::kinds::ConstraintKind::NORMAL if self.is_normal_d(d) => {
                    assert!(
                        self.normal_class(d).is_some_and(|c| c.supports.is_none()),
                        "the erase of a NORMAL d node with its support d nodes (0x7403f0) comes with task B.4"
                    );
                }
                // `DCM2_arc_length_d_node::erase` (0x283f10): the circle loses the d node, then the base erase, whose
                // hx node (+304) finds no other occurrence of the d node on the circle.
                crate::model::kinds::ConstraintKind::ARC_LENGTH if self.is_arc_length(d) => {
                    self.erase_arc_length(d);
                    self.arc_lengths.remove(&d);
                }
                // `DCM2_equal_parameter_d_node::erase` (0x46a9b0): the p nodes and g3 and g4 lose the d node, then the
                // base erase.
                _ if self.p_nodes.equal_parameters.contains_key(&d) => self.erase_equal_parameter_links(d),
                // `DCM2_equal_relative_transform::erase` (0x94bb40): a star (+320) loses its link to the d node (+560),
                // +320 becomes null, then the base erase. The reset before erased the star (the clean-up 0x94bb70).
                _ if self.equal_relative_transforms.contains_key(&d) => {
                    let data = self.equal_relative_transforms.remove(&d);
                    assert!(
                        data.is_none_or(|data| data.star.is_none()),
                        "the erase of an EQUAL_RELATIVE_TRANSFORM d node with its star (0x94bb40) comes with task B.4"
                    );
                }
                _ => self.stop_at_override(d, 21),
            }
            self.erase_dimension_variable(d);
            self.erase_p_nodes_of_bonds(d);
            // Slot 21 of the second bond, then of the first bond: the bonds leave the lists of their g nodes. A
            // variable g node that a later `erase_variable_g_node` erases walks its bond list, thus a bond of an erased
            // d node must not stay there (the SIMPLE_DEPENDENCE of a variable in the api seeds 1274 and 1730).
            let [first, second] = self.d_nodes[d].bonds;
            self.erase_bond(second);
            self.erase_bond(first);
            move_to_list(&mut self.d_nodes, &mut self.d_lists, d, None, None);
            let node = self.d_nodes.remove(d).expect("a d node of the dimension list");
            // `DCM2_high_frustum_wrapper::erased_node` (0x61d6e0): the flag 0x20 of the data goes to slot 25 of the
            // profile manager, if there is one.
            if node.data.flags & crate::model::dimension::flags::VALUE_ARGUMENT != 0 {
                if let Some(manager) = self.pgm.shared_manager() {
                    self.app.send_frustum_reads();
                    manager.pgm_erased_node(1, d_handle(d), node.app);
                }
            } else {
                self.app.erased_node(NodeType::DNode, d_handle(d), node.app);
            }
        }
        // The PGM d list (+2392) of the main partition: the high-level PGM d nodes.
        self.erase_all_high_level();
        if let Some(radii) = self.partitions[main].radii {
            while let Some(r) = self.r_lists[radii].head() {
                // `DCM2_r_node::erase` (0x9437e0) erases the variable of the cf node +128 first, as the d node does.
                // Measured in the API model of the seed 3922: `erased_node(4)` of the variable of `DCM_add_vr` comes
                // immediately before the `erased_node(2)` of its r node.
                if let Some(v) = self.r_nodes[r].variable.take() {
                    self.erase_variable_g_node(v);
                }
                move_to_list(&mut self.r_nodes, &mut self.r_lists, r, None, None);
                let node = self.r_nodes.remove(r).expect("an r node of the radius list");
                self.app.erased_node(NodeType::RNode, r_handle(r), node.app);
            }
        }
        self.erase_equations(main);
        let unknown = self.partitions[main].unknown;
        while let Some(g) = self.g_lists[unknown].head() {
            self.erase_all_g_node(g);
        }
        // The dormant list (+96) is the last list of `erase_all` (refer to the module `dormant`).
        if let Some(dormant) = self.partitions[main].dormant {
            while let Some(g) = self.g_lists[dormant].head() {
                self.erase_all_g_node(g);
            }
        }
    }

    /// Slot 21 of a g node of the unknown list in `erase_all`: `DCM2_g_node::erase` (0x5fb5b0), with the overrides
    /// of a pattern node (0x79db80) and of a 2D pattern node (0x7a60a0). O(k) in the application g lists, plus the
    /// erases that the origins step causes.
    ///
    /// 1. A pattern node leaves the application g list of its reference, and a 2D pattern node leaves the lists of
    ///    its four g nodes. Slot 67 of the node data of a spline (`on_erase_g_node`) removes the links of the spline
    ///    to its control points and condition points.
    /// 2. The origins step: while the application g list (origins +40) is not empty, its first node `i` leaves the
    ///    list (slot 155), and then `i` gets slot 44 (`on_erase`) with the node ([`Self::on_erase_g`]). Slot 44 of a
    ///    pattern node of the node erases the pattern node. Thus the `erased_node` of the pattern node comes before
    ///    the `erased_node` of its reference, although the reference can be first in the unknown list.
    /// 3. The d nodes and the r nodes of the node went before (the dimension list and the radius list are first in
    ///    `erase_all`). Each offset of the offset list (+192), from the head, gets slot 21: thus the `erased_node` of
    ///    an offset curve comes immediately before the `erased_node` of its parent, at the position of the parent in
    ///    the unknown list (measured in the API model of the seed 371). An offset first leaves the list of its parent
    ///    (slot 67 of its node data, [`Self::offset_on_erase_g_node`]). Slot 43 sends `erased_node(4, v, av)` for a variable, or `erased_node(0, g, ag)` for a node
    ///    that is not internal. Then the geometry (+208) goes, and the node leaves its list (`DCM2_node::erase`).
    pub(crate) fn erase_all_g_node(&mut self, g: Id<GNode>) {
        self.erase_all_g_node_with(g, false);
    }

    /// Slot 21 of a dormant g node in the destructor of a partition that `merge_all` or `merge` deletes (the dormant
    /// list +96, which `move_nodes` does not move). The d nodes of the node went to the target partition and are
    /// alive: `DCM2_g_node::erase` (0x5fb5b0) erases the d node of each bond (+168, from the head) after the origins
    /// step, then the d nodes of the hx list (+432) and the r nodes of the radius bonds (+176) after the offsets.
    /// Measured in the API model of the seed 1140: `erased_node(1)` of the two d nodes of the dormant node, then its
    /// `erased_node(0)`, then the main partition. O(k) as [`Self::erase_all_g_node`], plus the erases of the d nodes.
    pub(crate) fn erase_dormant_g_node(&mut self, g: Id<GNode>) {
        self.erase_all_g_node_with(g, true);
    }

    /// [`Self::erase_all_g_node`], with the erase of the relations of the node for `relations`. O(k).
    fn erase_all_g_node_with(&mut self, g: Id<GNode>, relations: bool) {
        if self.g_nodes[g].t_node.is_some() || !self.g_nodes[g].llt_nodes.is_empty() {
            // Slot 21 of an llt node (0xb02530) takes the node from its t d node and from the llt list of its curve,
            // and an external t node sends `erased_node` with the node type 5.
            super::t_nodes::t_node_stop(
                "the erase of a t node or of a curve with llt nodes in erase_all",
                0xb0_2530,
            );
        }
        // `DCM2_copy_g_node::erase` (slot 21, 0x31dba0): the copy leaves the list +200 of its original first.
        if let Some(original) = self.g_nodes[g].copy_of {
            super::erase::remove_first(&mut self.g_nodes[original].copies, &g);
        }
        if let Some(reference) = self.g_nodes[g].pattern.as_ref().map(|data| data.reference) {
            super::erase::remove_first(&mut self.g_nodes[reference].app_g_nodes, &g);
        }
        self.erase_pattern_2d_links(g);
        self.spline_on_erase_g_node(g);
        self.conic_on_erase_g_node(g);
        self.offset_on_erase_g_node(g);
        while let Some(&i) = self.g_nodes[g].app_g_nodes.first() {
            self.g_nodes[g].app_g_nodes.remove(0);
            self.on_erase_g(i, g, relations);
        }
        // The bond list (+168): slot 21 of the d node of each bond, from the head. Only a dormant node of a deleted
        // partition has live relations here (refer to [`Self::erase_dormant_g_node`]).
        if relations {
            let bonds = self.g_nodes[g].bonds;
            while let Some(h) = self.bond_lists[bonds].head() {
                self.erase_d_node(self.bonds[h].d_node);
            }
        }
        // The offset list (+192), after the bonds: slot 21 of each offset, from the head (the newest offset).
        while let Some(o) = self.newest_offset(g) {
            self.erase_all_g_node_with(o, relations);
        }
        // The hx list (+432) and the radius bonds (+176), as in `erase_g_node`.
        if relations {
            let thirds: Vec<_> = self.g_nodes[g]
                .app_d_nodes
                .iter()
                .rev()
                .copied()
                .filter(|&d| self.d_nodes[d].extra.contains(&Some(g)))
                .collect();
            for d in thirds {
                self.erase_d_node(d);
            }
            if let Some(list) = self.g_nodes[g].radius_bonds {
                while let Some(h) = self.radius_bond_lists[list].head() {
                    self.erase_r_node(self.radius_bonds[h].r_node);
                }
            }
        }
        // `DCM2_set_g_node::erase` (0x961d90) of a set: the local types tables go (`DCM2_types_tables::clean_up`), the
        // passive members come back (`restore_passive_set_members` with no counts, the module `passive_in_set`),
        // `remove_members_from_set` (0x72db10, `remove_set` of each member), then `DCM2_node_list::move_to_list`
        // (0x730b20) puts the members into the list of the set, where `erase_all` erases them after the set. The
        // member list goes with the set.
        if self.geometry(g).type_bit & 0x0400_0380 != 0
            && let Some(members) = self.g_nodes[g].app_set.as_deref().map(|d| d.members)
        {
            self.erase_local_tables(g);
            self.restore_passive_set_members_of(g, None, false);
            let list = self.g_nodes[g].links.list_field();
            for m in nodes_of(&self.g_nodes, &self.g_lists, members) {
                self.g_nodes[m].original_set = None;
                move_to_list(&mut self.g_nodes, &mut self.g_lists, m, list, None);
            }
            self.set_lists.remove(&members);
            self.g_lists.remove(members);
        }
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, None, None);
        let node = self.g_nodes.remove(g).expect("a g node of the unknown list");
        // `DCM2_g_node::erase` deletes the geometry at +208 (0x5fb9bc thru 0x5fb9fb). Each node here is an
        // application node with its own geometry.
        let geometry = self.geometries.remove(node.geometry).expect("the geometry of a g node");
        // `DCM2_g_node::erased_node` (0x5e5400): first the PGM frustum (+32 bit 1) through slot 25 of the profile
        // manager, because the manager globals byte +25 is 0 here (`erase_all`, 0x630fb0, reads it for the walk of
        // slot 3 of the profile manager, and no path of the port sets it). Measured in the pgm seed 4437: the two
        // points of `add_g` (slot 27) send slot 25 at their position in the unknown list.
        if geometry.pgm.frustum && node.public_variable.is_none() {
            self.pgm_erased_g_node(g, geometry.pgm.pointer);
        }
        if node.public_variable.is_some() {
            // Slot 43 of a variable (`DCM2_variable_g_node::erased_node`) sends the node type 4.
            self.app.erased_node(NodeType::VNode, v_handle(g), geometry.app);
        } else if !geometry.internal {
            self.app.erased_node(NodeType::GNode, g_handle(g), geometry.app);
        }
        // `action_on_g_node_erase` (0x271940) of the rigidity analyser, before `DCM2_node::erase`. The test reads only
        // the id of the node.
        self.rigidity_on_erase_g(g);
    }

    /// Slot 44 of the g node `i` (`on_erase(g)`) in the origins step of the erase of `g` in `erase_all`. O(k) in the
    /// application g list of `i`, plus the erase of `i`.
    ///
    /// Each class first calls slot 42 of its node data (`DCM2_g_node_data::on_erase`, 0x5de450): `i` loses `g` from
    /// its application g list (slot 155). Then:
    ///
    /// - `DCM2_pattern_node::on_erase` (0x79f630): if `g` is the reference (+528), the reference becomes null and
    ///   slot 21 erases `i`. The null reference keeps the erase of `i` from the list of `g`.
    /// - `DCM2_patt2d_g_node::on_erase` (0x7a6720): each of the fields +528 thru +552 that is `g` becomes null. If a
    ///   reference (+528 or +536) is null, slot 21 erases `i`.
    /// - `DCM2_spline_g_node_data::on_erase` (0x98cd00): if `g` is a control point or the g node of a condition of
    ///   the spline `i`, `clear_arrays(g)` and then slot 21 erase `i`.
    /// - The base function (0x277140) of each other node does nothing more.
    ///
    /// `relations` is the flag of [`Self::erase_all_g_node_with`] of `g`: the erase of `i` also erases the relations
    /// of `i` when the d nodes are alive.
    fn on_erase_g(&mut self, i: Id<GNode>, g: Id<GNode>, relations: bool) {
        super::erase::remove_first(&mut self.g_nodes[i].app_g_nodes, &g);
        if self.g_nodes[i].pattern.as_ref().is_some_and(|data| data.reference == g) {
            self.erase_all_g_node_with(i, relations);
            return;
        }
        if let Some(data) = self.g_nodes[i].pattern_2d.as_deref_mut() {
            for field in &mut data.intermediates {
                if *field == Some(g) {
                    *field = None;
                }
            }
            if data.references.contains(&g) {
                self.erase_all_g_node_with(i, relations);
            }
            return;
        }
        if self.geometry(i).spline.is_some() {
            let n = self.spline(i).control_nodes.len();
            let control = (0..n).any(|k| self.control_point(i, k) == Some(g));
            let condition = self.spline(i).conditions.iter().any(|c| c.g_node == Some(g));
            if control || condition {
                self.clear_spline_arrays(i, Some(g));
                self.erase_all_g_node_with(i, relations);
            }
            return;
        }
        // `DCM2_conic_g_node_data::on_erase` (0x30ebb0): a control point of a conic erases the conic.
        if self.geometry(i).conic.is_some() && self.conic_has_control_point(i, g) {
            self.clear_conic_arrays(i, Some(g));
            self.erase_all_g_node_with(i, relations);
            return;
        }
        // `DCM2_copy_g_node::on_erase` (0x31dc20): a copy of `g` (slot 302 gives `g`) gets slot 21.
        if self.g_nodes[i].copy_of == Some(g) {
            self.erase_all_g_node_with(i, relations);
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

    /// The variable of `DCM_add_vr` goes immediately before its r node, as the variable of a d node goes before the d
    /// node (the API model of the seed 3922).
    #[test]
    fn the_delete_erases_the_variable_of_an_r_node_before_the_r_node() {
        let mut s = system();
        let r = s.r_lists[s.partitions[s.main].radii.expect("a radius list")]
            .head()
            .expect("the radius 11");
        s.add_vr(AppPtr::from_addr(12), r);
        s.app.take_log();
        let log = s.delete().take_log();
        assert_eq!(
            log[..3],
            ["erased_node(1, 10)", "erased_node(4, 12)", "erased_node(2, 11)"]
        );
        assert_eq!(log.len(), 6, "{log:?}");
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
    fn the_erase_of_a_reference_erases_its_pattern_node_first() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.0, 0.0], [0.6, 0.8]));
        app.shapes.insert(2, Shape::Point([1.0, 2.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let line = s.add_g(AppPtr::from_addr(1)).expect("the line");
        let pattern = s.add_pattern(AppPtr::from_addr(10), line).expect("a linear pattern");
        s.add_g(AppPtr::from_addr(2)).expect("the point");
        // The unknown list becomes [point, line, pattern]: the reference comes before its pattern node.
        crate::model::list::move_to_tail(&mut s.g_nodes, &mut s.g_lists, pattern);
        s.app.take_log();
        assert_eq!(
            s.delete().take_log(),
            ["erased_node(0, 2)", "erased_node(0, 10)", "erased_node(0, 1)"]
        );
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
