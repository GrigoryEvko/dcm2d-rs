//! The p nodes in the solve of a partition (notes section 47): `DCM2_p_node::initialise` (0x856fd0),
//! `initialise_before_preprocess` (0x858500), and the discontinuity sides of `pre_process_constraints` (0x644050).
//!
//! `gdb` gave the sequence of the p node functions in the solve of `e2_p_node_term` (step 23). Each function of this
//! module has its place in that sequence:
//!
//! 1. The walk of `partition()`: refer to the module `partition::p_nodes`.
//! 2. `DCM2_g_node::initialise` (0x5fa9b0, step 7): `initialise_p_nodes_of_g`.
//! 3. `DCM2_g_node_list::initialise_before_preprocess` in `initialise_nodes` (0x640540, decompiled line 33):
//!    `p_nodes_before_preprocess`.
//! 4. `process_equal_parameter_constraints` (0x46bc60, step 5 of `pre_process_constraints`) and
//!    `DCM2_g_node::process_discon_sides` (0x856e10, step 9): `process_discon_sides`.
//!
//! The next functions of the sequence are the p node rules of `prune_overconstrained` (0x644410), from
//! `DCM2_equal_para_imply` (0x469780). They have no port, thus `stop_at_p_node_rules` stops there.

use dcm_frustum::app::Application;

use super::equal_distance::EqualLink;
use super::nodes::{FixedState, GNode};
use super::p_node::{PNode, not_ported};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::list::nodes_of;

/// The bit 0x20 of the d node flag word +296: `initialise_before_preprocess` (0x858500) of a fixed p node made the
/// PARAMETER_VALUE d node of the p node (`make_parameter_bond`, 0x858440).
pub const D_HAS_PARAMETER_BOND: u32 = 0x20;

impl<F: Application> System<F> {
    /// Return the p nodes of the p node list of the g node `g` (+184), from the head. O(n) in the p nodes of `g`.
    #[must_use]
    pub fn p_nodes_of_g(&self, g: Id<GNode>) -> Vec<Id<PNode>> {
        self.p_nodes
            .by_g
            .get(&g)
            .map(|&list| nodes_of(&self.p_nodes.nodes, &self.p_nodes.lists, list))
            .unwrap_or_default()
    }

    /// `DCM2_p_node::initialise()` (0x856fd0) of the p node `p`. `parameter_node` (0x8577a0) and
    /// `make_parameter_node` (0x857540) have an inline copy. O(1).
    ///
    /// 1. `DCM2_s_node::set_status_slots_from_current` (0x9d6530): the internal status of the apply state goes into
    ///    the three statuses and the two stored statuses.
    /// 2. If the PGM solve iteration (manager +2224) is 1, the statuses +252 and +260 get the public status +256.
    /// 3. The bit 1 of +184 is cleared. A node with a fixed state that is not 0 adds 1 to the global data +136, and
    ///    also to +140 with the bit 0 of +184. A fixed node adds 1 to +144. The global data is that of the partition
    ///    of the g node of `p` (+56).
    pub fn initialise_p_node(&mut self, p: Id<PNode>) {
        let k = super::edit::status_slot(self.globals.apply_state.0);
        let iteration = self.solve_iteration;
        let partition = self.partition_of_p(p);
        let node = &mut self.p_nodes.nodes[p];
        let current = node.s_status[k];
        node.s_status = [current; 3];
        node.stored_status = [current; 2];
        if iteration == 1 {
            node.previous_status = [node.status; 2];
        }
        node.flags &= !super::p_node::INCREMENTAL;
        let counts = &mut self.partitions[partition].global_data.p_nodes;
        if node.fixed == FixedState::FIXED {
            counts.fixed += 1;
        } else {
            counts.free += 1;
            if node.flags & super::p_node::APPLICATION != 0 {
                counts.application += 1;
            }
        }
    }

    /// Step 7 of `DCM2_g_node::initialise` (0x5fa9b0, slot 194): [`Self::initialise_p_node`] on each p node of the
    /// list +184 of the g node `g`, from the head. O(n) in the p nodes of `g`.
    pub(crate) fn initialise_p_nodes_of_g(&mut self, g: Id<GNode>) {
        for p in self.p_nodes_of_g(g) {
            self.initialise_p_node(p);
        }
    }

    /// `DCM2_g_node_list::initialise_before_preprocess` (decompiled line 33 of `initialise_nodes`, 0x640540) on the
    /// unknown list of the partition `p`: `DCM2_g_node::initialise_before_preprocess` (slot 196, 0x5e81e0) of each
    /// node, from the head. O(n + q) in the g nodes and the p nodes.
    ///
    /// A g node with a p node list calls `DCM2_g_node::process_p_nodes` only if `use_t_nodes` is true (the manager
    /// globals byte +16, which is 0 in the port). Then [`Self::p_node_before_preprocess`] runs on each p node of the
    /// list, from the head.
    pub(crate) fn p_nodes_before_preprocess(&mut self, p: Id<Partition>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            for q in self.p_nodes_of_g(g) {
                self.p_node_before_preprocess(q);
            }
        }
    }

    /// `DCM2_p_node::initialise_before_preprocess()` (0x858500) of the p node `p`. O(1) for the ported path.
    ///
    /// The function first sets the bit 0x10 of the d node of the bond (+296) and writes 0 into the parametric end
    /// (+216). A node with a fixed state that is not 0 and with no term (the list +136) then returns. `gdb` measured
    /// these two writes for the free p node of `e2_p_node_term`.
    ///
    /// # Panics
    ///
    /// For a fixed node (`lock_help_points`, `directed_distance`, and `make_parameter_bond`, 0x858440) and for a
    /// node with terms (the `DCM2_var_para_d_node` and its `DCM2_variable_g_node`).
    pub(crate) fn p_node_before_preprocess(&mut self, p: Id<PNode>) {
        let node = &mut self.p_nodes.nodes[p];
        node.parametric_end = 0;
        let (fixed, terms) = (node.fixed, !node.terms.is_empty());
        let d = self.bonds[node.bond].d_node;
        self.d_nodes[d].flags |= super::p_node::D_HAS_P_NODE;
        if fixed == FixedState::FIXED {
            not_ported(
                "initialise_before_preprocess of a fixed p node (lock_help_points, directed_distance, and \
                 make_parameter_bond 0x858440)",
                0x85_8500,
            );
        }
        if terms {
            not_ported(
                "initialise_before_preprocess of a p node with terms (DCM2_var_para_d_node and its variable g node)",
                0x85_8500,
            );
        }
    }

    /// Step 5 and step 9 of `pre_process_constraints` (0x644050) for the p nodes of the partition `p`. O(n + q) in
    /// the g nodes and the p nodes, plus the bonds of the walks of `find_equal_para`.
    ///
    /// - Step 5, `process_equal_parameter_constraints` (0x46bc60): it returns if the global data count +68 (the
    ///   EQUAL_PARAMETER d nodes) is 0.
    /// - Step 9, `DCM2_g_node_list::apply` with slot 300 (`DCM2_g_node::process_discon_sides`, 0x856e10): each g node
    ///   of the unknown list calls [`Self::get_discon_side`] on each p node of its list +184, from the head.
    ///
    /// # Panics
    ///
    /// If the count +68 is not 0: `process_equal_parameter_constraints` has no port. Also for the stops of
    /// [`Self::get_discon_side`].
    pub(crate) fn process_discon_sides(&mut self, p: Id<Partition>) {
        if self.partitions[p].global_data.equal_parameters != 0 {
            not_ported(
                "process_equal_parameter_constraints of a partition with EQUAL_PARAMETER d nodes",
                0x46_bc60,
            );
        }
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            for q in self.p_nodes_of_g(g) {
                self.get_discon_side(q);
            }
        }
    }

    /// `DCM2_p_node::get_discon_side(null)` (0x856b60) of the p node `p`. O(b) in the bonds of the walk of
    /// [`Self::fixed_set`].
    ///
    /// The function first calls `DCM2_p_node_util::fixed_set(p, false, false)`. With a null application pointer
    /// (+192) or with no fixed set, it calls `DCM2_dimension_data::set_discon_side_specified(g, 0)` on the dimension
    /// data of the d node of the bond. That call clears the bit 0x10 of +36 of the end record of the geometry. The
    /// port keeps no field for the bit, because `reset_discon_sides` (0x72dec0, step 8) clears it before, and only
    /// this function sets it.
    ///
    /// # Panics
    ///
    /// For a p node with an application pointer and a fixed set: `parameter_value` (0x853440), `is_discon`, and the
    /// callback `p_node_discon_side` (slot 45 of the frustum wrapper).
    pub(crate) fn get_discon_side(&mut self, p: Id<PNode>) {
        let fixed = self.fixed_set(p);
        if self.p_nodes.nodes[p].app.is_null() || fixed.is_none() {
            return;
        }
        not_ported(
            "get_discon_side of a p node with an application pointer and a fixed set (parameter_value, is_discon, and \
             p_node_discon_side)",
            0x85_6b60,
        );
    }

    /// `DCM2_p_node_util::fixed_set(p, false, false)` (0x856a90): `p` if it is fixed (+248 is 0). Else the first
    /// fixed node of [`Self::find_equal_p_nodes`], or `None`. O(b) in the bonds of the walk of `find_equal_para`.
    #[must_use]
    pub fn fixed_set(&self, p: Id<PNode>) -> Option<Id<PNode>> {
        if self.p_nodes.nodes[p].fixed == FixedState::FIXED {
            return Some(p);
        }
        self.find_equal_p_nodes(p)
            .into_iter()
            .find(|&q| self.p_nodes.nodes[q].fixed == FixedState::FIXED)
    }

    /// `DCM2_p_node::find_equal_p_nodes(stack, false, false)` (0x855c60) of the p node `p`: the p nodes that an
    /// internal equal parameter d node makes equal to `p`. O(b) in the bonds of the first geometry of the d node of
    /// `p`.
    ///
    /// The function calls `DCM2_g_node::find_equal_para(g1, g2, p, false)` (0x4693c0) with the two geometries of the
    /// d node of the bond of `p`. It walks the bond list of g1 (+168) from the head. A bond of an internal equal
    /// dimension (the d node +288 is not null) to g2 gives slot 275 of its d node, if `equal_para_pnode` of the d
    /// node is `p`. With no such bond, the result is empty.
    ///
    /// # Panics
    ///
    /// If a bond of g1 has an internal equal dimension to g2: `equal_para_pnode`, slot 275, and the walk of the hes
    /// nodes (+528) have no port.
    #[must_use]
    pub fn find_equal_p_nodes(&self, p: Id<PNode>) -> Vec<Id<PNode>> {
        let d = self.bonds[self.p_nodes.nodes[p].bond].d_node;
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        for bond in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g1].bonds) {
            let other = self.bonds[bond].d_node;
            let internal = self
                .d_nodes
                .get(other)
                .is_some_and(|node| matches!(node.equal, Some(EqualLink::Handler { .. })));
            let pair = self.bonds[bond].pair.map(|pair| self.bonds[pair].g_node);
            if internal && pair == Some(g2) {
                not_ported(
                    "find_equal_para (0x4693c0) with an internal equal dimension: equal_para_pnode, slot 275, and the \
                     hes nodes of find_equal_p_nodes",
                    0x85_5c60,
                );
            }
        }
        Vec::new()
    }

    /// Stop at the p node rules of `prune_overconstrained` (0x644410) for a partition with p nodes. `gdb` measured
    /// them in `e2_p_node_term` after `process_discon_sides`, in this sequence: `DCM2_equal_para_imply` (0x469780)
    /// and its `imply` (0x46a320), `prune_fixed_p_node_symmetries` (0xa90120), `prune_redundant_equal_d_nodes`
    /// (0x469840), `DCM2_add_offset_equal_parameters` (0x46b680), `mark_effectively_fixed_p_nodes` (0x855c00),
    /// `DCM2_process_equal_parameters` (0x46c5d0), and `DCM2_process_equal_para_fixed_norm` (0x46c510). O(q) in the p
    /// nodes.
    ///
    /// # Panics
    ///
    /// If a p node is in the partition `p`.
    #[track_caller]
    pub(crate) fn stop_at_p_node_rules(&self, p: Id<Partition>) {
        self.stop_at_p_nodes_in(
            p,
            "the p node rules of prune_overconstrained (DCM2_equal_para_imply)",
            0x46_9780,
        );
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::p_node::{D_HAS_P_NODE, PNodeCounts};
    use crate::system::test_app::{Shape, TestApp};

    /// The system of `e2_equal_parameter`: a fixed ellipse 1 with the points 2 and 3 on it (the coincidents 10 and
    /// 11), and the p nodes 20 and 21 of the two coincidents on the ellipse.
    fn system() -> (System<TestApp>, Id<GNode>, [Id<PNode>; 2]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
        app.shapes.insert(2, Shape::Point([2.9, 0.6]));
        app.shapes.insert(3, Shape::Point([-0.5, 2.1]));
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        app.dimensions.insert(11, (DType::Coincident, 0.0));
        app.help_parameters.borrow_mut().insert((10, 1), 0.2);
        app.help_parameters.borrow_mut().insert((11, 1), 1.1);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3].map(|id| s.add_g(AppPtr::from_addr(id)).expect("a geometry"));
        let d10 = s.add_d(AppPtr::from_addr(10), g[1], g[0]).expect("a coincident");
        let d11 = s.add_d(AppPtr::from_addr(11), g[2], g[0]).expect("a coincident");
        let p20 = s.parameter_node(AppPtr::from_addr(20), g[0], d10).expect("a p node");
        let p21 = s.parameter_node(AppPtr::from_addr(21), g[0], d11).expect("a p node");
        let _ = s.app.take_log();
        (s, g[0], [p20, p21])
    }

    fn counts(s: &System<TestApp>, p: Id<PNode>) -> (i32, i32, i32) {
        let PNodeCounts {
            free,
            application,
            fixed,
        } = s.partitions[s.partition_of_p(p)].global_data.p_nodes;
        (free, application, fixed)
    }

    /// The initialise of the solve: `zero` of the global data, then step 7 of each g node initialise.
    fn initialise(s: &mut System<TestApp>, ellipse: Id<GNode>, p: Id<PNode>) {
        let partition = s.partition_of_p(p);
        s.partitions[partition].global_data.zero();
        s.initialise_p_nodes_of_g(ellipse);
    }

    #[test]
    fn the_counters_agree_with_the_measures_of_e2_equal_parameter() {
        let (mut s, ellipse, [p20, p21]) = system();
        // The inline copy in parameter_node counts before the application bit.
        assert_eq!(counts(&s, p20), (2, 0, 0));
        initialise(&mut s, ellipse, p20);
        assert_eq!(counts(&s, p20), (2, 2, 0), "after the first solve");
        s.fix_p_node(p20);
        assert_eq!(counts(&s, p20), (1, 2, 1), "after DCM_fix_p");
        initialise(&mut s, ellipse, p20);
        assert_eq!(counts(&s, p20), (1, 1, 1), "after the second solve");
        assert_eq!(s.p_nodes_of_g(ellipse), vec![p21, p20], "a new node goes to the head");
    }

    #[test]
    fn the_initialise_copies_the_status_of_the_state_and_clears_the_bit_1() {
        let (mut s, _, [p20, _]) = system();
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        let node = &mut s.p_nodes.nodes[p20];
        node.s_status[k] = 11;
        node.status = 10;
        node.flags |= crate::system::p_node::INCREMENTAL;
        s.solve_iteration = 1;
        s.initialise_p_node(p20);
        let node = &s.p_nodes.nodes[p20];
        assert_eq!((node.s_status, node.stored_status), ([11; 3], [11; 2]));
        assert_eq!(node.previous_status, [10, 10]);
        assert_eq!(node.flags & crate::system::p_node::INCREMENTAL, 0);
    }

    #[test]
    fn a_free_p_node_with_no_terms_gets_two_writes_before_the_preprocess() {
        let (mut s, _, [p20, _]) = system();
        let d = s.bonds[s.p_nodes.nodes[p20].bond].d_node;
        s.d_nodes[d].flags &= !D_HAS_P_NODE;
        s.p_nodes.nodes[p20].parametric_end = 2;
        s.p_node_before_preprocess(p20);
        assert_eq!(s.d_nodes[d].flags & D_HAS_P_NODE, D_HAS_P_NODE);
        assert_eq!(s.p_nodes.nodes[p20].parametric_end, 0);
        assert_eq!(s.d_nodes[d].flags & D_HAS_PARAMETER_BOND, 0);
    }

    #[test]
    #[should_panic(expected = "initialise_before_preprocess of a fixed p node")]
    fn a_fixed_p_node_stops_before_the_preprocess() {
        let (mut s, _, [p20, _]) = system();
        s.fix_p_node(p20);
        s.p_node_before_preprocess(p20);
    }

    #[test]
    fn a_free_p_node_has_no_fixed_set_and_no_discontinuity_side() {
        let (mut s, ellipse, [p20, p21]) = system();
        assert_eq!(s.find_equal_p_nodes(p20), Vec::new());
        assert_eq!(s.fixed_set(p20), None);
        let partition = s.partition_of(ellipse);
        s.process_discon_sides(partition);
        assert!(s.app.take_log().is_empty());
        // A fixed node is its own fixed set.
        s.fix_p_node(p21);
        assert_eq!(s.fixed_set(p21), Some(p21));
    }

    #[test]
    #[should_panic(expected = "get_discon_side of a p node with an application pointer and a fixed set")]
    fn a_fixed_application_p_node_stops_in_get_discon_side() {
        let (mut s, _, [p20, _]) = system();
        s.fix_p_node(p20);
        s.get_discon_side(p20);
    }

    #[test]
    #[should_panic(expected = "the p node rules of prune_overconstrained (DCM2_equal_para_imply)")]
    fn the_solve_stops_at_the_p_node_rules() {
        let (s, ellipse, _) = system();
        s.stop_at_p_node_rules(s.partition_of(ellipse));
    }
}
