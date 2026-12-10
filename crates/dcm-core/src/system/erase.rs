//! The erase of one node: `DCM_erase_g`, `DCM_erase_d`, and `DCM_erase_r` (task S.5).
//!
//! Each C function calls a method of `dimension_system` (0x3a1fb0, 0x3a2130, 0x3a22b0), and that method calls the
//! erase of the manager with the node. The manager erase has three steps:
//!
//! 1. It pushes the partition of the node on the repartition stack (`set_requires_partitioning`, 0x6a6d70). The
//!    erase of an r node (0x691fb0) does not push.
//! 2. It calls `erase_node` of the partition: a reset of the partition, then slot 21 (`erase`) of the node, then the
//!    changed status 4. The erase of an isolated g node (0x642420) does not reset the partition.
//! 3. It deletes the re-evaluate checker and the dynamic evaluate checker.
//!
//! Slot 21 of a g node (`DCM2_g_node::erase`, 0x5fb5b0) first erases the d nodes of its bond list (+168), from the
//! head, and then the r nodes of its list of radius bonds (+176), from the head. These erases call slot 21 directly:
//! they do not reset the partition again and do not push. Then the g node sends its own `erased_node` callback. Each
//! d node and each r node sends its `erased_node` callback before it leaves its list.
//!
//! The manager keeps a stack of the nodes in erase (`erasing`, 0x68a700), and `erase_node` does nothing for a node on
//! this stack (`check_recursion`, 0x68a7f0). The stack has an effect only when the application erases a node from a
//! callback. The callbacks of the core get `&F` only, and the C library stops the process at a call into a system
//! during its own callback. Thus the port has no erase stack.
//!
//! Each manager erase also does a test of two conditions: slot 4 or 5 of the manager (`allowed_to_erase`, 0x6a05f0 and
//! 0x6a0600, which give 1) and the byte +25 of the manager globals. The constructor of the globals writes 0 into that
//! byte, and the port has no writer of it. The meaning of the byte is not read. Thus each erase of the port continues.

use dcm_frustum::app::Application;
use dcm_types::enums::NodeType;

use super::delete::{d_handle, g_handle, r_handle, v_handle};
use super::nodes::{Bond, DNode, GNode, RNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::move_to_list;

/// The changed status that `erase_node` writes into the partition (+2776): "not known, calculate it again".
const CHANGED_NOT_KNOWN: i32 = 4;

/// `DCM2_g_node_origins::remove_application_v_node` (0x279550): remove the first entry `node` from `list`, and keep
/// the order of the other entries. No entry gives no change. O(n) in the entries.
pub(super) fn remove_first<T: PartialEq>(list: &mut Vec<T>, node: &T) {
    if let Some(index) = list.iter().position(|entry| entry == node) {
        list.remove(index);
    }
}

impl<F: Application> System<F> {
    /// Erase a geometry node and each node that depends on it: `DCM2_idim_sys_manager::erase(DCM2_g_node *)`
    /// (0x691ca0).
    ///
    /// The steps: for each part child c of `g`, from the first, `set_requires_partitioning` of the partition of c,
    /// `erase_node` of c, and `remove_part_child`. Then `set_requires_partitioning` of the partition of `g`, then
    /// `erase_node` (0x642420, refer to `erase_g_in`), then the delete of the two checkers. Slot 35 of the manager
    /// (`erasing`, 0x6a0700) is empty. O(n) in the nodes of the partitions.
    ///
    /// The callbacks: for each part child, `erased_node` for each d node of its bonds. Then `erased_node` for each d
    /// node of the bonds of `g`, then for each r node of `g`, then for `g`. A part child sends no `erased_node`. A d
    /// node with a variable sends the `erased_node` of the variable first (refer to `erase_variable_of_d_node`).
    ///
    /// # Panics
    ///
    /// For the paths with equations that have no port (refer to `stop_at_erase_of_a_term`).
    pub fn erase_g(&mut self, g: Id<GNode>) {
        if !self.g_nodes[g].llt_nodes.is_empty() {
            super::t_nodes::t_node_stop("the erase of a curve with llt nodes (DCM2_llt_node::erase)", 0xb0_2530);
        }
        self.stop_at_erase_of_a_term(g);
        while let Some(&c) = self.g_nodes[g].part_children.first() {
            let p = self.partition_of(c);
            self.set_requires_partitioning(p);
            self.erase_g_in(p, c);
            self.g_nodes[g].part_children.remove(0);
        }
        let p = self.partition_of(g);
        self.set_requires_partitioning(p);
        self.erase_g_in(p, g);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
    }

    /// Erase a dimension node: `DCM2_idim_sys_manager::erase(DCM2_d_node *)` (0x691e10).
    ///
    /// The steps: `set_requires_partitioning` of the partition of `d`, then `erase_node` (0x642710): `reset(1, 0, 1,
    /// 0)` of the partition, slot 21 of the node (`erase_d_node`), and the changed status 4. Then the delete
    /// of the two checkers. Slot 36 of the manager (`erasing`, 0x6a0710) is empty. O(n) in the nodes of the partition.
    ///
    /// The tests of the original before the erase: the flag 0x20 of the dimension data (slot 40, +120), or slot 5
    /// (`allowed_to_erase`, which gives 1). Then the same flag, or slot 168 of the node with no object at +312, or the
    /// globals byte +25 equal to 0. Thus the erase always occurs in the port. `erase_node` reads no e node: a system
    /// with equations takes the same steps.
    ///
    /// # Panics
    ///
    /// For the panics of `erase_d_node` (the variable of the d node with a term of an e node, task B.2).
    pub fn erase_d(&mut self, d: Id<DNode>) {
        let p = self.partition_of_d(d);
        self.set_requires_partitioning(p);
        self.reset_with(p, true, false, true, false);
        self.erase_d_node(d);
        self.partitions[p].changed_status = CHANGED_NOT_KNOWN;
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
    }

    /// Erase a radius node: `DCM2_idim_sys_manager::erase(DCM2_r_node *)` (0x691fb0).
    ///
    /// Different from the erase of a g node or a d node, the manager does not push the partition on the repartition
    /// stack. The steps: `erase_node` (0x641270): `reset(true)` (the clone 0x640e30) of the partition of `r`, slot 21
    /// of the node (`erase_r_node`), and the changed status 4. Then the delete of the two checkers. O(n) in
    /// the nodes of the partition. `erase_node` reads no e node: a system with equations takes the same steps.
    ///
    /// # Panics
    ///
    /// For the panics of `erase_r_node` (the variable of the r node with a term of an e node, task B.2).
    pub fn erase_r(&mut self, r: Id<RNode>) {
        let p = self.partition_of_r(r);
        self.reset(p, true);
        self.erase_r_node(r);
        self.partitions[p].changed_status = CHANGED_NOT_KNOWN;
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
    }

    /// Return the partition of an r node: slot 28 through the owner of its list, the radius list (+160), the system
    /// radius list (+152), or the auto-dimension r list (+2920) of a partition. O(p) in the partitions.
    ///
    /// # Panics
    ///
    /// If the node is in no radius list of a partition. Each application r node is in one.
    #[must_use]
    pub fn partition_of_r(&self, r: Id<RNode>) -> Id<Partition> {
        let list = self.r_nodes[r]
            .links
            .list_field()
            .expect("an application r node is in a list");
        self.partition_list
            .iter()
            .copied()
            .find(|&p| {
                let q = &self.partitions[p];
                [q.radii, q.system_radii, q.auto_radii].contains(&Some(list))
            })
            .expect("each r node list is a radius list of a partition")
    }

    /// `DCM2_idimension_system::erase_node(DCM2_g_node *)` (0x642420) on the partition `p` of `g`. O(n) in the nodes
    /// of the partition.
    ///
    /// Slot 22 of the manager (`configured`) is the base function, thus the test of the reset always runs. An isolated
    /// node (refer to [`Self::isolated`]) gets no reset: the partition keeps its solve state. The original then calls
    /// slot 21 (`erase`) of each soft reference (+216) that references the node (`DCM2_soft_reference::references`,
    /// 0x9800a0: its moved node, or one of the two constraints of its body freedom), removes the node from the state
    /// check (`DCM2_state_check::remove`, 0x9cd490), and clears the byte +2428. A node that is not isolated gets
    /// `reset(1, 0, 1, 0)`. Then slot 21 of the node ([`Self::erase_g_node`]), the changed flag of the deduce object
    /// (+2712, its +64), and the changed status 4.
    pub(crate) fn erase_g_in(&mut self, p: Id<Partition>, g: Id<GNode>) {
        if self.isolated(g) {
            let partition = &mut self.partitions[p];
            partition
                .soft_references
                .retain(|sr| sr.node != g && !sr.freedom.references(g));
            if let Some((_, nodes)) = &mut partition.state_check {
                nodes.retain(|&node| node != g);
            }
            partition.balance_valid = false;
        } else {
            self.reset_with(p, true, false, true, false);
        }
        self.erase_g_node(g);
        self.partitions[p].deduce.changed = true;
        self.partitions[p].changed_status = CHANGED_NOT_KNOWN;
    }

    /// `DCM2_g_node_util::isolated(g)` (0x603c50): `true` if the node has no relation. O(1).
    ///
    /// The original reads slot 156 (`get_g`), slot 157 (`get_d`), slot 158 (`get_r`), slot 159 (`get_e`), slot 162
    /// (`get_s`), `my_set`, and the count of the bond list (+168). The two lists of the application v nodes
    /// ([`GNode::app_d_nodes`] and [`GNode::app_r_nodes`]) give `get_d` and `get_r`. The port has no e node and no set.
    ///
    /// `get_g` (the overload 0x287e10 with a new flag, then slot 156, the node data `get_g` 0x287f50) counts the g nodes
    /// of the list +192 of the node and of its children, then `DCM2_g_node_origins::get_g` (0x2798d0) counts each g
    /// node of the application g list of the origins (+40 thru +48), which [`GNode::app_g_nodes`] holds: the control
    /// points and the condition points of a spline, the spline of such a point, and the pattern nodes of a reference.
    /// The list +192 is empty in the port (refer to `erase_g_node`). `gdb` measured `isolated` in the 35
    /// erases of `x2_comsol_spline`: 0 for each spline (bonds of the internal d nodes) and for each point with a bond,
    /// 1 for each other point after the erase of its spline. No measured erase had application g links and no bond,
    /// thus the test of the origins comes from reading.
    #[must_use]
    pub fn isolated(&self, g: Id<GNode>) -> bool {
        let node = &self.g_nodes[g];
        node.app_d_nodes.is_empty()
            && node.app_r_nodes.is_empty()
            && node.app_g_nodes.is_empty()
            && self.bond_lists[node.bonds].is_empty()
    }

    /// Slot 21 of an application g node: `DCM2_g_node::erase` (0x5fb5b0). O(k) in the bonds and the radius bonds.
    ///
    /// The steps that have a state in the port, in the order of the original:
    ///
    /// 0. Slot 67 of the node data (`on_erase_g_node`): a spline removes its links ([`Self::spline_on_erase_g_node`]).
    ///    Then the origins step: each g node of the application g list gets `on_erase` (slot 44) with the node. For a
    ///    spline whose control point or condition point is the node ([`Self::spline_links_point`]), that call removes
    ///    the links of the spline (`clear_arrays`) and erases the spline. A conic stops
    ///    ([`Self::stop_at_conic_on_erase`]).
    /// 1. Each d node of the bond list (+168), from the head, gets slot 21 ([`Self::erase_d_node`]). Each erase removes
    ///    the bond at the head. Then the bond list goes.
    ///    Then each offset of the offset list (+192), from the head (the newest offset), gets slot 21. An offset first
    ///    leaves the list of its parent (`DCM2_offset_g_node_data::on_erase_g_node`, 0x76adb0).
    /// 2. Each r node of the list of the radius bonds (+176), from the head, gets slot 21 ([`Self::erase_r_node`]).
    ///    Then the list goes.
    /// 3. If `system(false)` (slot 55) is false and the part parent (slot 316) is the node itself, slot 43
    ///    (`DCM2_g_node::erased_node`, 0x5e5400) sends `erased_node(0, g, ag)` for a geometry with the application
    ///    frustum (geometry +32 bit 0, that is not internal). The PGM path of that function needs the PGM frustum bit,
    ///    which the slice does not set.
    /// 4. The geometry (+208) goes, then the node leaves its list (`DCM2_node::erase`, 0x72ff80).
    ///
    /// The other objects of the original (the node data +120, the split data +112, the freedom +480, the list +400, the
    /// depth +448, the set of the origins, the type nodes, the p list, the split children,
    /// the drag data +328, and the rigidity analyser) are null or empty for an application node of the slice.
    ///
    /// # Panics
    ///
    /// If a d node with three or four geometries has the node (its list +432 of hx nodes, or a bond): task B.4.
    pub(crate) fn erase_g_node(&mut self, g: Id<GNode>) {
        // `DCM2_copy_g_node::erase` (slot 21, 0x31dba0): the copy leaves the list +200 of its original first.
        if let Some(original) = self.g_nodes[g].copy_of {
            remove_first(&mut self.g_nodes[original].copies, &g);
        }
        // Slot 67 of the node data, the first call of `DCM2_g_node::erase`: `on_erase_g_node` of a spline.
        self.spline_on_erase_g_node(g);
        self.conic_on_erase_g_node(g);
        self.offset_on_erase_g_node(g);
        // The origins step: `on_erase` (slot 44) of each g node of the application g list.
        self.stop_at_conic_on_erase(g);
        // `DCM2_pattern_node::erase` (slot 21, 0x79db80): the reference loses the pattern node (its slot 155).
        if let Some(reference) = self.g_nodes[g].pattern.as_ref().map(|data| data.reference) {
            remove_first(&mut self.g_nodes[reference].app_g_nodes, &g);
        }
        // `DCM2_patt2d_g_node::erase` (slot 21, 0x7a60a0): the four g nodes +528 thru +552 lose the 2D pattern node.
        self.erase_pattern_2d_links(g);
        // The origins step: each g origin `i`, from the first, leaves the list (slot 155), and gets slot 44
        // (`on_erase(g)`). The node data part (0x5de450) removes `g` from the list of `i`. For a pattern node that has
        // `g` as a reference, `DCM2_pattern_node::on_erase` (0x79f630) or `DCM2_patt2d_g_node::on_erase` (0x7a6720)
        // also erases it. A pattern node has the part child or the parent of its reference in its own list after a
        // part child move (`move_g_origin`): the base function (0x277140) of that line does nothing more.
        while let Some(&i) = self.g_nodes[g].app_g_nodes.first() {
            self.g_nodes[g].app_g_nodes.remove(0);
            let references_g = self.g_nodes[i].pattern.as_ref().is_some_and(|data| data.reference == g)
                || self.g_nodes[i].pattern_2d.is_some();
            assert!(
                !references_g,
                "DCM2_pattern_node::on_erase (0x79f630) or DCM2_patt2d_g_node::on_erase (0x7a6720) of a pattern node of \
                 an erased reference comes with task B.4"
            );
            remove_first(&mut self.g_nodes[i].app_g_nodes, &g);
            // `DCM2_copy_g_node::on_erase` (0x31dc20): a copy of `g` (slot 302 gives `g`) gets slot 21.
            if self.g_nodes[i].copy_of == Some(g) {
                self.erase_g_node(i);
            } else if self.spline_links_point(i, g) {
                // `DCM2_spline_g_node_data::on_erase` (0x98cd00): `clear_arrays(g)`, then slot 21 of the spline.
                self.clear_spline_arrays(i, Some(g));
                self.erase_g_node(i);
            }
        }
        let bonds = self.g_nodes[g].bonds;
        while let Some(h) = self.bond_lists[bonds].head() {
            self.erase_d_node(self.bonds[h].d_node);
        }
        self.bond_lists.remove(bonds);
        // The offset list +192: slot 21 of each offset, from the head (the newest offset).
        while let Some(o) = self.newest_offset(g) {
            self.erase_g_node(o);
        }
        // The hx list +432: the d nodes with the node as their third geometry, newest first.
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
        if let Some(list) = self.g_nodes[g].radius_bonds.take() {
            while let Some(h) = self.radius_bond_lists[list].head() {
                self.erase_r_node(self.radius_bonds[h].r_node);
            }
            self.radius_bond_lists.remove(list);
        }
        if !self.system_node(g) && self.g_nodes[g].part_parent.is_none() {
            // `DCM2_g_node::erased_node` (0x5e5400): first the PGM frustum (+32 bit 1) through slot 25 of the profile
            // manager with the PGM frustum pointer, if the manager globals byte +25 is 0 (only `erase_all` sets it,
            // and it has its own path), then the application frustum (+32 bit 0).
            let pgm = self.geometry(g).pgm;
            if pgm.frustum {
                self.pgm_erased_g_node(g, pgm.pointer);
            }
            if !self.geometry(g).internal {
                let ag = self.geometry(g).app;
                self.app.erased_node(NodeType::GNode, g_handle(g), ag);
            }
        }
        self.rigidity_on_erase_g(g);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, None, None);
        let node = self.g_nodes.remove(g).expect("a live g node");
        self.geometries.remove(node.geometry).expect("the geometry of a g node");
    }

    /// Slot 21 of an application d node: `DCM2_d_node::erase` (0x414e70). O(k) in the application v nodes of the two
    /// ends.
    ///
    /// The steps that have a state in the port, in the order of the original:
    ///
    /// 1. `DCM2_g_node::on_erase(g, d)` (0x5e54b0) for the g node of the first bond, then of the second bond: each
    ///    removes the node from its list of application v nodes.
    /// 2. Slot 21 of the second bond (+120, its +64), then of the first bond ([`Self::erase_bond`]).
    /// 3. If the cf node +128 is not null, the erase of the variable of the node ([`Self::erase_variable_of_d_node`]).
    /// 4. Slot 55 (`DCM2_d_node::erased_node`, 0x402950) sends `erased_node(1, d, ad)` if the node is in the dimension
    ///    list of its partition (+104 or +112) and the bit 0x2 of the byte +233 is 0. A between-fixed d node of the
    ///    system dimension list (+144) sends nothing.
    /// 5. `DCM2_v_node::erase` (0xb865d0) and `DCM2_node::erase`: the node leaves its list.
    ///
    /// The helper +288, the object +304, and the internal data of the dimension data are null in the slice. The third
    /// `on_erase` of the types 0 and 38 needs a directed distance with a line (the kinds 2 and 3),
    /// which `add_d` of the port refuses (task B.4). The p nodes of the type 46 are not in the slice.
    ///
    /// # Panics
    ///
    /// For a d node with three or four geometries (the hx nodes, 0x61f070) that is not an EQUAL_DISTANCE, a MIDPOINT,
    /// a SYMMETRIC, an ARC_LENGTH, a PATTERNED, or a 2D pattern d node: task B.4. An ARC_LENGTH first leaves its
    /// circle (`erase_arc_length`). For an EQUAL_DISTANCE, refer to
    /// `erase_equal_distance_hx_nodes`. A MIDPOINT first leaves g3 (`erase_midpoint_links`), and a SYMMETRIC with its
    /// star or its equal radii stops (task B.4). Then the hx node +304 takes the d node from its third geometry. An
    /// EQUAL_PARAMETER d node first leaves its p nodes and g3 and g4 ([`Self::erase_equal_parameter_links`]).
    pub(crate) fn erase_d_node(&mut self, d: Id<DNode>) {
        if self.d_nodes[d].t_d.is_some() {
            super::t_nodes::t_node_stop("DCM2_t_d_node::erase (the erase of its llt nodes)", 0xaf_2b70);
        }
        let kind = self.d_nodes[d].kind;
        let equal_distance = kind == ConstraintKind::EQUAL_DISTANCE;
        let third_kind = matches!(kind, ConstraintKind::MIDPOINT | ConstraintKind::SYMMETRIC);
        assert!(
            equal_distance
                || (self.d_nodes[d].extra[1].is_none()
                    && (self.d_nodes[d].extra[0].is_none()
                        || third_kind
                        || self.is_arc_length(d)
                        || self.patterned.contains_key(&d)
                        || self.is_external_equal_d(d)
                        || self.patterned_2d_d(d).is_some())),
            "the erase of a d node with three or four geometries (the hx nodes, 0x61f070) comes with task B.4"
        );
        if self.curve_length_solve.of_d.contains_key(&d) {
            // Slot 21 of a curve length d node erases its solve object first (the g node erase of the type 23).
            super::curve_length::not_ported(
                "DCM2_curve_length_d_node::erase (0x2f4d20) of the solve object (0x2f4c30)",
                0x2f_4d20,
            );
        }
        // `DCM2_equal_parameter_d_node::erase` (0x46a9b0) before the base erase.
        self.erase_equal_parameter_links(d);
        match kind {
            ConstraintKind::EQUAL_DISTANCE => self.erase_equal_distance_hx_nodes(d),
            // `DCM2_midpoint_d_node::erase` (0x6e48c0) before the base erase.
            ConstraintKind::MIDPOINT => self.erase_midpoint_links(d),
            // `DCM2_symmetric_d_node::erase` (0x415110) writes null into +328 of the object at +344 before the base
            // erase. Only `DCM2_replace_midpoints_with_symmetry` (0x6ef160) writes +344, and its port stops by name
            // before it writes.
            ConstraintKind::SYMMETRIC => assert!(
                self.d_nodes[d].star.is_none() && !self.symmetric_equal_radii.contains_key(&d),
                "the erase of a SYMMETRIC d node with its star or its equal radii (0x415110) comes with task B.4"
            ),
            // `DCM2_normal_d_node::erase` (0x7403f0): slot 37 (`clean_up`), then the base erase. The reset before
            // cleaned up the node.
            ConstraintKind::NORMAL => assert!(
                self.normal_class(d).is_none_or(|c| c.supports.is_none()),
                "the erase of a NORMAL d node with its support d nodes (0x7403f0) comes with task B.4"
            ),
            ConstraintKind::ARC_LENGTH if self.is_arc_length(d) => self.erase_arc_length(d),
            _ => {}
        }
        // `DCM2_external_equal_d_node::erase` (slot 21, 0x4be360): slot 21 of the hx node of the size (+336), which
        // takes the d node from the size (the hx node below), then the base erase.
        self.external_equal.remove(&d);
        // `DCM2_patt2d_ext_d_node::erase` (slot 21, 0x7a5d00): the 2D pattern node loses the d node first.
        let patterned_2d = self.erase_patterned_2d_d(d);
        if let Some(third) = self.d_nodes[d].extra[0].filter(|_| !patterned_2d && !equal_distance) {
            // Slot 21 of the hx node +304 of a PATTERNED d node: the pattern node loses the d node (its list +432).
            remove_first(&mut self.g_nodes[third].app_d_nodes, &d);
            self.patterned.remove(&d);
            self.arc_lengths.remove(&d);
        }
        let [first, second] = self.d_nodes[d].bonds;
        for h in [first, second] {
            let g = self.bonds[h].g_node;
            remove_first(&mut self.g_nodes[g].app_d_nodes, &d);
        }
        self.erase_bond(second);
        self.erase_bond(first);
        let list = self.d_nodes[d].links.list_field();
        let in_dimension_list = list
            .and_then(|list| self.d_owner.get(&list).map(|&p| self.partitions[p].dimensions == list))
            .unwrap_or(false);
        self.erase_variable_of_d_node(d, in_dimension_list);
        if in_dimension_list {
            let ad = self.d_nodes[d].app;
            // `DCM2_high_frustum_wrapper::erased_node` (0x61d6e0): slot 25 of the profile manager (if there is one) for
            // the flag 0x20 of the dimension data, else the application frustum.
            if self.d_nodes[d].data.flags & crate::model::dimension::flags::VALUE_ARGUMENT != 0 {
                if let Some(manager) = self.pgm.shared_manager() {
                    self.app.send_frustum_reads();
                    manager.pgm_erased_node(1, d_handle(d), ad);
                }
            } else {
                self.app.erased_node(NodeType::DNode, d_handle(d), ad);
            }
        }
        move_to_list(&mut self.d_nodes, &mut self.d_lists, d, None, None);
        self.d_nodes.remove(d).expect("a live d node");
    }

    /// The hx nodes of an EQUAL_DISTANCE `d`: the steps of `DCM2_equal_dimension_d_node::erase` (slot 21, 0x465530)
    /// before `DCM2_d_node::erase`, and the erase of the hx node +304 in `DCM2_d_node::erase`. O(k) in the application
    /// v nodes of g3 and g4.
    ///
    /// With S the result of slot 129 (`system(false)`: the d node is not in the dimension list of its partition), each
    /// step with S false removes the first occurrence of `d` from the application v nodes
    /// (`DCM2_g_node::remove_application_d_node`):
    ///
    /// 1. `DCM2_hx_node::erase` (0x61f360) of the hx node +360: the g node of the hx node, g4.
    /// 2. g3 (+312, slot 176 `eq_dist_gn3`), then g4 (+320, slot 177 `eq_dist_gn4`).
    /// 3. `DCM2_hx_node::erase` of the hx node +304 in `DCM2_d_node::erase`: g3.
    ///
    /// Thus a g node that holds `d` one time loses it in its first step, and the other steps do not change it.
    ///
    /// # Panics
    ///
    /// For a d node with its equal size and internal d nodes (+336 thru +352, the slot 89 of an EQUAL_DISTANCE): the
    /// erase of an equal distance after a prepare with no clean up comes with task B.4.
    fn erase_equal_distance_hx_nodes(&mut self, d: Id<DNode>) {
        assert!(
            self.d_nodes[d].equal.is_none(),
            "the erase of an EQUAL_DISTANCE with its equal size (+336) comes with task B.4"
        );
        let [Some(g3), Some(g4)] = self.d_nodes[d].extra else {
            panic!("an EQUAL_DISTANCE d node has g3 and g4 at +312 and +320");
        };
        let list = self.d_nodes[d].links.list_field();
        let system = !list
            .and_then(|list| self.d_owner.get(&list).map(|&p| self.partitions[p].dimensions == list))
            .unwrap_or(false);
        if system {
            return;
        }
        for g in [g4, g3, g4, g3] {
            remove_first(&mut self.g_nodes[g].app_d_nodes, &d);
        }
    }

    /// The cf node +128 in the erase of the d node `d` (0x414f5e thru 0x414f7a):
    /// `DCM2_variable_g_node::erase_from_v_node_erase(variable_g(d), cf)` (0xb7fa60). Nothing occurs for a d node with no
    /// public variable. `in_dimension_list` tells if `d` is in the dimension list of its partition. O(t) in the terms of
    /// the variable.
    ///
    /// The function has three paths, and the port has one of them:
    ///
    /// 1. The byte +560 of the variable is set: the cf node goes, and the variable stays. Only `add_to_v` (0xb7beb0)
    ///    sets the byte. The constructor of a public variable (0xb7db30) writes 0, and the port has no `add_to_v`.
    /// 2. Slot 129 of the d node (`DCM2_d_node::system(false)`) is true, that is the d node is not in a dimension list
    ///    (+104 or +112) of its partition: the cf node goes, d +128 becomes null, and the variable stays.
    /// 3. Else `DCM2_g_node::erase` (0x5fb5b0) of the variable, with no `DCM2_variable_g_node::erase` (0xb7f840): a
    ///    direct jump at 0xb7fab7. Thus the dimension data gets no `make_external`. Refer to
    ///    [`Self::erase_variable_g_node`].
    ///
    /// Measured with `gdb` in the steps `erase` of `x2_comsol_measure`: the erase of the point 2 erases the DISTANCE 7,
    /// whose variable 8 has the byte +560 at 0. Slot 129 gives 0, and `DCM2_g_node::erase` of the variable erases its cf
    /// list (`DCM2_cf_node_list::erase`, 0x2d5810, then `DCM2_cf_node::erase`, 0x2d6260). The callbacks are
    /// `erased_node(4, 8)`, then `erased_node(1, 7)`, then `erased_node(0, 2)`.
    ///
    /// # Panics
    ///
    /// For path 2, and for a variable with a term of an e node: the e node then keeps its other terms in a subsequent
    /// solve, which is not measured. The two come with task B.2 (the erase of the variables).
    pub(crate) fn erase_variable_of_d_node(&mut self, d: Id<DNode>, in_dimension_list: bool) {
        let Some(&v) = self.dimension_variables.get(&d) else {
            return;
        };
        assert!(
            in_dimension_list,
            "erase_from_v_node_erase (0xb7fa60) of the variable of a d node that is not in a dimension list (slot 129 \
             is true, 0xb7fa8a) comes with task B.2 (the erase of the variables)"
        );
        assert!(
            self.public_variable(v).equations.is_empty(),
            "the erase of a d node whose variable is a term of an e node (DCM2_cf_node_list::erase, 0x2d5810, then \
             DCM2_e_node::remove_reference, 0x458e00) comes with task B.2 (the erase of the variables)"
        );
        self.dimension_variables.remove(&d);
        self.erase_variable_g_node(v);
    }

    /// The cf node +128 in the erase of the r node `r` (`DCM2_r_node::erase`, 0x9437e0, before `on_radius_erase`):
    /// `DCM2_variable_g_node::erase_from_v_node_erase(variable_g(r), cf)` (0xb7fa60). Nothing occurs for an r node with
    /// no variable. O(t) in the terms of the variable.
    ///
    /// The three paths of the function are those of [`Self::erase_variable_of_d_node`]. The byte +560 of the variable
    /// is 0 in the port, and slot 129 of an r node (`DCM2_r_node::system`, 0x93de20) is false for an r node in the
    /// radius list of its partition (+160 or +168). Thus `DCM2_g_node::erase` (0x5fb5b0) of the variable runs
    /// ([`Self::erase_variable_g_node`]): it sends `erased_node(4, v, av)` before the `erased_node` of the r node. An r
    /// node of the system radius list (the internal r node of an arc length) takes path 2: the link goes, and the
    /// variable stays.
    ///
    /// # Panics
    ///
    /// For a variable of an r node of a radius list with a term of an e node: task B.2 (the erase of the variables).
    pub(crate) fn erase_variable_of_r_node(&mut self, r: Id<RNode>) {
        let Some(v) = self.r_nodes[r].variable else {
            return;
        };
        if self.r_system(r) {
            // Path 2: the cf node goes, r +128 becomes null, and the variable stays (the internal r node of an arc
            // length, whose variable the clean up of the unknown list erases).
            self.r_nodes[r].variable = None;
            self.public_variable_mut(v).dimension = None;
            return;
        }
        assert!(
            self.public_variable(v).equations.is_empty(),
            "the erase of an r node whose variable is a term of an e node (DCM2_cf_node_list::erase, 0x2d5810, then \
             DCM2_e_node::remove_reference, 0x458e00) comes with task B.2 (the erase of the variables)"
        );
        self.r_nodes[r].variable = None;
        self.erase_variable_g_node(v);
    }

    /// `DCM2_g_node::erase` (0x5fb5b0) of a public variable `v`: the steps with a state in the port. The caller removes
    /// the link from the d node of a dimension variable. O(t) in the terms of the e nodes of the variable.
    ///
    /// 1. Each d node of the bond list (+168), from the head (the newest bond), gets slot 21 ([`Self::erase_d_node`]):
    ///    the d nodes of `DCM_add_dv`. Then each r node of the list of the radius bonds (+176), from the head, gets
    ///    slot 21 ([`Self::erase_r_node`]). Measured in the API model of the seed 137: the delete of the system
    ///    erases the distance 45 with the variable 48, and the `erased_node(1)` of the two `DCM_add_dv` d nodes of the
    ///    variable (the newest first) come before `erased_node(4)` of the variable.
    /// 2. Slot 43 (`DCM2_variable_g_node::erased_node`, 0xb7c600) sends `erased_node(4, v, av)` through
    ///    `DCM2_high_frustum_wrapper::erased_node` (0x61d610). That wrapper has no test of the internal bit. The test
    ///    of slot 55 and of the part parent (0x5fb96f thru 0x5fb989) is true for a public variable, and the call of
    ///    slot 43 is at 0x5fbc57.
    /// 3. The geometry (+208) goes. The cf list (+344) goes: for each cf node, slot 57 of its v node, then the erase
    ///    of the cf node. For the cf node of an e node, slot 57 is `DCM2_e_node::remove_reference` (0x458e00), which
    ///    removes the cf node from the stack of the e node and keeps the order of the other cf nodes.
    /// 4. The node leaves its list (`DCM2_node::erase`, 0x72ff80).
    ///
    /// The other objects of the original (the split data, the freedom +480, the origins, the type nodes, the depth, and
    /// the p list) are null or empty for a public variable.
    ///
    /// # Panics
    ///
    /// If `v` is not a public variable, or if it has a part child (task B.2), and for the panics of
    /// [`Self::erase_d_node`] and [`Self::erase_r_node`].
    pub(crate) fn erase_variable_g_node(&mut self, v: Id<GNode>) {
        let node = &self.g_nodes[v];
        assert!(
            node.public_variable.is_some(),
            "erase_variable_g_node: the node is not a public variable"
        );
        assert!(
            node.part_children.is_empty(),
            "DCM2_g_node::erase (0x5fb5b0) of a variable with a part child comes with task B.2"
        );
        let bonds = node.bonds;
        while let Some(h) = self.bond_lists[bonds].head() {
            self.erase_d_node(self.bonds[h].d_node);
        }
        if let Some(list) = self.g_nodes[v].radius_bonds.take() {
            while let Some(h) = self.radius_bond_lists[list].head() {
                self.erase_r_node(self.radius_bonds[h].r_node);
            }
            self.radius_bond_lists.remove(list);
        }
        let av = self.geometry(v).app;
        self.app.erased_node(NodeType::VNode, v_handle(v), av);
        self.remove_variable_g_node(v);
    }

    /// The part of `DCM2_g_node::erase` (0x5fb5b0) of [`Self::erase_variable_g_node`] after the `erased_node`
    /// callback: the cf list of the variable goes (`DCM2_cf_node_list::erase`, 0x2d5810, which removes each term from
    /// the stack of its e node), then the node leaves its list, and the erase frees the bond list, the geometry, and
    /// the node. O(e·t) in the e nodes of the variable and their terms.
    pub(crate) fn remove_variable_g_node(&mut self, v: Id<GNode>) {
        for e in self.public_variable(v).equations.clone() {
            if let Some(e_node) = self.e_nodes.get_mut(e) {
                e_node.terms.retain(|term| term.variable != v);
            }
        }
        move_to_list(&mut self.g_nodes, &mut self.g_lists, v, None, None);
        let node = self.g_nodes.remove(v).expect("a live variable");
        self.bond_lists.remove(node.bonds);
        self.geometries
            .remove(node.geometry)
            .expect("the geometry of a variable");
    }

    /// Slot 21 of a bond: `DCM2_h_node::erase` (0x61e200). The type class data (+72) and the two objects +80 and +88
    /// are null in the slice. An active bond (+52 is 0) decreases the active count (+16) of its list, and each bond
    /// decreases the count +20. Then the bond leaves its list. O(1).
    fn erase_bond(&mut self, h: Id<Bond>) {
        // The p node +88 (slot 168, `DCM2_p_node::erase`) goes before the object +80.
        if let Some(&p) = self.p_nodes.by_bond.get(&h) {
            self.erase_p_node(p);
        }
        let (g, passive) = (self.bonds[h].g_node, self.bonds[h].passive);
        let counts = &mut self.g_nodes[g].bond_counts.0;
        if !passive {
            counts[0] -= 1;
        }
        counts[1] -= 1;
        move_to_list(&mut self.bonds, &mut self.bond_lists, h, None, None);
        self.bonds.remove(h).expect("a live bond");
    }

    /// Slot 21 of an application r node: `DCM2_r_node::erase` (0x9437e0). O(k) in the application r nodes of the g
    /// node.
    ///
    /// The steps that have a state in the port, in the order of the original:
    ///
    /// 0. A cf node +128 (the variable of `DCM_add_vr`): `erase_from_v_node_erase` (0xb7fa60) of the variable, refer
    ///    to [`Self::erase_variable_of_r_node`]. The geometry of the node is not the type 24, thus the original does
    ///    not call `tidy_up_after_r_node_erase`.
    /// 1. `DCM2_g_node::on_radius_erase(g, r)` (0x5e54e0) for the g node of the constraint (+240): it removes the node
    ///    from the list of application v nodes.
    /// 2. Slot 21 of the radius bond (+120): `DCM2_ap_node::erase` (0x61e1e0). The active count (+16) of its list
    ///    decreases for an active bond (+52 is 0), and the count +20 always. Then the bond leaves its list.
    /// 3. `DCM2_high_frustum_wrapper::erased_node` (0x61d940) sends `erased_node(2, r, ar)` if the node is in the radius
    ///    list of its partition (+160 or +168) and the bit 0x2 of the byte +233 is 0.
    /// 4. `DCM2_v_node::erase` (0xb865d0) and `DCM2_node::erase`: the node leaves its list.
    ///
    /// The internal data of the dimension data is null in the slice.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::erase_variable_of_r_node`].
    pub(crate) fn erase_r_node(&mut self, r: Id<RNode>) {
        // Slot 21 of a `DCM2_int_patt_val_r_node` (0x7a6340) first writes null into +64 of its f node (+272).
        if let Some(f) = self.r_nodes[r].int_patt_val.and_then(|ipv| ipv.flip)
            && let Some(node) = self.f_nodes.get_mut(f)
        {
            node.r = None;
        }
        self.erase_variable_of_r_node(r);
        let (g, h) = (self.r_nodes[r].g_node, self.r_nodes[r].bond);
        remove_first(&mut self.g_nodes[g].app_r_nodes, &r);
        // The radius bond can be on a position child (`split_position`): the counts are the counts of its list.
        let owner = self.radius_bonds[h].g_node;
        let passive = self.radius_bonds[h].passive;
        let counts = &mut self.g_nodes[owner].radius_bond_counts.0;
        if !passive {
            counts[0] -= 1;
        }
        counts[1] -= 1;
        move_to_list(&mut self.radius_bonds, &mut self.radius_bond_lists, h, None, None);
        self.radius_bonds.remove(h).expect("a live radius bond");
        let list = self.r_nodes[r].links.list_field();
        let in_radius_list = list.is_some_and(|list| {
            self.partition_list
                .iter()
                .any(|&p| self.partitions[p].radii == Some(list))
        });
        if in_radius_list {
            let ar = self.r_nodes[r].app;
            self.app.erased_node(NodeType::RNode, r_handle(r), ar);
        }
        move_to_list(&mut self.r_nodes, &mut self.r_lists, r, None, None);
        self.r_nodes.remove(r).expect("a live r node");
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::{DType, SolvingMode};

    use super::*;
    use crate::model::list::nodes_of;
    use crate::system::test_app::{Shape, TestApp};

    /// Make a system with the fixed point 1, the point 2, the circle 3, the free point 4, the distances 10 (1 to 2)
    /// and 12 (2 to 3), and the radius 11 on the circle. Return the system and the four g nodes.
    fn system() -> (System<TestApp>, [Id<GNode>; 4]) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Point([0.0, 0.0])),
            (2, Shape::Point([3.0, 4.0])),
            (3, Shape::Circle([5.0, 9.0], 1.5)),
            (4, Shape::Point([-7.0, 2.0])),
        ]);
        app.dimensions.insert(10, (DType::Distance, 5.0));
        app.dimensions.insert(11, (DType::Radius, 2.0));
        app.dimensions.insert(12, (DType::Distance, 6.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3, 4].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"));
        s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a distance");
        s.add_r(AppPtr::from_addr(11), g[2]).expect("a radius");
        s.add_d(AppPtr::from_addr(12), g[1], g[2]).expect("a distance");
        s.fix(g[0]);
        s.app.take_log();
        (s, g)
    }

    /// Return the application pointers of the nodes of the dimension list of main.
    fn dimensions(s: &System<TestApp>) -> Vec<usize> {
        nodes_of(&s.d_nodes, &s.d_lists, s.partitions[s.main].dimensions)
            .into_iter()
            .map(|d| s.d_nodes[d].app.addr())
            .collect()
    }

    #[test]
    fn remove_first_keeps_the_order_and_removes_one_entry() {
        let mut list = vec![1, 2, 3, 2];
        remove_first(&mut list, &2);
        assert_eq!(list, [1, 3, 2]);
        remove_first(&mut list, &9);
        assert_eq!(list, [1, 3, 2]);
    }

    #[test]
    fn only_a_node_with_no_relation_is_isolated() {
        let (s, g) = system();
        assert_eq!(g.map(|g| s.isolated(g)), [false, false, false, true]);
    }

    #[test]
    fn the_erase_of_an_isolated_node_erases_the_soft_references_to_it() {
        use crate::system::soft_reference::{BodyFreedom, SoftReference};
        let (mut s, g) = system();
        let p = s.partition_of(g[3]);
        let to = |node, first| SoftReference {
            node,
            freedom: BodyFreedom {
                first,
                ..BodyFreedom::default()
            },
            rotate: false,
        };
        let identity = crate::model::transform::Transform2d::IDENTITY;
        let kept = to(g[0], Some((g[1], identity)));
        s.partitions[p].soft_references = vec![to(g[3], None), kept, to(g[0], Some((g[3], identity)))];
        s.erase_g(g[3]);
        assert_eq!(s.partitions[p].soft_references, [kept]);
    }

    #[test]
    fn the_partition_of_an_r_node_is_the_owner_of_its_radius_list() {
        let (s, g) = system();
        let r = s.g_nodes[g[2]].app_r_nodes[0];
        assert_eq!(s.partition_of_r(r), s.main);
    }

    #[test]
    fn the_erase_of_a_g_node_erases_its_d_nodes_from_the_head_then_its_r_nodes_then_the_node() {
        let (mut s, g) = system();
        let geometries = s.geometries.len();
        s.erase_g(g[2]);
        // The bond list of the circle holds the last bond first: the distance 12. Then the radius 11, then the circle.
        assert_eq!(
            s.app.take_log(),
            ["erased_node(1, 12)", "erased_node(2, 11)", "erased_node(0, 3)"]
        );
        assert!(!s.g_nodes.contains(g[2]));
        assert_eq!(s.geometries.len(), geometries - 1);
        assert!(s.r_nodes.is_empty() && s.radius_bonds.is_empty());
        assert_eq!(dimensions(&s), [10]);
        // The point 2 keeps only the bond of the distance 10, and its two counts decrease by 1.
        assert_eq!(s.g_nodes[g[1]].app_d_nodes.len(), 1);
        assert_eq!(nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g[1]].bonds).len(), 1);
        assert_eq!(s.g_nodes[g[1]].bond_counts.0, [1, 1]);
        // The partition reset ran, and the main partition does not go on the repartition stack.
        assert_eq!(s.partitions[s.main].changed_status, 4);
        assert!(s.repartition.is_empty());
    }

    #[test]
    fn the_erase_of_an_isolated_g_node_keeps_the_solve_state() {
        let (mut s, g) = system();
        s.re_evaluate(true, SolvingMode::StandardSolve);
        s.app.take_log();
        let p = s.partition_of(g[3]);
        let e_status = s.partitions[p].e_status;
        assert_ne!(e_status, 0, "the solve leaves the partition solved");
        s.partitions[p].state_check = Some((1, vec![g[3], g[0], g[3]]));
        s.erase_g(g[3]);
        assert_eq!(s.app.take_log(), ["erased_node(0, 4)"]);
        let partition = &s.partitions[p];
        assert_eq!(partition.e_status, e_status);
        assert_eq!(partition.state_check, Some((1, vec![g[0]])));
        assert_eq!(partition.changed_status, 4);
        assert!(!partition.balance_valid);
        assert!(s.re_evaluate_checker.is_none() && s.dynamic_checker.is_none());
    }

    #[test]
    fn the_erase_of_a_d_node_removes_its_bonds_and_pushes_its_partition() {
        let (mut s, g) = system();
        s.re_evaluate(true, SolvingMode::StandardSolve);
        s.app.take_log();
        let d = s.g_nodes[g[0]].app_d_nodes[0];
        let p = s.partition_of_d(d);
        s.erase_d(d);
        assert_eq!(s.app.take_log(), ["erased_node(1, 10)"]);
        assert!(!s.d_nodes.contains(d));
        assert!(s.g_nodes[g[0]].app_d_nodes.is_empty() && s.isolated(g[0]));
        assert_eq!(s.g_nodes[g[0]].bond_counts.0, [0, 0]);
        // The reset makes the partition unsolved, and the partition (not main) goes on the repartition stack.
        assert_ne!(
            p, s.main,
            "the solve puts the constrained nodes into a partition other than main"
        );
        assert_eq!(s.partitions[p].e_status, 0);
        assert!(s.repartition.contains(&p));
    }

    #[test]
    fn the_erase_of_a_bond_decreases_the_active_count_only_for_an_active_bond() {
        let (mut s, g) = system();
        let [first, second] = s.d_nodes[s.g_nodes[g[1]].app_d_nodes[0]].bonds;
        s.bonds[first].passive = true;
        s.g_nodes[g[0]].bond_counts.0 = [0, 1];
        s.erase_bond(first);
        assert_eq!(s.g_nodes[g[0]].bond_counts.0, [0, 0]);
        s.erase_bond(second);
        assert_eq!(s.g_nodes[g[1]].bond_counts.0, [1, 1]);
        assert!(!s.bonds.contains(first) && !s.bonds.contains(second));
    }

    #[test]
    fn the_erase_of_an_r_node_does_not_push_its_partition() {
        let (mut s, g) = system();
        s.re_evaluate(true, SolvingMode::StandardSolve);
        s.app.take_log();
        let r = s.g_nodes[g[2]].app_r_nodes[0];
        let p = s.partition_of_r(r);
        assert_ne!(
            p, s.main,
            "the solve puts the constrained nodes into a partition other than main"
        );
        s.erase_r(r);
        assert_eq!(s.app.take_log(), ["erased_node(2, 11)"]);
        assert!(!s.repartition.contains(&p));
        assert!(s.g_nodes[g[2]].app_r_nodes.is_empty());
        assert_eq!(s.g_nodes[g[2]].radius_bond_counts.0, [0, 0]);
        // The erase of an r node keeps the list of the radius bonds of its g node.
        assert!(s.g_nodes[g[2]].radius_bonds.is_some());
        assert_eq!((s.partitions[p].e_status, s.partitions[p].changed_status), (0, 4));
    }

    /// Return the text of the panic of a call that must stop.
    ///
    /// # Panics
    ///
    /// If the call did not stop.
    fn panic_text(result: std::thread::Result<()>) -> String {
        let payload = result.expect_err("the call stops");
        payload
            .downcast_ref::<String>()
            .cloned()
            .or_else(|| payload.downcast_ref::<&str>().map(|text| (*text).to_owned()))
            .unwrap_or_default()
    }

    /// Make the measure system of `x2_comsol_measure`: the fixed points 1 and 4, their coincident copies 2 and 5 (the
    /// COINCIDENT 3 and 6), the DISTANCE 7 between the copies, and the variable 8 of the distance. Return the system
    /// after a solve, and the four g nodes.
    fn measure() -> (System<TestApp>, [Id<GNode>; 4]) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Point([1.336_931_687_685_298_4, 0.2])),
            (2, Shape::Point([1.336_931_687_685_298_4, 0.2])),
            (4, Shape::Point([2.0, 1.0])),
            (5, Shape::Point([2.0, 1.0])),
        ]);
        app.dimensions.insert(3, (DType::Coincident, 0.0));
        app.dimensions.insert(6, (DType::Coincident, 0.0));
        app.dimensions.insert(7, (DType::Distance, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 4, 5].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
        s.fix(g[0]);
        s.fix(g[2]);
        s.add_d(AppPtr::from_addr(3), g[0], g[1]).expect("a coincident");
        s.add_d(AppPtr::from_addr(6), g[2], g[3]).expect("a coincident");
        let d = s.add_d(AppPtr::from_addr(7), g[1], g[3]).expect("a distance");
        s.add_vd(AppPtr::from_addr(8), d);
        s.re_evaluate(true, SolvingMode::StandardSolve);
        s.app.take_log();
        (s, g)
    }

    #[test]
    fn the_erase_of_a_g_node_erases_the_variable_of_its_distance_before_the_distance() {
        let (mut s, g) = measure();
        let v = s.dimension_variables.values().copied().next().expect("the variable");
        let logs: Vec<Vec<String>> = g
            .iter()
            .map(|&node| {
                s.erase_g(node);
                s.app.take_log()
            })
            .collect();
        // The records of `x2_comsol_measure`, the entries 396 thru 411.
        assert_eq!(
            logs,
            [
                vec!["erased_node(1, 3)", "erased_node(0, 1)"],
                vec!["erased_node(4, 8)", "erased_node(1, 7)", "erased_node(0, 2)"],
                vec!["erased_node(1, 6)", "erased_node(0, 4)"],
                vec!["erased_node(0, 5)"],
            ]
        );
        assert!(!s.g_nodes.contains(v) && s.dimension_variables.is_empty());
        assert!(s.g_nodes.is_empty() && s.d_nodes.is_empty() && s.geometries.is_empty());
        assert_eq!(s.bond_lists.len(), 0, "the erase of each g node removes its bond list");
        assert!(s.delete().take_log().is_empty());
    }

    #[test]
    fn the_erase_of_the_variable_of_a_d_node_removes_its_terms_from_the_e_nodes() {
        let (mut s, g) = measure();
        let v = s.dimension_variables.values().copied().next().expect("the variable");
        s.app.equations.insert(9, (0, -1.0));
        let e = s.add_e(AppPtr::from_addr(9)).expect("a linear equation");
        assert_eq!(s.add_v_to_e(AppPtr::NULL, e, v), 1);
        s.app.take_log();
        let text = panic_text(std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            s.erase_g(g[1]);
        })));
        assert!(text.contains("remove_reference"), "{text}");
        // The helper of the delete removes the term of the variable and sends the callback of the variable.
        let (mut s, _) = measure();
        let v = s.dimension_variables.values().copied().next().expect("the variable");
        s.app.equations.insert(9, (0, -1.0));
        let e = s.add_e(AppPtr::from_addr(9)).expect("a linear equation");
        s.add_v_to_e(AppPtr::NULL, e, v);
        s.app.take_log();
        s.dimension_variables.clear();
        s.erase_variable_g_node(v);
        assert_eq!(s.app.take_log(), ["erased_node(4, 8)"]);
        assert!(s.e_nodes[e].terms.is_empty() && !s.g_nodes.contains(v));
    }

    #[test]
    fn the_erase_of_a_g_node_term_of_an_e_node_stops() {
        let text = panic_text;
        let (mut s, _) = measure();
        let v = s.dimension_variables.values().copied().next().expect("the variable");
        let stop = text(std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            s.erase_g(v);
        })));
        assert!(stop.contains("0xb7f840"), "{stop}");
        let (mut s, g) = measure();
        s.app.equations.insert(9, (1, 0.0));
        let e = s.add_e(AppPtr::from_addr(9)).expect("a non-linear equation");
        assert_eq!(s.add_g_to_e(AppPtr::NULL, e, g[0]), 1);
        s.app.take_log();
        let stop = text(std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            s.erase_g(g[0]);
        })));
        assert!(stop.contains("remove_reference"), "{stop}");
        // A g node with no term continues in the system with the equation.
        let (mut s, g) = measure();
        s.app.equations.insert(9, (1, 0.0));
        let e = s.add_e(AppPtr::from_addr(9)).expect("a non-linear equation");
        s.add_g_to_e(AppPtr::NULL, e, g[0]);
        s.app.take_log();
        s.erase_g(g[2]);
        assert_eq!(s.app.take_log(), ["erased_node(1, 6)", "erased_node(0, 4)"]);
        assert!(!s.g_nodes.contains(g[2]));
    }

    #[test]
    fn a_solve_after_the_erase_of_a_d_node_and_of_a_g_node_runs() {
        let (mut s, g) = system();
        s.re_evaluate(true, SolvingMode::StandardSolve);
        let d = s.g_nodes[g[0]].app_d_nodes[0];
        s.erase_d(d);
        s.re_evaluate(true, SolvingMode::StandardSolve);
        s.erase_g(g[1]);
        s.re_evaluate(true, SolvingMode::StandardSolve);
        s.app.take_log();
        // The delete erases the remaining nodes: the r node first, then the g nodes 1, 3, and 4 in a list order.
        let mut log = s.delete().take_log();
        assert_eq!(log.first().map(String::as_str), Some("erased_node(2, 11)"));
        log.sort();
        assert_eq!(
            log,
            [
                "erased_node(0, 1)",
                "erased_node(0, 3)",
                "erased_node(0, 4)",
                "erased_node(2, 11)"
            ]
        );
    }
}
