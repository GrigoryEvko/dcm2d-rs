//! The rules of `prune_overconstrained` (0x644410) for the offset curves. Each rule acts only if the global data
//! counts an offset geometry (+36). The port has the walks of each rule and the tests that decide if the rule acts. A
//! rule that can act on a model of the port stops by name, with its address and the task C.1ew, where the action has
//! no port.

use dcm_frustum::app::Application;

use super::nodes::GNode;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

impl<F: Application> System<F> {
    /// `DCM2_process_offset_angle_constraints(unknown_list, global_data)` (0xa36b40, decompiled line 660 of
    /// `prune_overconstrained`). The result is `true` if the rule changed the graph. O(n·b) for n nodes and b bonds.
    ///
    /// With an offset count (+36) that is not 0, each offset node (slot 12 of the node data) of the unknown list with
    /// an internal status other than 2 gets the walk of `store_all_active(4, 5)` and `store_all_active(1)`: its active
    /// PARALLEL, PERPENDICULAR, and ANGLE bonds. For each bond whose d node has the bit 1 of +296 clear, the roots of
    /// the two offset trees (slot 13 of the node data) give the identity classes (+144):
    ///
    /// - The same class (more than 0): a PARALLEL d node gets `prune(14)` (slot 58), and the other types set the
    ///   internal status 2 of the partner (slot 29).
    /// - Different classes: a d node that is not an ANGLE gets `prune(14)`, and a new constraint of its type joins the
    ///   two roots (`make_constraint`, 0x5f12d0).
    ///
    /// # Panics
    ///
    /// If the rule acts: the three actions have no port (task C.1ew).
    pub(crate) fn process_offset_angle_constraints(&mut self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.offsets == 0 {
            return false;
        }
        let unknown = self.partitions[p].unknown;
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if self.s_status(g) == 2 || self.g_nodes[g].offset_parent.is_none() {
                continue;
            }
            let mut stack = Vec::new();
            let kinds = [
                ConstraintKind::PARALLEL,
                ConstraintKind::PERPENDICULAR,
                ConstraintKind::PARALLEL,
            ];
            self.store_all_active_of_kinds(g, kinds, None, &mut stack);
            let angles = [ConstraintKind::ANGLE; 3];
            self.store_all_active_of_kinds(g, angles, None, &mut stack);
            for h in stack {
                let d = self.bonds[h].d_node;
                if self.d_nodes[d].flags & 2 != 0 {
                    continue;
                }
                let partner = self.other_node(h);
                let class = self.g_nodes[self.offset_root(g)].identity_class;
                let same = class > 0 && class == self.g_nodes[self.offset_root(partner)].identity_class;
                assert!(
                    !same && self.d_nodes[d].kind == ConstraintKind::ANGLE,
                    "DCM2_process_offset_angle_constraints (0xa36b40) acts on a d node of the type {}: the prune and \
                     the new constraint have no port (task C.1ew)",
                    self.d_nodes[d].kind.0
                );
            }
        }
        false
    }

    /// `DCM2_prune_offset_equal_distances(unknown_list, global_data, dlist)` (0x8e2110): the imply form (decompiled line
    /// 1331, `imply` set, with `system_dimension_list`) or the prune form (line 1691, with no d node list). The result
    /// is `true` if the rule acted. O(n·b²) for n nodes and b bonds.
    ///
    /// `DCM2_offset_eqd_occ_search` (`process_list`, 0x8df380) takes each node of the unknown list whose alias is 3
    /// (`an_alias_parametric`, 0x591380: the types 3 thru 6 and 18 thru 21). Each offset A′ of such a base A gets
    /// `find_offset_eqd_diamonds(A, A′)` (0x8e0ce0), if A and A′ are not of one identity class and
    /// `is_base_offset_pair(A, A′)` (0x8dda30) holds: the identity class of the root of A′ is the class of A (more than
    /// 0). The walk then needs an edge connection of A or of an identical of A: an active COINCIDENT to a point with a
    /// second active COINCIDENT to a curve (`DCM2_ec_coi_pts::find_connections`, 0x8de560), or an active TANGENT or
    /// type 40 bond (`DCM2_ec_tangent::find_connections`, 0x8defe0).
    ///
    /// The port has the walk to the edge connections. A base with an edge connection stops by name: the diamonds of the
    /// rule (a new EQUAL_DISTANCE, a new TANGENT, and the prunes) have no port.
    ///
    /// # Panics
    ///
    /// For a base curve with an offset and an edge connection (task C.1ew).
    pub(crate) fn prune_offset_equal_distances(&mut self, p: Id<Partition>, imply: bool) -> bool {
        let unknown = self.partitions[p].unknown;
        for a in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if self.geometry(a).is_not_geometry() || self.geometry(a).kind.class_alias() != GeometryKind::ELLIPSE {
                continue;
            }
            let class = self.g_nodes[a].identity_class;
            for offset in self.g_nodes[a].offsets.clone() {
                if class > 0 && self.g_nodes[offset].identity_class == class {
                    continue;
                }
                if !(class > 0 && self.g_nodes[self.offset_root(offset)].identity_class == class) {
                    continue;
                }
                assert!(
                    !self.has_edge_connection(a),
                    "DCM2_prune_offset_equal_distances (0x8e2110, {} form) of a base curve with an edge connection \
                     has no port (task C.1ew)",
                    if imply { "imply" } else { "prune" }
                );
            }
        }
        false
    }

    /// `true` if `a` or a node identical to it (through the identity bonds) has an edge connection of
    /// `DCM2_offset_eqd_occ_search`: an active COINCIDENT to a point that has a different active COINCIDENT, or an
    /// active TANGENT or type 40 bond. The test is wider than the curve tests of `DCM2_ec_coi_pts` (0x8de560): a
    /// model that passes it gets no edge connection. O(b²) in the bonds.
    fn has_edge_connection(&self, a: Id<GNode>) -> bool {
        let mut stack = vec![a];
        let mut seen = vec![a];
        while let Some(g) = stack.pop() {
            for h in self.active_bonds(g) {
                let d = self.bonds[h].d_node;
                let other = self.other_node(h);
                if self.d_nodes[d].flags & 1 != 0 {
                    if !seen.contains(&other) {
                        seen.push(other);
                        stack.push(other);
                    }
                    continue;
                }
                match self.d_nodes[d].kind {
                    ConstraintKind::TANGENT | ConstraintKind(40) => return true,
                    ConstraintKind::COINCIDENT if self.geometry(other).kind == GeometryKind::POINT => {
                        let more = self.active_bonds(other).into_iter().any(|k| {
                            k != self.bonds[h].pair.unwrap_or(k)
                                && self.d_nodes[self.bonds[k].d_node].kind == ConstraintKind::COINCIDENT
                        });
                        if more {
                            return true;
                        }
                    }
                    _ => {}
                }
            }
        }
        false
    }

    /// `DCM2_prune_bonds_between_offsets(unknown_list, dimension_list, system_dimension_list, global_data)` (0xa11af0,
    /// decompiled line 1648). The caller does not read a result. O(n·b) for n nodes and b bonds.
    ///
    /// With an offset count (+36) that is not 0, the cases of the function act only on these shapes (the bonds count
    /// with no test of the status or of the passive flag, as `store_all_active` 0x5ea880 does):
    ///
    /// - `prune_offset_bonds_case_1` (0x9fdd70): a base curve (the types 3 thru 6 with offsets) with a COINCIDENT and a
    ///   TANGENT.
    /// - `prune_offset_bonds_case_6` (0xa040b0): more than one offset geometry (+36), more than one circle (+12), and
    ///   more than two nodes in the tree of a base without its RESOLVED offsets.
    /// - `prune_offset_bonds_case_7` (0x9fd2c0): a fixed base curve with a COINCIDENT.
    /// - `prune_offset_bonds_case_4` (0x9ff160): a base curve with more than one offset and an internal equal distance.
    /// - `prune_offset_bonds_case_2` (0xa00dc0): an internal equal distance of the system dimension list, active at its
    ///   first bond, between two nodes of one offset tree.
    /// - `prune_offset_bonds_case_3` and `_5` (0xa00980, 0xa112f0): a TANGENT, active at its first bond, with an end in
    ///   an offset tree whose root has offsets.
    ///
    /// The port has these tests. A model with one of these shapes stops by name: the prunes and the status changes of
    /// the cases have no port.
    ///
    /// # Panics
    ///
    /// For a shape where a case can act (task C.1ew).
    pub(crate) fn prune_bonds_between_offsets(&mut self, p: Id<Partition>) {
        let data = &self.partitions[p].global_data;
        let (offsets, circles) = (data.offsets, data.circles);
        if offsets == 0 {
            return;
        }
        let stop = |case: &str| -> ! {
            panic!("{case} of DCM2_prune_bonds_between_offsets (0xa11af0) can act: it has no port (task C.1ew)")
        };
        let unknown = self.partitions[p].unknown;
        for b in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if !(3..=6).contains(&self.geometry(b).kind.0) || self.g_nodes[b].offsets.is_empty() {
                continue;
            }
            let kinds: Vec<ConstraintKind> = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[b].bonds)
                .into_iter()
                .map(|h| self.d_nodes[self.bonds[h].d_node].kind)
                .collect();
            let coincident = kinds.contains(&ConstraintKind::COINCIDENT);
            if coincident && kinds.contains(&ConstraintKind::TANGENT) {
                stop("prune_offset_bonds_case_1 (0x9fdd70)");
            }
            let tree = 1 + self
                .offset_tree(b)
                .into_iter()
                .filter(|&o| self.s_status(o) != 11)
                .count();
            if offsets > 1 && circles > 1 && tree > 2 {
                stop("prune_offset_bonds_case_6 (0xa040b0)");
            }
            if self.g_nodes[b].fixed == super::nodes::FixedState::FIXED && coincident {
                stop("prune_offset_bonds_case_7 (0x9fd2c0)");
            }
            let equal = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[b].bonds)
                .into_iter()
                .any(|h| self.an_internal_equal_distance(self.bonds[h].d_node));
            if self.g_nodes[b].offsets.len() > 1 && equal {
                stop("prune_offset_bonds_case_4 (0x9ff160)");
            }
        }
        let lists = [self.partitions[p].system_dimensions, self.partitions[p].dimensions];
        for (i, list) in lists.into_iter().enumerate() {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                let [h1, h2] = self.d_nodes[d].bonds;
                if self.bonds[h1].passive {
                    continue;
                }
                let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
                let (r1, r2) = (self.offset_root(g1), self.offset_root(g2));
                if i == 0 && self.an_internal_equal_distance(d) && r1 == r2 {
                    stop("prune_offset_bonds_case_2 (0xa00dc0)");
                }
                let in_tree = |r: Id<GNode>| !self.g_nodes[r].offsets.is_empty();
                if self.d_nodes[d].kind == ConstraintKind::TANGENT && (in_tree(r1) || in_tree(r2)) {
                    stop("prune_offset_bonds_case_3 or _5 (0xa00980, 0xa112f0)");
                }
            }
        }
    }

    /// `DCM2_mark_not_resolvable_offsets(dimension_list)` (0x76ac50, decompiled line 2226): with an offset count (+36)
    /// that is not 0, each DISTANCE (the type 0, not the effective type) between two nodes of one offset tree (the same
    /// root) whose two half spaces (+92, +96 of the dimension data) are the same and not 0 gets the internal status 2
    /// (`set_status(2, false)`, slot 29). O(n) in the d nodes of the list.
    pub(crate) fn mark_not_resolvable_offsets(&mut self, p: Id<Partition>) {
        if self.partitions[p].global_data.offsets == 0 {
            return;
        }
        let list = self.partitions[p].dimensions;
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            if self.d_nodes[d].kind != ConstraintKind::DISTANCE {
                continue;
            }
            let [h1, h2] = self.d_nodes[d].bonds;
            let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            let [s1, s2] = self.d_nodes[d].data.half_spaces;
            if self.offset_root(g1) == self.offset_root(g2) && s1 == s2 && s1 != 0 {
                self.set_d_status(d, 2);
            }
        }
    }

    /// `DCM2_constraints_implied_by_offsets(global_data, unknown_list, dlist, a4, a5)` (0xa1eb30): the imply form
    /// (decompiled line 1314, with a4 = a3 = `system_dimension_list` and a5 = the r node list) or the prune form (line
    /// 2099, with a4 = a5 = null, `prune` set). The result is `true` if a rule acted. O(n·b) for n nodes and b bonds.
    ///
    /// With an offset count (+36) that is not 0, each node of the unknown list of the types 3 thru 6 with an offset (a
    /// base curve) gets the cases of the function. Each case needs one of these:
    ///
    /// - `imply_from_offsets_case_1` (0xa1bdd0): a TANGENT bond of the base to a line.
    /// - `imply_from_offsets_case_2` (0xa01750) and `imply_prune_from_offsets_case_3` (0xa1e360): a circle with a
    ///   TANGENT bond to the base and to an offset (`tangent_to_common_circle`, 0x9fbd90).
    /// - `DCM2_imply_prune_from_offsets_case4::process` (0xa0cda0): a spline base (`valid_seed`, 0xa0b730).
    /// - `prune_offsets_case_1` (0x9ffdb0, prune form): more than two nodes in the tree of the base and of its offsets
    ///   with an internal status other than 11 (`gather_offset_tree(.., false, false)`).
    /// - `prune_offsets_case_3` and `_4` (0x9fea00, 0xa12530, prune form): a COINCIDENT bond of the base.
    /// - `prune_offsets_case_2` (0x9fbf10, prune form): an internal equal distance of the d node list that is not
    ///   passive at its two bonds, with more than one offset geometry (+36).
    ///
    /// The port has the tests of these needs. A model with one of them stops by name: the actions (a PERPENDICULAR, an
    /// EQUAL_PARAMETER, a RADIUS r node, an EQUAL_RADIUS, and the prunes) have no port.
    ///
    /// # Panics
    ///
    /// If one of the cases can act (task C.1ew).
    pub(crate) fn constraints_implied_by_offsets(&mut self, p: Id<Partition>, prune: bool) -> bool {
        let offsets = self.partitions[p].global_data.offsets;
        if offsets == 0 {
            return false;
        }
        let unknown = self.partitions[p].unknown;
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if !(3..=6).contains(&self.geometry(g).kind.0) || self.g_nodes[g].offsets.is_empty() {
                continue;
            }
            let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds);
            let has = |s: &Self, kind: ConstraintKind| bonds.iter().any(|&h| s.d_nodes[s.bonds[h].d_node].kind == kind);
            assert!(
                !has(self, ConstraintKind::TANGENT),
                "DCM2_constraints_implied_by_offsets (0xa1eb30) of a base curve with a TANGENT bond (the cases 1 thru 3) \
                 has no port (task C.1ew)"
            );
            assert!(
                self.geometry(g).kind.0 != 5,
                "DCM2_imply_prune_from_offsets_case4 (0xa0cda0) of a spline base has no port (task C.1ew)"
            );
            if !prune {
                continue;
            }
            let tree = 1 + self
                .offset_tree(g)
                .into_iter()
                .filter(|&o| self.s_status(o) != 11)
                .count();
            assert!(
                tree <= 2,
                "prune_offsets_case_1 (0x9ffdb0) of an offset tree with {tree} nodes has no port (task C.1ew)"
            );
            assert!(
                !has(self, ConstraintKind::COINCIDENT),
                "prune_offsets_case_3 and _4 (0x9fea00, 0xa12530) of a base curve with a COINCIDENT bond have no port \
                 (task C.1ew)"
            );
        }
        if prune && offsets > 1 {
            let system = self.partitions[p].system_dimensions;
            for d in nodes_of(&self.d_nodes, &self.d_lists, system) {
                let [h1, h2] = self.d_nodes[d].bonds;
                let passive = self.bonds[h1].passive && self.bonds[h2].passive;
                assert!(
                    passive || !self.an_internal_equal_distance(d),
                    "prune_offsets_case_2 (0x9fbf10) of an internal equal distance with more than one offset geometry \
                     has no port (task C.1ew)"
                );
            }
        }
        false
    }
}
