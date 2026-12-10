//! The rules of `prune_overconstrained` (0x644410) for the offset curves. Each rule acts only if the global data
//! counts an offset geometry (+36). The port has the walks of each rule and the tests that decide if the rule acts. A
//! rule that can act on a model of the port stops by name, with its address and the task C.1ew, where the action has
//! no port.

use dcm_frustum::app::Application;

use super::nodes::{FixedState, GNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::status::NodeStatus;

impl<F: Application> System<F> {
    /// `DCM2_process_offset_angle_constraints(unknown_list, global_data)` (0xa36b40, decompiled line 660 of
    /// `prune_overconstrained`). The result is `true` if the rule changed the graph. O(n·b) for n nodes and b bonds.
    ///
    /// With an offset count (+36) that is not 0, each offset node (slot 12 of the node data) of the unknown list with
    /// an internal status other than 2 gets the walk of `store_all_active(4, 5)` (0x5eaf30) and `store_all_active(1)`
    /// (0x5ea880): its active PARALLEL, PERPENDICULAR, and ANGLE bonds, on one stack. The loop reads the stack from the
    /// top (the ANGLE bonds first). For each bond whose d node D has the bit 1 of +296 clear, the roots of the two
    /// offset trees (slot 13 of the node data) give the identity classes (+144). The flag `result` holds over the
    /// whole rule:
    ///
    /// - The same class (more than 0): a PARALLEL D gets `prune(14)` (slot 58), whose result becomes `result`, only
    ///   while `result` is `false`. An ANGLE or a PERPENDICULAR D gives the internal status 2 to the partner (slot 29).
    /// - Different classes: a D that is not an ANGLE gets `prune(14)`. If the prune succeeds, `make_constraint(type of
    ///   D, root of the partner, null, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0) on the root of the node
    ///   joins the two roots with a d node of the system dimension list (+144), `copy_pp_alignment_from` (0x384c30)
    ///   gives it the pp alignment of D, and `result` becomes `true`.
    ///
    /// # Panics
    ///
    /// As [`Self::prune_d_node`] and [`Self::make_parallel_class_constraint`].
    pub(crate) fn process_offset_angle_constraints(&mut self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.offsets == 0 {
            return false;
        }
        let mut result = false;
        let unknown = self.partitions[p].unknown;
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if self.s_status(g) == 2 || self.g_nodes[g].offset_parent.is_none() {
                continue;
            }
            let mut stack = Vec::new();
            let kinds = (ConstraintKind::PARALLEL, ConstraintKind::PERPENDICULAR);
            self.store_active_bonds_of_kinds(g, kinds, None, &mut stack);
            self.store_active_bonds_of_kind(g, ConstraintKind::ANGLE, None, &mut stack);
            for &h in stack.iter().rev() {
                let d = self.bonds[h].d_node;
                if self.d_nodes[d].flags & 2 != 0 {
                    continue;
                }
                let partner = self.other_node(h);
                let (root, partner_root) = (self.offset_root(g), self.offset_root(partner));
                let class = self.g_nodes[root].identity_class;
                let kind = self.d_nodes[d].kind;
                if class > 0 && class == self.g_nodes[partner_root].identity_class {
                    if kind == ConstraintKind::PARALLEL {
                        if !result {
                            result = self.prune_d_node(d, NodeStatus::Pruned);
                        }
                    } else {
                        self.set_g_status(partner, 2);
                    }
                } else if kind != ConstraintKind::ANGLE && self.prune_d_node(d, NodeStatus::Pruned) {
                    let list = self.partitions[p].system_dimensions;
                    let new = self.make_parallel_class_constraint(p, root, partner_root, kind, list);
                    self.copy_pp_alignment_from(new, d);
                    result = true;
                }
            }
        }
        result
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
                // The first tests of the two cases need a circle with a concentric point at the other end. A port of
                // the two cases (task C.1oo) lets the matrix model of the seed 2397 past the stop (`gdb`: no prune of
                // the two cases), and that model then differs at the entry 394 in the first `re_evaluate`: the
                // original resolves the internal point before the offset curve 0xdc00170 (the type 21), and gives the
                // spline 0xdc00120 the resolvable code 23 (`DCM2_local_subdiagram::mark_resolved`, then
                // `estimate_size` with `DCM2_lines_intersect`). The port resolves the offset curve first and gives
                // the spline the code 4. Thus each TANGENT with an end in a tree with offsets stops here.
                let in_tree = |r: Id<GNode>| !self.g_nodes[r].offsets.is_empty();
                if self.d_nodes[d].kind == ConstraintKind::TANGENT && (in_tree(r1) || in_tree(r2)) {
                    stop("prune_offset_bonds_case_3 or _5 (0xa00980, 0xa112f0)");
                }
            }
        }
    }

    /// `DCM2_imply_prune_from_offsets_case4::valid_seed(g)` (0xa0b730): `true` for a spline base `g` (the type 5)
    /// that is rigid in effect, has no extension, has limits, and has an offset. O(n) in the control points.
    ///
    /// 1. A type other than 5 gives `false`.
    /// 2. A spline that is not fixed (+140 is not 0) must be fixed in effect: its fixed info (`fixed_info`, the
    ///    partition +2680) is fixed, or [`Self::case4_effectively_fixed`] holds, or it is in a set of the type 10, or
    ///    slot 24 of its node data (`rigid`, the rigidity 0) is true. Else `false`.
    /// 3. A lower or an upper extension (slots 108 and 109) gives `false`, after a call of slot 70 that has no effect.
    ///    The port has no extension of a spline.
    /// 4. Slot 70 (`has_limits`) of the geometry gives `false` for a periodic spline.
    /// 5. The result is `n_offsets() != 0`.
    fn case4_valid_seed(&self, g: Id<GNode>) -> bool {
        if self.geometry(g).kind != GeometryKind::SPLINE {
            return false;
        }
        if self.g_nodes[g].fixed != FixedState::FIXED {
            let info_fixed = self.fixed_info(g).is_some_and(|info| self.fixed_info_fixed(&info));
            let rigid_set = self.my_set(g).is_some_and(|s| self.geometry(s).kind.0 == 10);
            if !info_fixed && !self.case4_effectively_fixed(g) && !rigid_set && self.spline(g).rigidity != 0 {
                return false;
            }
        }
        !self.spline(g).periodic && !self.g_nodes[g].offsets.is_empty()
    }

    /// `DCM2_imply_prune_from_offsets_case4::effectively_fixed(g)` (0xa01650, the spline part of 0xa0b960): `true` if
    /// each control point of the spline `g` (slot 33 of the node data, from the index 0) is fixed (+140 is 0), has a
    /// fixed info that is fixed, or is a spline that is effectively fixed. A spline with no control point gives
    /// `true`, and a missing control g node gives `false`. O(n) in the control points.
    fn case4_effectively_fixed(&self, g: Id<GNode>) -> bool {
        for i in 0..self.spline(g).control_nodes.len() {
            let Some(cp) = self.control_point(g, i) else {
                return false;
            };
            let fixed = self.g_nodes[cp].fixed == FixedState::FIXED
                || self.fixed_info(cp).is_some_and(|info| self.fixed_info_fixed(&info));
            if !fixed && (self.geometry(cp).kind != GeometryKind::SPLINE || !self.case4_effectively_fixed(cp)) {
                return false;
            }
        }
        true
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
    /// base curve) gets the cases of the function ([`Self::constraints_implied_by_offsets_of_base`]):
    ///
    /// - `imply_from_offsets_case_1` (0xa1bdd0), `imply_from_offsets_case_2` (0xa01750, imply form), and
    ///   `imply_prune_from_offsets_case_3` (0xa1e360): refer to the module `offset_implied`.
    /// - `DCM2_imply_prune_from_offsets_case4::process` (0xa0cda0): a spline base (`valid_seed`, 0xa0b730).
    /// - `prune_offsets_case_1` (0x9ffdb0, prune form): more than two nodes in the tree of the base and of its offsets
    ///   with an internal status other than 11 (`gather_offset_tree(.., false, false)`).
    /// - `prune_offsets_case_3` and `_4` (0x9fea00, 0xa12530, prune form): a COINCIDENT bond of the base.
    ///
    /// Then, in the prune form, each d node of the d node list that is not passive at its two bonds and is an internal
    /// equal distance gets `prune_offsets_case_2` (0x9fbf10), which needs more than one offset geometry (+36).
    ///
    /// The port has the tests of the needs of case 4 and of the prune cases. A model with one of them stops by name:
    /// their actions have no port.
    ///
    /// # Panics
    ///
    /// If case 4 or a prune case can act (task C.1ew), and for the panics of the cases 1 thru 3.
    pub(crate) fn constraints_implied_by_offsets(&mut self, p: Id<Partition>, prune: bool) -> bool {
        let offsets = self.partitions[p].global_data.offsets;
        if offsets == 0 {
            return false;
        }
        let list = (!prune).then_some(self.partitions[p].system_dimensions);
        let mut result = false;
        let unknown = self.partitions[p].unknown;
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if !(3..=6).contains(&self.geometry(g).kind.0) || self.g_nodes[g].offsets.is_empty() {
                continue;
            }
            result = self.constraints_implied_by_offsets_of_base(p, g, list, result);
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
        result
    }

    /// `DCM2_imply_prune_from_offsets_case4::process(g, list)` (0xa0cda0) of the base curve `g`: `false` if `g` is not
    /// a valid seed ([`Self::case4_valid_seed`]). O(n) in the control points.
    ///
    /// # Panics
    ///
    /// For a valid seed: `gather_offset_constrained_circles` (0xa0bb90) and the rest of the case have no port (task
    /// C.1ew).
    pub(crate) fn case4_process(&mut self, g: Id<GNode>) -> bool {
        assert!(
            !self.case4_valid_seed(g),
            "DCM2_imply_prune_from_offsets_case4::gather_offset_constrained_circles (0xa0bb90) of a valid spline seed \
             has no port (task C.1ew)"
        );
        false
    }

    /// `prune_offsets_case_1(g)` (0x9ffdb0, static) of the base curve `g`: `false` if the tree of `g` and of its
    /// offsets with an internal status other than 11 has two nodes or less. O(n) in the tree.
    ///
    /// # Panics
    ///
    /// For a tree of more than two nodes: the case has no port (task C.1ew).
    pub(crate) fn prune_offsets_case_1(&mut self, g: Id<GNode>) -> bool {
        let tree = 1 + self
            .offset_tree(g)
            .into_iter()
            .filter(|&o| self.s_status(o) != 11)
            .count();
        assert!(
            tree <= 2,
            "prune_offsets_case_1 (0x9ffdb0) of an offset tree with {tree} nodes has no port (task C.1ew)"
        );
        false
    }

    /// `true` if a bond of the bond list of `g` (also a passive bond) has a COINCIDENT d node. O(b).
    fn has_coincident_bond(&self, g: Id<GNode>) -> bool {
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .any(|h| self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::COINCIDENT)
    }

    /// `prune_offsets_case_3(g)` (0x9fea00, static) of the base curve `g`: `false` for a base with no COINCIDENT bond.
    /// O(b).
    ///
    /// # Panics
    ///
    /// For a base with a COINCIDENT bond: the case has no port (task C.1ew).
    pub(crate) fn prune_offsets_case_3(&mut self, g: Id<GNode>) -> bool {
        assert!(
            !self.has_coincident_bond(g),
            "prune_offsets_case_3 and _4 (0x9fea00, 0xa12530) of a base curve with a COINCIDENT bond have no port \
             (task C.1ew)"
        );
        false
    }

    /// `prune_offsets_case_4(g)` (0xa12530, static) of the base curve `g`: `false` for a base with no COINCIDENT bond.
    /// O(b).
    ///
    /// # Panics
    ///
    /// For a base with a COINCIDENT bond: the case has no port (task C.1ew).
    pub(crate) fn prune_offsets_case_4(&mut self, g: Id<GNode>) -> bool {
        self.prune_offsets_case_3(g)
    }
}
