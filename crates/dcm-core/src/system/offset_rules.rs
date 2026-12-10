//! The rules of `prune_overconstrained` (0x644410) for the offset curves. Each rule acts only if the global data
//! counts an offset geometry (+36). The port has the walks of each rule and the tests that decide if the rule acts. A
//! rule that can act on a model of the port stops by name, with its address and the task C.1ew, where the action has
//! no port.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::{Bond, DNode, FixedState, GNode};
use super::offset_implied::is_circle;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::status::NodeStatus;

/// The ends of a TANGENT in `prune_offset_bonds_case_3` (0xa00980) and `prune_offset_bonds_case_5` (0xa112f0).
#[derive(Clone, Copy, Debug)]
struct OffsetCircleEnds {
    /// The end in the offset tree (case 3) or the end with offsets (case 5)
    curve: Id<GNode>,
    /// The other end, a circle of the type 2 or 12
    circle: Id<GNode>,
    /// The root of the offset tree of `curve` (case 3), or `curve` (case 5)
    root: Id<GNode>,
    /// The concentric point of `circle`
    centre: Id<GNode>,
    /// The first bond of the TANGENT (case 3), or the bond of the TANGENT on `curve` (case 5)
    bond: Id<Bond>,
}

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
    /// The port has these tests. A model with one of these shapes stops by name. The cases 3 and 5 have a port
    /// ([`Self::prune_offset_bonds_case_3`], [`Self::prune_offset_bonds_case_5`]) that stays behind its stop. The
    /// prunes and the status changes of the other cases have no port.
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
                if self.d_nodes[d].kind != ConstraintKind::TANGENT {
                    continue;
                }
                // The stop of the two cases (refer to `prune_offset_bonds_case_3`): the matrix model of the seed 2397
                // passes the cases with no prune and then differs in the resolve (task C.1ow).
                let in_tree = |r: Id<GNode>| !self.g_nodes[r].offsets.is_empty();
                if in_tree(r1) || in_tree(r2) {
                    stop("prune_offset_bonds_case_3 or _5 (0xa00980, 0xa112f0)");
                }
                self.prune_offset_bonds_case_3(p, d);
                if i == 1 {
                    self.prune_offset_bonds_case_5(p, d);
                }
            }
        }
    }

    /// `DCM2_h_node::has_parameter()` (0x859d40) of the bond `h`: with t nodes (`use_t_nodes`), `true` if `h` has a
    /// t node (+80). Else `DCM2_g_node::parameter_node(h)` of the g node of `h` is not null. O(1).
    fn bond_has_parameter(&self, p: Id<Partition>, h: Id<Bond>) -> bool {
        if self.use_t_nodes(p) {
            self.bonds[h].t_node.is_some()
        } else {
            self.has_parameter(h)
        }
    }

    /// `DCM2_h_node::has_fixed_parameter()` (0x859d90) of the bond `h`. O(1).
    ///
    /// - With a t node T (+80): `true` if T is not free (`DCM2_g_node::free`, 0x5e5510: the fixed state +140 is 1 or
    ///   less as an unsigned value). Else `true` if the type class of T (`DCM2_g_node::type_class`, 0xb39120) exists
    ///   and has the state 3 (`fc_state`, 0xb327a0).
    /// - Else the p node of `h` (+88) has the fixed state 0 ([`Self::has_fixed_parameter`]).
    ///
    /// # Panics
    ///
    /// As [`Self::node_type_class`].
    fn bond_has_fixed_parameter(&self, h: Id<Bond>) -> bool {
        let Some(t) = self.bonds[h].t_node else {
            return self.has_fixed_parameter(h);
        };
        if (0..=1).contains(&self.g_nodes[t].fixed.0) {
            return true;
        }
        self.node_type_class(t)
            .is_some_and(|c| self.type_classes.classes[c].state == super::type_classes::FcState::Fixed)
    }

    /// The steps 1 and 2 of [`Self::prune_offset_bonds_case_3`] for the TANGENT `d`: the ends, or `None` where the
    /// case ends. O(n + b) for the concentric point.
    fn offset_bonds_case_3_ends(&self, d: Id<DNode>) -> Option<OffsetCircleEnds> {
        let h0 = self.d_nodes[d].bonds[0];
        let (mut curve, mut circle) = (self.bonds[h0].g_node, self.other_node(h0));
        let mut root = self.offset_root(curve);
        if self.g_nodes[root].offsets.is_empty() {
            root = self.offset_root(circle);
            if self.g_nodes[root].offsets.is_empty() {
                return None;
            }
            std::mem::swap(&mut curve, &mut circle);
        }
        if !is_circle(self.geometry(circle).kind) {
            return None;
        }
        let centre = self.concentric_point(circle, false)?;
        Some(OffsetCircleEnds {
            curve,
            circle,
            root,
            centre,
            bond: h0,
        })
    }

    /// The steps 1 and 2 of [`Self::prune_offset_bonds_case_5`] for the TANGENT `d`: the ends, with the bond h in
    /// `bond`, or `None` where the case ends. O(n + b) for the concentric point.
    ///
    /// # Panics
    ///
    /// As [`Self::bond_has_fixed_parameter`].
    fn offset_bonds_case_5_ends(&self, p: Id<Partition>, d: Id<DNode>) -> Option<OffsetCircleEnds> {
        let h0 = self.d_nodes[d].bonds[0];
        let pair0 = self.bonds[h0].pair.expect("a bond of a d node has a pair (+64)");
        if !self.bond_has_fixed_parameter(h0) && !self.bond_has_fixed_parameter(pair0) {
            return None;
        }
        let (mut h, mut curve, mut circle) = (h0, self.bonds[h0].g_node, self.bonds[pair0].g_node);
        if self.g_nodes[curve].offsets.is_empty() {
            if self.g_nodes[circle].offsets.is_empty() {
                return None;
            }
            h = pair0;
            std::mem::swap(&mut curve, &mut circle);
        }
        if !is_circle(self.geometry(circle).kind) {
            return None;
        }
        let centre = self.concentric_point(circle, false)?;
        self.bond_has_parameter(p, h).then_some(OffsetCircleEnds {
            curve,
            circle,
            root: curve,
            centre,
            bond: h,
        })
    }

    /// `prune_offset_bonds_case_3(d)` (0xa00980, static) of the TANGENT `d`, called by
    /// [`Self::prune_bonds_between_offsets`] for each TANGENT of the two d node lists that is active at its first bond
    /// (+120). O(c²) in the COINCIDENT bonds of the curve and of the centre.
    ///
    /// 1. The ends of `d`: A is the g node of the first bond (+120), B the g node of its pair (+64). R is the root of
    ///    the offset tree of A (slot 13 of the node data). If R has no offset, R becomes the root of B, and A and B
    ///    swap. If that root also has no offset, the case does nothing.
    /// 2. B must be a circle (the types 2 and 12) with a concentric point C (`concentric_point(false)`, 0x5ff0e0).
    /// 3. S1 is `store_all_bonds(6)` (0x5ecc80, also the passive bonds) of C. With S1 empty, the case does nothing.
    /// 4. The dependees of R get a flag F, with no identicals (`set_flag_on_dependees(F, false)`).
    /// 5. Each bond h of `store_all_bonds(6)` of A, from the top, to a point P (the type 0): the d node of h must be
    ///    active at its first bond, or have the bit 1 of +296, or P must have F. Then h must have a parameter
    ///    (`DCM2_h_node::has_parameter`), and P must be `coincident_to` B.
    /// 6. Each bond k of S1, from the top, to a node X that is not A and whose root is R: the same activity test on
    ///    the d node of k (with F on C), a parameter on the pair of k, and `DCM2_h_node::equal_parameter(h, pair of
    ///    k)`. The first such k gives `prune_with_t_nodes(5, PRUNED)` (0x407d90) on `d`, and the case ends.
    ///
    /// The call site keeps the case behind a named stop for each TANGENT with an end in a tree with offsets. Matrix
    /// seed 2397 (the size 40) has the shape of step 2. `gdb` measured no prune of the two cases. The model then
    /// differs at the entry 394 in the first `re_evaluate`. The original resolves the internal point before the offset
    /// curve 0xdc00170 (the type 21), and gives the spline 0xdc00120 the resolvable code 23
    /// (`DCM2_local_subdiagram::mark_resolved`, then `estimate_size` with `DCM2_lines_intersect`). The port resolves
    /// the offset curve first and gives the spline the code 4. The api seeds 587, 1730, 400, and 1274 show the same
    /// sequence (an offset ellipse that the original resolves before a circle). The cause is in the resolve (task
    /// C.1ow), not in this case.
    ///
    /// Measured on 2026-12-10 (task C.1ov): with the stop only at the shape of step 2 of case 3 or of case 5, the
    /// matrix profile moves 86 of the 87 models of the stop to later stops, and seed 2397 to a difference (no TANGENT
    /// of that model has the shape of step 2). Thus the stop holds for each TANGENT with an end in a tree with
    /// offsets. When the resolve of task C.1ow agrees, remove the stop.
    fn prune_offset_bonds_case_3(&mut self, p: Id<Partition>, d: Id<DNode>) {
        let Some(OffsetCircleEnds {
            curve,
            circle,
            root,
            centre,
            ..
        }) = self.offset_bonds_case_3_ends(d)
        else {
            return;
        };
        let mut centre_bonds = Vec::new();
        self.store_all_bonds_of_kind(centre, ConstraintKind::COINCIDENT, None, &mut centre_bonds);
        if centre_bonds.is_empty() {
            return;
        }
        let mut flag = HashSet::new();
        self.flag_dependees(root, false, &mut flag);
        let mut curve_bonds = Vec::new();
        self.store_all_bonds_of_kind(curve, ConstraintKind::COINCIDENT, None, &mut curve_bonds);
        let active = |s: &Self, x: Id<DNode>, g: Id<GNode>| {
            !s.bonds[s.d_nodes[x].bonds[0]].passive || s.d_nodes[x].flags & 2 != 0 || flag.contains(&g)
        };
        for &h in curve_bonds.iter().rev() {
            let point = self.other_node(h);
            if self.geometry(point).kind != GeometryKind::POINT || !active(self, self.bonds[h].d_node, point) {
                continue;
            }
            if !self.bond_has_parameter(p, h) || !self.coincident_to(point, circle) {
                continue;
            }
            for &k in centre_bonds.iter().rev() {
                let pair = self.bonds[k].pair.expect("a bond of a d node has a pair (+64)");
                let other = self.bonds[pair].g_node;
                if other == curve || self.offset_root(other) != root {
                    continue;
                }
                if active(self, self.bonds[k].d_node, centre)
                    && self.bond_has_parameter(p, pair)
                    && self.h_node_equal_parameter(p, h, pair)
                {
                    self.prune_with_t_nodes(d, NodeStatus::Pruned);
                    return;
                }
            }
        }
    }

    /// `prune_offset_bonds_case_5(d)` (0xa112f0, static) of the TANGENT `d` of the dimension list, called after
    /// [`Self::prune_offset_bonds_case_3`]. O(c³) in the COINCIDENT bonds of the walks.
    ///
    /// 1. The first bond h (+120) of `d` or its pair must have a fixed parameter (`has_fixed_parameter`).
    /// 2. A is the g node of h, B the g node of the pair. If A has no offset (`n_offsets`), B must have one: then h
    ///    becomes the pair, and A and B swap. B must be a circle (the types 12 and 2) with a concentric point C
    ///    (`concentric_point(false)`), and h must have a parameter.
    /// 3. The dependees of A get a flag F, with identicals (`set_flag_on_dependees(F, true)`).
    /// 4. Each bond k of `store_all_bonds(6)` of A, from the top, to a point P (the type 0) whose identity class
    ///    (+144) is 0 or less or is not the class of C: k must be active (+52 is not 1) or P must have F, and
    ///    `equal_parameter(h, k)` must hold. Then `line_through_points(P, C, &hp, &hc, true)` (0x5f18d0) gives the line
    ///    L, with hp the bond of P and hc the bond of C.
    /// 5. Each bond m of `store_all_active(6)` of L, from the top, to a point Q whose class is 0 or less or is not the
    ///    class of C or of P: the first bond n of `store_all_active(6)` of Q, from the top, whose other node has a
    ///    root (slot 13) of the class of A (more than 0) and with `equal_parameter(h, pair of n)`. With no such n, the
    ///    walk goes to the next m.
    /// 6. The d node of m gets `prune(14)` (slot 58), then `DCM2_prune_repeated_constraint(d of m, S, true)`
    ///    (0x8e72d0) with S the d nodes of n, hc, hp, and k.
    /// 7. Each bond t of `store_all_active(7)` of B, from the top, to a line M that is `perpendicular` to L and
    ///    `coincident_to` P: the d node of hp gets `prune(14)`, then `DCM2_prune_repeated_constraint(d of hp, S′,
    ///    true)` with S′ the d nodes of k, hc, and n. The first such t ends the step.
    ///
    /// The call site keeps the case behind the named stop of [`Self::prune_offset_bonds_case_3`].
    ///
    /// # Panics
    ///
    /// As [`Self::bond_has_fixed_parameter`], [`Self::h_node_equal_parameter`], and
    /// [`Self::prune_repeated_constraint_of_stack`].
    fn prune_offset_bonds_case_5(&mut self, p: Id<Partition>, d: Id<DNode>) {
        let Some(OffsetCircleEnds {
            curve: base,
            circle,
            centre,
            bond: h,
            ..
        }) = self.offset_bonds_case_5_ends(p, d)
        else {
            return;
        };
        let mut flag = HashSet::new();
        self.flag_dependees(base, true, &mut flag);
        let mut base_bonds = Vec::new();
        self.store_all_bonds_of_kind(base, ConstraintKind::COINCIDENT, None, &mut base_bonds);
        let class_of = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        for &k in base_bonds.iter().rev() {
            let point = self.other_node(k);
            if self.geometry(point).kind != GeometryKind::POINT {
                continue;
            }
            let class = class_of(self, point);
            let other_class = class <= 0 || class_of(self, centre) != class;
            if !other_class || (self.bonds[k].passive && !flag.contains(&point)) {
                continue;
            }
            let x = self.bonds[k].d_node;
            if !self.h_node_equal_parameter(p, h, k) {
                continue;
            }
            let Some((line, hp, hc)) = self.line_through_points_bonds(point, centre) else {
                continue;
            };
            for m in self.active_stack(line, ConstraintKind::COINCIDENT) {
                let q = self.other_node(m);
                if self.geometry(q).kind != GeometryKind::POINT {
                    continue;
                }
                let c = class_of(self, q);
                if c > 0 && (c == class_of(self, centre) || c == class_of(self, point)) {
                    continue;
                }
                let found = self.active_stack(q, ConstraintKind::COINCIDENT).into_iter().find(|&n| {
                    let r = class_of(self, self.offset_root(self.other_node(n)));
                    let pair = self.bonds[n].pair.expect("a bond of a d node has a pair (+64)");
                    r > 0 && r == class_of(self, base) && self.h_node_equal_parameter(p, h, pair)
                });
                let Some(n) = found else {
                    continue;
                };
                let (dn, dm) = (self.bonds[n].d_node, self.bonds[m].d_node);
                let (dp, dc) = (self.bonds[hp].d_node, self.bonds[hc].d_node);
                let _ = self.prune_d_node(dm, NodeStatus::Pruned);
                self.prune_repeated_constraint_of_stack(dm, &[dn, dc, dp, x], true);
                for t in self.active_stack(circle, ConstraintKind::TANGENT) {
                    let l = self.other_node(t);
                    if self.geometry(l).kind == GeometryKind::LINE
                        && self.perpendicular(l, line)
                        && self.coincident_to(l, point)
                    {
                        let _ = self.prune_d_node(dp, NodeStatus::Pruned);
                        self.prune_repeated_constraint_of_stack(dp, &[x, dc, dn], true);
                        break;
                    }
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

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the shapes 1, 2, ... in this sequence. Each g node gets its own identity class, from 1.
    fn system(shapes: &[Shape]) -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (a, &shape) in (1..).zip(shapes) {
            s.app.shapes.insert(a, shape);
        }
        let g: Vec<_> = (1..=shapes.len())
            .map(|a| s.add_g(AppPtr::from_addr(a)).unwrap())
            .collect();
        for (class, &x) in (1..).zip(&g) {
            s.g_nodes[x].identity_class = class;
        }
        (s, g)
    }

    /// The active d node `a` of the type `kind` between `x` and `y`.
    fn constraint(s: &mut System<TestApp>, a: usize, kind: DType, x: Id<GNode>, y: Id<GNode>) -> Id<DNode> {
        s.app.dimensions.insert(a, (kind, 0.0));
        let d = s.add_d(AppPtr::from_addr(a), x, y).expect("a d node");
        s.activate(d);
        d
    }

    /// The points 1 and 2 are COINCIDENT to the line 3. `line_through_points(2, &a2, &a3, true)` (0x5f18d0) of the
    /// point 1 gives the line, the bond of the point 1 to the line in `a2`, and the bond of the point 2 in `a3`. The
    /// circle 4 at the end of a TANGENT has no offset, thus `prune_offset_bonds_case_3` and `_5` do nothing.
    #[test]
    fn the_line_through_two_points_gives_the_two_bonds_and_a_tangent_with_no_offset_stays() {
        let (mut s, g) = system(&[
            Shape::Point([0.0, 0.0]),
            Shape::Point([1.0, 0.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Circle([0.5, 1.0], 1.0),
        ]);
        let d1 = constraint(&mut s, 11, DType::Coincident, g[0], g[2]);
        let d2 = constraint(&mut s, 12, DType::Coincident, g[1], g[2]);
        let (line, hp, hq) = s
            .line_through_points_bonds(g[0], g[1])
            .expect("a line through the points");
        assert_eq!(line, g[2]);
        assert_eq!((s.bonds[hp].g_node, s.bonds[hp].d_node), (g[0], d1));
        assert_eq!((s.bonds[hq].g_node, s.bonds[hq].d_node), (g[1], d2));
        assert_eq!(s.line_through_points(g[0], g[1]), Some(g[2]));
        assert_eq!(s.line_through_points_bonds(g[0], g[3]), None);

        let t = constraint(&mut s, 13, DType::Tangent, g[2], g[3]);
        let p = s.partition_of_d(t);
        s.prune_offset_bonds_case_3(p, t);
        s.prune_offset_bonds_case_5(p, t);
        assert!(!s.bonds[s.d_nodes[t].bonds[0]].passive, "the TANGENT stays active");
    }
}
