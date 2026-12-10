//! `DCM2_make_t_node_implications` (0xb0fb60) and the rules of `DCM2_equal_t_occ` that it calls (task C.1ml).
//!
//! # The rules
//!
//! The function joins the parameters of the bonds of a curve into equal t values: a `DCM2_t_value_g_node` for each
//! class of the t nodes with one value. Each rule finds two bonds with t nodes (+80) whose parameters must be equal,
//! and calls `DCM2_t_node::make_equal_t_value` (0xb04690), `DCM2_imply_equal_t::make_equal_t` (0xb09830), or
//! `DCM2_g_node::make_constraint` (a COINCIDENT or a TANGENT of a curve join). The walks of the rules read the bonds,
//! the type classes, and the t nodes, and change nothing until such a call.
//!
//! The port makes no `DCM2_t_value_g_node`: each function of the original that makes one is a named stop. Thus slot
//! 287 (`t_value_g_node`) gives null for each g node of the port, and the steps of the original that start at a t
//! value g node (`imply_from_t_value`, 0xb0e080, and `imply_from_identities`, 0xb08760) do nothing. The other walks
//! have their port, and each call that changes the graph is a named stop with its name and address. Thus a model
//! that reaches no such call takes the path of the original, and the result is `false`.
//!
//! # Measured
//!
//! `gdb` counted the calls in the original in the `feat` sessions of the seeds 193, 488, 489, 1118, 1142, 2770,
//! 3308, 3653, 3755, and 4919. With no t value g node, no rule changes the graph, except `imply_from_fixed_t`
//! (0xb09210) of two fixed t nodes with equal values in the seed 489 (three calls of `make_equal_t_value`). The t
//! value g nodes of the seeds 489, 1118, and 1142 come from `DCM2_normal_d_node::construct_half` (0x7426a0) and from
//! `DCM2_application_equal_t_node::initialise` (0xaf79c0), which are named stops of the port. With them,
//! `imply_from_t_value` makes COINCIDENT constraints (`make_coincident`, 0xb0d160).

use dcm_frustum::app::Application;

use super::occ::{COINCIDENT, TANGENT};
use super::t_node_stop;
use crate::model::arena::Id;
use crate::model::list::{NodeList, nodes_of};
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::type_classes::GComp;
use crate::system::{Partition, System};

impl<F: Application> System<F> {
    /// `DCM2_make_t_node_implications(system, pass)` (0xb0fb60) of the partition `p`, at the decompiled lines 601
    /// (`pass` 1) and 1079 (`pass` 2) of `prune_overconstrained`. The result is `true` if a rule changed the graph.
    /// O(r·(n + d)) for r rounds over the n nodes of `unknown_list` (with the members of their sets) and the d nodes
    /// of the two dimension lists.
    ///
    /// Without `use_t_nodes` the result is `false`. Else the original repeats these steps while a step gives `true`:
    ///
    /// 1. Three passes (the index 0, 1, and 2 at +32 of the `DCM2_equal_t_occ`). Each pass walks `unknown_list` with
    ///    `imply_from_t_value` (0xb0e080) for each node with a t value g node (slot 287) whose class has no
    ///    contradiction: no node of the port has one. Then `imply_equal_t_values(unknown_list)`
    ///    ([`Self::imply_equal_t_values`]) again while it gives `true`. The pass 2 then calls
    ///    `imply_from_curve_join` ([`Self::imply_from_curve_join_list`]) on `dimension_list` (+104), and on
    ///    `system_dimension_list` (+144) if the first call gives `false`. A change in the pass 0 skips the passes 1
    ///    and 2.
    /// 2. `DCM2_imply_equal_t::imply(unknown_list)` (0xb0aeb0, [`Self::imply_equal_t`]). A `true` starts at step 1
    ///    again.
    /// 3. A change in the passes of step 1 starts at step 1 again.
    ///
    /// # Panics
    ///
    /// At each call of a rule that changes the graph (the rules of the equal t values make t value g nodes, which
    /// the port does not have), and with an offset curve in an offset tree of a rule.
    pub(crate) fn make_t_node_implications(&mut self, p: Id<Partition>, pass: i32) -> bool {
        if !self.use_t_nodes(p) {
            return false;
        }
        let mut result = false;
        loop {
            let mut changed;
            loop {
                changed = false;
                let unknown = self.partitions[p].unknown;
                // An empty `unknown_list` skips the passes (the jump to LABEL_23).
                let mut index = if self.g_lists[unknown].is_empty() { 3 } else { 0 };
                let mut early = false;
                while index < 3 {
                    // Slot 287 gives null for each node: the walk of `imply_from_t_value` does nothing.
                    let mut implied = false;
                    while self.imply_equal_t_values(unknown) {
                        implied = true;
                    }
                    let mut joined = false;
                    if index == 2 {
                        let (dimensions, system) =
                            (self.partitions[p].dimensions, self.partitions[p].system_dimensions);
                        joined = self.imply_from_curve_join_list(dimensions) || self.imply_from_curve_join_list(system);
                    }
                    if joined || {
                        changed |= implied;
                        changed
                    } {
                        if index == 0 {
                            // LABEL_30: the passes 1 and 2 do not run.
                            changed = true;
                            result = true;
                            early = true;
                            break;
                        }
                        changed = true;
                    }
                    index += 1;
                }
                if !early {
                    result |= changed;
                }
                let unknown = self.partitions[p].unknown;
                if self.imply_equal_t(p, unknown, pass) {
                    result = true;
                    continue;
                }
                break;
            }
            if !changed {
                return result;
            }
        }
    }

    /// `DCM2_equal_t_occ::imply_equal_t_values(list)` (0xb08c40): the walk of the nodes of `list` from the head. O(n)
    /// in the nodes and their bonds.
    ///
    /// A node with a t value g node (slot 287) gets `imply_from_identities` (0xb08480) of its t nodes in the pass 0:
    /// no node of the port has one. An alias parametric node (`an_alias_parametric`, 0x591380) gets
    /// `imply_from_triangles` ([`Self::imply_from_triangles`]), and then, if it is not an offset node (slot 12 of the
    /// node data, `offset_node`), `imply_between_offsets` ([`Self::imply_between_offsets_of_node`]). The result is
    /// `true` if a rule gave `true`.
    pub(super) fn imply_equal_t_values(&mut self, list: Id<NodeList<GNode>>) -> bool {
        let mut result = false;
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if !self.an_alias_parametric(g) {
                continue;
            }
            result |= self.imply_from_triangles(g);
            if self.g_nodes[g].offset_parent.is_none() {
                result |= self.imply_between_offsets_of_node(g);
            }
        }
        result
    }

    /// `DCM2_equal_t_occ::imply_from_triangles(g)` (0xb08940). O(b²) in the bonds of the offset tree of `g`.
    ///
    /// The stack S of `stack_bonds_from_offset_tree(g, false)` ([`Self::stack_bonds_from_offset_tree`]), read from
    /// the top. For each bond A of S with a COINCIDENT or a TANGENT d node and a t node (+80), each other bond B of S
    /// with a d node of the same type and a t node: if the two t nodes are not `t_identical`
    /// ([`Self::t_identical`]), slot 36 of their classes (`can_be_merged`) is `true`, `imply_coincident_from(A, B)`
    /// ([`Self::imply_coincident_from`]) is `true`, and `can_make_equal_t_value` ([`Self::can_make_equal_t_value`])
    /// is `true`, the original calls `make_equal_t_value`.
    ///
    /// # Panics
    ///
    /// At the call of `DCM2_t_node::make_equal_t_value` (0xb04690). For the errors of [`Self::can_be_merged`].
    fn imply_from_triangles(&mut self, g: Id<GNode>) -> bool {
        let stack: Vec<Id<Bond>> = self.stack_bonds_from_offset_tree(g, false).into_iter().rev().collect();
        for (i, &a) in stack.iter().enumerate() {
            let kind = self.d_nodes[self.bonds[a].d_node].kind.0;
            if !matches!(kind, COINCIDENT | TANGENT) {
                continue;
            }
            let Some(t7) = self.bonds[a].t_node else {
                continue;
            };
            for (j, &b) in stack.iter().enumerate() {
                if i == j || self.d_nodes[self.bonds[b].d_node].kind.0 != kind {
                    continue;
                }
                let Some(t10) = self.bonds[b].t_node else {
                    continue;
                };
                if self.t_identical(t7, t10) {
                    continue;
                }
                let (x, y) = (self.t_class(t7), self.t_class(t10));
                let mergeable = self
                    .can_be_merged(x, y)
                    .unwrap_or_else(|e| panic!("DCM2_equal_t_occ::imply_from_triangles (0xb08940): {e}"));
                if mergeable && self.imply_coincident_from(a, b) && self.can_make_equal_t_value(t7, t10) {
                    t_node_stop(
                        "DCM2_t_node::make_equal_t_value of DCM2_equal_t_occ::imply_from_triangles",
                        0xb0_4690,
                    );
                }
            }
        }
        false
    }

    /// `DCM2_equal_t_occ::imply_coincident_from(a1, a2)` (0xb08880) of the bonds `a1` and `a2`: `true` if the d node
    /// of `a1` is a TANGENT, the classes at the other ends of the two bonds (`DCM2_h_node::type_class` of the pairs)
    /// are lines (the kind 1025) with one direction class (`type_class(1)`), `excluded_case(a1, a2)` is `false`, and
    /// `equal_t_chirality_ok(a1, a2)` is `true`. O(1).
    ///
    /// # Panics
    ///
    /// For a pair with no type class (the original reads a null pointer), and for the panics of
    /// [`Self::excluded_case`] and [`Self::equal_t_chirality_ok`].
    fn imply_coincident_from(&self, a1: Id<Bond>, a2: Id<Bond>) -> bool {
        let tt = self.active_tt(self.partition_of(self.bonds[a1].g_node));
        let class = |h: Id<Bond>| {
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            self.bond_type_class(pair, tt)
                .expect("DCM2_equal_t_occ::imply_coincident_from (0xb08880) of a pair with a type class")
        };
        let (v5, v8) = (class(a1), class(a2));
        if self.d_nodes[self.bonds[a1].d_node].kind.0 != TANGENT
            || self.type_classes.class(v5).kind() != GComp::LINE
            || self.type_classes.class(v8).kind() != GComp::LINE
            || self.direction_class_of(v5) != self.direction_class_of(v8)
            || self.excluded_case(a1, a2)
        {
            return false;
        }
        self.equal_t_chirality_ok(a1, a2)
    }

    /// `DCM2_equal_t_occ::imply_between_offsets(g)` (0xb066a0): the walk of the bond items of the class of `g`
    /// (`DCM2_g_node::type_class`, 0xb39120) from the head. An item whose d node is active for the rules
    /// ([`Self::active_for_rules`]), is a COINCIDENT or a TANGENT, and whose bond has a t node (+80) gets
    /// `imply_between_offsets(h)` ([`Self::imply_between_offsets_of_bond`]). O(b) for b items.
    ///
    /// # Panics
    ///
    /// For a node with no type class (the original reads a null pointer), and for the panics of
    /// [`Self::imply_between_offsets_of_bond`].
    fn imply_between_offsets_of_node(&self, g: Id<GNode>) -> bool {
        let class = self
            .own_type_class(g)
            .expect("DCM2_equal_t_occ::imply_between_offsets (0xb066a0) of a node with a type class");
        let mut result = false;
        for &t in &self.type_classes.class(class).items {
            let h = self.type_classes.items[t].bond;
            let d = self.bonds[h].d_node;
            if !self.active_for_rules(d) {
                continue;
            }
            if matches!(self.d_nodes[d].kind.0, COINCIDENT | TANGENT) && self.bonds[h].t_node.is_some() {
                result |= self.imply_between_offsets_of_bond(h);
            }
        }
        result
    }

    /// `DCM2_equal_t_occ::imply_between_offsets(h)` (0xb06540) of the bond `h` on the curve C: the stack of
    /// `gather_offset_tree(C, true, false)` ([`Self::gather_offset_tree_full`]) without its top (C). Each other node
    /// of the stack gets `imply_equal_t_between_equal_offsets` (0xb060a0) or `imply_equal_t_between_offsets`
    /// (0xb06160). Thus a curve with no offset does nothing, and the result is `false`. O(n) in the tree.
    ///
    /// # Panics
    ///
    /// For a curve with an offset: the two rules of the offsets have no port.
    fn imply_between_offsets_of_bond(&self, h: Id<Bond>) -> bool {
        let mut tree = Vec::new();
        self.gather_offset_tree_full(self.bonds[h].g_node, true, false, &mut tree);
        if tree.len() > 1 {
            t_node_stop(
                "imply_equal_t_between_offsets of DCM2_equal_t_occ::imply_between_offsets (a curve with an offset)",
                0xb0_6540,
            );
        }
        false
    }

    /// `DCM2_equal_t_occ::imply_from_curve_join(list)` (0xb0f910): the walk of the d nodes of `list` from the head.
    /// O(d·b) in the d nodes and the items of the classes.
    ///
    /// A d node that is not active for the rules ([`Self::active_for_rules`]) does nothing. A COINCIDENT whose first
    /// bond (+120) has a t node gets `imply_tangent_from_curve_join` ([`Self::imply_tangent_from_curve_join`]). A
    /// TANGENT whose first bond has a t node with a class that is not fixed (`fc_state` is not 3), and whose pair has
    /// a t node, gets `imply_from_curve_join(h)` ([`Self::imply_from_curve_join`]).
    pub(super) fn imply_from_curve_join_list(&mut self, list: Id<NodeList<DNode>>) -> bool {
        let mut result = false;
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            if !self.active_for_rules(d) {
                continue;
            }
            let h = self.d_nodes[d].bonds[0];
            match self.d_nodes[d].kind.0 {
                COINCIDENT if self.bonds[h].t_node.is_some() => {
                    result |= self.imply_tangent_from_curve_join(h);
                }
                TANGENT => {
                    let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
                    if let Some(t) = self.bonds[h].t_node
                        && self.t_class_not_fixed(t)
                        && self.bonds[pair].t_node.is_some()
                    {
                        result |= self.imply_from_curve_join(h);
                    }
                }
                _ => {}
            }
        }
        result
    }

    /// `DCM2_equal_t_occ::imply_tangent_from_curve_join(h)` (0xb0f380) of the bond `h` (with a t node) of a
    /// COINCIDENT on the curve C1 to the node P. O(b²) in the items of the two classes.
    ///
    /// V4 is the class of the pair of `h` (`DCM2_h_node::type_class`), and V5 the class of `h`. With no V4, or a V5 of
    /// an offset (the bit 0x80 of the kind) or with a contradiction, the result is `false`. Else the walk of the items
    /// of V4 from the head, for each COINCIDENT item that is active for the rules, to the class V11 of a curve C2 at
    /// its other end: V11 is not V5, its kind has the bits 0x201 or a bit of 0x7000, and not the bit 0x80.
    ///
    /// 1. A V11 with a contradiction gives `false` at once.
    /// 2. If V5 has no active TANGENT to V11 (`constrained(V11, 7, true, false, true)`,
    ///    [`Self::class_constrained`]), C1 and C2 have different offset bases (slot 13 of the node data), the
    ///    implication is allowed (`allowed_implication(C1, C2)`, 0x5f4f40), and the bond of C2 has a t node: the walk
    ///    of the items of V5 from the head, for each active COINCIDENT item to a line class V23 (the kind 1025). If V11
    ///    has an active TANGENT bond B to V23, the t node of the item is `t_identical` to the t node of `h`, and the t
    ///    node of B is `t_identical` to the t node of the bond of C2, the original makes the TANGENT of C1 and C2.
    ///
    /// # Panics
    ///
    /// At the call of `DCM2_g_node::make_constraint` (0x5f0ff0), and for the panics of [`Self::class_constrained`].
    fn imply_tangent_from_curve_join(&self, h: Id<Bond>) -> bool {
        let tt = self.active_tt(self.partition_of(self.bonds[h].g_node));
        let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
        let Some(v4) = self.bond_type_class(pair, tt) else {
            return false;
        };
        let v5 = self
            .bond_type_class(h, tt)
            .expect("DCM2_equal_t_occ::imply_tangent_from_curve_join (0xb0f380) of a bond with a type class");
        let own = self.type_classes.class(v5);
        if own.kind().0 & 0x80 != 0 || own.includes_contradiction() {
            return false;
        }
        let t39 = self.bonds[h].t_node.expect("a curve join bond has a t node");
        for &item in &self.type_classes.class(v4).items {
            let d9 = self.bonds[self.type_classes.items[item].bond].d_node;
            if self.d_nodes[d9].kind.0 != COINCIDENT || !self.active_for_rules(d9) {
                continue;
            }
            let v11 = self.partner_class(item);
            if v5 == v11 {
                continue;
            }
            let k = self.type_classes.class(v11).kind().0;
            if !((k & 0x201) == 0x201 || k & 0x7000 != 0) || k & 0x80 != 0 {
                continue;
            }
            if self.type_classes.class(v11).includes_contradiction() {
                return false;
            }
            if self.class_constrained(v5, v11, TANGENT, true, false).is_some() {
                continue;
            }
            let c1 = self.bonds[h].g_node;
            let c2_bond = self.item_partner_bond(item);
            let c2 = self.bonds[c2_bond].g_node;
            if self.offset_base(c1) == self.offset_base(c2) || !self.allowed_implication(c1, c2) {
                continue;
            }
            let Some(t41) = self.bonds[c2_bond].t_node else {
                continue;
            };
            for &item35 in &self.type_classes.class(v5).items {
                let bond35 = self.type_classes.items[item35].bond;
                let d37 = self.bonds[bond35].d_node;
                if self.d_nodes[d37].kind.0 != COINCIDENT || !self.active_for_rules(d37) {
                    continue;
                }
                let v23 = self.partner_class(item35);
                if self.type_classes.class(v23).kind() != GComp::LINE {
                    continue;
                }
                let Some(b44) = self.class_constrained(v11, v23, TANGENT, true, false) else {
                    continue;
                };
                let identical = |a: Option<Id<GNode>>, b: Id<GNode>| a.is_some_and(|a| self.t_identical(b, a));
                if identical(self.bonds[bond35].t_node, t39) && identical(self.bonds[b44].t_node, t41) {
                    t_node_stop(
                        "DCM2_g_node::make_constraint (the TANGENT of a curve join) of \
                         DCM2_equal_t_occ::imply_tangent_from_curve_join",
                        0xb0_f380,
                    );
                }
            }
        }
        false
    }

    /// `DCM2_equal_t_occ::imply_from_curve_join(h)` (0xb073b0) of the bond `h` of a TANGENT whose two bonds have t
    /// nodes. O(b·k) in the items of the classes.
    ///
    /// V2 is the class of `h`, V5 the class of its pair, and V18 and V6 the classes of their t nodes. The entries of
    /// slot 47 of V2 (`mutual_coincident(V5, 512, stack, false)`, [`Self::mutual_coincident_classes`]) from the top:
    /// for each point class that is COINCIDENT to the two curves, T1 is the t node of the bond of the curve of V2 to
    /// the point (`h_from_mutual1` → +64 → +80) and T2 the t node of the bond of the curve of V5. If T1 and T2 exist,
    /// the class of T2 is V6, the class of T1 is not V18, and `can_make_equal_t_value(T1, t node of h)` is `true`, the
    /// original calls `make_equal_t_value`.
    ///
    /// # Panics
    ///
    /// At the call of `DCM2_t_node::make_equal_t_value` (0xb04690). For a bond with no type class, or an entry with
    /// no bond of V2 (the original reads null pointers).
    fn imply_from_curve_join(&mut self, h: Id<Bond>) -> bool {
        let tt = self.active_tt(self.partition_of(self.bonds[h].g_node));
        let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
        let class = |s: &Self, h: Id<Bond>| {
            s.bond_type_class(h, tt)
                .expect("DCM2_equal_t_occ::imply_from_curve_join (0xb073b0) of a bond with a type class")
        };
        let (v2, v5) = (class(self, h), class(self, pair));
        let own_t = self.bonds[h].t_node.expect("a curve join bond has a t node");
        let v18 = self.t_class(own_t);
        let v6 = self.t_class(self.bonds[pair].t_node.expect("a curve join pair has a t node"));
        for entry in self.mutual_coincident_classes(v2, v5, GComp::POSITION, false) {
            let this_bond = entry
                .this_bond
                .expect("DCM2_tc_mutual_coincident::h_from_mutual1 (0xb3a280) of an entry with a bond");
            let t12 = self.bonds[this_bond].t_node;
            let Some(t13) = self.bonds[entry.other_bond].t_node else {
                continue;
            };
            let class13 = self.t_class(t13);
            if let Some(t12) = t12
                && v6 == class13
                && self.t_class(t12) != v18
                && self.can_make_equal_t_value(t12, own_t)
            {
                t_node_stop(
                    "DCM2_t_node::make_equal_t_value of DCM2_equal_t_occ::imply_from_curve_join",
                    0xb0_4690,
                );
            }
        }
        false
    }
}
