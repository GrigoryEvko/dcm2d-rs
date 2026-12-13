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
//! The t value g nodes are the module [`crate::system::value_nodes`]: `make_equal_t_value` makes and merges them. The
//! walks of the rules have their port, with the steps that start at a t value g node (`imply_from_t_value`, 0xb0e080,
//! and `imply_from_identities`, 0xb08760). The IDENTICAL and the COINCIDENT of `imply_from` (0xb0dcb0, with
//! `make_coincident`, 0xb0d160) have their port. Each other call that makes a constraint, and each other rule of
//! `imply_from` that would act, is a named stop with its name and address.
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
use crate::model::kinds::ConstraintKind;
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
    /// 1. Three passes (the index 0, 1, and 2 at +32 of the `DCM2_equal_t_occ`). Each pass walks `unknown_list` from
    ///    the head with `imply_from_t_value` ([`Self::imply_from_t_value`]) for each t value g node (slot 287) whose
    ///    class has no contradiction. A `true` of the walk gives one `imply_equal_t_values(unknown_list)`
    ///    ([`Self::imply_equal_t_values`]) and the walk again. Else a `true` of `imply_equal_t_values` gives the walk
    ///    again. The pass 2 then calls
    ///    `imply_from_curve_join` ([`Self::imply_from_curve_join_list`]) on `dimension_list` (+104), and on
    ///    `system_dimension_list` (+144) if the first call gives `false`. A change in the pass 0 skips the passes 1
    ///    and 2.
    /// 2. `DCM2_imply_equal_t::imply(unknown_list)` (0xb0aeb0, [`Self::imply_equal_t`]). A `true` starts at step 1
    ///    again.
    /// 3. A change in the passes of step 1 starts at step 1 again.
    ///
    /// # Panics
    ///
    /// At each call of a rule that has no port (refer to the called functions), and with an offset curve in an offset
    /// tree of a rule.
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
                    let mut implied = false;
                    loop {
                        let mut walked = false;
                        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
                            if self.t_value_without_contradiction(g) {
                                walked |= self.imply_from_t_value(g, index);
                            }
                        }
                        if walked {
                            let _ = self.imply_equal_t_values(unknown, index);
                            implied = true;
                            continue;
                        }
                        if self.imply_equal_t_values(unknown, index) {
                            implied = true;
                            continue;
                        }
                        break;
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

    /// `true` if `g` is a t value g node (slot 287) whose class (0xb39120) does not include a contradiction: the test of
    /// the walks of `imply_from_t_value` (0xb0e080) and `imply_from_identities` (0xb08480). O(1).
    fn t_value_without_contradiction(&self, g: Id<GNode>) -> bool {
        self.t_value_g_node(g).is_some()
            && !self
                .own_type_class(g)
                .is_some_and(|c| self.type_classes.class(c).includes_contradiction())
    }

    /// `DCM2_equal_t_occ::imply_equal_t_values(list)` (0xb08c40): the walk of the nodes of `list` from the head. O(n)
    /// in the nodes and their bonds.
    ///
    /// A t value g node (slot 287) whose class has no contradiction gets `imply_from_identities` in the pass `index` 0
    /// ([`Self::imply_from_identities_of_value`]), and each t value g node goes on to the next node. An alias parametric
    /// node (`an_alias_parametric`, 0x591380) gets
    /// `imply_from_triangles` ([`Self::imply_from_triangles`]), and then, if it is not an offset node (slot 12 of the
    /// node data, `offset_node`), `imply_between_offsets` ([`Self::imply_between_offsets_of_node`]). The result is
    /// `true` if a rule gave `true`.
    pub(super) fn imply_equal_t_values(&mut self, list: Id<NodeList<GNode>>, index: i32) -> bool {
        let mut result = false;
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if self.t_value_g_node(g).is_some() {
                if index == 0 && self.t_value_without_contradiction(g) {
                    result |= self.imply_from_identities_of_value(g);
                }
                continue;
            }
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

    /// `DCM2_equal_t_occ::imply_from_t_value(V)` (0xb0e080) of the t value `v` in the pass `index`. O(r·b²) for r
    /// rounds and b bonds of the t nodes of the class.
    ///
    /// A class of `v` with a contradiction gives `false`. Else S is the list of the bonds (+528) of the t nodes at
    /// the other ends of the active bonds of each t value member of the class of `v` whose curve (+568) has the class
    /// of the curve of `v`, in the sequence of the members from the head and of the bonds from the head (the two
    /// stacks of the original give that sequence). Then a maximum of 50 rounds: the first bond A of S whose d node is
    /// not a dimension (`DCM2_v_node::a_dimension`), and each later bond B of S with the same bond class
    /// (`DCM2_h_node::type_class`) whose d node is not a dimension, get `imply_from(A, B)` ([`Self::equal_t_imply_from`])
    /// and `imply_extra_tangent_to_line(A, B)` ([`Self::imply_extra_tangent_to_line`]). A `true` ends the round, and
    /// the next round starts at the head of S. With no `true` for A, the next A of S follows. The result is `true` if a
    /// round gave `true`.
    ///
    /// # Panics
    ///
    /// For the panics of the two rules.
    fn imply_from_t_value(&mut self, v: Id<GNode>, index: i32) -> bool {
        let class = self.t_class(v);
        if self.type_classes.class(class).includes_contradiction() {
            return false;
        }
        let curve_class =
            |s: &Self, x: Id<GNode>| s.value_node(x).and_then(|d| d.curve).and_then(|c| s.own_type_class(c));
        let own = curve_class(self, v);
        let mut stack = Vec::new();
        for m in self.type_classes.class(class).members.clone() {
            if self.t_value_g_node(m).is_none() || curve_class(self, m) != own {
                continue;
            }
            for h in self.active_bonds(m) {
                let t = self.other_node(h);
                if let Some(bond) = self.g_nodes[t].t_node.as_deref().and_then(|x| x.bond) {
                    stack.push(bond);
                }
            }
        }
        let tt = self.active_tt(self.partition_of(v));
        let dimension = |s: &Self, h: Id<Bond>| crate::numeric::cache::a_dimension(s.d_nodes[s.bonds[h].d_node].kind);
        let mut result = false;
        'rounds: for _ in 0..50 {
            for (i, &a) in stack.iter().enumerate() {
                if dimension(self, a) {
                    continue;
                }
                for &b in &stack[i + 1..] {
                    if self.bond_type_class(b, tt) != self.bond_type_class(a, tt) || dimension(self, b) {
                        continue;
                    }
                    let from = self.equal_t_imply_from(a, b, index);
                    if self.imply_extra_tangent_to_line(a, b) || from {
                        result = true;
                        continue 'rounds;
                    }
                }
            }
            break;
        }
        result
    }

    /// `DCM2_equal_t_occ::imply_from(a1, a2)` (0xb0dcb0) of two bonds of t nodes in the pass `index`, with P1 and P2
    /// the nodes at the other ends of the two bonds. O(1) until a rule acts.
    ///
    /// Two nodes P1 and P2 of one identity class (+144, more than 0) give `false`. With T1 and T2 the types of the d
    /// nodes of `a1` and `a2`:
    ///
    /// - A COINCIDENT and a TANGENT: the pass 1 calls `make_coincident(P1, P2)` (0xb0d160), and the pass 2 calls
    ///   `make_equal_t_on_corner` for an alias parametric at the end of the TANGENT. Each other case gives `false`.
    /// - Two COINCIDENT d nodes: P1 and P2 of different types call `make_coincident` in the pass 1, else step L.
    /// - Two TANGENT d nodes: two lines go to step L. Else the pass 1 calls `imply_tangent_from_two_tangents` and the
    ///   pass 2 `imply_equal_t_from_two_tangents`.
    /// - L: the pass 0 with slot 36 (`can_be_merged`) of the classes of P1 and P2 makes the constraint of the type 8
    ///   (`IDENTICAL`) of P1 and P2 at the head of the system dimension list (+144, the list +16 of the
    ///   `DCM2_equal_t_occ`): `make_constraint(IDENTICAL, P2, list, null, null, NOT_SPECIFIED, false, true)`
    ///   (0x5f12d0, [`Self::make_identical`]). Then `collect_constraint_loops(2)` (0x316130) with `false` gives `true`.
    /// - Each other pair of types gives `false`.
    ///
    /// # Panics
    ///
    /// At each other call that can change the graph: the functions above have no port. For a `true` of
    /// `collect_constraint_loops(2)`: the `DCM2_constraint_loop` "equal_t_occ::imply_from" has no port.
    fn equal_t_imply_from(&mut self, a1: Id<Bond>, a2: Id<Bond>, index: i32) -> bool {
        let (p1, p2) = (self.other_node(a1), self.other_node(a2));
        let identity = self.g_nodes[p1].identity_class;
        if identity > 0 && self.g_nodes[p2].identity_class == identity {
            return false;
        }
        let kind = |h: Id<Bond>| self.d_nodes[self.bonds[h].d_node].kind.0;
        let (k1, k2) = (kind(a1), kind(a2));
        let stop = |what: &str| -> ! { t_node_stop(&format!("{what} of DCM2_equal_t_occ::imply_from"), 0xb0_dcb0) };
        let pk = |g: Id<GNode>| self.geometry(g).kind.0;
        let corner = |s: &Self, tangent_end: Id<GNode>| s.an_alias_parametric(tangent_end);
        match (k1, k2) {
            (COINCIDENT, TANGENT) | (TANGENT, COINCIDENT) => {
                let tangent_end = if k2 == TANGENT { p2 } else { p1 };
                match index {
                    1 => self.equal_t_coincident_loops(p1, p2, a1, a2),
                    2 if corner(self, tangent_end) => stop("DCM2_equal_t_occ::make_equal_t_on_corner"),
                    _ => false,
                }
            }
            (COINCIDENT, COINCIDENT) if pk(p1) != pk(p2) => index == 1 && self.equal_t_coincident_loops(p1, p2, a1, a2),
            (TANGENT, TANGENT) if !(pk(p1) == 1 && pk(p2) == 1) => match index {
                1 => stop("DCM2_equal_t_occ::imply_tangent_from_two_tangents"),
                2 => stop("DCM2_equal_t_occ::imply_equal_t_from_two_tangents"),
                _ => false,
            },
            (COINCIDENT, COINCIDENT) | (TANGENT, TANGENT) => {
                if index != 0 {
                    return false;
                }
                let (c1, c2) = (self.own_type_class(p1), self.own_type_class(p2));
                let (Some(c1), Some(c2)) = (c1, c2) else {
                    stop("slot 36 (can_be_merged) of a null class");
                };
                let mergeable = self
                    .can_be_merged(c1, c2)
                    .unwrap_or_else(|e| panic!("DCM2_equal_t_occ::imply_from (0xb0dcb0): {e}"));
                if !mergeable {
                    return false;
                }
                let p = self.partition_of(p1);
                let list = self.partitions[p].system_dimensions;
                let _ = self.make_identical(p, p1, p2, list);
                if self.collect_constraint_loops(p, 2) {
                    stop("the DCM2_constraint_loop \"equal_t_occ::imply_from\"");
                }
                true
            }
            _ => false,
        }
    }

    /// `DCM2_g_node::make_constraint(kind, g2, list, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0) on `g1` in
    /// the partition `p`, for a type `kind` with no class step (not 2, 4, 5, 8, or 12): the new d node at the head of
    /// `list`. O(b·(m + b)) for the type classes of the new d node.
    ///
    /// The function calls `make_constraint(g1, g2, kind, list, null, true, null, true, NOT_SPECIFIED, 3, false)`
    /// (0x5f0ff0): the d node constructor, slot 39 (`just_constructed`), slot 51 (`initialise(0, true, false)`) with
    /// slot 210 (`update_type_classes(true, true)`, [`Self::update_type_classes_of_new_d`]), and the prune of a new
    /// identity ([`Self::prune_new_identity`]). The alignment is not specified, thus
    /// `DCM2_pp_alignment_handler::add_constraint` does not occur.
    ///
    /// # Panics
    ///
    /// For the panics of the called functions.
    pub(crate) fn make_constraint_without_class_step(
        &mut self,
        p: Id<Partition>,
        g1: Id<GNode>,
        g2: Id<GNode>,
        kind: ConstraintKind,
        list: Id<NodeList<DNode>>,
    ) -> Id<DNode> {
        assert!(
            !matches!(kind.0, 2 | 4 | 5 | 8 | 12),
            "make_constraint (0x5f12d0) of the type {} has a class step",
            kind.0
        );
        let d = self.make_unpruned_constraint(g1, g2, kind, list);
        self.update_type_classes_of_new_d(p, d);
        self.prune_new_identity(g1, g2, d);
        d
    }

    /// The `make_coincident` path of `DCM2_equal_t_occ::imply_from` (0xb0dcb0, `LABEL_19`) in the pass 1 for the nodes
    /// P1 and P2 at the other ends of the bonds `a1` and `a2`. O(1) until a rule acts.
    ///
    /// `make_coincident(P1, P2, a1, a2)` ([`Self::equal_t_make_coincident`]). No new d node gives `false`. Else
    /// `collect_constraint_loops(2)` (0x316130) with `false` gives `true`.
    ///
    /// # Panics
    ///
    /// For a `true` of `collect_constraint_loops(2)`: the `DCM2_constraint_loop` "equal_t_occ::imply_from" (with the
    /// two d nodes of the bonds and the new d node as the implied one) has no port. For the panics of
    /// [`Self::equal_t_make_coincident`].
    fn equal_t_coincident_loops(&mut self, p1: Id<GNode>, p2: Id<GNode>, a1: Id<Bond>, a2: Id<Bond>) -> bool {
        if self.equal_t_make_coincident(p1, p2, a1, a2).is_none() {
            return false;
        }
        let p = self.partition_of(p1);
        if self.collect_constraint_loops(p, 2) {
            t_node_stop(
                "the DCM2_constraint_loop \"equal_t_occ::imply_from\" of a COINCIDENT of make_coincident of \
                 DCM2_equal_t_occ::imply_from",
                0xb0_dcb0,
            );
        }
        true
    }

    /// `DCM2_equal_t_occ::make_coincident(a1, a2, a3, a4)` (0xb0d160) of the g nodes `a1` and `a2` with the bonds
    /// `a3` and `a4` of the t nodes: the new COINCIDENT d node, or `None`. O(b) in the bond items of the classes.
    ///
    /// The loop of the function:
    ///
    /// 1. With C1 and C2 the classes of `a1` and `a2` (`DCM2_g_node::type_class`, 0xb39120): slot 32 of C1
    ///    (`coincident(C2, false, null, null)`) `true` gives `None`. Slot 37 of C1 (`can_be_coincident(C2)`) that is
    ///    not the base function (0x600490) and gives `false` also gives `None`. Only a pos class has the two slots
    ///    (`DCM2_pos_type_class::coincident`, 0xb30240, [`Self::coincident_bond`], and `can_be_coincident`, 0xb3c140,
    ///    [`Self::can_be_coincident`]). The base slot 32 (0xb301e0) gives `false`.
    /// 2. If no node is an alias parametric (0x591380): `make_constraint(a1, COINCIDENT, a2, list +16 of the
    ///    DCM2_equal_t_occ, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0) gives the result. The list is the
    ///    system dimension list (+144). The type 6 has no class step and the alignment is not specified, thus the
    ///    steps are the d node of 0x5f0ff0 with slot 210 and the prune of a new identity
    ///    ([`Self::make_constraint_without_class_step`]).
    /// 3. A geometry type of `a1` that is not 0 (a point): with a type of `a2` that is not 0 either, the result is
    ///    `None`. Else the function exchanges `a1` with `a2` and `a3` with `a4`, and the loop starts again.
    ///
    /// After the loop (`a1` is a point and a node is an alias parametric): `supports_t_node` of the other bond of
    /// `a4` `false` gives `None`.
    ///
    /// # Panics
    ///
    /// For a node with no type class (the original calls a slot of a null class), for the errors of
    /// `can_be_coincident`, and for the COINCIDENT of a point and a parametric with a help point (the
    /// `DCM2_help_point_dimension` with a help parameter at the parameter of `a4`, slot 197 of its d node), which has
    /// no port.
    pub(crate) fn equal_t_make_coincident(
        &mut self,
        mut a1: Id<GNode>,
        mut a2: Id<GNode>,
        mut a3: Id<Bond>,
        mut a4: Id<Bond>,
    ) -> Option<Id<DNode>> {
        loop {
            let class = |s: &Self, g: Id<GNode>| {
                s.own_type_class(g)
                    .expect("DCM2_equal_t_occ::make_coincident (0xb0d160) calls a slot of the class of each node")
            };
            let (c1, c2) = (class(self, a1), class(self, a2));
            if self.type_classes.class(c1).flavour == crate::system::type_classes::ClassFlavour::Pos {
                if self.coincident_bond(c1, c2, false).is_some() {
                    return None;
                }
                let can = self.can_be_coincident(c1, c2).unwrap_or_else(|e| {
                    panic!("can_be_coincident of DCM2_equal_t_occ::make_coincident (0xb0d160) stops at {e}")
                });
                if !can {
                    return None;
                }
            }
            if !self.an_alias_parametric(a1) && !self.an_alias_parametric(a2) {
                let p = self.partition_of(a1);
                let list = self.partitions[p].system_dimensions;
                return Some(self.make_constraint_without_class_step(p, a1, a2, ConstraintKind::COINCIDENT, list));
            }
            if self.geometry(a1).kind.0 == 0 {
                break;
            }
            if self.geometry(a2).kind.0 != 0 {
                return None;
            }
            std::mem::swap(&mut a1, &mut a2);
            std::mem::swap(&mut a3, &mut a4);
        }
        let _ = a3;
        let pair = self.bonds[a4]
            .pair
            .expect("a bond of a d node has the other bond (+64)");
        if !self.supports_t_node(pair) {
            return None;
        }
        t_node_stop(
            "the COINCIDENT with a help parameter (DCM2_help_point_dimension) of a point and a parametric of \
             DCM2_equal_t_occ::make_coincident",
            0xb0_d160,
        )
    }

    /// `DCM2_equal_t_occ::imply_extra_tangent_to_line(a1, a2)` (0xb05b30) of two bonds of t nodes: the TANGENT to a line
    /// that two tangents at one point imply. The result is `false` (the original returns 0 on each path). O(1) until
    /// the rule acts.
    ///
    /// The rule acts if the node at the other end of `a1` has a point class, the d node of `a2` is a TANGENT, and the
    /// bond class of the pair of `a2` has a kind with the bits 0x201 or a bit of 0x7002. Else the same test with `a1`
    /// and `a2` exchanged. With neither, the result is `false`.
    ///
    /// # Panics
    ///
    /// If the rule acts: `coi_to_discontinuity`, `mutually_constrained`, and the TANGENT of the rule have no port.
    fn imply_extra_tangent_to_line(&self, a1: Id<Bond>, a2: Id<Bond>) -> bool {
        let tt = self.active_tt(self.partition_of(self.bonds[a1].g_node));
        let test = |x: Id<Bond>, y: Id<Bond>| {
            let pair = self.bonds[y].pair.expect("a bond of a d node has a pair");
            let point = self.node_class(self.other_node(x), GComp::POSITION).is_some();
            let tangent = self.d_nodes[self.bonds[y].d_node].kind.0 == TANGENT;
            let kind = self
                .bond_type_class(pair, tt)
                .map_or(0, |c| self.type_classes.class(c).kind().0);
            point && tangent && ((kind & 0x201) == 0x201 || kind & 0x7002 != 0)
        };
        if test(a1, a2) || test(a2, a1) {
            t_node_stop(
                "coi_to_discontinuity, mutually_constrained, and the TANGENT of DCM2_equal_t_occ::imply_extra_tangent_to_line",
                0xb0_5b30,
            );
        }
        false
    }

    /// `DCM2_equal_t_occ::imply_from_identities(V)` (0xb08760) of the t value `v`: the walk of the active bonds of `v`
    /// (the first +16 bonds) from the head. A t node T with a bond (+528) at the other end gets
    /// `imply_from_identities(T)` ([`Self::imply_from_identities_of_t`]). A `true` starts the walk again at the head,
    /// and the result is `true`. O(r·b) for r restarts and b bonds.
    fn imply_from_identities_of_value(&mut self, v: Id<GNode>) -> bool {
        let mut result = false;
        'walk: loop {
            for h in self.active_bonds(v) {
                let t = self.other_node(h);
                if self.g_nodes[t].t_node.as_deref().is_some_and(|x| x.bond.is_some())
                    && self.imply_from_identities_of_t(t)
                {
                    result = true;
                    continue 'walk;
                }
            }
            return result;
        }
    }

    /// `DCM2_equal_t_occ::imply_from_identities(T)` (0xb08480) of the t node `t` with its bond H (+528) on the curve
    /// C (slot 377), and P the node at the other end of H (slot 372, `other_g_node`). O(b) for b items of the class of
    /// C, plus the merges.
    ///
    /// The d node of H must not be a dimension (`DCM2_v_node::a_dimension`, 0xb86360), P must not be an alias
    /// parametric, a COINCIDENT needs a point P (the type 0), and a TANGENT needs a line or a circle P (the types 1, 2,
    /// and 12). Each other case gives `false`. Then, if the class of C is an ellipse class (519), with V the t value of
    /// `t` ([`Self::my_t_value`]): for each bond item of the class of C from the head whose d node is not passive (its
    /// two bonds are not passive, `DCM2_d_node::passive`, 0x4078a0), has the type of the d node of H, whose bond K is
    /// not H, whose partner class is the class of P, and whose bond has a t node U (+80): a circle class of P needs
    /// slot 36 (`can_be_merged`) of the class of U with the class of `t`. If `equal_t_chirality_ok(H, K)`, U with no t
    /// value gets `make_equal_to(U, V, null)` ([`Self::make_equal_to`]), and a different t value W of U gets slot 369
    /// of V with W (`make_equal`, [`Self::value_make_equal`]). Each of these two changes makes the result `true`, and
    /// the walk goes on at the next item.
    ///
    /// # Panics
    ///
    /// For a `t` with no t value or no class, for the errors of [`Self::can_be_merged`], and for the panics of the
    /// called functions.
    fn imply_from_identities_of_t(&mut self, t: Id<GNode>) -> bool {
        let h = self.g_nodes[t]
            .t_node
            .as_deref()
            .and_then(|x| x.bond)
            .expect("a t node of imply_from_identities has its bond");
        let d = self.bonds[h].d_node;
        let kind = self.d_nodes[d].kind;
        if crate::numeric::cache::a_dimension(kind) {
            return false;
        }
        let p = self.other_node(h);
        if self.an_alias_parametric(p) {
            return false;
        }
        let pk = self.geometry(p).kind.0;
        match kind.0 {
            COINCIDENT if pk == 0 => {}
            TANGENT if matches!(pk, 1 | 2 | 12) => {}
            _ => return false,
        }
        let curve = self.t_parametric(t).expect("a t node has its curve");
        let v11 = self
            .own_type_class(curve)
            .expect("DCM2_equal_t_occ::imply_from_identities (0xb08480) of a curve with a type class");
        let v28 = self.own_type_class(p);
        if self.type_classes.class(v11).kind() != GComp::ELLIPSE {
            return false;
        }
        let v33 = self
            .my_t_value(t)
            .expect("DCM2_equal_t_occ::imply_from_identities (0xb08480) of a t node with a t value");
        let v34 = self.t_class(t);
        let mut result = false;
        for item in self.type_classes.class(v11).items.clone() {
            let k = self.type_classes.items[item].bond;
            let dk = self.bonds[k].d_node;
            let [k1, k2] = self.d_nodes[dk].bonds;
            if (self.bonds[k1].passive && self.bonds[k2].passive) || self.d_nodes[dk].kind != kind || k == h {
                continue;
            }
            let partner = self.type_classes.items[item]
                .partner
                .map(|x| self.type_classes.items[x].class);
            if partner != v28 {
                continue;
            }
            let Some(u) = self.bonds[k].t_node else {
                continue;
            };
            if v28.is_some_and(|c| self.type_classes.class(c).kind() == GComp::CIRCLE) {
                let cu = self.t_class(u);
                let mergeable = self
                    .can_be_merged(cu, v34)
                    .unwrap_or_else(|e| panic!("DCM2_equal_t_occ::imply_from_identities (0xb08480): {e}"));
                if !mergeable {
                    continue;
                }
            }
            if !self.equal_t_chirality_ok(h, k) {
                continue;
            }
            match self.my_t_value(u) {
                None => {
                    let _ = self.make_equal_to(u, v33, None);
                    result = true;
                }
                Some(w) if w != v33 => {
                    self.value_make_equal(v33, w);
                    result = true;
                }
                Some(_) => {}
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
        let p = self.partition_of(g);
        let mut result = false;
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
                    // The stack of the new d nodes (v25) is local: only the constraint loop reads it.
                    let mut made = Vec::new();
                    let _ = self.make_equal_t_value(t7, t10, Some(&mut made));
                    assert!(
                        !self.collect_constraint_loops(p, 2),
                        "the DCM2_constraint_loop \"equal_t_occ::imply_from_triangles\" of imply_from_triangles \
                         (0xb08940) comes with task {}",
                        crate::system::value_nodes::TASK
                    );
                    result = true;
                }
            }
        }
        result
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
        let mut result = false;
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
                let _ = self.make_equal_t_value(t12, own_t, None);
                result = true;
            }
        }
        result
    }
}
