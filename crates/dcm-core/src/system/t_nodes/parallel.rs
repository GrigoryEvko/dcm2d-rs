//! The t node form of the prune of the constraints in parallel with a DEPENDENCE (task C.1pr):
//! `DCM2_some_preprocessing::t_node_prune_in_parallel_with_dependence` (0xb144b0), with
//! `t_node_consistent_with_dependence` (0xb14300) and `process_t_node_in_parallel_with_dependence` (0xb14270).
//!
//! `prune_between_parametric_bonds` (0x6332a0) and `prune_in_parallel_with_dependence` (0x633260) call this form in
//! the place of `p_node_prune_in_parallel_with_dependence` (0x632fa0) when the system uses t nodes
//! (`use_t_nodes`, 0xaf7ca0). The p node form walks the bonds of the dependee. The t node form walks the bond items
//! (`DCM2_tc_h_node`) of the type class of the dependent, thus it also finds a constraint whose other end is a node
//! of the class of the dependee, and not the dependee itself.
//!
//! The lists of the bond items are circular lists with no sentinel. The port keeps each list as a `Vec` from the head
//! (refer to [`crate::system::type_classes::TypeClasses`]), and a walk reads the next item of the list as the
//! original reads the next pointer.

use dcm_frustum::app::Application;

use super::TNodeKind;
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::status::NodeStatus;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, FixedState, GNode};
use crate::system::type_classes::{FcState, TcItem, TypeClass};

/// The bit of d node +296 that the prune of a parallel constraint sets: the same bit as in
/// `p_node_prune_in_parallel_with_dependence` (0x632fa0)
const D_PARALLEL_PRUNED: u32 = 2;
/// The status that the original writes (slot 29, `set_status(2, false)`) into a parallel constraint that is not
/// satisfied
const NOT_SATISFIED: i32 = 2;

impl<F: Application> System<F> {
    /// `DCM2_some_preprocessing::t_node_prune_in_parallel_with_dependence(d)` (0xb144b0) of the DEPENDENCE `d`. The
    /// result is `true` if the function pruned a d node. O(c·(c + m·b)) for c items of the class of the dependent, with
    /// the walks of [`Self::t_node_consistent_with_dependence`].
    ///
    /// D is the class of the first bond of `d` (the dependent, `DCM2_h_node::type_class`, 0x61ef70), and E the class
    /// of the second bond (the dependee). The walk goes over the items of D from the head. Each item T with the bond
    /// h and the d node e acts if all of these hold:
    ///
    /// 1. The partner of T (+80) is in E, the two bonds of e are active (+52), e is not a DEPENDENCE (the types 15 and
    ///    24), h is on the dependent, and slot 75 of e (`fixed_value`, [`Self::d_fixed_value`]) is `true`.
    /// 2. If the partner bond is on the dependee (`DCM2_d_node::dependee`, 0x7952b0): for a dependent that is not a
    ///    spline or a conic (the types 5 and 6), `DCM2_satisfied_in_parallel_with_dependence::find(e)` (0x8bdfa0).
    ///    For a spline or a conic, a t node of h with the byte +584 counts as satisfied, else slot 107 of e
    ///    (`satisfied(0, 0, false)`, [`Self::d_node_satisfied`]).
    /// 3. Else [`Self::t_node_consistent_with_dependence`] of T with the item of the first bond of `d`
    ///    (`DCM2_h_node::tc_h_node`, 0x61e920).
    ///
    /// A test of step 2 or 3 that fails gives slot 29 of e (`set_status(2, false)`). Else
    /// [`Self::process_t_node_in_parallel_with_dependence`] of the t node of the first bond of e and then of the t
    /// node of its pair bond, and e with no bit 2 of +296 gets `DCM2_d_node::prune_without_t_nodes(14)` (0x4144f0) and
    /// the bit. The result becomes the byte of slot 75, which is 1 there.
    ///
    /// The prune moves the item of h to the tail of D (`DCM2_ap_node::passify`, 0x61da80). The original reads the
    /// next item before the body, and stops when that next item is the head as it was before the body. Thus a moved
    /// item can come again, as a passive item, and the walk does not change it.
    ///
    /// # Panics
    ///
    /// For a first bond of `d` with no type class (the original reads a null pointer), for a next item that the body
    /// erased (the original reads freed memory), and for the panics of the called functions.
    pub(crate) fn t_node_prune_in_parallel_with_dependence(&mut self, d: Id<DNode>) -> bool {
        let [h1, h2] = self.d_nodes[d].bonds;
        let own = self
            .h_type_class(h1)
            .expect("t_node_prune_in_parallel_with_dependence (0xb144b0): the dependent has a type class");
        let dependee_class = self.h_type_class(h2);
        let mut current = *self
            .type_classes
            .class(own)
            .items
            .first()
            .expect("t_node_prune_in_parallel_with_dependence (0xb144b0): the class of the dependent has items");
        let mut result = false;
        loop {
            let head = self.type_classes.class(own).items[0];
            let next = self.next_tc_item(own, current);
            result |= self.prune_parallel_item(d, current, dependee_class);
            if next == head {
                return result;
            }
            current = next;
        }
    }

    /// The body of the walk of [`Self::t_node_prune_in_parallel_with_dependence`] for the item `t` of the class of the
    /// dependent of `d`. The result is `true` if the body pruned the d node of `t`. O(c + m·b), refer to
    /// [`Self::t_node_consistent_with_dependence`].
    fn prune_parallel_item(&mut self, d: Id<DNode>, t: Id<TcItem>, dependee_class: Option<Id<TypeClass>>) -> bool {
        if dependee_class.is_none() || self.other_end_class(t) != dependee_class {
            return false;
        }
        let h = self.type_classes.items[t].bond;
        let e = self.bonds[h].d_node;
        let e1 = self.d_nodes[e].bonds[0];
        let e2 = self.bonds[e1].pair.expect("a bond of a d node has a pair");
        let kind = self.d_nodes[e].kind;
        let [d1, _] = self.d_nodes[d].bonds;
        let dependent = self.bonds[d1].g_node;
        if self.bonds[e1].passive
            || self.bonds[e2].passive
            || matches!(kind, ConstraintKind::DEPENDENCE | ConstraintKind::SIMPLE_DEPENDENCE)
            || self.bonds[h].g_node != dependent
            || !self.d_fixed_value(e)
        {
            return false;
        }
        let dependee = self.d_dependee(d).expect("a DEPENDENCE has its dependee");
        let consistent = if self.bonds[self.item_partner_bond(t)].g_node == dependee {
            if !matches!(self.geometry(dependent).kind.0, 5 | 6) {
                self.satisfied_in_parallel_found(e)
            } else if self.bonds[h].t_node.is_some_and(|x| self.t_data(x).interp_parameter) {
                true
            } else {
                self.d_node_satisfied(e)
            }
        } else {
            let own_item = self.h_tc_item(d1);
            self.t_node_consistent_with_dependence(t, own_item)
        };
        if !consistent {
            self.set_d_status(e, NOT_SATISFIED);
            return false;
        }
        let first = self.bonds[e1].t_node;
        self.process_t_node_in_parallel_with_dependence(first);
        let second = self.bonds[e2].t_node;
        self.process_t_node_in_parallel_with_dependence(second);
        if self.d_nodes[e].flags & D_PARALLEL_PRUNED != 0 {
            return false;
        }
        self.prune_without_t_nodes(e, NodeStatus::Pruned);
        self.d_nodes[e].flags |= D_PARALLEL_PRUNED;
        true
    }

    /// `DCM2_some_preprocessing::t_node_consistent_with_dependence(a1, a2)` (0xb14300): `true` if the t node of the
    /// bond of the item `a1` agrees with the other constraints between the class of the dependent and the dependee.
    /// `a2` is the item of the first bond of the DEPENDENCE. O(c·(m·b + c)) for c items of the class, m members, and
    /// b bonds (`my_t_value`).
    ///
    /// With no t node V at the bond of `a1` (+80), the result is `true`. Else Q is the g node of the partner bond of
    /// `a2` (the dependee), and the walk goes over the items of the class of `a2`, from the item after `a2` to the
    /// item before it. An item whose d node is a DEPENDENCE (the types 15 and 24), whose partner bond is not on Q, or
    /// whose bond has no t node W, does not count. Then:
    ///
    /// - If the bond of the item is on the g node of the bond of `a1`: W with no t value (`my_t_value`, 0xb00e00)
    ///   gives `false`. Else the walk of the items of the class of the partner P of `a1`, from the item after P to
    ///   the item before it, must find an item whose partner bond is on that g node, whose d node has the type of the
    ///   d node of P, and whose partner bond has a t node with the identity class (+144) of W, more than 0. Else the
    ///   result is `false`.
    /// - Else W and V must be `t_identical` (0xb00820), or both fixed (+140 is 0) with `value_equal_to` (0xb007c0,
    ///   W first). Else the result is `false`.
    ///
    /// The end of the walk gives `true`.
    ///
    /// # Panics
    ///
    /// With a t node V and no item `a2` (the original reads a null pointer), for an item with no partner, and for the
    /// panics of the called functions.
    fn t_node_consistent_with_dependence(&self, a1: Id<TcItem>, a2: Option<Id<TcItem>>) -> bool {
        let own_bond = self.type_classes.items[a1].bond;
        let Some(v) = self.bonds[own_bond].t_node else {
            return true;
        };
        let a2 = a2.expect("t_node_consistent_with_dependence (0xb14300): the DEPENDENCE has its bond item");
        let dependee = self.bonds[self.item_partner_bond(a2)].g_node;
        let own_node = self.bonds[own_bond].g_node;
        for t in self.tc_items_after(a2) {
            let h = self.type_classes.items[t].bond;
            let kind = self.d_nodes[self.bonds[h].d_node].kind;
            if matches!(kind, ConstraintKind::DEPENDENCE | ConstraintKind::SIMPLE_DEPENDENCE)
                || self.bonds[self.item_partner_bond(t)].g_node != dependee
            {
                continue;
            }
            let Some(w) = self.bonds[h].t_node else {
                continue;
            };
            if self.bonds[h].g_node == own_node {
                let partner = self.type_classes.items[a1]
                    .partner
                    .expect("a bond item of t_node_consistent_with_dependence (0xb14300) has its partner");
                let partner_kind = self.d_nodes[self.bonds[self.type_classes.items[partner].bond].d_node].kind;
                if self.my_t_value(w).is_none() {
                    return false;
                }
                let class = self.g_nodes[w].identity_class;
                let found = self.tc_items_after(partner).into_iter().any(|x| {
                    let pair = self.item_partner_bond(x);
                    let x_kind = self.d_nodes[self.bonds[self.type_classes.items[x].bond].d_node].kind;
                    self.bonds[pair].g_node == own_node
                        && x_kind == partner_kind
                        && self.bonds[pair].t_node.is_some_and(|y| {
                            let k = self.g_nodes[y].identity_class;
                            k > 0 && k == class
                        })
                });
                if !found {
                    return false;
                }
            } else if !self.t_identical(w, v)
                && (self.g_nodes[w].fixed != FixedState::FIXED
                    || self.g_nodes[v].fixed != FixedState::FIXED
                    || !self.t_value_equal_to(w, v))
            {
                return false;
            }
        }
        true
    }

    /// `DCM2_some_preprocessing::process_t_node_in_parallel_with_dependence(t)` (0xb14270), inline in
    /// `t_node_prune_in_parallel_with_dependence` (0xb144b0) for the t node `t` of a bond of a parallel constraint.
    /// O(b) in the bonds of the t star.
    ///
    /// No t node, a t node with the byte +584, or a scalar class with a contradiction (the state 5) changes nothing.
    /// Else, with I the ic t node of `t` (slot 384, `ic_t_node`):
    ///
    /// - A class with a state that is not 0 (`DCM2_type_class::fc_state`, 0xb327a0): with no I, or a fixed I (+140
    ///   is 0), `DCM2_t_node::original_bond_pruned` (0xaff100).
    /// - The state 0: with an I, `DCM2_ic_t_node::is_defined_elsewhere` (0xb023d0, [`Self::is_defined_elsewhere`]) of
    ///   I, and then `original_bond_pruned`.
    ///
    /// `original_bond_pruned` erases the t star (slot 21 of +536), writes null into +536 and 1 into +580: this is
    /// [`Self::prune_t_star`], and the port does not keep +580.
    ///
    /// # Panics
    ///
    /// For a t node with no type class (the original reads a null pointer), and for the panics of
    /// [`Self::is_defined_elsewhere`].
    fn process_t_node_in_parallel_with_dependence(&mut self, t: Option<Id<GNode>>) {
        let Some(t) = t else {
            return;
        };
        if self.t_data(t).interp_parameter {
            return;
        }
        let class = self.type_classes.class(self.t_class(t));
        if class.includes_contradiction() {
            return;
        }
        let ic = self.ic_t_node(t);
        if class.state == FcState::Free {
            let Some(i) = ic else {
                return;
            };
            self.is_defined_elsewhere(i);
            self.prune_t_star(t);
            return;
        }
        if ic.is_some_and(|i| self.g_nodes[i].fixed != FixedState::FIXED) {
            return;
        }
        self.prune_t_star(t);
    }

    /// `DCM2_ic_t_node::is_defined_elsewhere()` (0xb023d0) of the ic t node `i`: the `RESOLVING_DEPENDENCE` of `i` on
    /// its curve. O(b·(m + b)) for the type classes of the new d node.
    ///
    /// 1. Slot 91 of `i` (`DCM2_t_node::freeze(false)`, 0xb033c0, [`Self::freeze_t_node`]).
    /// 2. Slot 377 of `i` is `DCM2_t_node::parametric` (0xafdb80), thus the function reads it inline: the g node of
    ///    the bond (+528), else +552, else +608 with bit 0 of +492 ([`Self::t_parametric`]).
    /// 3. `make_constraint(RESOLVING_DEPENDENCE, curve, null, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0): the
    ///    null list is the system dimension list (+144). The type 66 has no class step
    ///    ([`Self::make_constraint_without_class_step`]).
    ///
    /// # Panics
    ///
    /// For an ic t node with no curve (the original makes a d node to a null node), and for the panics of the called
    /// functions.
    fn is_defined_elsewhere(&mut self, i: Id<GNode>) {
        self.freeze_t_node(i);
        let curve = self
            .t_parametric(i)
            .expect("DCM2_ic_t_node::is_defined_elsewhere (0xb023d0) of an ic t node with a curve");
        let p = self.partition_of(i);
        let list = self.partitions[p].system_dimensions;
        let _ = self.make_constraint_without_class_step(p, i, curve, ConstraintKind::RESOLVING_DEPENDENCE, list);
    }

    /// Slot 384 of the t node `t` (`ic_t_node`): the node itself for a `DCM2_ic_t_node` (0xb04a70), and null for a
    /// `DCM2_t_node` and a `DCM2_llt_node` (0xb049b0). O(1).
    fn ic_t_node(&self, t: Id<GNode>) -> Option<Id<GNode>> {
        match self.t_data(t).kind {
            TNodeKind::Bond | TNodeKind::LongLived => None,
            TNodeKind::Interp => Some(t),
        }
    }

    /// The data of the t node `t`. O(1).
    ///
    /// # Panics
    ///
    /// For a g node that is not a t node.
    fn t_data(&self, t: Id<GNode>) -> &super::TNodeData {
        self.g_nodes[t].t_node.as_deref().expect("a t node has its data")
    }

    /// `DCM2_h_node::type_class()` (0x61ef70) of the bond `h`, with the active tt of the partition of its g node (g
    /// node +56 → +216). O(1).
    fn h_type_class(&self, h: Id<Bond>) -> Option<Id<TypeClass>> {
        let tt = self.active_tt(self.partition_of(self.bonds[h].g_node));
        self.bond_type_class(h, tt)
    }

    /// `DCM2_h_node::tc_h_node()` (0x61e920) of the bond `h`: its bond item of the active tt of the partition of its g
    /// node, or `None`. O(1).
    fn h_tc_item(&self, h: Id<Bond>) -> Option<Id<TcItem>> {
        let tt = self.active_tt(self.partition_of(self.bonds[h].g_node));
        self.type_classes.bond_items.get(&(h, tt)).copied()
    }

    /// The next item (+16) of the item `t` in the circular list of the class `c`. O(c) in the items of the class.
    ///
    /// # Panics
    ///
    /// If `t` is not in the list of `c`: the original then reads an item that a prune erased.
    fn next_tc_item(&self, c: Id<TypeClass>, t: Id<TcItem>) -> Id<TcItem> {
        let items = &self.type_classes.class(c).items;
        let i = items
            .iter()
            .position(|&x| x == t)
            .expect("t_node_prune_in_parallel_with_dependence (0xb144b0) reads a bond item that the prune erased");
        items[(i + 1) % items.len()]
    }

    /// The items of the class of the item `t`, from the item after `t` to the item before `t` in the circular list.
    /// O(c) in the items of the class.
    fn tc_items_after(&self, t: Id<TcItem>) -> Vec<Id<TcItem>> {
        let class = self.type_classes.items[t].class;
        let items = &self.type_classes.class(class).items;
        let i = items
            .iter()
            .position(|&x| x == t)
            .expect("a bond item is in the list of its class");
        items[i + 1..].iter().chain(&items[..i]).copied().collect()
    }
}
