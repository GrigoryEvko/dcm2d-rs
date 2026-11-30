//! The failure slots of `DCM2_numerical_g_node` (vtable 0xdb3f80): slot 72 (`not_changed`, 0x35d940), slot 73
//! (`reset_not_changed_transforms`, 0x35d8a0), slot 74 (`not_consistent`, 0x35dde0), and slot 124
//! (`numerical_g_node`, 0x3611b0).
//!
//! The other slots of the failure path are the base functions of `DCM2_g_node` (measured in the relocations of the
//! vtable): slot 29 (`set_status`), slot 30 (`set_worse_status`), slot 69 (`set_not_changed`), slot 70
//! (`set_not_consistent`), slot 71 (`set_uncomputed_statuses`), slot 94 (`unmovable`), slot 241
//! (`reset_geometry_transform`), and slot 310. Slot 36 (`all_connected`) is the base 0x2834a0. But the walks of the
//! failure path start at a member, thus they do not come to a numeric node through slot 36: a numeric node has no bond.
//!
//! Slot 217 (`stack_computed_supports`, 0x35e310) and slot 218 (0x35ea70) are not in the port. Only slot 70
//! (`DCM2_g_node::set_not_consistent`, 0x9303a0) calls slot 217, and it calls slot 124 first. Slot 124 gives the
//! node itself, thus slot 70 gives the status 8 and does not call slot 217. Slot 218 runs only from slot 217, or from
//! a bond to the node.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::{Bond, GNode, VNode};

impl<F: Application> System<F> {
    /// The member of a numeric node to which slot 72 (0x35d940) and slot 73 (0x35d8a0) give the call. `None` for a
    /// node that is not a numeric node. O(n) in the members.
    ///
    /// The two slots go through the g records of the subdiagram (+528: the count +48, the array +56), from the index
    /// 0. The first member whose slot 267 (`equal_size`) gives null gets the slot with the same arguments, and the
    /// function returns. Slot 267 gives the node itself for an equal size, and null for each other node. Thus the
    /// result is `Some(None)` if all the members are equal sizes, and the slot does nothing.
    pub(crate) fn numerical_first_member(&self, g: Id<GNode>) -> Option<Option<Id<GNode>>> {
        let s = self.g_nodes[g].subdiagram.as_ref()?;
        Some(
            s.g.iter()
                .map(|r| r.node)
                .find(|&m| self.g_nodes[m].equal_size.is_none()),
        )
    }

    /// `DCM2_numerical_g_node::not_consistent(s)` (slot 74, 0x35dde0) of the numeric node `g`. O(m n) in the v
    /// records and the members, plus the cost of [`Self::not_consistent_propagation`].
    ///
    /// 1. `DCM2_subdiagram::set_status(s, null)` (0xaaa2d0, [`Self::subdiagram_set_status`]).
    /// 2. For each v record (+64, +72), from the index 0: if slot 3 (`a_d_node`) gives `true`, let d be slot 65 (the d
    ///    node). If `contains(g, false, true)` (0xaafea0) gives a different result for the g nodes of the first bond
    ///    (+120) and of its pair (+64), the bond on the member goes on a stack.
    /// 3. `not_consistent_propagation(stack, s)` (0x5fcce0) on the numeric node. The stack holds the bonds from the
    ///    top, thus the last push is first.
    ///
    /// `contains` reads `my_set` of the g node, which is null in the port. Thus only a member gives `true`.
    ///
    /// Measured with `gdb` in the generated CAD seed 8816: each of the three calls gets the status 8, with one member
    /// and four v records. The stack from the top holds the bonds of the d nodes with the creation numbers 1 and 25,
    /// as in the port. In the seed 2082, the original calls slot 72 five times, slot 74 three times, and slot 73
    /// three times. No walk visits the numeric node itself.
    ///
    /// # Panics
    ///
    /// If `g` has no subdiagram, and for the panics of [`Self::subdiagram_set_status`] and of
    /// [`Self::not_consistent_propagation`].
    pub(crate) fn numerical_not_consistent(&mut self, g: Id<GNode>, s: i32) {
        let sub = self.g_nodes[g]
            .subdiagram
            .take()
            .expect("DCM2_numerical_g_node::not_consistent (0x35dde0) needs the subdiagram of the node");
        self.subdiagram_set_status(&sub, s);
        let member = |x: Id<GNode>| sub.g.iter().any(|r| r.node == x);
        let mut stack: Vec<Id<Bond>> = Vec::new();
        for r in &sub.v {
            let VNode::D(d) = r.node else {
                continue;
            };
            let first = self.d_nodes[d].bonds[0];
            let pair = self.bonds[first]
                .pair
                .expect("a bond of a d node has the other bond of the d node (+64)");
            let in_first = member(self.bonds[first].g_node);
            if in_first != member(self.bonds[pair].g_node) {
                stack.push(if in_first { first } else { pair });
            }
        }
        self.g_nodes[g].subdiagram = Some(sub);
        stack.reverse();
        self.not_consistent_propagation(&stack, s);
    }
}
