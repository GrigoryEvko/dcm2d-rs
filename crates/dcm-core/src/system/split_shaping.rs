//! The bonds of a spline at a split: the step for the types 15 and 24 of `split_off_one_point` (0x9c16c0) and of
//! `DCM2_split::replace_edge` (0x9c00c0), and `move_shaping_and_curve_length_constraints` (0x9b6c70).
//!
//! # The two callers
//!
//! The two callers move a bond to the split child of its g node. A bond of a d node of the type 15 or 24 (a spline
//! and one of its control points: the dependent is the g node of the first bond, `DCM2_d_node::dependent`, 0x795270)
//! gets one more step before the move ([`System::split_dependent_bond`]):
//!
//! - If the bond is on a point and the other end is a spline or a conic (the types 5 and 6), slot 29 of the node data
//!   of the other end (`set_split_control_point(g, child)`) replaces the point by its child. The slot of
//!   `DCM2_spline_g_node_data` (0x987f40) is empty. The slot of `DCM2_conic_g_node_data` (0x308de0) writes the child
//!   into the control point array.
//! - If the bond is on the dependent and the dependent is a spline or a conic, the dependent goes on a stack with a
//!   flag. Each node goes on the stack one time only.
//!
//! After all the moves, each node of the stack from the top gets
//! [`System::move_shaping_and_curve_length_constraints`] to its split child.

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{Bond, DNode, GNode};
use crate::model::arena::Id;
use crate::model::list::nodes_of;

/// The bits of `t_propagate_for_splitting` (0x404470) for the types 20 to 80: a set bit gives `false`.
const NO_T_PROPAGATE_BITS: u64 = 0x10D0_40F7_E301_0001;

/// Panic for a branch of the spline bonds of a split that the scenarios of task B.5 do not take.
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) of the spline bonds of a split comes with task B.5")
}

impl<F: Application> System<F> {
    /// The step of `split_off_one_point` (0x9c16c0) and `replace_edge` (0x9c00c0) for the bond `bond` before its move
    /// to the split child of its g node. `pending` is the stack of the dependents (the flag of the original keeps
    /// each node on it one time only). O(s) in the stack.
    ///
    /// A bond of a d node that is not of the type 15 or 24 makes no change. Refer to the module documentation.
    ///
    /// # Panics
    ///
    /// For a point with a conic at the other end (`DCM2_conic_g_node_data::set_split_control_point`, 0x308de0): the
    /// port keeps no control point array of a conic.
    pub fn split_dependent_bond(&self, bond: Id<Bond>, pending: &mut Vec<Id<GNode>>) {
        let d = self.bonds[bond].d_node;
        if !matches!(self.d_nodes[d].kind.0, 15 | 24) {
            return;
        }
        self.split_set_control_point(bond);
        let g = self.bonds[bond].g_node;
        let dependent = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        if g == dependent && matches!(self.geometry(g).kind.0, 5 | 6) && !pending.contains(&g) {
            pending.push(g);
        }
    }

    /// Slot 29 of the node data of the other end of `bond` (`set_split_control_point(g, x)`) for a bond of the type 15
    /// or 24 on a point g, if the other end is a spline or a conic. `split_off_one_point`, `replace_edge`, and
    /// `DCM2_split_child_data::unsplit` (0x9af9e0, with x the parent) call it before the move of the bond to x. O(1).
    ///
    /// The slot of `DCM2_spline_g_node_data` (0x987f40) is empty. The slot of `DCM2_conic_g_node_data` (0x308de0)
    /// replaces g by x in the control point array.
    ///
    /// # Panics
    ///
    /// For a conic: the port keeps no control point array of a conic.
    pub fn split_set_control_point(&self, bond: Id<Bond>) {
        let pair = self.bonds[bond]
            .pair
            .expect("a bond of a d node has the other bond of the d node (+64)");
        let other = self.bonds[pair].g_node;
        if self.geometry(other).kind.0 == 6 && self.geometry(self.bonds[bond].g_node).kind.0 == 0 {
            not_ported("DCM2_conic_g_node_data::set_split_control_point", 0x30_8de0);
        }
    }

    /// The end of `split_off_one_point` and `replace_edge`: each node of `pending` from the top (the flag goes off)
    /// gets [`Self::move_shaping_and_curve_length_constraints`] to its split child. O(s·b).
    ///
    /// # Panics
    ///
    /// For a node with no split child, and where the called function panics.
    pub fn split_move_dependents(&mut self, mut pending: Vec<Id<GNode>>) {
        while let Some(g) = pending.pop() {
            let child = self
                .split_child(g)
                .expect("a dependent spline of a split has a split child (0x9b6c70)");
            self.move_shaping_and_curve_length_constraints(g, child);
        }
    }

    /// `move_shaping_and_curve_length_constraints(a, b)` (0x9b6c70): the shaping constraints and the curve lengths of
    /// the spline `a` move to `b`. O(b) in the bonds of `a`, plus the p nodes of the curve lengths.
    ///
    /// The walk takes the first bonds of the list of `a` (+168) from the head, for the count of the active bonds (+16).
    /// A bond whose d node gives `t_propagate_for_splitting` (slot 206, [`Self::t_propagate_for_splitting`]) with
    /// t nodes in use (`DCM2_idimension_system::use_t_nodes`, 0xaf7ca0) stays. Then:
    ///
    /// - A shaping constraint ([`Self::shaping_constraint`]) goes on the stack. `t_shaping_constraint` (0x406280)
    ///   gives `false`, because slot 224 (`ted_star_d_node`) is null in the port.
    /// - A CURVE_LENGTH (25) goes on the stack. If `DCM2_g_node::parameter_node(h)` ([`Self::parameter_node_of_bond`])
    ///   gives a p node with a bond +120, that bond and its other bond (+64) also go on the stack.
    /// - The type 66 goes on the stack if the g node of the other bond is a t node (slot 279). Only a t node gives
    ///   `true`, and a t node exists only with t nodes in use.
    ///
    /// Then each bond of the stack, from the top, moves to `b` ([`Self::move_bond_to_g_node`]).
    ///
    /// # Panics
    ///
    /// For the type 66 with t nodes in use, and where [`Self::t_propagate_for_splitting`] and
    /// [`Self::parameter_node_of_bond`] panic.
    pub fn move_shaping_and_curve_length_constraints(&mut self, a: Id<GNode>, b: Id<GNode>) {
        let use_t = self.use_t_nodes(self.partition_of(a));
        let count = usize::try_from(self.g_nodes[a].bond_counts.0[0]).unwrap_or(0);
        let walk: Vec<Id<Bond>> = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[a].bonds)
            .into_iter()
            .take(count)
            .collect();
        let mut stack = Vec::new();
        for h in walk {
            let d = self.bonds[h].d_node;
            if use_t && self.t_propagate_for_splitting(d) {
                continue;
            }
            match self.d_nodes[d].kind.0 {
                kind if Self::shaping_constraint(kind) => stack.push(h),
                25 => {
                    stack.push(h);
                    let bond = self
                        .parameter_node_of_bond(a, h)
                        .and_then(|p| self.p_nodes.nodes[p].parameter_bond);
                    if let Some(bond) = bond {
                        stack.push(bond);
                        stack.push(
                            self.bonds[bond]
                                .pair
                                .expect("a bond of a d node has the other bond of the d node (+64)"),
                        );
                    }
                }
                66 if use_t => not_ported(
                    "DCM2_g_node::t_node of a type 66 in move_shaping_and_curve_length_constraints",
                    0x9b_6c70,
                ),
                _ => {}
            }
        }
        while let Some(h) = stack.pop() {
            self.move_bond_to_g_node(h, b);
        }
    }

    /// `DCM2_d_node::t_propagate_for_splitting()` (slot 206, 0x404470) of `d`. O(k) in the chain of the
    /// PARAMETER_VALUE d nodes.
    ///
    /// - A type more than 80 gives `true`. A type of 19 or less gives `true` if it is not 12 and not 17.
    /// - A type of 20 to 80 gives `false` if its bit of 0x10D040F7E3010001 (from the type 20) is set.
    /// - A PARAMETER_VALUE (46) continues with the d node of the bond +112 of `DCM2_g_node::parameter_node(h)` of its
    ///   first bond h. Each other type gives `true`.
    ///
    /// # Panics
    ///
    /// For a d node with a helper object (+288): `correct_non_rigid_bond` of its equal derivative handler. For a
    /// PARAMETER_VALUE with no p node (the original reads a null pointer).
    ///
    /// A `DCM2_tcl_star_d_node` (a star d node of the type 25 of a tcl star) has its own slot 206 (0xaec260), which
    /// gives `false`.
    #[must_use]
    pub fn t_propagate_for_splitting(&self, d: Id<DNode>) -> bool {
        let tcl_star_d = self.d_nodes[d].kind.0 == 25
            && self
                .star_of_d(d)
                .and_then(|star| self.g_nodes[star].star.as_ref())
                .is_some_and(|data| data.kind == super::star::StarKind::TCurveLength);
        if tcl_star_d {
            return false;
        }
        let mut d = d;
        loop {
            if self.d_nodes[d].equal.is_some() {
                not_ported(
                    "DCM2_d_node::t_propagate_for_splitting with a helper object (+288)",
                    0x40_4470,
                );
            }
            let kind = self.d_nodes[d].kind.0;
            if kind > 80 {
                return true;
            }
            if kind <= 19 {
                return kind != 12 && kind != 17;
            }
            if (NO_T_PROPAGATE_BITS >> (kind - 20)) & 1 != 0 {
                return false;
            }
            if kind != 46 {
                return true;
            }
            let first = self.d_nodes[d].bonds[0];
            let p = self
                .parameter_node_of_bond(self.bonds[first].g_node, first)
                .expect("a PARAMETER_VALUE has its p node (t_propagate_for_splitting, 0x404470)");
            d = self.bonds[self.p_nodes.nodes[p].bond].d_node;
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::model::kinds::ConstraintKind;
    use crate::model::list::nodes_of;
    use crate::system::split_one_point::tests::bowtie;

    #[test]
    fn the_types_give_the_t_propagation_of_the_bits() {
        let (mut s, p) = bowtie();
        let h = s.bond_lists[s.g_nodes[p[1]].bonds]
            .head()
            .expect("a bond of the point 2");
        let d = s.bonds[h].d_node;
        let expected = [
            (0, true),
            (12, false),
            (17, false),
            (19, true),
            (20, false),
            (21, true),
            (36, false),
            (46 + 34, false),
            (79, true),
            (81, true),
        ];
        for (kind, result) in expected {
            s.d_nodes[d].kind = ConstraintKind(kind);
            assert_eq!(s.t_propagate_for_splitting(d), result, "the type {kind}");
        }
    }

    #[test]
    fn the_shaping_constraints_of_the_spline_move_to_the_child_from_the_top() {
        // The point 1 has four distances. Two of them get the shaping types 49 and 59, and one gets the curve length
        // 25 with no p node. The three move to the point 2 and arrive in the sequence of the walk, because the stack
        // moves them from its top to the head.
        let (mut s, p) = bowtie();
        let walk = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[p[0]].bonds);
        let kinds = [49, 25, 0, 59];
        for (&h, kind) in walk.iter().zip(kinds) {
            if kind != 0 {
                s.d_nodes[s.bonds[h].d_node].kind = ConstraintKind(kind);
            }
        }
        let before = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[p[1]].bonds);
        s.move_shaping_and_curve_length_constraints(p[0], p[1]);
        let moved: Vec<_> = [0, 1, 3].map(|i| walk[i]).into();
        let after = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[p[1]].bonds);
        assert_eq!(after[..3], moved[..]);
        assert_eq!(after[3..], before[..]);
        assert_eq!(nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[p[0]].bonds), [walk[2]]);
    }
}
