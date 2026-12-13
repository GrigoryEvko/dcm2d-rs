//! The rule `DCM2_constraints_implied_by_zero_radius_circles` (0xa0d600, decompiled line 1348 of
//! `prune_overconstrained`).
//!
//! A circle C whose centre point CP is on C itself has the radius 0. Thus each point P that is COINCIDENT to C is the
//! same point as CP, and the rule makes the IDENTICAL of P and CP.
//!
//! Measured with `gdb` (task C.1iz): the CAD model 13921 makes such an IDENTICAL, after the EQUAL_RADIUS of
//! `DCM2_imply_equal_radii_from_rigid_radii` (0x8dd550).
//!
//! The module also has `DCM2_prune_from_zero_radii` (0xa0d0e0, decompiled line 2187): a circle class whose radius is
//! fixed at 0 has the COINCIDENT bonds of its points pruned (task C.1pg).

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::RNode;
use super::type_classes::{FcState, GComp, TypeClass};
use super::{Partition, System};
use crate::branch::jbe;
use crate::model::NodeStatus;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

/// The index of the types table of the circles (the mask 514): the pointer +40 of a `DCM2_types_tables` (the tables
/// start at +16)
const CIRCLE_TABLE: usize = 3;

impl<F: Application> System<F> {
    /// `DCM2_constraints_implied_by_zero_radius_circles(unknown_list, system_dimension_list, global)` (0xa0d600). The
    /// result is `true` if the rule makes an IDENTICAL. O(c·b) for c circles with b bonds, plus the makes.
    ///
    /// Each circle C (the types 2 and 12) of `unknown_list` from the head, with no flag of `set_flag_on_identicals`,
    /// gets the flag ([`Self::flag_active_identicals`]). If C has no fixed set (`fixed_set(null, null)`, 0x5e6aa0),
    /// or the radius (slot 54) of its fixed set is not more than the linear resolution (`comisd` with `ja` to the
    /// skip, thus a NaN goes on), CP is `concentric_point(C, false)`. If CP is `coincident_to` C: each bond of
    /// `store_all_active(C, COINCIDENT)` from the top, to a point P whose identity class (+144) is 0 or less or is
    /// not the class of CP, with `allowed_implication(P, CP)` (0x5ef3e0):
    ///
    /// 1. With `collect_constraint_loops(2)`, a loop "imply_zero_radius_circle_case_1" gets `add_path(C, CP, 512)`
    ///    and the d node of the bond.
    /// 2. `make_constraint(P, IDENTICAL, CP, system_dimension_list, null, null, NOT_SPECIFIED, false, true)`
    ///    (0x5f12d0, [`Self::make_identical`]). The loop gets the new d node, then `loop_complete`.
    ///
    /// # Panics
    ///
    /// For the panics of the make.
    pub(crate) fn constraints_implied_by_zero_radius_circles(&mut self, p: Id<Partition>) -> bool {
        let mut flagged = HashSet::new();
        let mut result = false;
        for c in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if !matches!(self.geometry(c).kind.0, 2 | 12) || flagged.contains(&c) {
                continue;
            }
            self.flag_active_identicals(c, &mut flagged);
            let view = self.bond_globals().view;
            let linear = self.globals.resolutions.linear;
            let small_fixed_set = self
                .fixed_set_node(c, None)
                .is_none_or(|f| jbe(self.bond_geometry(f).radius(&view).abs(), linear));
            if !small_fixed_set {
                continue;
            }
            let Some(centre) = self.concentric_point(c, false) else {
                continue;
            };
            if !self.coincident_to(centre, c) {
                continue;
            }
            for h in self.active_stack(c, ConstraintKind::COINCIDENT) {
                let point = self.other_node(h);
                let class = self.g_nodes[point].identity_class;
                if self.geometry(point).kind != GeometryKind::POINT
                    || (class > 0 && class == self.g_nodes[centre].identity_class)
                    || !self.allowed_implication(point, centre)
                {
                    continue;
                }
                let members = self.collect_constraint_loops(p, 2).then(|| {
                    let mut members = self.equivalence_path(c, centre, GComp::POSITION);
                    members.push(self.bonds[h].d_node);
                    members
                });
                let list = self.partitions[p].system_dimensions;
                let d = self.make_identical(p, point, centre, list);
                if let Some(mut members) = members {
                    members.push(d);
                    self.partitions[p].plan.zero_radius_circle_loops.push(members);
                }
                result = true;
            }
        }
        result
    }

    /// `DCM2_prune_from_zero_radii(system)` (0xa0d0e0, decompiled line 2187 of `prune_overconstrained`). The result
    /// is `true` if a prune gives `true`. O(c·i) for c classes with i bond items, plus the prunes.
    ///
    /// With no type classes (the manager globals byte +16, option 1038100, and option 10510 give no use), the result
    /// is `false`. Else each class of the table 3 (the mask 514, the circles) of the active tt, from the head:
    ///
    /// 1. The class has a type node (`empty`, 0xb33f10, is false) and no contradiction (the state 5). G is the g node
    ///    of the first type node (class +80 → +56).
    /// 2. The constrained value of the internal freedom of G for the type 0 (`DCM2_g_node::internal_freedom`,
    ///    0x6608c0) has the state 3 (fixed), and its first value is less than the linear resolution L (`comisd`,
    ///    thus a NaN fails): the radius is fixed at 0.
    /// 3. Slot 320 of the class, `DCM2_pos_type_class::rigid_r_node(3)` (0xb31190, [`Self::pos_rigid_r_node`]), gives
    ///    a node.
    /// 4. With the point class PC of G (`DCM2_g_node::point_class`), each active bond item of the class (the list
    ///    +104, from the head) whose partner item (+80) has the class PC and whose d node is a COINCIDENT goes onto a
    ///    stack. A partner class of the kind 1025 or 514 with a TANGENT d node goes onto the stack if slot 256 of PC
    ///    accepts the partner class (a named stop of the port).
    /// 5. Each d node of the stack, from the top, gets slot 58 (`prune(14)`).
    ///
    /// Measured with `gdb` (task C.1pg): the rule prunes the COINCIDENT of a point and a circle in the `matrix`
    /// sessions 563, 1304, 4377, and 4850 (in 4850 in each evaluate and re-evaluate).
    ///
    /// # Panics
    ///
    /// For a class with no internal freedom of its node (the original reads a null pointer), for the TANGENT branch of
    /// the step 4 (slot 256 of a position class, task B.4), and for the panics of the prunes.
    pub(crate) fn prune_from_zero_radii(&mut self, p: Id<Partition>) -> bool {
        if !self.use_type_classes() {
            return false;
        }
        let tt = self.active_tt(p);
        let linear = self.globals.resolutions.linear;
        let mut result = false;
        for class in self.type_classes.classes_of_unchecked(p, tt, CIRCLE_TABLE) {
            let c = &self.type_classes.classes[class];
            let Some(&g) = c.members.first() else {
                continue;
            };
            if c.includes_contradiction() {
                continue;
            }
            let f = self.internal_freedom_of(g, 0, tt).expect(
                "DCM2_prune_from_zero_radii (0xa0d0e0) reads the internal freedom of the node of each circle class",
            );
            let value = &self.type_classes.freedoms[f].value;
            // `comisd` with `jbe` to the skip: a value of L or more, or a NaN, does not go on.
            if value.state != FcState::Fixed || jbe(linear, value.values[0]) {
                continue;
            }
            if self.pos_rigid_r_node(class, tt).is_none() {
                continue;
            }
            let pc = self.point_class(g);
            let mut stack = Vec::new();
            for &item in &self.type_classes.classes[class].items {
                let it = &self.type_classes.items[item];
                if it.passive {
                    continue;
                }
                let partner = it
                    .partner
                    .expect("a bond item of a d node has the item of the other end (+80)");
                let partner_class = self.type_classes.items[partner].class;
                let d = self.bonds[it.bond].d_node;
                let kind = self.d_nodes[d].kind;
                if pc == Some(partner_class) && kind == ConstraintKind::COINCIDENT {
                    stack.push(d);
                    continue;
                }
                let comp = self.type_classes.classes[partner_class].kind();
                assert!(
                    !((comp.0 == 1025 || comp.0 == 514) && kind == ConstraintKind::TANGENT),
                    "slot 256 of the point class for a TANGENT in DCM2_prune_from_zero_radii (0xa0d0e0) comes with \
                     task B.4"
                );
            }
            for d in stack.into_iter().rev() {
                result |= self.prune_d_node(d, NodeStatus::Pruned);
            }
        }
        result
    }

    /// `DCM2_pos_type_class::rigid_r_node(3)` (slot 320, 0xb31190) of the position class `class`: the first r node
    /// with the rigid bit (+232 bit 0) and the type 3 (RADIUS). O(m·r) for m members of the internal freedom and r
    /// radius bonds.
    ///
    /// G is the g node of the first type node of the class (+80 → +56). With no type node, or no internal freedom of
    /// G for the type 3, the result is `None`. Else each member of the internal freedom (the list +200, from the head)
    /// whose g node has a radius bond list (+176) with an active count (+16) that is not 0: the first (active count)
    /// radius bonds of the list, from the head.
    pub(crate) fn pos_rigid_r_node(&self, class: Id<TypeClass>, tt: u8) -> Option<Id<RNode>> {
        let &g = self.type_classes.classes[class].members.first()?;
        let f = self.internal_freedom_of(g, 3, tt)?;
        self.type_classes.freedoms[f].members.iter().find_map(|member| {
            let node = &self.g_nodes[member.g];
            let list = node.radius_bonds?;
            let count = usize::try_from(node.radius_bond_counts.0[0]).unwrap_or(0);
            nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
                .into_iter()
                .take(count)
                .map(|h| self.radius_bonds[h].r_node)
                .find(|&r| self.r_nodes[r].rigid && self.r_nodes[r].kind.0 == 3)
        })
    }
}
