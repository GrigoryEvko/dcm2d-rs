//! The rule `DCM2_prune_priority_offset_cases(unknown_list)` (0x8c92a0, decompiled line 1675 of
//! `prune_overconstrained`), with its part `prune_eq_dist_from_eq_rad` (0x8a8490).
//!
//! The rule stacks the equal distances of the unknown list. Then it calls the offset cases 1, 2, and 4
//! (`DCM2_prune_offset_case_1`, 0x882520, `DCM2_prune_offset_case_2`, 0x8806a0, `DCM2_prune_offset_case_4`,
//! 0x8777a0), and with the type classes `DCM2_prune_over_rigid_offsets` (0x8a6540) and
//! `DCM2_prune_eq_dist_from_eq_rad` (0x8a8eb0). The port has the stack and `prune_eq_dist_from_eq_rad`. The offset
//! cases and `prune_over_rigid_offsets` have no port: the port does not call them, as before this module.
//!
//! Measured with `gdb` (task C.1pg): in the `matrix` seed 1340, `prune_eq_dist_from_eq_rad` makes the internal
//! distance between the concentric circles 0 and 6 passive. Without the rule, the J of the first Newton iteration
//! (`full_pre_solve`) has 18 × 15 rows in the port and 17 × 15 in the original.
//!
//! Measured with `gdb` (task C.1pl, a breakpoint on 0x8a8490 and on `DCM2_d_node::prune`, 0x4145f0, with a return
//! address in 0x8a8490): the original prunes in the calls 2, 6, 12, 25, 38, 51, 64, 77, and 90 of the rule in the
//! `matrix` seed 1340 (93 calls), in 3 of 618 calls in 2946, and in 5 of 144 calls in 2362. The port prunes in the
//! calls 2 and 6 of 1340, as the original, and then stops at `ellipse_resolvable` (0x9096c0). The seed 2362 agrees.
//! In 2946 the port differs before the first prune of the original (call 242): its first difference is the status
//! 3 in place of 9 of the scalable set 7 and its members, which this rule does not cause.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::{Bond, DNode, GNode};
use super::type_classes::{FcState, GComp, InternalFreedom};
use super::{Partition, System};
use crate::model::NodeStatus;
use crate::model::arena::Id;
use crate::model::list::nodes_of;

/// The bit 1 of d node +296: a d node between two fixed geometries
const D_BETWEEN_FIXED: u32 = 2;
/// The component 2 of `active_equivalence_path` and `add_path`: the radius (the EQUAL_RADIUS types 12 and 44, and
/// the identities)
const RADIUS_COMPONENT: GComp = GComp(2);
/// The geometry type of a point
const POINT_TYPE: i32 = 0;

impl<F: Application> System<F> {
    /// `DCM2_prune_priority_offset_cases(unknown_list)` (0x8c92a0) of the partition `p`. The result is `true` if a
    /// rule of the port prunes a d node. The caller does not read it. O(n) in the unknown list, plus the rule.
    ///
    /// 1. Each g node E of the unknown list from the head whose slot 270 (`equal_dist`) is not null, and that has no
    ///    flag of `set_flag_on_identicals(flag, null, null, false)`, gets the flag with its active identicals
    ///    ([`Self::flag_active_identicals`]), and goes on the stack of the equal distances.
    /// 2. `DCM2_prune_offset_case_1`, `_2`, and `_4`: no port (refer to the module doc).
    /// 3. With the type classes ([`Self::use_type_classes`]): `DCM2_prune_over_rigid_offsets` (no port), then
    ///    `DCM2_prune_eq_dist_from_eq_rad` (0x8a8eb0): [`Self::prune_eq_dist_from_eq_rad`] of each equal distance of
    ///    the stack from the index 0. The stack grows downward, thus the walk starts at the last equal distance of
    ///    the unknown list.
    ///
    /// With types tables that are not complete (a mark of the make), the port cannot read the classes, and the result
    /// is `false`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::prune_eq_dist_from_eq_rad`].
    pub(crate) fn prune_priority_offset_cases(&mut self, p: Id<Partition>) -> bool {
        if !self.use_type_classes() {
            return false;
        }
        let tt = self.active_tt(p);
        if !self.type_classes.marks(p, tt).is_empty() {
            return false;
        }
        let mut flagged = HashSet::new();
        let mut stack = Vec::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if !self.is_equal_dist(g) || flagged.contains(&g) {
                continue;
            }
            self.flag_active_identicals(g, &mut flagged);
            stack.push(g);
        }
        let mut result = false;
        for &size in stack.iter().rev() {
            result |= self.prune_eq_dist_from_eq_rad(p, size);
        }
        result
    }

    /// `prune_eq_dist_from_eq_rad(equal_dist)` (0x8a8490) of the equal size `size`. The result is `true` if the rule
    /// prunes an internal distance. O(h²) in the active hes nodes, plus the prunes.
    ///
    /// An internal distance between a circle and its centre (the two ends have the same position class) has the
    /// value of the radius. Thus two such distances of one equal size, with circles of one radius freedom that an
    /// EQUAL_RADIUS path joins, are the same constraint, and the rule prunes all of them but one.
    ///
    /// 1. With fewer than two hes nodes (`DCM2_equal_size_util`, +1060: the node count of the hes lists), the result
    ///    is `false`.
    /// 2. Each active hes node from the head (`get_next_hes`): the d node D, the ends g1 (the bond +120) and g2 (its
    ///    pair). The position class P of g1 (`point_class`) must have no contradiction, and must be the position
    ///    class of g2. If g1 is a circle (the types 2 and 12) and g2 a point, B is the bond of g1. If g2 is a circle
    ///    and g1 a point, B is the bond of g2. The class of B (`DCM2_h_node::type_class`) with no contradiction must
    ///    have a radius freedom R whose state is not 5 (contradicted), with two members or more. Then B goes on the
    ///    stack S.
    /// 3. With fewer than two bonds in S, the result is `false`.
    /// 4. The groups. A bond A comes from the top of S. Each other bond X of S from the top goes into the group of A
    ///    if X has the radius freedom of A and an active radius path (`active_equivalence_path` with the component
    ///    2) goes from the g node of X to the g node of A. Else X goes on the stack Q. The kept bond K is A, or the
    ///    last X of the group whose d node has the bit 1 of +296 or `in_parallel_with_dependence`. The bonds of Q go
    ///    back to S in their sequence.
    /// 5. A group of two bonds or more: each bond X of the group that is not K, from the last bond of the group,
    ///    gets slot 58 (`prune(14)`) of its d node ([`Self::prune_d_node`]). With `collect_constraint_loops(1)`, a
    ///    loop gets `add` of the d node of X and of K, and `add_path` of their g nodes with the component 2. Then
    ///    `DCM2_prune_repeated_constraint(d(X), d(K), null, 0, 0)`.
    ///
    /// # Panics
    ///
    /// For an equal size with identicals ([`Self::equal_size_util_counts`]), and for the panics of the prune.
    pub(crate) fn prune_eq_dist_from_eq_rad(&mut self, p: Id<Partition>, size: Id<GNode>) -> bool {
        let _ = self.equal_size_util_counts(size);
        if self.equal_size(size).hes.len() <= 1 {
            return false;
        }
        let tt = self.active_tt(p);
        let hes: Vec<Id<DNode>> = {
            let es = self.equal_size(size);
            es.hes[..es.active].to_vec()
        };
        let mut s: Vec<Id<Bond>> = hes.into_iter().filter_map(|d| self.circle_centre_bond(d, tt)).collect();
        if s.len() <= 1 {
            return false;
        }
        let mut result = false;
        while let Some(a) = s.pop() {
            let freedom = self.bond_radius_freedom(a, tt);
            let a_node = self.bonds[a].g_node;
            let mut group = vec![a];
            let mut rest = Vec::new();
            let mut kept = a;
            while let Some(x) = s.pop() {
                let x_node = self.bonds[x].g_node;
                let joined = self.bond_radius_freedom(x, tt) == freedom
                    && (x_node == a_node || !self.equivalence_path(x_node, a_node, RADIUS_COMPONENT).is_empty());
                if !joined {
                    rest.push(x);
                    continue;
                }
                group.push(x);
                let d = self.bonds[x].d_node;
                if self.d_nodes[d].flags & D_BETWEEN_FIXED != 0 || self.in_parallel_with_dependence(d) {
                    kept = x;
                }
            }
            while let Some(x) = rest.pop() {
                s.push(x);
            }
            if group.len() > 1 {
                self.prune_eq_rad_group(p, &group, kept);
                result = true;
            }
        }
        result
    }

    /// The bond B of step 2 of [`Self::prune_eq_dist_from_eq_rad`] for the hes d node `d`, or `None`. O(1).
    fn circle_centre_bond(&self, d: Id<DNode>, tt: u8) -> Option<Id<Bond>> {
        let first = self.d_nodes[d].bonds[0];
        let pair = self.bond_pair(first);
        let (g1, g2) = (self.bonds[first].g_node, self.bonds[pair].g_node);
        let class = self.point_class(g1)?;
        if self.type_classes.class(class).includes_contradiction() || self.point_class(g2) != Some(class) {
            return None;
        }
        let circle = |g: Id<GNode>| matches!(self.geometry(g).kind.0, 2 | 12);
        let point = |g: Id<GNode>| self.geometry(g).kind.0 == POINT_TYPE;
        let bond = if circle(g1) && point(g2) {
            first
        } else if circle(g2) && point(g1) {
            pair
        } else {
            return None;
        };
        let freedom = self.bond_radius_freedom(bond, tt)?;
        let f = &self.type_classes.freedoms[freedom];
        (f.value.state != FcState::Contradicted && f.members.len() > 1).then_some(bond)
    }

    /// `DCM2_type_class::internal_freedom(RADIUS)` (0xb35230) of the class of the bond `h`
    /// (`DCM2_h_node::type_class`, 0x61ef70), or `None` for a bond with no class or a class with a contradiction.
    /// O(1).
    fn bond_radius_freedom(&self, h: Id<Bond>, tt: u8) -> Option<Id<InternalFreedom>> {
        let class = self.bond_type_class(h, tt)?;
        if self.type_classes.class(class).includes_contradiction() {
            return None;
        }
        self.class_internal_freedom(class)
    }

    /// Step 5 of [`Self::prune_eq_dist_from_eq_rad`] (the decompiled lines from `LABEL_37`): the prunes of the bonds of
    /// `group` that are not `kept`, from the last bond of the group. O(g) prunes.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::prune_d_node`] and of `DCM2_prune_repeated_constraint`.
    fn prune_eq_rad_group(&mut self, p: Id<Partition>, group: &[Id<Bond>], kept: Id<Bond>) {
        let kept_d = self.bonds[kept].d_node;
        for &x in group.iter().rev() {
            if x == kept {
                continue;
            }
            let d = self.bonds[x].d_node;
            let _ = self.prune_d_node(d, NodeStatus::Pruned);
            if self.collect_constraint_loops(p, 1) {
                let mut members = vec![d, kept_d];
                let path = self.equivalence_path(self.bonds[x].g_node, self.bonds[kept].g_node, RADIUS_COMPONENT);
                for e in path {
                    if !members.contains(&e) {
                        members.push(e);
                    }
                }
                self.partitions[p].plan.zero_triangle_loops.push(members);
            }
            let _ = self.prune_repeated_constraint_with(d, Some(kept_d), false, false);
        }
    }
}
