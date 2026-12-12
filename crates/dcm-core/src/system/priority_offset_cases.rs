//! The rule `DCM2_prune_priority_offset_cases(unknown_list)` (0x8c92a0, decompiled line 1675 of
//! `prune_overconstrained`), with its part `prune_eq_dist_from_eq_rad` (0x8a8490).
//!
//! The rule stacks the equal distances of the unknown list. Then it calls the offset cases 1, 2, and 4
//! (`DCM2_prune_offset_case_1`, 0x882520, `DCM2_prune_offset_case_2`, 0x8806a0, `DCM2_prune_offset_case_4`,
//! 0x8777a0), and with the type classes `DCM2_prune_over_rigid_offsets` (0x8a6540) and
//! `DCM2_prune_eq_dist_from_eq_rad` (0x8a8eb0). The port has the stack, `DCM2_prune_offset_case_2` (task C.1ps), and
//! `prune_eq_dist_from_eq_rad`. The offset cases 1 and 4 and `prune_over_rigid_offsets` have no port: the port does
//! not call them, as before this module.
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
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;

/// The bit 1 of d node +296: a d node between two fixed geometries
const D_BETWEEN_FIXED: u32 = 2;
/// The component 2 of `active_equivalence_path` and `add_path`: the radius (the EQUAL_RADIUS types 12 and 44, and
/// the identities)
const RADIUS_COMPONENT: GComp = GComp(2);
/// The geometry type of a point
const POINT_TYPE: i32 = 0;
/// The geometry type of a line
const LINE_TYPE: i32 = 1;
/// The constraint type of an EQUAL_RADIUS d node
const EQUAL_RADIUS_TYPE: i32 = 12;
/// The internal type 42: a star d node of a pattern star
const PATTERN_STAR_TYPE: i32 = 42;
/// The bit 2 of d node +296 that `prune_offset_case_2` (0x87fc60) tests on an internal distance of an alias
/// parametric
const D_OFFSET_DISTANCE: u32 = 4;
/// The bit 0x40000 of d node +296 that `prune_offset_case_2` (0x87fc60) sets before the prune
const D_OFFSET_CASE_2: u32 = 0x4_0000;

impl<F: Application> System<F> {
    /// `DCM2_prune_priority_offset_cases(unknown_list)` (0x8c92a0) of the partition `p`. The result is `true` if a
    /// rule of the port prunes a d node. The caller does not read it. O(n) in the unknown list, plus the rule.
    ///
    /// 1. Each g node E of the unknown list from the head whose slot 270 (`equal_dist`) is not null, and that has no
    ///    flag of `set_flag_on_identicals(flag, null, null, false)`, gets the flag with its active identicals
    ///    ([`Self::flag_active_identicals`]), and goes on the stack of the equal distances.
    /// 2. `DCM2_prune_offset_case_1` and `_4`: no port (refer to the module doc). `DCM2_prune_offset_case_2`
    ///    (0x8806a0): [`Self::prune_offset_case_2`] of each equal distance of the stack from the index 0, with the
    ///    flag `!use best code` (the manager globals byte +19) if the type classes are in use, else `true`.
    /// 3. With the type classes ([`Self::use_type_classes`]): `DCM2_prune_over_rigid_offsets` (no port), then
    ///    `DCM2_prune_eq_dist_from_eq_rad` (0x8a8eb0): [`Self::prune_eq_dist_from_eq_rad`] of each equal distance of
    ///    the stack from the index 0. The stack grows downward, thus the walk starts at the last equal distance of
    ///    the unknown list.
    ///
    /// With types tables that are not complete (a mark of the make), the port cannot read the classes, and step 3
    /// does not run.
    ///
    /// # Panics
    ///
    /// As [`Self::prune_offset_case_2`].
    ///
    /// For the panics of [`Self::prune_eq_dist_from_eq_rad`].
    pub(crate) fn prune_priority_offset_cases(&mut self, p: Id<Partition>) -> bool {
        let mut flagged = HashSet::new();
        let mut stack = Vec::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if !self.is_equal_dist(g) || flagged.contains(&g) {
                continue;
            }
            self.flag_active_identicals(g, &mut flagged);
            stack.push(g);
        }
        // `DCM2_prune_offset_case_2` (0x8806a0) walks the stack from the index 0, thus from the last push. The flag
        // argument is `!use best code` (the manager globals byte +19) with the type classes, else `true`.
        let with_equal_radius = !self.use_type_classes() || !self.globals.use_best_code;
        let mut result = false;
        for &size in stack.iter().rev() {
            if self.g_nodes.contains(size) {
                result |= self.prune_offset_case_2(size, with_equal_radius);
            }
        }
        if !self.use_type_classes() {
            return result;
        }
        let tt = self.active_tt(p);
        if !self.type_classes.marks(p, tt).is_empty() {
            return result;
        }
        for &size in stack.iter().rev() {
            result |= self.prune_eq_dist_from_eq_rad(p, size);
        }
        result
    }

    /// The live walk of `DCM2_equal_size_util::get_next_hes` (0x488c80) over the equal sizes `sizes`: the active hes
    /// node after `current` in the list +528 of its size at this time, else the first active hes node of the next
    /// size. A passive node stops the walk of its list (an active node that becomes passive goes to the tail). O(h).
    fn next_active_hes(&self, sizes: &[Id<GNode>], current: Option<(usize, Id<DNode>)>) -> Option<(usize, Id<DNode>)> {
        let mut start = 0;
        if let Some((i, d)) = current {
            let es = self.equal_size(sizes[i]);
            if let Some(k) = es.hes.iter().position(|&x| x == d)
                && k + 1 < es.active
            {
                return Some((i, es.hes[k + 1]));
            }
            start = i + 1;
        }
        (start..sizes.len()).find_map(|i| {
            let es = self.equal_size(sizes[i]);
            (es.active > 0).then(|| (i, es.hes[0]))
        })
    }

    /// The two ends of the internal distance `d` as (circle, point) if they are concentric (`DCM2_g_node::concentric`)
    /// and one is a point and the other a circle (the types 2 and 12), else `None`. O(1).
    fn concentric_circle_and_point(&self, d: Id<DNode>) -> Option<(Id<GNode>, Id<GNode>)> {
        let [a, b] = self.d_ends(d);
        if !self.concentric(a, b) {
            return None;
        }
        let circle = |g: Id<GNode>| matches!(self.geometry(g).kind.0, 2 | 12);
        let point = |g: Id<GNode>| self.geometry(g).kind.0 == POINT_TYPE;
        if point(a) && circle(b) {
            Some((b, a))
        } else if circle(a) && point(b) {
            Some((a, b))
        } else {
            None
        }
    }

    /// The static `prune_offset_case_2(es, stack, flag, a4)` (0x87fc60) of the equal size `size`. The result is `true`
    /// if the rule prunes. O(h·b·h·b) in the hes nodes, the bonds of the circles, and the bonds of the tests.
    ///
    /// The rule finds a TANGENT (or an EQUAL_RADIUS) of a circle C whose length is an internal distance of the size:
    /// an internal distance from the centre P of C to C has the length of the radius of C.
    ///
    /// 1. With no active hes node (`DCM2_equal_size_util` with the identicals) between a point and a concentric
    ///    circle, the result is `false`.
    /// 2. The ends of each active hes node and their identicals get a flag F (`set_flag_on_identicals`).
    /// 3. Each active hes node of the live walk (refer to [`Self::next_active_hes`]) between a point P and a concentric
    ///    circle C: each of the first n bonds of C from the head (n the active count, +16) to a node O with the flag
    ///    F, whose d node T is a TANGENT, or an EQUAL_RADIUS with `a4`:
    ///    - O a circle (the types 2 and 12): A is `an_alias_parametric(O)`.
    ///    - Else T must be a TANGENT, and O a line or an alias parametric. A is `an_alias_parametric(O)`, and L
    ///      (`v19`) is `true` for a line.
    ///
    ///    Then the hes nodes of the size from the head (a second util): the first hes node with an end in the
    ///    identity class of O (+144, more than 0) gives X, the other end (the second end if the two match). With A
    ///    or L: X must have the type of a line if O is a line, the d node of the hes node must have the bit 2 of
    ///    +296 if A, and an active COINCIDENT of X (its first n bonds from the head) must go to the identity class of
    ///    P. Else, for a TANGENT, X must be concentric to O, and be a circle coincident to P (`coincident_to`, or
    ///    `implied_coi_due_to_circ_pattern`, 0x87f980), or a point in the identity class of P. For an EQUAL_RADIUS,
    ///    X must be a point concentric to O. The first such hes node pushes T on the stack S.
    /// 4. After the bonds of C: each d node of S from the top. With its two bonds active, the bit 0x40000 of +296 and
    ///    slot 58 (`prune(14)`). Then `DCM2_prune_repeated_constraint(d, null, null, 0, 0)` (0x8e70d0). The rule's
    ///    output stack and flag of the caller get the d node: no caller reads them.
    ///
    /// The result is `true` if a stack S was not empty.
    ///
    /// Measured with `gdb` in the `matrix` seed 2726: the rule prunes the TANGENT 30 of the circle 11 and the line 14
    /// (`DCM2_d_node::prune` from 0x88001b) in each evaluate. With no body for the rule, `_case_28` of
    /// `DCM2_prune_equal_distance_consistencies` found the line by the TANGENT and pruned the internal distance 81.
    ///
    /// # Panics
    ///
    /// For an identical of `size` that is not an equal size, for `implied_coi_due_to_circ_pattern` with pattern star
    /// bonds (type 42) on the point (task B.4), and as [`Self::prune_d_node`] and
    /// [`Self::prune_repeated_constraint_with`].
    fn prune_offset_case_2(&mut self, size: Id<GNode>, with_equal_radius: bool) -> bool {
        let sizes = self.stack_all_identicals(size);
        let mut cur = None;
        let mut found = false;
        while let Some((i, d)) = self.next_active_hes(&sizes, cur) {
            cur = Some((i, d));
            if self.concentric_circle_and_point(d).is_some() {
                found = true;
                break;
            }
        }
        if !found {
            return false;
        }
        let mut flagged = HashSet::new();
        let mut cur = None;
        while let Some((i, d)) = self.next_active_hes(&sizes, cur) {
            cur = Some((i, d));
            for g in self.d_ends(d) {
                self.flag_active_identicals(g, &mut flagged);
            }
        }
        let mut result = false;
        let mut cur = None;
        while let Some((i, d)) = self.next_active_hes(&sizes, cur) {
            cur = Some((i, d));
            let Some((circle, point)) = self.concentric_circle_and_point(d) else {
                continue;
            };
            let stack = self.offset_case_2_tangents(&sizes, circle, point, &flagged, with_equal_radius);
            if stack.is_empty() {
                continue;
            }
            result = true;
            for t in stack.into_iter().rev() {
                let [h1, h2] = self.d_nodes[t].bonds;
                if !self.bonds[h1].passive && !self.bonds[h2].passive {
                    self.d_nodes[t].flags |= D_OFFSET_CASE_2;
                    let _ = self.prune_d_node(t, NodeStatus::Pruned);
                }
                let _ = self.prune_repeated_constraint_with(t, None, false, false);
            }
        }
        result
    }

    /// Step 3 of [`Self::prune_offset_case_2`] for the circle `circle` and its centre `point`: the stack S, in the
    /// sequence of the pushes. O(b·h·b).
    fn offset_case_2_tangents(
        &self,
        sizes: &[Id<GNode>],
        circle: Id<GNode>,
        point: Id<GNode>,
        flagged: &HashSet<Id<GNode>>,
        with_equal_radius: bool,
    ) -> Vec<Id<DNode>> {
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let same = |a: Id<GNode>, b: Id<GNode>| class(a) > 0 && class(a) == class(b);
        let kind = |g: Id<GNode>| self.geometry(g).kind.0;
        let mut stack = Vec::new();
        for h in self.first_active_bonds(circle) {
            let other = self.other_node(h);
            if !flagged.contains(&other) {
                continue;
            }
            let t = self.bonds[h].d_node;
            let tk = self.d_nodes[t].kind;
            let tangent = tk == ConstraintKind::TANGENT;
            if !tangent && tk.0 != EQUAL_RADIUS_TYPE || (tk.0 == EQUAL_RADIUS_TYPE && !with_equal_radius) {
                continue;
            }
            let ko = kind(other);
            let alias = self.an_alias_parametric(other);
            let (tangent_path, line) = if matches!(ko, 2 | 12) {
                (tangent, false)
            } else {
                if !tangent || (!alias && ko != LINE_TYPE) {
                    continue;
                }
                (false, ko == LINE_TYPE)
            };
            let along = alias || line;
            let mut hit = false;
            let mut cur = None;
            while let Some((i, e)) = self.next_active_hes(sizes, cur) {
                cur = Some((i, e));
                let [x, y] = self.d_ends(e);
                let far = if same(x, other) {
                    y
                } else if same(y, other) {
                    x
                } else {
                    continue;
                };
                hit = if along {
                    (!alias || self.d_nodes[e].flags & D_OFFSET_DISTANCE != 0)
                        && (ko != LINE_TYPE || kind(far) == LINE_TYPE)
                        && self.first_active_bonds(far).into_iter().any(|k| {
                            self.d_nodes[self.bonds[k].d_node].kind == ConstraintKind::COINCIDENT
                                && same(self.other_node(k), point)
                        })
                } else if tangent_path {
                    self.concentric(far, other)
                        && if kind(far) == POINT_TYPE {
                            same(far, point)
                        } else {
                            matches!(kind(far), 2 | 12)
                                && (self.coincident_to(far, point) || self.implied_coi_due_to_circ_pattern(point, far))
                        }
                } else {
                    kind(far) == POINT_TYPE && self.concentric(far, other)
                };
                if hit {
                    break;
                }
            }
            if hit {
                stack.push(t);
            }
        }
        stack
    }

    /// The first n bonds of `g` from the head, with n the active count of its bond list (+16). O(b).
    fn first_active_bonds(&self, g: Id<GNode>) -> Vec<Id<Bond>> {
        let n = usize::try_from(self.g_nodes[g].bond_counts.0[0]).unwrap_or(0);
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .take(n)
            .collect()
    }

    /// The static `implied_coi_due_to_circ_pattern(a1, a2)` (0x87f980): `false` if `a1` is not a point, if `a2` is
    /// not a circle (the types 2 and 12), or if `a1` has no active bond of the type 42 (a pattern star d node). O(b).
    ///
    /// # Panics
    ///
    /// With a pattern star bond: the walk of the circular patterns (`collect_patterned_set`) comes with task B.4.
    fn implied_coi_due_to_circ_pattern(&self, a1: Id<GNode>, a2: Id<GNode>) -> bool {
        if self.geometry(a1).kind.0 != POINT_TYPE || !matches!(self.geometry(a2).kind.0, 2 | 12) {
            return false;
        }
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(a1, ConstraintKind(PATTERN_STAR_TYPE), None, &mut stack);
        assert!(
            stack.is_empty(),
            "implied_coi_due_to_circ_pattern (0x87f980) of a point with a pattern star bond (collect_patterned_set) \
             comes with task B.4"
        );
        false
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
