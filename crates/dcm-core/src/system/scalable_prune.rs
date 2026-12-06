//! The set rules of `prune_overconstrained` (0x644410, task C.1ev): `DCM2_move_passive_in_set` (0x79a370, decompiled
//! line 407) and `DCM2_process_scalable_sets` (0x93d270, decompiled lines 666 and 2013).
//!
//! Each function walks the sets of the unknown list. The port has the walks and the tests that select the sets and
//! the members that a rule can change. Where a rule can change the graph, a guard stops with the name of the rule. A
//! guard test is a superset of the tests of the original: it does not read the flags of the original, and it stops
//! at the first member that the rule can read further.
//!
//! The probe with `gdb` of 96 api models (the seeds of the old stop of task C.1ev): `move_passive_set_members`
//! (0x960b20) gives `true` 71 times in 7,605 calls, `process_scalable_set_1` (0x93c340), `process_scalable_set_2`
//! (0x93b470), `process_ani_scalable_set_1` (0x934e40), and `prune_excess_point_cois_between_sets` (0x936250) give
//! `false` at each call, and `prune_scalable_set_3` (0x933e80) gives `true` at each call (refer to
//! [`System::guard_prune_scalable_set_3`]).

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::{Bond, FixedState, GNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

/// The bit 1 of d node +296: a d node between two fixed geometries, or between two members of a set.
const D_BETWEEN_FIXED: u32 = 2;
/// The bit 0 of d node +296: an identity d node.
const D_IDENTITY: u32 = 1;
/// The bit 0x20 of g node +488, which `stack_passive_in_set` (0x79b750) tests.
const G_FLAG_20: u32 = 0x20;

impl<F: Application> System<F> {
    /// The sets of the unknown list of `p` that the two rules read: an application set (the type bits 0x4000380)
    /// whose slot 55 (`system(false)`) is `false`, from the head of the list. O(n).
    ///
    /// The rules skip the internal rigid set of a spline (`process_spline_and_set_stack`, 0x9a1ad0), whose slot 55 is
    /// `true`. `gdb` measured the `wide` model of the seed 6615: the count +116 is 1 at the second
    /// `prune_overconstrained`, and `move_passive_set_members` has no hit.
    fn rule_sets(&self, p: Id<Partition>) -> Vec<Id<GNode>> {
        nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown)
            .into_iter()
            .filter(|&g| self.is_app_set(g) && !self.system_node(g))
            .collect()
    }

    /// `DCM2_move_passive_in_set(unknown_list)` (0x79a370, decompiled line 407 of `prune_overconstrained`). The result
    /// is `true` if `move_passive_set_members` (0x960b20) of a set gives `true`. O(n + m·b) in the nodes, the members,
    /// and their bonds.
    ///
    /// For each set with members, `DCM2_passive_in_set_repository::store_passive_set_members` (0x79ba60) makes three
    /// flags of the members (`flag_dependees_in_set`, the lines through an active point, and the useful points), then
    /// `stack_passive_in_set` (0x79b750) stacks the members that the flags do not hold. The stacked members become
    /// passive: their active bonds and the pairs of the bonds get `passify`, and the members leave the set. The flags
    /// only remove members from the stack, thus [`Self::passive_in_set_candidates`] (the stack without the flags) is
    /// a superset of the stack. With no candidate, the stack is empty: the repository gives `false` and the set does
    /// not change. Then `DCM2_restore_passive_in_set` (decompiled line 2285) does not act.
    ///
    /// # Panics
    ///
    /// For a set with a candidate: the flags and the moves of the stacked members come with task C.1ev.
    pub(crate) fn move_passive_in_set(&self, p: Id<Partition>) -> bool {
        for set in self.rule_sets(p) {
            if self.set_members(set).is_empty() {
                continue;
            }
            assert!(
                self.passive_in_set_candidates(set).is_empty(),
                "DCM2_passive_in_set_repository::store_passive_set_members (0x79ba60) of a set with a passive member \
                 comes with task C.1ev"
            );
        }
        false
    }

    /// The tests of `stack_passive_in_set` (0x79b750) without the three flags: the members of `set` from the tail of
    /// the member list. O(m·b) in the members and their bonds.
    ///
    /// A candidate is a point or a line (the type 0 or 1), is not fixed or frozen in a set that is not fixed (+140), is
    /// not dragged directly (`being_dragged_directly(false)`), has no bit 0x20 in +488, has the resolving bias kind 1,
    /// and is passive in the set ([`Self::passive_in_set`]).
    fn passive_in_set_candidates(&self, set: Id<GNode>) -> Vec<Id<GNode>> {
        let set_not_fixed = self.g_nodes[set].fixed != FixedState::FIXED;
        let mut members = self.set_members(set);
        members.reverse();
        members
            .into_iter()
            .filter(|&g| {
                let node = &self.g_nodes[g];
                u32::try_from(self.geometry(g).kind.0).is_ok_and(|t| t <= 1)
                    && !(node.fixed.0 <= 1 && set_not_fixed)
                    && !self.being_dragged_directly(g, false)
                    && node.flags & G_FLAG_20 == 0
                    && self.resolving_bias_kind(g) == 1
                    && self.passive_in_set(set, g)
            })
            .collect()
    }

    /// `DCM2_passive_in_set_repository::is_passive_in_set(g)` (0x79b630): the dormant lists of a g node are null
    /// (0x42a590 and 0x42a5a0), thus the result is `true` if the d node of each active bond of `g` has the bit 1 of
    /// +296 and the other end of the bond is in `set` (`my_set`). O(b) in the active bonds.
    fn passive_in_set(&self, set: Id<GNode>, g: Id<GNode>) -> bool {
        self.active_bonds(g).into_iter().all(|h| {
            self.d_nodes[self.bonds[h].d_node].flags & D_BETWEEN_FIXED != 0
                && self.my_set(self.other_node(h)) == Some(set)
        })
    }

    /// `DCM2_process_scalable_sets(system, a2)` (0x93d270). The result is `false`: each rule that the port has gives
    /// `false`. With `a2` (the rule pass, decompiled line 666), each scalable set (the type 7) gets
    /// `process_scalable_set_1(.., true)`. Without `a2` (decompiled line 2013), each scalable set gets
    /// `process_scalable_set_1(.., false)`, `process_scalable_set_2`, `prune_symmetric_into_scalable`, and
    /// `prune_scalable_set_3`, and each uni- or bi-scalable set (the types 8 and 9) gets
    /// `process_ani_scalable_set_1`. Then `prune_excess_point_cois_between_sets`. O(n + m·b) in the nodes, the
    /// members, and their bonds.
    ///
    /// The original gives `false` at once if the unknown list is empty, or if the sum of the counts +104, +108, and
    /// +112 of the global data (the scalable sets) is 0.
    ///
    /// # Panics
    ///
    /// Where a guard of a rule stops (refer to the guards of the rules).
    pub(crate) fn process_scalable_sets(&self, p: Id<Partition>, a2: bool) -> bool {
        let data = &self.partitions[p].global_data;
        let count = data
            .scalable_sets
            .wrapping_add(data.uni_scalable_sets)
            .wrapping_add(data.bi_scalable_sets);
        if self.g_lists[self.partitions[p].unknown].is_empty() || count == 0 {
            return false;
        }
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            match self.geometry(g).kind.0 {
                7 => {
                    let _ = self.process_scalable_set_1(p, g, a2);
                    if !a2 {
                        self.guard_process_scalable_set_2(g);
                        self.guard_prune_symmetric_into_scalable(p, g);
                        self.guard_prune_scalable_set_3(g);
                    }
                }
                8 | 9 if !a2 && self.is_app_set(g) => self.guard_process_ani_scalable_set_1(g),
                _ => {}
            }
        }
        if !a2 {
            self.guard_prune_excess_point_cois_between_sets(p);
        }
        false
    }

    /// The walk of `process_scalable_set_1(set, list, a3)` (0x93c340) up to its first change of the graph. The rule
    /// gives `false` at once with no member, or if the count of the sets (+116 of the global data of the first member)
    /// is 0. Without `a3`, it also gives `false` if the system object +3280 is not null (always null in the port).
    /// O(m² · n) in the members and their identicals.
    ///
    /// 1. Each member M from the head whose alias (slot 3) is 0 and that does not have the flag F1. M and its
    ///    identicals get F1 (`set_flag_on_identicals`). A new flag F2.
    /// 2. Each identical I of M (`stack_identicals`, from the top of the stack) whose graph node R is a set (the type
    ///    10) without F2. R gets F2. The first line L1 of the members of `set` and the first line L2 of the members of
    ///    R (each from the head, L2 in the inner loop) that are parallel (`DCM2_g_node::parallel`, the class +148)
    ///    select a pair. With `a3`, a pair ends the step for I. Without `a3`, no pair ends it.
    /// 3. A new flag F3. Each member N from M to the end of the member list whose alias is 0, that has no F3, and whose
    ///    identity class (+144) is not the positive class of M. N and its identicals get F3. Each identical J of N
    ///    (from the top of the stack) whose graph node is R gets to the change of the graph: without `a3`, the
    ///    transform of M to I with the pair, and with `a3` (if M, I, N, and J are points) the lines parallel to M N and
    ///    to I J (`get_or_make_line_parallel_to_points`, 0x936110). With `a3`, the first such J ends the walk of N.
    ///
    /// # Panics
    ///
    /// At the change of the graph of step 3.
    fn process_scalable_set_1(&self, p: Id<Partition>, set: Id<GNode>, a3: bool) -> bool {
        let members = self.set_members(set);
        if members.is_empty() || self.partitions[p].global_data.sets == 0 {
            return false;
        }
        let alias_point = |g: Id<GNode>| self.geometry(g).kind.class_alias() == GeometryKind::POINT;
        let lines = |s: Id<GNode>| {
            self.set_members(s)
                .into_iter()
                .filter(|&g| self.geometry(g).kind == GeometryKind::LINE)
        };
        let mut f1: HashSet<Id<GNode>> = HashSet::new();
        for (i, &m) in members.iter().enumerate() {
            if !alias_point(m) || f1.contains(&m) {
                continue;
            }
            f1.extend(self.stack_identicals(m));
            let mut f2: HashSet<Id<GNode>> = HashSet::new();
            for identical in self.stack_identicals(m).into_iter().rev() {
                let r = self.graph_node(identical);
                if self.geometry(r).kind != GeometryKind::SET || !f2.insert(r) {
                    continue;
                }
                let pair = lines(set).find_map(|l1| lines(r).find(|&l2| self.g_parallel(l1, l2)).map(|l2| (l1, l2)));
                if pair.is_some() == a3 {
                    continue;
                }
                let class = self.g_nodes[m].identity_class;
                let mut f3: HashSet<Id<GNode>> = HashSet::new();
                for &n in &members[i..] {
                    let own = self.g_nodes[n].identity_class;
                    if (own > 0 && own == class) || !alias_point(n) || f3.contains(&n) {
                        continue;
                    }
                    f3.extend(self.stack_identicals(n));
                    let found = self
                        .stack_identicals(n)
                        .into_iter()
                        .rev()
                        .find(|&j| self.graph_node(j) == r);
                    let Some(j) = found else {
                        continue;
                    };
                    assert!(
                        a3,
                        "the transform of process_scalable_set_1 (0x93c340) of two members with identicals in a rigid \
                         set with a parallel line comes with task C.1lb"
                    );
                    let point = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::POINT;
                    assert!(
                        !(point(m) && point(identical) && point(n) && point(j)),
                        "the lines parallel to the points of process_scalable_set_1 (0x93c340, \
                         get_or_make_line_parallel_to_points 0x936110) come with task C.1lb"
                    );
                    break;
                }
            }
        }
        false
    }

    /// The walk of `process_scalable_set_2(set, list)` (0x93b470) up to its first change of the graph. The result of
    /// the rule is `false` with no change if the walk does not get to that change. O(m² · b) in the members and the
    /// identity bonds.
    ///
    /// 1. Slot 117 (`any_kind_of_anisotropically_scalable_set`) of the set gives `false` at once.
    /// 2. The members from the head: the first angular member A (`an_angular_geometry(false)`) that is new in the
    ///    flagged nodes F, and that has a direct PARALLEL bond (`store_all_direct_bonds(4)`: the bonds of the full list
    ///    with no `ignore`, read from the top of the stack) to a fixed node (+140 is 0), selects the bond B.
    /// 3. Then each member P from the head that is a free point (+140 is not 0, the type 0) and new in F: the identity
    ///    bonds of the identicals of P (`stack_identicals(stack, hstack, false)`), from the top of the stack. Each bond
    ///    h puts its two ends X and Y into F. Until a fixed end in the set (`graph_node` is the set) is found: with no
    ///    candidate yet and slot 276 (`constraint_solvability_state(0, 0, 0)`) 4, h is the candidate if Y is fixed and
    ///    X is in the set, and the other bond of h if Y is in the set and X is fixed. A fixed end in the set clears the
    ///    candidate. The first candidate of the walk is kept. The second candidate goes to the compare of the angles
    ///    (`angle_from_line_to_point_dir`), which can make a DISTANCE and prune a d node.
    ///
    /// Measured with `gdb` in the `wide` models of the seeds 8557, 3938, and 7823: each call gives 0 and no call
    /// gets to `angle_from_line_to_point_dir`.
    ///
    /// # Panics
    ///
    /// For a second candidate (the compare of the angles, the DISTANCE, and the constraint loop).
    fn guard_process_scalable_set_2(&self, set: Id<GNode>) {
        if self.is_app_set(set) && self.app_set_data(set).kind.anisotropic() {
            return;
        }
        let members = self.set_members(set);
        let mut flagged: Vec<Id<GNode>> = Vec::new();
        let push = |flagged: &mut Vec<Id<GNode>>, g: Id<GNode>| {
            let new = !flagged.contains(&g);
            if new {
                flagged.push(g);
            }
            new
        };
        let found = members.iter().copied().find(|&a| {
            if !self.an_angular_geometry(a) || !push(&mut flagged, a) {
                return false;
            }
            nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[a].bonds)
                .into_iter()
                .filter(|&h| {
                    let d = self.bonds[h].d_node;
                    !self.d_ignore(d) && self.d_nodes[d].kind == ConstraintKind::PARALLEL
                })
                .rev()
                .any(|h| self.g_nodes[self.other_node(h)].fixed == FixedState::FIXED)
        });
        if found.is_none() {
            return;
        }
        let fixed = |g: Id<GNode>| self.g_nodes[g].fixed == FixedState::FIXED;
        let mut first = None;
        for &p in &members {
            if fixed(p) || self.geometry(p).kind != GeometryKind::POINT || !push(&mut flagged, p) {
                continue;
            }
            let mut bonds = Vec::new();
            self.identity_bonds_of_identicals(p, &mut vec![p], &mut bonds);
            let (mut held, mut candidate) = (false, None);
            while let Some(h) = bonds.pop() {
                let (x, y) = (self.bonds[h].g_node, self.other_node(h));
                push(&mut flagged, x);
                push(&mut flagged, y);
                if held {
                    continue;
                }
                let (x_in, y_in) = (self.graph_node(x) == set, self.graph_node(y) == set);
                if (x_in && fixed(x)) || (y_in && fixed(y)) {
                    held = true;
                    continue;
                }
                if candidate.is_none() && self.constraint_solvability_state(self.bonds[h].d_node, 0) == 4 {
                    if fixed(y) && x_in {
                        candidate = Some(h);
                    } else if y_in && fixed(x) {
                        candidate = self.bonds[h].pair;
                    }
                }
            }
            if held {
                candidate = None;
            }
            if let Some(h) = candidate {
                assert!(
                    first.is_none(),
                    "the compare of the angles of process_scalable_set_2 (0x93b470, angle_from_line_to_point_dir) comes \
                     with task C.1ev"
                );
                first = Some(h);
            }
        }
    }

    /// `DCM2_g_node_util::stack_identicals(g, flag, stack, hstack, false, false, false, false)` (0x606310) from `g`:
    /// each active bond of `g` from the head (a passive bond ends the walk of `g`) whose d node is an identity (the
    /// bit 0 of +296) and whose other end has no flag goes onto `bonds`, and the walk continues at the other end.
    /// `visited` holds the nodes with the flag. O(n · b).
    fn identity_bonds_of_identicals(&self, g: Id<GNode>, visited: &mut Vec<Id<GNode>>, bonds: &mut Vec<Id<Bond>>) {
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if self.bonds[h].passive {
                return;
            }
            if self.d_nodes[self.bonds[h].d_node].flags & D_IDENTITY == 0 {
                continue;
            }
            let other = self.other_node(h);
            if visited.contains(&other) {
                continue;
            }
            bonds.push(h);
            visited.push(other);
            self.identity_bonds_of_identicals(other, visited, bonds);
        }
    }

    /// The walk of `prune_symmetric_into_scalable(set)` (0x9372f0) up to the axes of the symmetries. The rule gives
    /// `false` at once if the count of the SYMMETRIC constraints (+52 of the global data) is 0, or if the set has no
    /// member. O(m² · i) in the members and the bond items of their classes.
    ///
    /// 1. Each member A from the head with constraints (slot 199, `n_constraints(true)`, is not 0) and a type class CA
    ///    (`DCM2_g_node::type_class`, 0xb39120).
    /// 2. Each member B after A with constraints. Its type class CB must have the kind of CA (+8, +44). Then
    ///    `symmetric_about(CA, CB, true)` gives the classes of the axes of the symmetries of A and B.
    /// 3. An axis class with no node in the set (`gnode_in_set`) and with bond items (+104) gets the walk of its items:
    ///    `DCM2_calculate_symmetry_axis`, the move of the axis (`transform_to_coincide` between `save_transform` and
    ///    `restore_transform`), and the prune of the satisfied d nodes. The guard stops at an axis class with bond
    ///    items, also if it has a node in the set (the local types table of the set has no port).
    ///
    /// # Panics
    ///
    /// For an axis class with bond items.
    fn guard_prune_symmetric_into_scalable(&self, p: Id<Partition>, set: Id<GNode>) {
        if self.partitions[p].global_data.symmetric == 0 {
            return;
        }
        let members = self.set_members(set);
        let constrained = |g: Id<GNode>| self.n_constraints(g, true) != 0;
        for (i, &a) in members.iter().enumerate() {
            if !constrained(a) {
                continue;
            }
            let Some(ca) = self.node_type_class(a) else {
                continue;
            };
            for &b in &members[i + 1..] {
                if !constrained(b) {
                    continue;
                }
                let cb = self
                    .node_type_class(b)
                    .expect("prune_symmetric_into_scalable (0x9372f0) reads the type class of a constrained member");
                if self.type_classes.class(cb).kind() != self.type_classes.class(ca).kind() {
                    continue;
                }
                let axes = self.symmetric_about(ca, cb, true);
                assert!(
                    axes.into_iter()
                        .flatten()
                        .all(|c| self.type_classes.class(c).items.is_empty()),
                    "prune_symmetric_into_scalable (0x9372f0) of two members of a scalable set that are symmetric \
                     about an axis comes with task C.1lb"
                );
            }
        }
    }

    /// The guard of `prune_scalable_set_3(set, system)` (0x933e80). The rule acts only with the type classes
    /// (`use_type_classes`, the manager globals byte +16, option 1038100, or option 10510 more than 0). Then its
    /// result is `true`, which `DCM2_process_scalable_sets` does not read at the decompiled line 2013. It reads the
    /// point class (`point_class`) of each member, with no contradiction and with more than one member. A circle
    /// (the types 2 and 12) of that class, whose circle class has no contradiction and no member in the set, can
    /// give the prune of a DISTANCE (the status 14).
    ///
    /// # Panics
    ///
    /// For a circle in the point class of a member.
    fn guard_prune_scalable_set_3(&self, set: Id<GNode>) {
        if !self.use_type_classes() {
            return;
        }
        for g in self.set_members(set) {
            let Some(c) = self.point_class(g) else {
                continue;
            };
            let class = self.type_classes.class(c);
            if class.includes_contradiction() || class.members.len() <= 1 {
                continue;
            }
            let circle = class.members.iter().any(|&n| {
                let kind = self.geometry(n).kind;
                kind == GeometryKind::CIRCLE || kind.0 == 12
            });
            assert!(
                !circle,
                "prune_scalable_set_3 (0x933e80) of a circle in the point class of a member of a scalable set comes \
                 with task C.1ev"
            );
        }
    }

    /// The guard of `process_ani_scalable_set_1(set)` (0x934e40) of a uni- or bi-scalable set. The rule reads only a
    /// point member with an active COINCIDENT bond to a line that has an active COINCIDENT bond to a different point.
    /// Then it tests the positions of the two points along the scale direction and can make constraints.
    ///
    /// # Panics
    ///
    /// For such a member.
    fn guard_process_ani_scalable_set_1(&self, set: Id<GNode>) {
        let coincident_partners = |g: Id<GNode>| {
            self.active_bonds(g)
                .into_iter()
                .filter(|&h| self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::COINCIDENT)
                .map(|h| self.other_node(h))
                .collect::<Vec<_>>()
        };
        for g in self.set_members(set) {
            if self.geometry(g).kind != GeometryKind::POINT {
                continue;
            }
            let reads = coincident_partners(g)
                .into_iter()
                .filter(|&l| self.geometry(l).kind == GeometryKind::LINE)
                .any(|l| {
                    coincident_partners(l)
                        .into_iter()
                        .any(|q| q != g && self.geometry(q).kind == GeometryKind::POINT)
                });
            assert!(
                !reads,
                "process_ani_scalable_set_1 (0x934e40) of a point member on a line with an other point comes with \
                 task C.1ev"
            );
        }
    }

    /// The guard of `prune_excess_point_cois_between_sets(system)` (0x936250). The rule acts only with the type
    /// classes. For each scalable set of the unknown list, it reads the point class of each member, with no
    /// contradiction. A node of that class in a different set whose slot 117
    /// (`any_kind_of_anisotropically_scalable_set`) is `false` gives the walk of the equivalence paths and the prune
    /// of the excess COINCIDENT d nodes.
    ///
    /// # Panics
    ///
    /// For a member whose point class holds a member of a different set that is not anisotropically scalable.
    fn guard_prune_excess_point_cois_between_sets(&self, p: Id<Partition>) {
        if !self.use_type_classes() {
            return;
        }
        for set in self.rule_sets(p) {
            if self.app_set_data(set).kind == super::set_node::SetKind::Rigid {
                continue;
            }
            for g in self.set_members(set) {
                let Some(c) = self.point_class(g) else {
                    continue;
                };
                let class = self.type_classes.class(c);
                if class.includes_contradiction() {
                    continue;
                }
                let other = class.members.iter().any(|&n| {
                    self.my_set(n)
                        .is_some_and(|s| s != set && (!self.is_app_set(s) || !self.app_set_data(s).kind.anisotropic()))
                });
                assert!(
                    !other,
                    "prune_excess_point_cois_between_sets (0x936250) of a point class with the members of two sets \
                     comes with task C.1ev"
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::{DType, GType};

    use crate::model::arena::Id;
    use crate::model::kinds::GeometryKind;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};
    use crate::system::{Partition, System};

    /// A scalable set (app 1) with the points 2 and 3 as members, and the point 4 out of the set. With `bond`, the
    /// DISTANCE 10 joins the points 2 and 4. Return the system, the main partition, the set, and the points 2 and 3.
    fn scalable_set(bond: bool) -> (System<TestApp>, Id<Partition>, Id<GNode>, [Id<GNode>; 2]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Set(GType::ScalableSet));
        for (a, x) in [(2, 0.0), (3, 1.0), (4, 5.0)] {
            app.shapes.insert(a, Shape::Point([x, 0.0]));
        }
        app.dimensions.insert(10, (DType::Distance, 5.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let set = s.add_g(AppPtr::from_addr(1)).expect("a set");
        let points = [2, 3, 4].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
        if bond {
            s.add_d(AppPtr::from_addr(10), points[0], points[2])
                .expect("a dimension");
        }
        s.add_to_set(points[0], set);
        s.add_to_set(points[1], set);
        let main = s.main;
        s.partitions[main].global_data.count_geometry(GeometryKind(7));
        (s, main, set, [points[0], points[1]])
    }

    #[test]
    fn a_member_with_a_bond_out_of_the_set_is_not_passive() {
        let (s, _, set, [p2, p3]) = scalable_set(true);
        assert!(!s.passive_in_set(set, p2));
        assert!(s.passive_in_set(set, p3));
        assert_eq!(s.passive_in_set_candidates(set), vec![p3]);
    }

    #[test]
    fn a_fixed_member_of_a_free_set_is_not_a_candidate() {
        let (mut s, _, set, [p2, p3]) = scalable_set(true);
        s.g_nodes[p3].fixed = crate::system::nodes::FixedState::FIXED;
        assert!(s.passive_in_set_candidates(set).is_empty());
        assert!(!s.passive_in_set(set, p2));
    }

    #[test]
    #[should_panic(expected = "store_passive_set_members (0x79ba60) of a set with a passive member")]
    fn a_member_with_no_bond_stops_the_move_of_the_passive_members() {
        let (s, main, _, _) = scalable_set(true);
        let _ = s.move_passive_in_set(main);
    }

    #[test]
    fn the_scalable_sets_with_no_set_and_no_symmetry_give_false() {
        let (s, main, _, _) = scalable_set(true);
        assert!(!s.process_scalable_sets(main, true));
        assert!(!s.process_scalable_sets(main, false));
    }

    /// The scalable set 1 with the points 2 and 3 and the line 4, and the rigid set 5 with the points 6 and 7 and the
    /// line 8. The identity COINCIDENT d nodes 10 (2 and 6) and 11 (3 and 7) give the identity classes 1 and 2. With
    /// `parallel`, the two lines have the parallel class 1. Return the system, the main partition, and the scalable
    /// set.
    fn identicals_in_a_rigid_set(parallel: bool) -> (System<TestApp>, Id<Partition>, Id<GNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Set(GType::ScalableSet));
        app.shapes.insert(5, Shape::Set(GType::Set));
        for (a, x) in [(2, 0.0), (3, 1.0), (6, 0.0), (7, 1.0)] {
            app.shapes.insert(a, Shape::Point([x, 0.0]));
        }
        app.shapes.insert(4, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        app.shapes.insert(8, Shape::Line([0.0, 2.0], [1.0, 0.0]));
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        app.dimensions.insert(11, (DType::Coincident, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let [scalable, rigid] = [1, 5].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a set"));
        let g = [2, 3, 4, 6, 7, 8].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"));
        for (d, (a, b, class)) in [(10, (g[0], g[3], 1)), (11, (g[1], g[4], 2))] {
            let d = s.add_d(AppPtr::from_addr(d), a, b).expect("a COINCIDENT");
            s.d_nodes[d].flags |= super::D_IDENTITY;
            s.g_nodes[a].identity_class = class;
            s.g_nodes[b].identity_class = class;
        }
        for &m in &g[..3] {
            s.add_to_set(m, scalable);
        }
        for &m in &g[3..] {
            s.add_to_set(m, rigid);
        }
        if parallel {
            s.g_nodes[g[2]].classes[0] = 1;
            s.g_nodes[g[5]].classes[0] = 1;
        }
        let main = s.main;
        s.partitions[main].global_data.count_geometry(GeometryKind::SET);
        (s, main, scalable)
    }

    #[test]
    #[should_panic(expected = "the transform of process_scalable_set_1 (0x93c340)")]
    fn identicals_in_a_rigid_set_with_a_parallel_line_get_to_the_transform() {
        let (s, main, set) = identicals_in_a_rigid_set(true);
        assert!(
            !s.process_scalable_set_1(main, set, true),
            "a parallel pair ends the rule pass"
        );
        let _ = s.process_scalable_set_1(main, set, false);
    }

    #[test]
    #[should_panic(expected = "get_or_make_line_parallel_to_points 0x936110")]
    fn identical_points_in_a_rigid_set_with_no_parallel_line_get_to_the_lines() {
        let (s, main, set) = identicals_in_a_rigid_set(false);
        assert!(
            !s.process_scalable_set_1(main, set, false),
            "no parallel pair ends the late pass"
        );
        let _ = s.process_scalable_set_1(main, set, true);
    }

    #[test]
    fn a_symmetry_with_no_constrained_member_does_not_read_the_type_classes() {
        let (mut s, main, set, _) = scalable_set(false);
        s.partitions[main].global_data.symmetric = 1;
        s.guard_prune_symmetric_into_scalable(main, set);
    }

    #[test]
    fn a_scalable_set_with_no_identical_in_a_rigid_set_gives_false() {
        let (mut s, main, set, _) = scalable_set(false);
        s.partitions[main].global_data.count_geometry(GeometryKind::SET);
        assert!(!s.process_scalable_set_1(main, set, true));
        assert!(!s.process_scalable_set_1(main, set, false));
    }
}
