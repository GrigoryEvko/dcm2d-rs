//! The two callees of the circular pattern steps of `DCM2_pattern_implies_coincident` (0x7efb70, task B.4):
//! `process_patterned_rigid_sets` (0x7ccde0) with `DCM2_patterned_sets_processor`, and
//! `pattern_imply_prune_angle_case_one` (0x7e4f00) with `DCM2_g_node::collect_patterned_set` (0x7c0db0).
//!
//! Measured with `gdb` in `x2_comsol_pattern` (4 calls of each function, the circular pattern node of steps 1682 to
//! 3120) and in `p4_circular_pattern` (2 calls of each function), each call gives 0:
//!
//! - `process_patterned_rigid_sets` gets the arguments `(true, true)` and a list. The manager globals byte +16 is 0, and
//!   the options let the processor run. In `generate_trees`, `my_set(true)` of the two members of the point class gives
//!   null. Then the walk reads the star d nodes of the full bond list of the node (1 in `p4_circular_pattern`, 3 in
//!   `x2_comsol_pattern`), and `patterned_axis_bond` gives 0 for each one at the test of the gact, which is not a line
//!   (no `my_set` call follows `gact_node`). Thus the processor has no tree, and `imply_patterned`,
//!   `process_polygon_side`, and `process_patterned_erts` give 0.
//! - In `p4_circular_pattern`, `pattern_imply_prune_angle_case_one` reads one star with a point gact.
//!   `collect_patterned_set` collects the gact and its partner (two calls), thus the sorted set has two nodes and the
//!   function does nothing. In `x2_comsol_pattern`, the node has no active star bond. That call has no list, thus
//!   the function cannot act. `DCM2_pattern_implies_angle` (0x7e5ba0) calls it with a list (task C.1mf).
//!
//! The port has no set node (`DCM2_set_g_node`), thus `my_set` gives null and the processor has no tree in the port
//! also. `DCM2_g_node::my_set(true)` (0x5f3c90) gives the set of `my_set(false)` only if that set has the geometry type
//! 10, thus it is null where `my_set(false)` is null. Each branch that the measured calls do not reach is a named panic.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::super::System;
use super::super::nodes::{Bond, DNode, GNode};
use super::super::pattern_star::PATTERN_STAR_D;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::model::status::NodeStatus;
use crate::options::keys::X2D_BEHAVIOUR;

/// The key of option 10510 (`FEQUIVALENCE_PROCESSING`, 1 by default).
const EQUIVALENCE_PROCESSING: i32 = 10_510;
/// Bit 0 of d +296: an identity bond.
const D_IDENTITY: u32 = 1;
/// The levels of `DCM2_patterned::find_int` that the recursion budget of the system (+2672) permits: each level takes
/// 76 of the budget, which is 400000 at the entry of the measured prunes (refer to `prune_rules`)
const FIND_INT_LEVELS: usize = 400_000 / 76;

/// The state of one walk of `DCM2_patterned::find_int` (the `DCM2_patterned` object of 0x7c0660).
struct PatternedWalk {
    /// The pattern node (+0)
    pattern: Id<GNode>,
    /// The identity class (+144) of the target node (+8)
    target: i32,
    /// The nodes with the flag of the walk (+16)
    flagged: HashSet<Id<GNode>>,
    /// The multiplier of the target (+1116)
    found: i32,
    /// The depth of the recursion
    depth: usize,
}

impl<F: Application> System<F> {
    /// `process_patterned_rigid_sets(pattern, list, unknown_list, true, true)` (0x7ccde0) of the circular pattern node
    /// `pattern`. The result is `true` if the function made a constraint, which the port does not do. O(b) in the full
    /// bond list of `pattern`.
    ///
    /// The function acts only if the manager globals byte +16 is set (the port does not have it, 0 in each measured
    /// call), if option 1038100 is on, or if option 10510 is more than 0. Then the processor (slot 138,
    /// `circular_pattern_node`, of `pattern`) gets its trees ([`Self::generate_patterned_set_trees`]). With the list
    /// and the two flags set, it calls `imply_patterned(list)`, `process_polygon_side(unknown_list, list)`, and
    /// `process_patterned_erts(list)`. Each of the three walks the trees of the processor (+1032, the count +1048),
    /// and gives 0 at once with no tree.
    ///
    /// # Panics
    ///
    /// Where [`Self::generate_patterned_set_trees`] panics.
    pub(super) fn process_patterned_rigid_sets(&self, pattern: Id<GNode>) -> bool {
        let options = &self.globals.options;
        if !(options.flag(X2D_BEHAVIOUR) || options.get(EQUIVALENCE_PROCESSING) > 0) {
            return false;
        }
        self.generate_patterned_set_trees(pattern);
        false
    }

    /// `DCM2_patterned_sets_processor::generate_trees()` (0x805cd0) of the circular pattern node `pattern`. O(b) in the
    /// full bond list.
    ///
    /// For a circular pattern node, the function first pushes `my_set(true)` of each member of the point class of the
    /// node. Then it walks the full bond list (+168) from the head. A bond with a d node of the type 42 must give
    /// `patterned_axis_bond(pattern, d, null)` ([`Self::patterned_axis_bond`]), and only then the walk of the other
    /// bonds makes a tree. With no set node, the first walk pushes nothing.
    ///
    /// # Panics
    ///
    /// For a patterned axis bond: the walk of the other bonds, `gather_tree` (0x805ad0), and the rigid set trees come
    /// with task B.4.
    fn generate_patterned_set_trees(&self, pattern: Id<GNode>) {
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[pattern].bonds) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind != PATTERN_STAR_D {
                continue;
            }
            assert!(
                !self.patterned_axis_bond(pattern, d),
                "gather_tree (0x805ad0) of DCM2_patterned_sets_processor::generate_trees (0x805cd0) comes with task \
                 B.4"
            );
        }
    }

    /// `patterned_axis_bond(pattern, d, null)` (0x804380) of a star d node `d` of the type 42. O(1).
    ///
    /// The result is `true` if these conditions are true, in this sequence:
    ///
    /// 1. The pattern node (slot 290 of slot 324, `star_d_node`) of `d` is `pattern`.
    /// 2. The star (slot 279, then slot 134) has an active component (+552 is not 0).
    /// 3. The gact of the star is a line.
    /// 4. The gact and the goth have a set (`my_set(true)`), and the two sets are different.
    fn patterned_axis_bond(&self, pattern: Id<GNode>, d: Id<DNode>) -> bool {
        let star = self
            .pattern_star_of_d(d)
            .expect("a d node of the type 42 is a star d node of a pattern star");
        if self.star_third_node(star) != pattern {
            return false;
        }
        let rigid = self.g_nodes[star].rigid_star.expect("a pattern star is a rigid star");
        let gact = self.gact_node(star);
        if rigid.component == 0 || !self.is_line(gact) {
            return false;
        }
        match (self.my_set(gact), self.my_set(self.goth_node(star))) {
            (Some(a), Some(b)) => a != b,
            _ => false,
        }
    }

    /// `pattern_imply_prune_angle_case_one(pattern, list)` (0x7e4f00) of the circular pattern node `pattern` with the
    /// list D. The result is `true` if the function made a constraint or pruned a d node. O(b·s²) for the b active
    /// bonds of `pattern` and the s nodes and bonds of the collected sets.
    ///
    /// With no list (the call of `DCM2_pattern_implies_coincident`), the function changes nothing and gives `false`:
    /// the makes and the prunes need the list, and the walk only reads the graph. Thus the port returns at once.
    ///
    /// For each active bond of `pattern` (the first bonds of the full bond list +168, as many as its active count +16)
    /// with a d node of the type 42: the gact of its star (slot 282, `star_orig_gact`) must be a point with no flag of
    /// the auto reset flag of the function. Then `collect_patterned_set(gact, stack, pattern, flag, 3, 0, null)`
    /// ([`Self::collect_patterned_set_with_multipliers`]) fills a stack S with the multipliers (+48). A stack of one
    /// node does nothing. Else:
    ///
    /// 1. `D3U_heapsort` with `sort_stack_order_fn` (0x7c1180) sorts S (from its top) with the largest multiplier
    ///    first. The first node and each node with a smaller multiplier than the node before it go onto a stack T. T
    ///    from its top has the multipliers in increasing sequence.
    /// 2. For each three nodes P1, P2, P3 of T from its top whose multipliers are m, m + 1, and m + 2: S3 is the
    ///    stack of `store_all_active(COINCIDENT)` of P3 and S1 that of P1, the two not empty. L1 is
    ///    `line_through_points(P1, P2, &h1, null, true)` ([`Self::line_through_points_bond`]) with the d node d1 of
    ///    h1, L2 that of P2 and P3 with d2, and L3 that of P1 and P3. L1 or L2 must not be null.
    /// 3. For each line A at the other end of a bond of S3 (from the top): A must not be in the identity class (+144,
    ///    more than 0) of L2, and if L2 is null or A is not in that class, not in the class of L3. Then for each line B
    ///    of S1: with L1, A in the class of L1 skips B, and else A in the class of L3 skips B. With no L1, A in the
    ///    class of L3 skips B. Then `DCM2_g_node::patterned(A, B, pattern, 1, null)` (0x7c0660,
    ///    [`Self::patterned_by`]) must be `true`:
    ///    - With L1 not parallel to A (the class +148) and `allowed_implication(L1, A)`: `make_constraint(A,
    ///      PARALLEL, L1, D, …)`.
    ///    - With L2 not parallel to B and `allowed_implication(L2, B)`: the PARALLEL of B and L2, and the next B.
    ///    - Else with d1 and L1 parallel to A: slot 58 (`prune(14)`) of d1, and d1 becomes null. Then with d2 and L2
    ///      parallel to B: the same for d2.
    ///
    /// At the end, the +48 of each node of S is 0 again.
    ///
    /// # Panics
    ///
    /// As [`Self::collect_patterned_set_with_multipliers`], [`Self::patterned_by`], the makes, and the prunes.
    pub(crate) fn pattern_imply_prune_angle_case_one(
        &mut self,
        pattern: Id<GNode>,
        list: Option<Id<NodeList<DNode>>>,
    ) -> bool {
        let Some(list) = list else {
            return false;
        };
        let mut flagged = HashSet::new();
        let mut result = false;
        for h in self.active_bonds(pattern) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind != PATTERN_STAR_D {
                continue;
            }
            let star = self
                .pattern_star_of_d(d)
                .expect("a d node of the type 42 is a star d node of a pattern star");
            let gact = self.gact_node(star);
            if self.geometry(gact).kind != GeometryKind::POINT || flagged.contains(&gact) {
                continue;
            }
            let mut set = Vec::new();
            self.collect_patterned_set_with_multipliers(gact, pattern, 0, &mut flagged, &mut set);
            if set.len() <= 1 {
                continue;
            }
            // The copy of the d3_stl stack reads it from its top: the reverse sequence of the pushes.
            let mut sorted: Vec<(Id<GNode>, i32)> = set.into_iter().rev().collect();
            d3u::sort::heapsort(&mut sorted, |a, b| match a.1.cmp(&b.1) {
                std::cmp::Ordering::Less => 1,
                std::cmp::Ordering::Equal => 0,
                std::cmp::Ordering::Greater => -1,
            });
            let mut pushes = vec![sorted[0]];
            for pair in sorted.windows(2) {
                if pair[0].1 > pair[1].1 {
                    pushes.push(pair[1]);
                }
            }
            let t: Vec<(Id<GNode>, i32)> = pushes.into_iter().rev().collect();
            for k in 0..t.len().saturating_sub(2) {
                let [(p1, m1), (p2, m2), (p3, m3)] = [t[k], t[k + 1], t[k + 2]];
                let step = m2.wrapping_sub(m1);
                if m3.wrapping_sub(m2) != step || step != 1 {
                    continue;
                }
                result |= self.case_one_triple(pattern, list, [p1, p2, p3]);
            }
        }
        result
    }

    /// The walk of one triple P1, P2, P3 of [`Self::pattern_imply_prune_angle_case_one`] (decompiled lines 210 to
    /// 400). The result is `true` for a make or a prune. O(s1 · s3) in the COINCIDENT bonds of P1 and P3, plus the
    /// walks of `patterned`.
    fn case_one_triple(&mut self, pattern: Id<GNode>, list: Id<NodeList<DNode>>, [p1, p2, p3]: [Id<GNode>; 3]) -> bool {
        let s3 = self.active_stack(p3, ConstraintKind::COINCIDENT);
        if s3.is_empty() {
            return false;
        }
        let s1 = self.active_stack(p1, ConstraintKind::COINCIDENT);
        if s1.is_empty() {
            return false;
        }
        let first = self.line_through_points_bond(p1, p2);
        let second = self.line_through_points_bond(p2, p3);
        let l3 = self.line_through_points(p1, p3);
        let (l1, mut d1) = (first.map(|x| x.0), first.map(|x| self.bonds[x.1].d_node));
        let (l2, mut d2) = (second.map(|x| x.0), second.map(|x| self.bonds[x.1].d_node));
        if l1.is_none() && l2.is_none() {
            return false;
        }
        let class = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        let in_class = |s: &Self, c: i32, line: Option<Id<GNode>>| line.is_some_and(|l| c == class(s, l));
        let mut result = false;
        for &h3 in &s3 {
            let a = self.other_node(h3);
            if self.geometry(a).kind != GeometryKind::LINE {
                continue;
            }
            let ca = class(self, a);
            if ca > 0 && (in_class(self, ca, l2) || in_class(self, ca, l3)) {
                continue;
            }
            for &h1 in &s1 {
                let b = self.other_node(h1);
                if self.geometry(b).kind != GeometryKind::LINE {
                    continue;
                }
                // The tests of the class of A (not of B) at 0x7e5603 thru 0x7e5652.
                if ca > 0 && (in_class(self, ca, l1) || in_class(self, ca, l3)) {
                    continue;
                }
                if !self.patterned_by(a, b, pattern, 1) {
                    continue;
                }
                if let Some(l1) = l1
                    && !self.g_parallel(l1, a)
                    && self.allowed_implication(l1, a)
                {
                    self.make_case_one_parallel(a, l1, list);
                    result = true;
                }
                if let Some(l2) = l2
                    && !self.g_parallel(l2, b)
                    && self.allowed_implication(l2, b)
                {
                    self.make_case_one_parallel(b, l2, list);
                    result = true;
                    continue;
                }
                if let (Some(d), Some(l1)) = (d1, l1)
                    && self.g_parallel(l1, a)
                {
                    self.prune_d_node(d, NodeStatus::Pruned);
                    d1 = None;
                    result = true;
                }
                if let (Some(d), Some(l2)) = (d2, l2)
                    && self.g_parallel(l2, b)
                {
                    self.prune_d_node(d, NodeStatus::Pruned);
                    d2 = None;
                    result = true;
                }
            }
        }
        result
    }

    /// `make_constraint(g, PARALLEL, line, D, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0) of
    /// `pattern_imply_prune_angle_case_one`. O(n) in the g nodes of the partition.
    fn make_case_one_parallel(&mut self, g: Id<GNode>, line: Id<GNode>, list: Id<NodeList<DNode>>) {
        let _ = self.make_triangle_constraint(g, line, ConstraintKind::PARALLEL, list);
    }

    /// `DCM2_g_node::line_through_points(q, &h, null, true)` (0x5f18d0) of the point `p`: the line and the bond h of
    /// [`Self::line_through_points`] (the bond of the COINCIDENT of `p` and the line). O(m·n) in the COINCIDENT bonds
    /// of the two points.
    fn line_through_points_bond(&self, p: Id<GNode>, q: Id<GNode>) -> Option<(Id<GNode>, Id<Bond>)> {
        let first = self.active_stack(p, ConstraintKind::COINCIDENT);
        let second = self.active_stack(q, ConstraintKind::COINCIDENT);
        first.into_iter().find_map(|h| {
            let line = self.other_node(h);
            let class = self.g_nodes[line].identity_class;
            let found = self.geometry(line).kind == GeometryKind::LINE
                && class > 0
                && second
                    .iter()
                    .any(|&k| self.g_nodes[self.other_node(k)].identity_class == class);
            found.then_some((line, h))
        })
    }

    /// `DCM2_g_node::patterned(b, pattern, k, null)` (0x7c0660) of `a`: `true` if a walk from `a` through the
    /// identities and the pattern stars of `pattern` gets to the identity class of `b`, and the multiplier of the walk
    /// m gives `equal_multipliers(m, k, false)` (slot 367, [`Self::equal_multipliers`]). Two nodes of one positive
    /// identity class (+144) give `equal_multipliers(0, k, false)`. O(n + b) for the walk.
    ///
    /// The walk is `DCM2_patterned::find_int` (0x7bfa70 and 0x7bf140, [`Self::patterned_find`]) with the byte +1112
    /// set and no out stacks.
    ///
    /// # Panics
    ///
    /// As [`Self::patterned_find`].
    pub(crate) fn patterned_by(&self, a: Id<GNode>, b: Id<GNode>, pattern: Id<GNode>, k: i32) -> bool {
        let class = self.g_nodes[a].identity_class;
        if class > 0 && class == self.g_nodes[b].identity_class {
            return self.equal_multipliers(pattern, 0, k);
        }
        let mut walk = PatternedWalk {
            pattern,
            target: self.g_nodes[b].identity_class,
            flagged: HashSet::new(),
            found: 0,
            depth: 0,
        };
        self.patterned_find(&mut walk, a, 0, None) && self.equal_multipliers(pattern, walk.found, k)
    }

    /// `DCM2_patterned::find_int(g, m, from)` (0x7bf140; 0x7bfa70 is the clone with m = 0 and no `from`) with the
    /// byte +1112 set: `true` if the walk from `g` gets to the target class. O(n + b) for the walk.
    ///
    /// `g` gets the flag. Then each bond of the full bond list of `g` (+168, all of its nodes) from the head, with a d
    /// node d that is not `from`, and with O the node at the other end:
    ///
    /// - An identity bond (bit 0 of d +296), or a PARALLEL with slot 113 of `g` (`angle_only`): O must have no flag.
    ///   O in the target class (+144, more than 0) gives m and `true`. Else the walk from O with m and d.
    /// - A star d node (the type 42) of `pattern` (slot 290) with a star partner Q that has no flag, or a PATTERNED d
    ///   node (the type 16) of `pattern` with O that has no flag (then Q is O): m' is m plus slot 293 of d
    ///   (`pattern_multiplier(g, Q)`). The walk from Q with m' and d runs also if Q is in the target class (the OR of
    ///   the original does not stop). With Q in the target class, the result is m'. Else a `true` walk keeps its
    ///   result.
    ///
    /// The first `true` stops the walk of the bonds.
    ///
    /// # Panics
    ///
    /// At the end of the recursion budget of the system (+2672, 76 for each level, the sticky byte +2676): task K.3.
    fn patterned_find(&self, walk: &mut PatternedWalk, g: Id<GNode>, m: i32, from: Option<Id<DNode>>) -> bool {
        walk.depth += 1;
        assert!(
            walk.depth <= FIND_INT_LEVELS,
            "the end of the recursion budget (+2672) in DCM2_patterned::find_int (0x7bf140) comes with task K.3"
        );
        walk.flagged.insert(g);
        let found = self.patterned_find_bonds(walk, g, m, from);
        walk.depth -= 1;
        found
    }

    /// The walk of the bonds of [`Self::patterned_find`]. O(b) plus the recursion.
    fn patterned_find_bonds(&self, walk: &mut PatternedWalk, g: Id<GNode>, m: i32, from: Option<Id<DNode>>) -> bool {
        let target = walk.target;
        let in_target = |s: &Self, x: Id<GNode>| {
            let c = s.g_nodes[x].identity_class;
            c > 0 && c == target
        };
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if Some(d) == from {
                continue;
            }
            let other = self.other_node(h);
            let kind = self.d_nodes[d].kind;
            if self.d_nodes[d].flags & D_IDENTITY != 0 || (kind == ConstraintKind::PARALLEL && self.angle_only(g)) {
                if walk.flagged.contains(&other) {
                    continue;
                }
                if in_target(self, other) {
                    walk.found = m;
                    return true;
                }
                if self.patterned_find(walk, other, m, Some(d)) {
                    return true;
                }
                continue;
            }
            let (next, origin) = if kind == PATTERN_STAR_D && self.bond_pattern_node(h) == Some(walk.pattern) {
                let Some(partner) = self.bond_star_partner(h) else {
                    continue;
                };
                let origin = self.pattern_star_origin(d).unwrap_or_else(|| {
                    panic!("slot 293 of a star d node that is not a pattern pin in DCM2_patterned::find_int (0x7bf140) comes with task B.4")
                });
                (partner, origin)
            } else if kind == ConstraintKind::PATTERNED && self.patterned_d(d).map(|x| x.pattern) == Some(walk.pattern)
            {
                (other, d)
            } else {
                continue;
            };
            if walk.flagged.contains(&next) {
                continue;
            }
            let m2 = m.wrapping_add(self.signed_pattern_multiplier(origin, g, next));
            let hit = in_target(self, next);
            let deeper = self.patterned_find(walk, next, m2, Some(d));
            if hit {
                walk.found = m2;
            }
            if hit || deeper {
                return true;
            }
        }
        false
    }

    /// `DCM2_g_node::collect_patterned_set(stack, pattern, flag, allowed, m, from)` (0x7c0db0) of `g`: push `g` on `out`
    /// and flag it, then follow its bonds. O(n + b) for the n nodes and the b bonds of the set.
    ///
    /// A node with the flag returns at once. Else it gets the multiplier m at +48 (which the caller sets to 0 again),
    /// the flag, and the push. Then each active bond (the first bonds of the full bond list +168, as many as its active
    /// count +16) with a d node that is not `from`:
    ///
    /// - An identity bond (bit 0 of d +296) to a node with no flag: the same function on that node, with m.
    /// - A d node of the type 42 with the pattern node P (slot 290): with a `pattern`, P must be `pattern`. With no
    ///   `pattern`, P must be a linear pattern (the type 16) with bit 0 of `allowed`, or a circular pattern (17) with
    ///   bit 1 of `allowed`. Then the same function on the star partner (slot 277) if it has no flag, with m plus the
    ///   multiplier of the bond (slot 293) for a `pattern`, else with 0.
    ///
    /// This form does not keep the multipliers: refer to [`Self::collect_patterned_set_with_multipliers`].
    pub(crate) fn collect_patterned_set(
        &self,
        g: Id<GNode>,
        (pattern, allowed): (Option<Id<GNode>>, i32),
        from: Option<Id<DNode>>,
        flagged: &mut HashSet<Id<GNode>>,
        out: &mut Vec<Id<GNode>>,
    ) {
        let mut members = Vec::new();
        self.collect_patterned_members(g, (pattern, allowed), None, from, flagged, &mut members);
        out.extend(members.into_iter().map(|(n, _)| n));
    }

    /// `DCM2_g_node::collect_patterned_set(stack, pattern, flag, 3, m, from)` (0x7c0db0) of `g` with the pattern node
    /// `pattern`: each node of the set with its multiplier (+48), in the sequence of the pushes. O(n + b) for the n
    /// nodes and the b bonds of the set.
    ///
    /// The node `g` gets the multiplier `m`. The partner of a star bond gets the multiplier of the node plus slot 293
    /// of the star d node (`pattern_multiplier(node, partner)`, 0x7be5b0, [`Self::signed_pattern_multiplier`]). A node
    /// keeps the multiplier of its first push. The caller sets +48 of each node to 0 again, thus the port does not
    /// write it.
    ///
    /// # Panics
    ///
    /// For a star d node of the type 42 that is not a star d node of a pattern star (slot 293 of a relative transform
    /// star d node, task B.4).
    pub(crate) fn collect_patterned_set_with_multipliers(
        &self,
        g: Id<GNode>,
        pattern: Id<GNode>,
        m: i32,
        flagged: &mut HashSet<Id<GNode>>,
        out: &mut Vec<(Id<GNode>, i32)>,
    ) {
        self.collect_patterned_members(g, (Some(pattern), 3), Some(m), None, flagged, out);
    }

    /// The body of [`Self::collect_patterned_set`]: with `m`, each node gets its multiplier, else 0. O(n + b).
    fn collect_patterned_members(
        &self,
        g: Id<GNode>,
        (pattern, allowed): (Option<Id<GNode>>, i32),
        m: Option<i32>,
        from: Option<Id<DNode>>,
        flagged: &mut HashSet<Id<GNode>>,
        out: &mut Vec<(Id<GNode>, i32)>,
    ) {
        if !flagged.insert(g) {
            return;
        }
        out.push((g, m.unwrap_or(0)));
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(d) == from {
                continue;
            }
            let other = self.other_node(h);
            if self.d_nodes[d].flags & D_IDENTITY != 0 && !flagged.contains(&other) {
                self.collect_patterned_members(other, (pattern, allowed), m, Some(d), flagged, out);
                continue;
            }
            if self.d_nodes[d].kind != PATTERN_STAR_D {
                continue;
            }
            let node = self.star_bond_pattern(h);
            let accepted = match pattern {
                Some(pattern) => node == pattern,
                None => match self.geometry(node).kind.0 {
                    17 => allowed & 2 != 0,
                    16 => allowed & 1 != 0,
                    _ => false,
                },
            };
            if !accepted {
                continue;
            }
            let Some(partner) = self.bond_star_partner(h) else {
                continue;
            };
            if flagged.contains(&partner) {
                continue;
            }
            let step = m.map(|m| {
                let origin = self.pattern_star_origin(d).unwrap_or_else(|| {
                    panic!("slot 293 of a star d node that is not a pattern pin in collect_patterned_set (0x7c0db0) comes with task B.4")
                });
                m.wrapping_add(self.signed_pattern_multiplier(origin, g, partner))
            });
            self.collect_patterned_members(partner, (pattern, allowed), step, Some(d), flagged, out);
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::super::prune_guards::tests::points;
    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// Add a PATTERNED d node (the application pointer `dimension`) of `a` and `b` with the pattern node `pattern`,
    /// with its star.
    fn star(s: &mut System<TestApp>, dimension: usize, a: Id<GNode>, b: Id<GNode>, pattern: Id<GNode>) {
        s.app.dimensions.insert(dimension, (DType::Patterned, 0.0));
        s.app.multipliers.insert(dimension, 1);
        let d = s
            .add_d3(AppPtr::from_addr(dimension), a, b, pattern)
            .expect("a patterned dimension");
        s.prepare_patterned_for_resolve(d, true);
    }

    /// The model of [`points`] with a circular pattern of the point g1 and a star of the points 31 and 32 with that
    /// pattern. The result gives the pattern node and the two points.
    fn circular_star() -> (System<TestApp>, Id<GNode>, [Id<GNode>; 2]) {
        let (mut s, g, _) = points();
        let pattern = s.add_pattern(AppPtr::from_addr(30), g[1]).expect("a circular pattern");
        s.app.shapes.insert(31, Shape::Point([1.0, 0.0]));
        s.app.shapes.insert(32, Shape::Point([0.0, 1.0]));
        let a = s.add_g(AppPtr::from_addr(31)).expect("the point 31");
        let b = s.add_g(AppPtr::from_addr(32)).expect("the point 32");
        star(&mut s, 33, a, b, pattern);
        (s, pattern, [a, b])
    }

    #[test]
    fn a_star_with_no_set_is_not_a_patterned_axis_bond() {
        let (s, pattern, _) = circular_star();
        let stars: Vec<_> = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[pattern].bonds)
            .into_iter()
            .map(|h| s.bonds[h].d_node)
            .filter(|&d| s.d_nodes[d].kind == PATTERN_STAR_D)
            .collect();
        assert!(!stars.is_empty(), "the pattern node has its star d node");
        assert!(stars.iter().all(|&d| !s.patterned_axis_bond(pattern, d)));
        assert!(!s.process_patterned_rigid_sets(pattern));
    }

    #[test]
    fn the_patterned_set_of_one_star_has_its_two_ends() {
        let (mut s, pattern, [a, b]) = circular_star();
        let mut set = Vec::new();
        s.collect_patterned_set(a, (Some(pattern), 3), None, &mut HashSet::new(), &mut set);
        assert_eq!(set, [a, b]);
        let list = s.partitions[s.main].system_dimensions;
        assert!(!s.pattern_imply_prune_angle_case_one(pattern, Some(list)));
    }

    #[test]
    fn the_multipliers_of_a_set_add_the_multiplier_of_each_star() {
        // The multiplier of the PATTERNED dimension 33 is 1: b is one step from a, and a is one step back from b.
        let (s, pattern, [a, b]) = circular_star();
        let mut set = Vec::new();
        s.collect_patterned_set_with_multipliers(a, pattern, 5, &mut HashSet::new(), &mut set);
        assert_eq!(set, [(a, 5), (b, 6)]);
        set.clear();
        s.collect_patterned_set_with_multipliers(b, pattern, 0, &mut HashSet::new(), &mut set);
        assert_eq!(set, [(b, 0), (a, -1)]);
    }

    #[test]
    fn with_no_pattern_the_allowed_types_select_the_circular_pattern() {
        let (s, _, [a, b]) = circular_star();
        let mut set = Vec::new();
        s.collect_patterned_set(a, (None, 1), None, &mut HashSet::new(), &mut set);
        assert_eq!(set, [a]);
        set.clear();
        s.collect_patterned_set(a, (None, 2), None, &mut HashSet::new(), &mut set);
        assert_eq!(set, [a, b]);
    }

    #[test]
    fn a_patterned_set_of_three_points_with_no_coincident_line_makes_nothing() {
        let (mut s, pattern, [_, b]) = circular_star();
        s.app.shapes.insert(34, Shape::Point([-1.0, 0.0]));
        let c = s.add_g(AppPtr::from_addr(34)).expect("the point 34");
        star(&mut s, 35, b, c, pattern);
        let list = s.partitions[s.main].system_dimensions;
        let before = s.d_nodes.len();
        assert!(!s.pattern_imply_prune_angle_case_one(pattern, Some(list)));
        assert!(!s.pattern_imply_prune_angle_case_one(pattern, None));
        assert_eq!(s.d_nodes.len(), before);
    }

    #[test]
    fn patterned_finds_the_partner_of_a_star_with_its_multiplier() {
        let (mut s, pattern, [a, b]) = circular_star();
        s.g_nodes[a].identity_class = 41;
        s.g_nodes[b].identity_class = 42;
        // The multiplier of the star from a to b is 1, and the circular count +540 is 0.
        assert!(s.patterned_by(a, b, pattern, 1));
        assert!(!s.patterned_by(a, b, pattern, 2));
        assert!(s.patterned_by(b, a, pattern, -1));
        assert!(
            s.patterned_by(a, a, pattern, 0),
            "one identity class gives the multiplier 0"
        );
    }
}
