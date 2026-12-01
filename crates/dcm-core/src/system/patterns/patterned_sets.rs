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
//!   function does nothing. In `x2_comsol_pattern`, the node has no active star bond.
//!
//! The port has no set node (`DCM2_set_g_node`), thus `my_set` gives null and the processor has no tree in the port
//! also. `DCM2_g_node::my_set(true)` (0x5f3c90) gives the set of `my_set(false)` only if that set has the geometry type
//! 10, thus it is null where `my_set(false)` is null. Each branch that the measured calls do not reach is a named panic.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::super::System;
use super::super::nodes::{DNode, GNode};
use super::super::pattern_star::PATTERN_STAR_D;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;
use crate::options::keys::X2D_BEHAVIOUR;

/// The key of option 10510 (`FEQUIVALENCE_PROCESSING`, 1 by default).
const EQUIVALENCE_PROCESSING: i32 = 10_510;
/// Bit 0 of d +296: an identity bond.
const D_IDENTITY: u32 = 1;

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

    /// `pattern_imply_prune_angle_case_one(pattern, list)` (0x7e4f00) of the circular pattern node `pattern`. The
    /// result is `true` if the function made a constraint, which the port does not do. O(b·s) for the b active bonds of
    /// `pattern` and the s nodes and bonds of the collected sets.
    ///
    /// For each active bond of `pattern` (the first bonds of the full bond list +168, as many as its active count +16)
    /// with a d node of the type 42: the gact of its star (slot 282, `star_orig_gact`) must be a point with no flag of
    /// the auto reset flag of the function. Then `collect_patterned_set(gact, stack, pattern, flag, 3, 0, null)`
    /// ([`Self::collect_patterned_set`]) fills a stack. A stack of one node does nothing. Else the function sorts the
    /// stack (`D3U_heapsort` with `sort_stack_order_fn`), keeps one node for each multiplier (+48), and walks each three
    /// nodes of the result with the multipliers m, m + 1, and m + 2. A result of two nodes or less does nothing. At the
    /// end, the +48 of each node of the stack is 0 again.
    ///
    /// # Panics
    ///
    /// For a stack of more than two nodes: the sort and the walk (decompiled lines 143 to 480, with
    /// `line_through_points` and the PARALLEL constraints) come with task B.4.
    pub(super) fn pattern_imply_prune_angle_case_one(&self, pattern: Id<GNode>) -> bool {
        let mut flagged = HashSet::new();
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
            self.collect_patterned_set(gact, (Some(pattern), 3), None, &mut flagged, &mut set);
            assert!(
                set.len() <= 2,
                "the sort and the walk of a patterned set of more than two nodes in \
                 pattern_imply_prune_angle_case_one (0x7e4f00) come with task B.4"
            );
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
        let (s, pattern, [a, b]) = circular_star();
        let mut set = Vec::new();
        s.collect_patterned_set(a, (Some(pattern), 3), None, &mut HashSet::new(), &mut set);
        assert_eq!(set, [a, b]);
        assert!(!s.pattern_imply_prune_angle_case_one(pattern));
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
    #[should_panic(expected = "the sort and the walk of a patterned set of more than two nodes")]
    fn a_patterned_set_of_three_points_stops() {
        let (mut s, pattern, [_, b]) = circular_star();
        s.app.shapes.insert(34, Shape::Point([-1.0, 0.0]));
        let c = s.add_g(AppPtr::from_addr(34)).expect("the point 34");
        star(&mut s, 35, b, c, pattern);
        s.pattern_imply_prune_angle_case_one(pattern);
    }
}
