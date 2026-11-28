//! Step 2 of the analysis of `DCM2_prune_constrained_to_fixed`: `prune_redundant_constraints(null)` (0x4fa190), its
//! stack of the nodes to analyse (`stack_nodes_to_analyse`, 0x4f54b0), and the concentric set pruner
//! (`DCM2_concentric_set_pruner::run`, 0x4f4cb0), which runs first because the constructor writes 1 into the byte +24.
//!
//! The flags of the original (`DCM2_flag` objects of the flag controller of the global data) are sets of nodes here.
//! A stack of the original (`d3_stl::stack`) is a `Vec` with its top at the end: a push is `Vec::push`, a pop is
//! `Vec::pop`, and a walk "from the top" (the index 0 from the top pointer) is a walk of the `Vec` in reverse.

use std::collections::HashSet;

use super::{Ctf, not_ported};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::nodes::{DNode, FixedState, GNode};
use dcm_frustum::app::Application;

/// The type bits of the set nodes (`0x4000380`): the scalable sets and the sets
const SET_TYPE_BITS: u32 = 0x400_0380;

/// The type bits of the geometries (`0xF047F`): the test before `analyse_node` (0x4fa5a0)
const GEOMETRY_TYPE_BITS: u32 = 0xF_047F;

/// Bit 0 of the flag word +296 of a d node: an identity
const D_IDENTITY: u32 = 1;

impl<F: Application> System<F> {
    /// `DCM2_constrained_to_fixed::prune_redundant_constraints(null)` (0x4fa190): the analysis of the free nodes of
    /// the unknown list, from the fixed nodes outward. O(n² · b) for n nodes and b bonds: a node that a later
    /// analysis solves goes on the stack again.
    ///
    /// 1. An empty unknown list returns at once. Else the concentric set pruner runs (the byte +24 is 1).
    /// 2. `stack_nodes_to_analyse` gives the stack S. Each point whose active COINCIDENT bonds go to two fixed
    ///    parametric curves or more (the types 4 thru 6) goes below the other nodes. No measured model has such a
    ///    point, and the port stops by name at it.
    /// 3. While S has a node: pop g. A node with the flag F is skipped. Else the identicals of g
    ///    (`stack_identicals`, then `filter_out_unsolvable`) and the analysis: `analyse_set` for a set,
    ///    `analyse_node` for a geometry, a pattern node (the types 16 and 17), or a t node, and
    ///    `analyse_equal_dist` for an equal size node. Each other node is skipped with no flag. After the analysis,
    ///    `set_flag_on_identicals(g, F, null, null, true)`, then each node of the solved stack, from its top, goes
    ///    back on S with no flag (`reset_flag_on_identicals(n, F, null, true)`). A solved pattern node does not go
    ///    back.
    ///
    /// The stack of the used d nodes (the fourth argument of `analyse_node`) serves all the nodes of the call.
    ///
    /// # Panics
    ///
    /// For each path that no measured model reaches (task K.3).
    pub(super) fn ctf_prune_redundant_constraints(&mut self, ctf: &Ctf) {
        if nodes_of(&self.g_nodes, &self.g_lists, ctf.unknown).is_empty() {
            return;
        }
        self.ctf_concentric_set_pruner(ctf);
        let analyse = self.ctf_stack_nodes_to_analyse(ctf);
        let mut stack = self.ctf_points_on_parametrics_last(analyse);
        let mut flag = HashSet::new();
        let mut solved: Vec<Id<GNode>> = Vec::new();
        let mut used: Vec<Id<DNode>> = Vec::new();
        while let Some(g) = stack.pop() {
            if flag.contains(&g) {
                continue;
            }
            let identicals = self.ctf_stack_identicals(g);
            self.ctf_filter_out_unsolvable(&identicals);
            let geometry = self.geometry(g);
            let kind = geometry.kind;
            if geometry.type_bit & SET_TYPE_BITS != 0 {
                not_ported("analyse_set in prune_redundant_constraints", 0x4f_8540);
            } else if geometry.type_bit & GEOMETRY_TYPE_BITS != 0
                || Self::ctf_pattern_kind(kind)
                || kind == GeometryKind::T_NODE
            {
                self.ctf_analyse_node(g, &identicals, &mut solved, &mut used);
            } else if self.g_nodes[g].equal_size.is_some() {
                self.ctf_analyse_equal_dist(g, &mut solved, &mut used);
            } else {
                continue;
            }
            self.ctf_set_flag_on_identicals(g, None, true, &mut flag);
            while let Some(n) = solved.pop() {
                if !Self::ctf_pattern_kind(self.geometry(n).kind) {
                    self.ctf_reset_flag_on_identicals(n, None, true, &mut flag);
                    stack.push(n);
                }
            }
        }
    }

    /// `true` for a linear or a circular pattern node (the types 16 and 17). O(1).
    pub(super) const fn ctf_pattern_kind(kind: GeometryKind) -> bool {
        matches!(kind, GeometryKind::LINEAR_PATTERN | GeometryKind::CIRCULAR_PATTERN)
    }

    /// The order of the stack of `prune_redundant_constraints` (0x4fa2c0 thru 0x4fa6a0): each node, from the top of
    /// `stack`, goes on the stack A, or on the stack B for a point with two active COINCIDENT bonds or more
    /// (`store_all_active(6)`) to a fixed parametric curve (the types 4 thru 6 of the base node of the partner, slot
    /// 13 of its node data). Then B and A go back from their tops: the nodes of A above the nodes of B, each group in
    /// the sequence of `stack`. With an empty B, the result is `stack`. O(n · b).
    ///
    /// # Panics
    ///
    /// For a point that goes on B (0x4fa7d6): no measured model has one (task K.3). For an offset curve partner:
    /// [`System::offset_base`] has no port of `DCM2_offset_g_node_data::offset_base` (2 recorded runs reach 0x4faaa8,
    /// and the port stops before at `DCM_add_offset_g`).
    fn ctf_points_on_parametrics_last(&self, stack: Vec<Id<GNode>>) -> Vec<Id<GNode>> {
        for &g in stack.iter().rev() {
            if self.geometry(g).kind != GeometryKind::POINT {
                continue;
            }
            let mut bonds = Vec::new();
            self.store_active_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut bonds);
            let on_fixed_curves = bonds
                .iter()
                .rev()
                .map(|&h| self.offset_base(self.other_node(h)))
                .filter(|&base| {
                    (4..=6).contains(&self.geometry(base).kind.0) && self.g_nodes[base].fixed == FixedState::FIXED
                })
                .count();
            if on_fixed_curves > 1 {
                not_ported(
                    "a point on two fixed parametric curves in prune_redundant_constraints",
                    0x4f_a7d6,
                );
            }
        }
        stack
    }

    /// `stack_nodes_to_analyse(stack)` (0x4f54b0) of an object with no set (+56 is null): each node of the unknown
    /// list, from the head, that is free (+140 is not 0) goes on the stack. A star g node (slot 130) is skipped, and a
    /// pattern node (the types 16 and 17) needs a bond whose d node is a star d node (slot 279). O(n · b).
    pub(super) fn ctf_stack_nodes_to_analyse(&self, ctf: &Ctf) -> Vec<Id<GNode>> {
        let mut stack = Vec::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, ctf.unknown) {
            if self.g_nodes[g].star.is_some() {
                continue;
            }
            if Self::ctf_pattern_kind(self.geometry(g).kind) {
                let star = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
                    .into_iter()
                    .any(|h| self.star_of_d(self.bonds[h].d_node).is_some());
                if !star {
                    continue;
                }
            }
            if self.g_nodes[g].fixed != FixedState::FIXED {
                stack.push(g);
            }
        }
        stack
    }

    /// `DCM2_g_node::stack_identicals(stack, null, false)` (0x5fc540, with `DCM2_g_node_util::stack_identicals`,
    /// 0x606310): `g`, then in depth first sequence each node that an identity bond (bit 0 of d +296) with an active
    /// bond connects. The result is the stack in its push sequence: `g` is at the bottom. O(n + b) in the identicals.
    pub(super) fn ctf_stack_identicals(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let mut stack = Vec::new();
        let mut flagged = HashSet::new();
        self.ctf_stack_identicals_from(g, &mut flagged, &mut stack);
        stack
    }

    /// The recursion of [`Self::ctf_stack_identicals`]. O(n + b) in the identicals.
    fn ctf_stack_identicals_from(&self, g: Id<GNode>, flagged: &mut HashSet<Id<GNode>>, stack: &mut Vec<Id<GNode>>) {
        stack.push(g);
        flagged.insert(g);
        for h in self.active_bonds(g) {
            if self.d_nodes[self.bonds[h].d_node].flags & D_IDENTITY == 0 {
                continue;
            }
            let other = self.other_node(h);
            if !flagged.contains(&other) {
                self.ctf_stack_identicals_from(other, flagged, stack);
            }
        }
    }

    /// `filter_out_unsolvable(stack)` (0x4d1030): the stack keeps each node whose set (`my_set`) is null, free, or
    /// a midstar node, in its sequence. `my_set` is null for each node of the port, thus the stack does not change.
    /// O(n).
    fn ctf_filter_out_unsolvable(&self, identicals: &[Id<GNode>]) {
        if identicals.iter().any(|&g| self.my_set(g).is_some()) {
            not_ported("filter_out_unsolvable of a set member", 0x4d_1030);
        }
    }

    /// `DCM2_g_node::set_flag_on_identicals(flag, null, from, active)` (0x5efc50): flag `g` (a node with the flag
    /// does nothing). Then each of the active bonds of `g` (the count +16 of the list +168, from the head) other than
    /// `from`, with an identity d node (bit 0 of +296), and with `active` only if the two bonds of the d node are
    /// active: the other node with no flag gets the same walk, with the pair of the bond as `from` and `active`
    /// false. O(n + b) in the identicals.
    pub(super) fn ctf_set_flag_on_identicals(
        &self,
        g: Id<GNode>,
        from: Option<Id<crate::system::nodes::Bond>>,
        active: bool,
        flag: &mut HashSet<Id<GNode>>,
    ) {
        if !flag.insert(g) {
            return;
        }
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if (active && !self.ctf_both_bonds_active(d)) || Some(h) == from || self.d_nodes[d].flags & D_IDENTITY == 0
            {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let other = self.bonds[pair].g_node;
            if !flag.contains(&other) {
                self.ctf_set_flag_on_identicals(other, Some(pair), false, flag);
            }
        }
    }

    /// `DCM2_g_node::reset_flag_on_identicals(flag, from, active)` (0x5f0040): remove the flag of `g`, then of each
    /// node with the flag that an identity bond of the active bonds (the count +16 of the list +168), other than
    /// `from`, connects. With `active`, only an identity d node whose two bonds are active: the recursion continues
    /// with `active` false. O(n + b) in the identicals.
    pub(super) fn ctf_reset_flag_on_identicals(
        &self,
        g: Id<GNode>,
        from: Option<Id<crate::system::nodes::Bond>>,
        active: bool,
        flag: &mut HashSet<Id<GNode>>,
    ) {
        if !flag.remove(&g) {
            return;
        }
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(h) == from || self.d_nodes[d].flags & D_IDENTITY == 0 || (active && !self.ctf_both_bonds_active(d))
            {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let other = self.bonds[pair].g_node;
            if flag.contains(&other) {
                self.ctf_reset_flag_on_identicals(other, Some(pair), false, flag);
            }
        }
    }

    /// `true` if the two bonds of `d` are active (the integer +52 of the first bond and of its pair is 0). O(1).
    fn ctf_both_bonds_active(&self, d: Id<DNode>) -> bool {
        let first = self.d_nodes[d].bonds[0];
        let pair = self.bonds[first].pair.expect("a bond of a d node has a pair");
        !self.bonds[first].passive && !self.bonds[pair].passive
    }

    /// `DCM2_concentric_set_pruner::run` (0x4f4cb0): for each circle or fixed radius circle (the types 2 and 12) of
    /// the unknown list with no flag, from the head, the walk of the concentric bonds (`search_concentric_nodes`,
    /// 0x4e45b0) gives a stack of the nodes of its concentric group, and `prune_stack` (0x4f48c0) acts on it. One
    /// flag serves all the walks. O(n · b).
    fn ctf_concentric_set_pruner(&mut self, ctf: &Ctf) {
        let mut flag = HashSet::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, ctf.unknown) {
            if flag.contains(&g)
                || !matches!(
                    self.geometry(g).kind,
                    GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE
                )
            {
                continue;
            }
            let mut group = Vec::new();
            let mut deque = Vec::new();
            self.ctf_search_concentric_nodes(g, &mut flag, &mut group, &mut deque);
            while let Some(n) = deque.pop() {
                self.ctf_search_concentric_nodes(n, &mut flag, &mut group, &mut deque);
            }
            self.ctf_prune_concentric_stack(&group);
        }
    }

    /// `search_concentric_nodes(g, flag, stack, deque)` (0x4e45b0): flag `g` and push it on the stack. Then each
    /// partner with no flag of the active CONCENTRIC bonds of `g` (`store_all_active(2)`, from the top) gets the flag
    /// and goes at the back of the deque. `run` takes the nodes from the back of the deque. O(b).
    fn ctf_search_concentric_nodes(
        &self,
        g: Id<GNode>,
        flag: &mut HashSet<Id<GNode>>,
        stack: &mut Vec<Id<GNode>>,
        deque: &mut Vec<Id<GNode>>,
    ) {
        flag.insert(g);
        stack.push(g);
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::CONCENTRIC, None, &mut bonds);
        for &h in bonds.iter().rev() {
            let partner = self.other_node(h);
            if flag.insert(partner) {
                deque.push(partner);
            }
        }
    }

    /// `DCM2_concentric_set_pruner::prune_stack(stack)` (0x4f48c0): for each circle or fixed radius circle of the
    /// stack with no flag, from the top: flag its identicals, then for each active TANGENT bond to a line that is
    /// identical to a fixed node, each active COINCIDENT bond to a point that is identical to a fixed node. A
    /// coincident line and point give `prune_pl`. O(n · b²).
    ///
    /// # Panics
    ///
    /// At `DCM2_geometries_coincident` of such a line and point (0x4f4c25): no measured model reaches it (task K.3).
    fn ctf_prune_concentric_stack(&self, stack: &[Id<GNode>]) {
        let mut flag = HashSet::new();
        for &g in stack.iter().rev() {
            if !matches!(
                self.geometry(g).kind,
                GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE
            ) || flag.contains(&g)
            {
                continue;
            }
            self.flag_active_identicals(g, &mut flag);
            let mut tangents = Vec::new();
            self.store_active_bonds_of_kind(g, ConstraintKind::TANGENT, None, &mut tangents);
            if tangents.is_empty() {
                continue;
            }
            let mut coincidents = Vec::new();
            self.store_active_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut coincidents);
            for &t in tangents.iter().rev() {
                let line = self.other_node(t);
                if self.geometry(line).kind != GeometryKind::LINE || !self.ctf_identical_to_fixed(line) {
                    continue;
                }
                for &c in coincidents.iter().rev() {
                    let point = self.other_node(c);
                    if self.geometry(point).kind == GeometryKind::POINT && self.ctf_identical_to_fixed(point) {
                        not_ported(
                            "DCM2_geometries_coincident and prune_pl of DCM2_concentric_set_pruner",
                            0x4f_4c25,
                        );
                    }
                }
            }
        }
    }

    /// `DCM2_concentric_set_pruner::identical_to_fixed(g)` (0x4e0c20): `true` if `g` is fixed, or if one of its
    /// identicals (`stack_identicals`) is fixed. O(n + b) in the identicals.
    fn ctf_identical_to_fixed(&self, g: Id<GNode>) -> bool {
        self.g_nodes[g].fixed == FixedState::FIXED
            || self
                .ctf_stack_identicals(g)
                .iter()
                .any(|&n| self.g_nodes[n].fixed == FixedState::FIXED)
    }
}

#[cfg(test)]
mod tests {
    use super::super::tests::coincident_points;
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// The analysis of the partition with `g`. O(p) in the partitions.
    fn ctf_of(s: &System<TestApp>, g: Id<GNode>) -> Ctf {
        let p = s
            .partition_list
            .iter()
            .copied()
            .find(|&p| nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unknown).contains(&g))
            .expect("a partition with the node");
        let partition = &s.partitions[p];
        Ctf {
            p,
            unknown: partition.unknown,
            d_lists: [partition.dimensions; 4],
        }
    }

    /// The free circle 1 at (0, 0) with the radius 1, concentric with the free circle 2, tangent to the fixed line
    /// 3 (y = 1), and coincident with the point 4 at (0, 1). The point is fixed if `fixed_point`. The result is the
    /// system after `partition()` and the two circles.
    fn circle_on_line_and_point(fixed_point: bool) -> (System<TestApp>, [Id<GNode>; 2]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        app.shapes.insert(2, Shape::Circle([0.0, 0.0], 2.0));
        app.shapes.insert(3, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        app.shapes.insert(4, Shape::Point([0.0, 1.0]));
        for (id, kind) in [(10, DType::Concentric), (11, DType::Tangent), (12, DType::Coincident)] {
            app.dimensions.insert(id, (kind, 0.0));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=4)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a concentric");
        s.add_d(AppPtr::from_addr(11), g[0], g[2]).expect("a tangent");
        s.add_d(AppPtr::from_addr(12), g[0], g[3]).expect("a coincident");
        s.fix(g[2]);
        if fixed_point {
            s.fix(g[3]);
        }
        s.partition();
        (s, [g[0], g[1]])
    }

    #[test]
    fn the_stack_has_the_free_nodes_and_the_identicals_follow_the_identity_bonds() {
        let (s, ctf, [a, b], _) = coincident_points();
        assert_eq!(s.ctf_stack_nodes_to_analyse(&ctf), [b]);
        // The COINCIDENT of the fixture is an identity: the walk goes from the free point to the fixed point.
        assert_eq!(s.ctf_stack_identicals(b), [b, a]);
        assert_eq!(s.ctf_stack_identicals(a), [a, b]);
        assert!(s.ctf_identical_to_fixed(b));
        let mut flag = HashSet::new();
        s.ctf_set_flag_on_identicals(b, None, true, &mut flag);
        assert_eq!(flag, HashSet::from([a, b]));
        s.ctf_reset_flag_on_identicals(a, None, true, &mut flag);
        assert!(flag.is_empty());
    }

    #[test]
    fn the_loop_analyses_the_free_point() {
        let (mut s, ctf, [a, b], d) = coincident_points();
        s.ctf_prune_redundant_constraints(&ctf);
        // `analyse_node` of the free point: the identical walk (the component 0) marks the COINCIDENT, and the bond
        // stack is empty, because the identity gives the bonds of the fixed point without the COINCIDENT.
        assert_eq!(s.d_nodes[d].number, 1);
        assert_eq!((s.g_nodes[a].number, s.g_nodes[b].number), (0, 0));
    }

    #[test]
    fn after_the_constructor_the_free_point_is_fixed_and_its_coincident_is_used() {
        let (mut s, ctf, [a, b], d) = coincident_points();
        s.ctf_construct(&ctf);
        // The identity walk gives the two points the components 1 and 2: all the components of a point.
        assert!(s.ctf_all_components_fixed(a) && s.ctf_all_components_fixed(b));
        assert!(s.ctf_is_all_used(d));
        // Step 2 has nothing to analyse: the free point is fixed, and its only bond is used.
        s.ctf_prune_redundant_constraints(&ctf);
        assert_eq!(s.d_nodes[d].number, 1);
    }

    #[test]
    fn the_concentric_pruner_walks_the_group_and_needs_a_fixed_point() {
        let (mut s, [c1, c2]) = circle_on_line_and_point(false);
        let ctf = ctf_of(&s, c1);
        let mut flag = HashSet::new();
        let (mut group, mut deque) = (Vec::new(), Vec::new());
        s.ctf_search_concentric_nodes(c1, &mut flag, &mut group, &mut deque);
        assert_eq!((group.as_slice(), deque.as_slice()), ([c1].as_slice(), [c2].as_slice()));
        // The free point is not identical to a fixed node: no prune.
        s.ctf_concentric_set_pruner(&ctf);
    }

    #[test]
    #[should_panic(expected = "DCM2_geometries_coincident and prune_pl of DCM2_concentric_set_pruner (0x4f4c25)")]
    fn the_concentric_pruner_stops_at_a_fixed_point_on_the_tangent_line() {
        let (mut s, [c1, _]) = circle_on_line_and_point(true);
        let ctf = ctf_of(&s, c1);
        s.ctf_concentric_set_pruner(&ctf);
    }
}
