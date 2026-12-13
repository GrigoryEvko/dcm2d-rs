//! Step 2 of the analysis of `DCM2_prune_constrained_to_fixed`: `prune_redundant_constraints(null)` (0x4fa190), its
//! stack of the nodes to analyse (`stack_nodes_to_analyse`, 0x4f54b0), and the concentric set pruner
//! (`DCM2_concentric_set_pruner::run`, 0x4f4cb0), which runs first because the constructor writes 1 into the byte +24.
//!
//! The flags of the original (`DCM2_flag` objects of the flag controller of the global data) are sets of nodes here.
//! A stack of the original (`d3_stl::stack`) is a `Vec` with its top at the end: a push is `Vec::push`, a pop is
//! `Vec::pop`, and a walk "from the top" (the index 0 from the top pointer) is a walk of the `Vec` in reverse.

use std::collections::HashSet;

use d3u::geom::Vec2;

use super::{Ctf, not_ported};
use crate::construct::geometry::BondGeometry;
use crate::construct::midstar::lines_intersect;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::status::NodeStatus;
use crate::system::System;
use crate::system::compute::NOT_GEOMETRY_BITS;
use crate::system::effectively_fixed::geometries_coincident;
use crate::system::nodes::{DNode, FixedState, GNode};
use crate::system::type_classes::{GComp, TypeClass};
use dcm_frustum::app::Application;

/// The type bits of the set nodes (`0x4000380`): the scalable sets and the sets
const SET_TYPE_BITS: u32 = 0x400_0380;

/// The state of `DCM2_concentric_set_pruner` (+24) for `prune_pl`, with the geometry that it keeps.
#[derive(Clone, Copy, Debug, Default)]
enum PlState {
    /// 0: no line yet
    #[default]
    Start,
    /// 1: the base point and the direction of the line of the first call (+32)
    Line(Vec2, Vec2),
    /// 2: the intersection of two lines (the point +40)
    Point(Vec2),
}

/// The state of `prune_pl` in one call of `prune_stack` (0x4f48c0): the state of the pruner and the d nodes with the
/// flag of the call.
#[derive(Debug, Default)]
struct PlPruner {
    /// The state (+24) and its geometry
    state: PlState,
    /// The d nodes that `prune_pl` flags
    flagged: HashSet<Id<DNode>>,
}

/// The flag of the selector of the analysis of one set (`DCM2_auto_reset_flag` of `stack_nodes_to_analyse`): the type
/// classes and the g nodes with the flag.
#[derive(Debug, Default)]
struct ClassFlag {
    /// The classes with the flag
    classes: HashSet<Id<TypeClass>>,
    /// The g nodes with the flag
    nodes: HashSet<Id<GNode>>,
}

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
    /// The argument F of `prune_redundant_constraints(F)` is `skip`: a node with the flag F is skipped as a node with
    /// the flag of the call. The analysis of the unknown list gives null (an empty `skip`), and the analysis of one set
    /// gives the flag of the pre-resolved nodes. The concentric set pruner runs only in the analysis of the unknown
    /// list (the byte +24).
    ///
    /// # Panics
    ///
    /// For each path that no measured model reaches (task K.3).
    pub(super) fn ctf_prune_redundant_constraints(&mut self, ctf: &Ctf, skip: &HashSet<Id<GNode>>) {
        if nodes_of(&self.g_nodes, &self.g_lists, ctf.unknown).is_empty() {
            return;
        }
        if ctf.set.is_none() && ctf.node.is_none() {
            self.ctf_concentric_set_pruner(ctf);
        }
        let analyse = self.ctf_stack_nodes_to_analyse(ctf);
        let mut stack = self.ctf_points_on_parametrics_last(analyse);
        let mut flag = HashSet::new();
        let mut solved: Vec<Id<GNode>> = Vec::new();
        let mut used: Vec<Id<DNode>> = Vec::new();
        while let Some(g) = stack.pop() {
            if flag.contains(&g) || skip.contains(&g) {
                continue;
            }
            let identicals = self.ctf_filter_out_unsolvable(self.stack_identicals(g));
            let geometry = self.geometry(g);
            let kind = geometry.kind;
            if geometry.type_bit & SET_TYPE_BITS != 0 {
                self.ctf_analyse_set(g, ctf, &mut solved, &mut used);
            } else if geometry.type_bit & GEOMETRY_TYPE_BITS != 0
                || Self::ctf_pattern_kind(kind)
                || kind == GeometryKind::T_NODE
            {
                self.ctf_analyse_node(g, &identicals, &mut solved, &mut used);
            } else if self.is_equal_dist(g) {
                // Slot 270 (`equal_dist`, the decompiled line 408 of 0x4fa190): the equal sizes of the equal
                // derivatives give null and are skipped with no flag.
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

    /// `stack_nodes_to_analyse(stack)` (0x4f54b0). O(n · b).
    ///
    /// With no set (+56 is null): each node of the unknown list, from the head, that is free (+140 is not 0) goes on
    /// the stack. A star g node (slot 130) is skipped, and a pattern node (the types 16 and 17) needs one of its
    /// active bonds (the count +16 of the list +168, from the head) with a star d node (slot 279).
    ///
    /// With the set S of the analysis of one set, and with `use_type_classes` (the manager globals byte +16, option
    /// 1038100, or option 10510 more than 0): [`Self::ctf_select_by_type_classes`]. Else each node of the unknown list,
    /// from the head, with the same skips, and with a pattern node that needs a star d node whose `gact_node` or
    /// `goth_node` has the graph node S: [`Self::ctf_set_candidate`] gives the node on the stack. A fixed node also
    /// goes on the stack.
    pub(super) fn ctf_stack_nodes_to_analyse(&self, ctf: &Ctf) -> Vec<Id<GNode>> {
        if let Some(set) = ctf.set
            && self.use_type_classes()
        {
            return self.ctf_select_by_type_classes(ctf, set);
        }
        let mut stack = Vec::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, ctf.unknown) {
            if self.g_nodes[g].star.is_some() {
                continue;
            }
            if Self::ctf_pattern_kind(self.geometry(g).kind) && !self.ctf_pattern_starred(g, ctf.set) {
                continue;
            }
            match ctf.set {
                None => {
                    if self.g_nodes[g].fixed != FixedState::FIXED {
                        stack.push(g);
                    }
                }
                Some(set) => stack.extend(self.ctf_set_candidate(g, set)),
            }
        }
        stack
    }

    /// The test of a pattern node `g` of `stack_nodes_to_analyse` (0x4f54b0) and of the selector
    /// (`flag_constrained_type_classes`, 0x4f4f00): one of the active bonds of `g`, from the head, has a star d node
    /// (slot 279). With the set S of the analysis, the star also needs a `gact_node` or a `goth_node` whose graph node
    /// is S. O(b).
    fn ctf_pattern_starred(&self, g: Id<GNode>, set: Option<Id<GNode>>) -> bool {
        self.active_bonds(g).into_iter().any(|h| {
            self.star_of_d(self.bonds[h].d_node).is_some_and(|star| {
                set.is_none_or(|s| {
                    self.graph_node(self.gact_node(star)) == s || self.graph_node(self.goth_node(star)) == s
                })
            })
        })
    }

    /// The node that `stack_nodes_to_analyse` (0x4f54b0, `LABEL_133`) pushes for a node `g` of the unknown list in the
    /// analysis of the set S. O(m) in the members of a set.
    ///
    /// - A node that is not a set: `g` if it has none of the type bits 0xA703800 (the nodes that are not geometry).
    /// - S: nothing.
    /// - Another set: `g`, or the head of its member list if slot 233 (`single_active_node`) is `true`.
    fn ctf_set_candidate(&self, g: Id<GNode>, set: Id<GNode>) -> Option<Id<GNode>> {
        if self.geometry(g).type_bit & SET_TYPE_BITS == 0 {
            return (self.geometry(g).type_bit & NOT_GEOMETRY_BITS == 0).then_some(g);
        }
        if g == set {
            return None;
        }
        if self.single_active_node(g) {
            self.set_members(g).first().copied()
        } else {
            Some(g)
        }
    }

    /// The type class part of `stack_nodes_to_analyse` (0x4f54b0) in the analysis of the set S, with
    /// `DCM2_selector_of_g_nodes_to_analyse::flag_constrained_type_classes` (0x4f4f00). O(m · c) for m members and the
    /// classes c of their walks.
    ///
    /// One flag F holds the classes and the nodes. For each member M of S, from the head of the member list, the
    /// direction class (`direction_class`, 0xb37320), the position class (`point_class`), and the type class
    /// (`DCM2_g_node::type_class`, 0xb39120) of M, in this sequence, in the active types table of the partition of M:
    /// a class C with no flag gets the flag, and the walk of its type nodes ([`Self::ctf_flag_class_nodes`]). Then
    /// each class C that is not null gets `flag_constrained_type_classes(C)` ([`Self::ctf_flag_constrained_classes`]).
    ///
    /// At the end, each node of the unknown list with the flag, from the head, goes on the stack: for a set whose slot
    /// 233 (`single_active_node`) is `true`, the head of its member list.
    ///
    /// # Panics
    ///
    /// For a type class of a member that is null: `flag_constrained_type_classes` reads its items with no test of
    /// null. And for the types tables that are not complete.
    fn ctf_select_by_type_classes(&self, ctf: &Ctf, set: Id<GNode>) -> Vec<Id<GNode>> {
        let mut flag = ClassFlag::default();
        for m in self.set_members(set) {
            let tt = self.active_tt(self.partition_of(m));
            let classes = [
                self.type_classes.type_class(m, GComp::DIRECTION, tt),
                self.type_classes.type_class(m, GComp::POSITION, tt),
                self.type_classes
                    .type_class(m, GComp::of_kind(self.geometry(m).kind), tt),
            ];
            for (k, class) in classes.into_iter().enumerate() {
                let Some(c) = class else {
                    assert!(
                        k < 2,
                        "flag_constrained_type_classes (0x4f4f00) of a member with no type class in \
                         stack_nodes_to_analyse (0x4f54b0) reads a null class"
                    );
                    continue;
                };
                if flag.classes.insert(c) {
                    self.ctf_flag_class_nodes(c, set, &mut flag);
                }
                self.ctf_flag_constrained_classes(c, set, &mut flag);
            }
        }
        let mut stack = Vec::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, ctf.unknown) {
            if !flag.nodes.contains(&g) {
                continue;
            }
            if self.geometry(g).type_bit & SET_TYPE_BITS != 0 && self.single_active_node(g) {
                stack.extend(self.set_members(g).first().copied());
            } else {
                stack.push(g);
            }
        }
        stack
    }

    /// The walk of the type nodes of the class `c` (the list +72, from the head) of the selector, in the analysis of
    /// the set S. O(t · b) for t type nodes. For the graph node N of the g node of each type node:
    ///
    /// - N with the flag, or a star g node (slot 130): skipped.
    /// - A pattern node (the types 16 and 17): skipped if it fails [`Self::ctf_pattern_starred`] with S.
    /// - A node that is not a set: flagged if it has none of the type bits 0xA703800.
    /// - S: skipped. Another set: flagged, unless slot 233 (`single_active_node`) is `true` and its member list is
    ///   empty.
    fn ctf_flag_class_nodes(&self, c: Id<TypeClass>, set: Id<GNode>, flag: &mut ClassFlag) {
        for &member in &self.type_classes.class(c).members {
            let n = self.graph_node(member);
            if flag.nodes.contains(&n) || self.g_nodes[n].star.is_some() {
                continue;
            }
            if Self::ctf_pattern_kind(self.geometry(n).kind) && !self.ctf_pattern_starred(n, Some(set)) {
                continue;
            }
            let bits = self.geometry(n).type_bit;
            let flagged = if bits & SET_TYPE_BITS == 0 {
                bits & NOT_GEOMETRY_BITS == 0
            } else {
                n != set && !(self.single_active_node(n) && self.set_members(n).is_empty())
            };
            if flagged {
                flag.nodes.insert(n);
            }
        }
    }

    /// `DCM2_selector_of_g_nodes_to_analyse::flag_constrained_type_classes(c, F)` (0x4f4f00) in the analysis of the set
    /// S. O(i · t) for i bond items and t type nodes.
    ///
    /// The bond items of `c` (the list +104), from the head, up to the first passive item (+52): the class of the
    /// other item of the same d node (+80, its class +8 → +24) with no flag gets the flag and the walk of its type
    /// nodes ([`Self::ctf_flag_class_nodes`]). Then, for an item with a third g node (slot 29, `gthird`: the hub of a
    /// rigid star), the type class of that node (`DCM2_g_node::type_class`) gets the same steps.
    fn ctf_flag_constrained_classes(&self, c: Id<TypeClass>, set: Id<GNode>, flag: &mut ClassFlag) {
        for &t in &self.type_classes.class(c).items {
            let item = self
                .type_classes
                .item(t)
                .expect("a bond item of a type class is not erased");
            if item.passive {
                break;
            }
            let other = item.partner.and_then(|o| self.type_classes.item(o)).map(|o| o.class);
            if let Some(o) = other
                && flag.classes.insert(o)
            {
                self.ctf_flag_class_nodes(o, set, flag);
            }
            if let Some(hub) = item.rigid_star_hub {
                let tt = self.active_tt(self.partition_of(hub));
                if let Some(h) = self
                    .type_classes
                    .type_class(hub, GComp::of_kind(self.geometry(hub).kind), tt)
                    && flag.classes.insert(h)
                {
                    self.ctf_flag_class_nodes(h, set, flag);
                }
            }
        }
    }

    /// `filter_out_unsolvable(stack)` (0x4d1030): the stack keeps each node whose set (`my_set`) is null, fixed (+140
    /// is 0), or has a single active member (slot 233, `single_active_node`), in its sequence. The original moves the
    /// nodes to a local stack and back, thus the sequence does not change. O(n · m) in the members of the sets.
    fn ctf_filter_out_unsolvable(&self, identicals: Vec<Id<GNode>>) -> Vec<Id<GNode>> {
        identicals
            .into_iter()
            .filter(|&g| {
                self.my_set(g)
                    .is_none_or(|set| self.g_nodes[set].fixed == FixedState::FIXED || self.single_active_node(set))
            })
            .collect()
    }

    /// `DCM2_g_node::set_flag_on_identicals(flag, null, from, active)` (0x5efc50): flag `g` (a node with the flag
    /// does nothing). Then each of the active bonds of `g` (the count +16 of the list +168, from the head) other than
    /// `from`, with an identity d node (bit 0 of +296), and with `active` only if the two bonds of the d node are
    /// active: the other node with no flag gets the same walk, with the pair of the bond as `from` and `active`
    /// false. O(n + b) in the identicals.
    pub(crate) fn ctf_set_flag_on_identicals(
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
    /// identical to a fixed node, each active COINCIDENT bond to a point that is identical to a fixed node. If
    /// `DCM2_geometries_coincident(line, point, L, A)` (0x5c4ab0) is true, `prune_pl` ([`Self::ctf_prune_pl`]) acts
    /// on the TANGENT and the COINCIDENT, with the count of the calls of `prune_pl` for the circle. O(n · b²).
    ///
    /// The state of the pruner (+24, and the line +32 and the point +40) starts again at each call. The flag of the
    /// call (`DCM2_auto_reset_flag`) holds the identicals and the d nodes that `prune_pl` flags.
    ///
    /// # Panics
    ///
    /// As [`Self::ctf_prune_pl`].
    fn ctf_prune_concentric_stack(&mut self, stack: &[Id<GNode>]) {
        let mut flag = HashSet::new();
        let mut pruner = PlPruner::default();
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
            let mut count = 0;
            for &t in tangents.iter().rev() {
                let line = self.other_node(t);
                if self.geometry(line).kind != GeometryKind::LINE || !self.ctf_identical_to_fixed(line) {
                    continue;
                }
                let tangent = self.bonds[t].d_node;
                for &c in coincidents.iter().rev() {
                    let point = self.other_node(c);
                    if self.geometry(point).kind != GeometryKind::POINT || !self.ctf_identical_to_fixed(point) {
                        continue;
                    }
                    let coincident = self.bonds[c].d_node;
                    let globals = self.bond_globals();
                    let r = self.globals.resolutions;
                    let (l, p) = (self.bond_geometry(line), self.bond_geometry(point));
                    if geometries_coincident(&l, &p, r.linear, r.angular, &globals) {
                        count += 1;
                        self.ctf_prune_pl(&mut pruner, [tangent, coincident], [point, line], count);
                    }
                }
            }
        }
    }

    /// `DCM2_concentric_set_pruner::prune_pl(tangent, coincident, point, line, count, flag)` (0x4e9990). O(1).
    ///
    /// The line L of the call goes through the point (slot 169 with `true`), with the direction `!u`
    /// (`D3U_vec2::operator!`, (u.y, −u.x)), u = `D3U_normalise` of the direction of the line (slot 52 with `(true,
    /// true)`). Then, by the state of the pruner:
    ///
    /// - 0: the state becomes 1, L is kept, and the TANGENT gets the flag.
    /// - 1: if `DCM2_lines_intersect` of the kept line and L gives a point x, the state becomes 2, x is kept, and the
    ///   two d nodes get the flag. Else, if the two lines are coincident and the COINCIDENT has no flag, the COINCIDENT
    ///   gets slot 58 (`prune`) with the status 14.
    /// - 2: if x and L are coincident, the COINCIDENT gets slot 58 with 14. Then, if `count` is more than 1 and the
    ///   TANGENT has no flag, the TANGENT gets slot 58 with 14.
    ///
    /// Each coincident test is `DCM2_geometries_coincident` with the linear and the angular resolutions.
    ///
    /// # Panics
    ///
    /// For a pruned d node with a helper object (+288) or with its own slot 58 (task B.5), and for the panics of
    /// [`Self::prune_without_t_nodes`].
    fn ctf_prune_pl(
        &mut self,
        pruner: &mut PlPruner,
        [tangent, coincident]: [Id<DNode>; 2],
        [point, line]: [Id<GNode>; 2],
        count: i32,
    ) {
        let globals = self.bond_globals();
        let view = globals.view;
        let r = self.globals.resolutions;
        let p = self.bond_geometry(point).value(&view);
        let u = self.bond_geometry(line).line_direction(&view, true, true).normalised();
        let n = Vec2::new(u.y, -u.x);
        let new_line = |point: Vec2, direction: Vec2| {
            BondGeometry::new(GeometryKind::LINE, GeometryValue::Line { point, direction })
        };
        let new = new_line(p, n);
        match pruner.state {
            PlState::Start => {
                pruner.state = PlState::Line(p, n);
                pruner.flagged.insert(tangent);
            }
            PlState::Line(q, m) => {
                let kept = new_line(q, m);
                if let Some(x) = lines_intersect(&kept, &new, &view) {
                    pruner.state = PlState::Point(x);
                    pruner.flagged.insert(tangent);
                    pruner.flagged.insert(coincident);
                } else if geometries_coincident(&kept, &new, r.linear, r.angular, &globals)
                    && !pruner.flagged.contains(&coincident)
                {
                    self.ctf_prune_14(coincident);
                }
            }
            PlState::Point(x) => {
                let kept = BondGeometry::new(GeometryKind::POINT, GeometryValue::Point { position: x });
                if geometries_coincident(&kept, &new, r.linear, r.angular, &globals) {
                    self.ctf_prune_14(coincident);
                    if count > 1 && !pruner.flagged.contains(&tangent) {
                        self.ctf_prune_14(tangent);
                    }
                }
            }
        }
    }

    /// D node slot 58 (`DCM2_d_node::prune`, 0x4145f0) with the status 14: with no helper object (+288),
    /// `prune_without_t_nodes(14)`. O(1).
    ///
    /// # Panics
    ///
    /// For a d node with a helper object or with its own slot 58 (task B.5).
    pub(super) fn ctf_prune_14(&mut self, d: Id<DNode>) {
        self.stop_at_override(d, 58);
        assert!(
            self.d_nodes[d].equal.is_none(),
            "DCM2_d_node::prune (0x4145f0) of a d node with a helper object (+288) in prune_pl (0x4e9990) of \
             DCM2_concentric_set_pruner comes with task B.5"
        );
        let _ = self.prune_without_t_nodes(d, NodeStatus::Pruned);
    }

    /// `DCM2_concentric_set_pruner::identical_to_fixed(g)` (0x4e0c20): `true` if `g` is fixed, or if one of its
    /// identicals (`stack_identicals`) is fixed. O(n + b) in the identicals.
    fn ctf_identical_to_fixed(&self, g: Id<GNode>) -> bool {
        self.g_nodes[g].fixed == FixedState::FIXED
            || self
                .stack_identicals(g)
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
            set: None,
            node: None,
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
        assert_eq!(s.stack_identicals(b), [b, a]);
        assert_eq!(s.stack_identicals(a), [a, b]);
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
        s.ctf_prune_redundant_constraints(&ctf, &HashSet::new());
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
        s.ctf_prune_redundant_constraints(&ctf, &HashSet::new());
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
    fn the_first_prune_pl_of_a_fixed_point_on_the_tangent_line_prunes_nothing() {
        let (mut s, [c1, _]) = circle_on_line_and_point(true);
        let ctf = ctf_of(&s, c1);
        s.ctf_concentric_set_pruner(&ctf);
        // `prune_pl` keeps the line of the first call and flags the TANGENT.
        assert!(s.d_nodes.iter().all(|(_, d)| !s.bonds[d.bonds[0]].passive));
    }

    #[test]
    fn prune_pl_in_the_state_2_prunes_a_coincident_at_the_point() {
        let (mut s, [c1, _]) = circle_on_line_and_point(true);
        let [tangent, coincident] = [ConstraintKind::TANGENT, ConstraintKind::COINCIDENT].map(|k| {
            s.d_nodes
                .iter()
                .find(|(_, d)| d.kind == k)
                .map(|(id, _)| id)
                .expect("the d node")
        });
        let point = s.bonds[s.d_nodes[coincident].bonds[1]].g_node;
        let line = s.bonds[s.d_nodes[tangent].bonds[1]].g_node;
        assert_eq!(s.geometry(point).kind, GeometryKind::POINT);
        assert_eq!(s.geometry(line).kind, GeometryKind::LINE);
        let _ = c1;
        // The kept point (0, 1) is on the line through the point (0, 1), thus the COINCIDENT goes. The count 1 keeps
        // the TANGENT.
        let mut pruner = PlPruner {
            state: PlState::Point(Vec2::new(0.0, 1.0)),
            flagged: HashSet::new(),
        };
        s.ctf_prune_pl(&mut pruner, [tangent, coincident], [point, line], 1);
        assert!(s.bonds[s.d_nodes[coincident].bonds[0]].passive);
        assert!(!s.bonds[s.d_nodes[tangent].bonds[0]].passive);
    }
}
