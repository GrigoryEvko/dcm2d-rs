//! The equal parameter pruner of `DCM2_g_node::mark_resolved` (0x908ee0): `DCM2_equal_para_pruner::run(true)`
//! (0x46a700), `DCM2_equal_para::prune_for_resolve` (0x485030), `find_connected` (0x484bf0), and the destructor of the
//! pruner (0x46a680) with `DCM2_equal_para::unprune_for_resolve` (0x485680).
//!
//! When slot 165 of a curve gives 0, the pruner looks at the internal equal parameter values (the PARAMETER_VALUE d
//! nodes with an equal parameter handler) on the curve. If all the other ends of the hes nodes of an equal parameter
//! are connected through COINCIDENT d nodes, the PARAMETER_VALUE d nodes get the prune, and the equal parameter goes
//! into the resolved list. Then `mark_resolved` runs again without the pruner, and the destructor undoes the prunes.
//!
//! `gdb` measured the path in `wide_19533_30` (a NORMAL of a line and an ellipse): `resolve_level` calls
//! `mark_resolved` of the ellipse, and `prune_for_resolve` prunes the two PARAMETER_VALUE d nodes. The prune of the
//! first one calls `equal_bond_pruned`, which prunes the second one, thus the second one gets two prunes.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::equal_distance::EqualLink;
use super::nodes::{Bond, DNode, GNode};
use super::resolve::RESOLVED;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{move_to_list, nodes_of};
use crate::model::status::NodeStatus;

/// The bit 0 of the d node flag word +296: an identity bond
const D_IDENTITY: u32 = 1;
/// The bit 1 of the d node flag word +296, which `find_connected` (0x484bf0) tests on a COINCIDENT d node
const D_BIT_1: u32 = 2;
/// The bit 0x40 of the d node flag word +296: the d node of a p node of an equal parameter
const D_EQUAL_PARAMETER: u32 = 0x40;

impl<F: Application> System<F> {
    /// `DCM2_equal_para_pruner(g)` (0x46a640), `run(true)` (0x46a700), and the second call of slot 178 in
    /// `DCM2_g_node::mark_resolved(alt, want, true)` (0x908ee0) after slot 165 gave 0. The result is the level. O(b)
    /// in the bonds of `g`, plus the prunes and the second `mark_resolved`.
    ///
    /// 1. The pruner runs only for a circle (the raw type 2 or 12) with three active bonds, or for a geometry whose
    ///    slot 3 (`alias`) gives 3.
    /// 2. `store_all_active(PARAMETER_VALUE)` gives a stack. A circle with more than one bond on the stack gives no
    ///    prune.
    /// 3. For each bond of the stack, from the top: an internal equal parameter value (the type 46 with a helper
    ///    object +288) whose first geometry is `g` (or any one for a circle) gives
    ///    [`Self::equal_para_prune_for_resolve`] of its equal parameter (slot 275) with that geometry. A prune pushes
    ///    the equal parameter onto the stack of the pruner.
    /// 4. If a prune occurred: slot 178 (`mark_resolved(alt, want, false)`) of `g` gives the level, and a level that
    ///    is not 0 sets the bit 1 of +488.
    /// 5. The destructor pops each equal parameter and calls [`Self::equal_para_unprune_for_resolve`].
    ///
    /// The result is the level and the alt. Without a prune, the alt is `alt`. With `with_alt`, the second call is
    /// [`Self::mark_resolved_alt`], else [`Self::mark_resolved`] (which gives the node itself as the alt).
    ///
    /// # Panics
    ///
    /// For the panics of the prune, the unprune, and `mark_resolved`.
    pub(crate) fn equal_para_pruner_mark_resolved(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        want: bool,
        alt: Option<Id<GNode>>,
    ) -> (i32, Id<GNode>) {
        let pruned = self.equal_para_pruner_run(p, g);
        let mut result = (0, alt.unwrap_or(g));
        if !pruned.is_empty() {
            result = if alt.is_some() {
                self.mark_resolved_alt(p, g, want, false)
            } else {
                (self.mark_resolved(p, g, want, false), g)
            };
            if result.0 != 0 {
                self.g_nodes[g].flags |= super::resolve::PRUNED;
            }
        }
        for &size in pruned.iter().rev() {
            self.equal_para_unprune_for_resolve(p, size);
        }
        result
    }

    /// `DCM2_equal_para_pruner::run(true)` (0x46a700) for `g`: refer to [`Self::equal_para_pruner_mark_resolved`].
    /// The result is the stack of the pruned equal parameters, with its top at the end. O(b) in the bonds of `g`.
    fn equal_para_pruner_run(&mut self, p: Id<Partition>, g: Id<GNode>) -> Vec<Id<GNode>> {
        let kind = self.geometry(g).kind;
        let circle = kind == GeometryKind::CIRCLE || kind == GeometryKind::FIXED_RADIUS_CIRCLE;
        if circle {
            if self.g_nodes[g].bond_counts.0[0] != 3 {
                return Vec::new();
            }
        } else if kind.class_alias() != GeometryKind::ELLIPSE {
            return Vec::new();
        }
        let stack = self.active_stack(g, ConstraintKind::PARAMETER_VALUE);
        let mut pruned = Vec::new();
        if circle && stack.len() > 1 {
            return pruned;
        }
        for h in stack {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind != ConstraintKind::PARAMETER_VALUE {
                continue;
            }
            let Some(EqualLink::Parameter { size, .. }) = self.d_nodes[d].equal else {
                continue;
            };
            let first = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            if (circle || first == g) && self.equal_para_prune_for_resolve(p, size, first) {
                pruned.push(size);
            }
        }
        pruned
    }

    /// `DCM2_equal_para::prune_for_resolve(a1, true)` (0x485030) of the equal parameter `size`. The result is `true`
    /// if the equal parameter got the prune. O(h·b) in the hes nodes and the bonds of the connected geometries.
    ///
    /// 1. No prune if the byte +561 is set, if a hes node is passive, or if the hes list is empty.
    /// 2. Each hes node needs a d node whose first geometry is `a1` and whose second geometry is a different node.
    /// 3. The second geometry of the first hes node, from the head, whose raw type is a point (0) starts
    ///    [`Self::equal_para_find_connected`]. No such hes node gives no prune.
    /// 4. If the second geometry of a hes node is not connected, the stack +2648 becomes empty, and no prune occurs.
    /// 5. Else the d nodes of the active hes nodes go onto the stack +1592, from the head. Each d node of that
    ///    stack, from the top, gets slot 58 (`prune(14)`, [`Self::prune_d_node`]), and the d node of the bond of its
    ///    p node loses the bit 0x40 of +296.
    /// 6. Each COINCIDENT d node of the stack +2648, from the top, gets slot 203 (`unprune`,
    ///    [`Self::unprune_d_node_any`]).
    /// 7. The equal parameter gets slot 29 (`set_status(11, 0)`), slot 20 (`move_to_list(R, null)`), and the plan
    ///    sequence counter (+2524) of the system in +320. The byte +561 becomes 1.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::prune_d_node`] and [`Self::unprune_d_node_any`].
    fn equal_para_prune_for_resolve(&mut self, p: Id<Partition>, size: Id<GNode>, a1: Id<GNode>) -> bool {
        let es = self.equal_size(size);
        if es.prune.resolved || es.hes.len() != es.active || es.active == 0 {
            return false;
        }
        let hes = es.hes.clone();
        let ends: Vec<[Id<GNode>; 2]> = hes.iter().map(|&d| self.d_ends_of(d)).collect();
        if ends.iter().any(|&[g1, g2]| g1 == g2 || g1 != a1) {
            return false;
        }
        let Some(start) = ends
            .iter()
            .map(|e| e[1])
            .find(|&g2| self.geometry(g2).kind == GeometryKind::POINT)
        else {
            return false;
        };
        let mut flagged = HashSet::new();
        self.equal_para_find_connected(size, start, &mut flagged);
        if !ends.iter().all(|e| flagged.contains(&e[1])) {
            self.equal_size_mut(size).prune.coincidents.clear();
            return false;
        }
        self.equal_size_mut(size).prune.values.extend(hes.iter().copied());
        let values = self.equal_size(size).prune.values.clone();
        for &d in values.iter().rev() {
            self.prune_d_node(d, NodeStatus::Pruned);
            let owner = self.p_node_owner(d);
            self.d_nodes[owner].flags &= !D_EQUAL_PARAMETER;
        }
        let coincidents = self.equal_size(size).prune.coincidents.clone();
        for &d in coincidents.iter().rev() {
            self.unprune_d_node_any(d);
        }
        self.set_node_status(size, RESOLVED);
        let resolved = self.partitions[p].resolved;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, size, Some(resolved), None);
        let partition = &mut self.partitions[p];
        self.g_nodes[size].sequence = partition.plan_counter;
        partition.plan_counter += 1;
        self.equal_size_mut(size).prune.resolved = true;
        true
    }

    /// `DCM2_equal_para::find_connected(g, flag, stack)` (0x484bf0) of the equal parameter `size`: `g` gets the flag,
    /// then each bond of `g`, from the head, can continue the walk on its other node. O(n·b) in the connected
    /// geometries and their bonds.
    ///
    /// A bond continues the walk if its d node is a COINCIDENT without the bit 1 of +296, its other node has no flag,
    /// and the other node is not in the set of `g` (`my_set`). Then:
    ///
    /// - An identity bond (bit 0 of +296) continues if the bond is active.
    /// - Else the other node must not have the status 11, and its identity class (+144) must be the class (more than
    ///   0) of the second geometry of an active hes node. A passive d node goes onto the stack +2648 first.
    fn equal_para_find_connected(&mut self, size: Id<GNode>, g: Id<GNode>, flagged: &mut HashSet<Id<GNode>>) {
        flagged.insert(g);
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            let flags = self.d_nodes[d].flags;
            if self.d_nodes[d].kind != ConstraintKind::COINCIDENT || flags & D_BIT_1 != 0 {
                continue;
            }
            let other = self.other_node(h);
            if flagged.contains(&other) {
                continue;
            }
            if let Some(set) = self.my_set(other)
                && Some(set) == self.my_set(g)
            {
                continue;
            }
            if flags & D_IDENTITY != 0 {
                if self.bonds[h].passive {
                    continue;
                }
            } else {
                if self.s_status(other) == RESOLVED {
                    continue;
                }
                let class = self.g_nodes[other].identity_class;
                let es = self.equal_size(size);
                let matched = es.hes[..es.active].iter().any(|&x| {
                    let c = self.g_nodes[self.d_ends_of(x)[1]].identity_class;
                    c > 0 && c == class
                });
                if !matched {
                    continue;
                }
                let [h1, h2] = self.d_nodes[d].bonds;
                if self.bonds[h1].passive && self.bonds[h2].passive {
                    self.equal_size_mut(size).prune.coincidents.push(d);
                }
            }
            self.equal_para_find_connected(size, other, flagged);
        }
    }

    /// `DCM2_equal_para::unprune_for_resolve()` (0x485680) of the equal parameter `size`, with the byte +561 set. O(h)
    /// in the stacks.
    ///
    /// 1. Each d node of the stack +1592, from the top, gets slot 203 (`unprune`, [`Self::unprune_d_node_any`]), and
    ///    the d node of the bond of its p node gets the bit 0x40 of +296.
    /// 2. Each d node of the stack +2648, from the top, gets slot 58 (`prune(14)`, [`Self::prune_d_node`]).
    /// 3. The equal parameter gets slot 29 (`set_status(1, 0)`) and slot 20 (`move_to_list(unknown_list, null)`). The
    ///    byte +561 becomes 0.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::prune_d_node`] and [`Self::unprune_d_node_any`].
    fn equal_para_unprune_for_resolve(&mut self, p: Id<Partition>, size: Id<GNode>) {
        if !self.equal_size(size).prune.resolved {
            return;
        }
        while let Some(d) = self.equal_size_mut(size).prune.values.pop() {
            self.unprune_d_node_any(d);
            let owner = self.p_node_owner(d);
            self.d_nodes[owner].flags |= D_EQUAL_PARAMETER;
        }
        while let Some(d) = self.equal_size_mut(size).prune.coincidents.pop() {
            self.prune_d_node(d, NodeStatus::Pruned);
        }
        self.set_node_status(size, NodeStatus::Unresolved as i32);
        let unknown = self.partitions[p].unknown;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, size, Some(unknown), None);
        self.equal_size_mut(size).prune.resolved = false;
    }

    /// Slot 58 of a d node (`DCM2_d_node::prune(status)`, 0x4145f0). The result is the result of the slot. O(h) in
    /// the hes nodes of an equal size, else O(b) in the moves of the bonds and the bonds of the t stars.
    ///
    /// - An internal distance or an internal equal parameter value (the helper object +288) calls slot 13 of its
    ///   handler: `DCM2_equal_dimension_handler::prune` (0x46e940, [`Self::equal_handler_prune`]), with the result 1.
    ///   `DCM2_equal_parameter_handler::prune` (0x46ed40) then calls `update_equal_pnode` (0x40d1c0) of the d node of
    ///   the bond of its p node ([`Self::update_equal_pnode`]).
    /// - Else `prune_without_t_nodes` (0x4144f0), and after a prune the t stars of the two bonds
    ///   ([`Self::prune_active_t_stars`]).
    ///
    /// # Panics
    ///
    /// For the handler of an equal derivative (task B.4), and for the panics of the callees.
    pub(crate) fn prune_d_node(&mut self, d: Id<DNode>, status: NodeStatus) -> bool {
        if self.d_nodes[d].kind.0 == 25 {
            // Slot 58 of a curve length d node is its own function (0x2f4570).
            return self.curve_length_prune(d, status);
        }
        match self.d_nodes[d].equal {
            Some(EqualLink::Handler { .. }) => {
                self.equal_handler_prune(d, status);
                true
            }
            Some(EqualLink::Parameter { .. }) => {
                self.equal_handler_prune(d, status);
                let owner = self.p_node_owner(d);
                self.update_equal_pnode(owner);
                true
            }
            Some(EqualLink::Derivative { .. }) => {
                panic!("DCM2_equal_derivative_handler::prune of slot 58 (0x4145f0) comes with task B.4")
            }
            Some(EqualLink::Owner { .. }) | None => {
                let pruned = self.prune_without_t_nodes(d, status);
                if pruned {
                    self.prune_active_t_stars(d);
                }
                pruned
            }
        }
    }

    /// Slot 203 of a d node (`DCM2_d_node::unprune()`, 0x413ab0). O(1), plus the move of a hes node.
    ///
    /// - An internal equal parameter value (slot 8 of the handler is not null) calls
    ///   `DCM2_equal_parameter_handler::unprune` (0x471190): slot 53 (`make_active`) and slot 29 (`set_status(1,
    ///   0)`) of the d node, `DCM2_ap_node::activate` (0x61dab0) of its hes node, the bit 0x40 of +296 of the d node
    ///   of the bond of its p node, and the byte +32 of the handler becomes 0.
    /// - An internal distance or an internal d node of an equal derivative: slot 8 of its handler
    ///   (`DCM2_equal_dimension_handler::equal_parameter_handler`, 0x471360) gives null, thus slot 53 (the base
    ///   `make_active`, [`Self::make_active_internal`]) and slot 29 (`set_status(1, 0)`). The byte +32 of the handler
    ///   does not change.
    /// - Else [`Self::unprune_d_node`].
    ///
    /// # Panics
    ///
    /// For a d node with an other helper object (task B.4).
    pub(crate) fn unprune_d_node_any(&mut self, d: Id<DNode>) {
        if matches!(
            self.d_nodes[d].equal,
            Some(EqualLink::Handler { .. } | EqualLink::Derivative { .. })
        ) {
            self.make_active_internal(d);
            self.set_d_status(d, NodeStatus::Unresolved as i32);
            return;
        }
        if !matches!(self.d_nodes[d].equal, Some(EqualLink::Parameter { .. })) {
            self.unprune_d_node(d);
            return;
        }
        self.make_active_internal(d);
        self.set_d_status(d, NodeStatus::Unresolved as i32);
        let size = self
            .equal_size_of_d(d)
            .expect("an internal equal parameter value has its equal parameter");
        let es = self.equal_size_mut(size);
        let k = es
            .hes
            .iter()
            .position(|&x| x == d)
            .expect("the d node has a hes node in its equal parameter");
        // `DCM2_ap_node::activate`: a passive hes node goes to the head of the list.
        if k >= es.active {
            es.hes.remove(k);
            es.hes.insert(0, d);
            es.active += 1;
        }
        let owner = self.p_node_owner(d);
        self.d_nodes[owner].flags |= D_EQUAL_PARAMETER;
        if let Some(EqualLink::Parameter { pruned, .. }) = self.d_nodes[d].equal.as_mut() {
            *pruned = false;
        }
    }

    /// `DCM2_d_node::update_equal_pnode()` (0x40d1c0) of `d`: the bit 0x40 of +296 is set if
    /// `DCM2_find_equal_d_node(h, null)` ([`Self::find_equal_d_node`]) of the first bond (+120) or of its pair (+64)
    /// gives a d node, and else it is clear. O(b) in the bonds of the two ends.
    pub(crate) fn update_equal_pnode(&mut self, d: Id<DNode>) {
        let [h1, h2] = self.d_nodes[d].bonds;
        if self.find_equal_d_node(h1, None).is_some() || self.find_equal_d_node(h2, None).is_some() {
            self.d_nodes[d].flags |= D_EQUAL_PARAMETER;
        } else {
            self.d_nodes[d].flags &= !D_EQUAL_PARAMETER;
        }
    }

    /// The d node of the bond (+112) of the p node of the internal equal parameter value `d`
    /// (`equal_para_pnode(d) +112 → +56`). O(1).
    ///
    /// # Panics
    ///
    /// If `d` has no equal parameter handler.
    fn p_node_owner(&self, d: Id<DNode>) -> Id<DNode> {
        let pn = self
            .equal_para_pnode(d)
            .expect("an internal equal parameter value has the p node of its handler");
        self.bonds[self.p_nodes.nodes[pn].bond].d_node
    }

    /// `DCM2_d_node::prune_equal_parameter_bonds()` (0x4078c0) of `d`, from `prune_without_t_nodes` (0x4144f0). O(b·h)
    /// in the active bonds of g1 and the hes nodes, plus the prunes.
    ///
    /// A d node with no bit 0x40 of +296 does not change. Else g1 is the g node of the first bond, and g2 the g node
    /// of its pair. The walk takes the active bonds of g1 (the count +16), from the head. A bond of the walk is an
    /// equal parameter bond of `d` if its partner is g2, its d node is a PARAMETER_VALUE (46) with an equal parameter
    /// handler (+288), and the bond of the p node of the handler (+112) is a bond of `d`.
    ///
    /// 1. If a bond of the walk to g2 has a d node of the type 15 or 24 (a dependence), the p node of each equal
    ///    parameter bond gets that bond at +128, and the function returns.
    /// 2. Else, for each equal parameter bond with the d node x: each other hes node of the equal parameter of x
    ///    (slot 77, all the hes nodes) whose owner d node (the d node of the bond of its p node) is not passive (slot
    ///    106) is a test. An owner that is not `d` and not a CURVE_LENGTH (25) puts x onto a stack. A CURVE_LENGTH
    ///    owner keeps x off the stack, unless a different owner puts it there. With no such test, x goes onto the
    ///    stack.
    /// 3. Each d node of the stack, from the top, gets slot 58 with the status 14 ([`Self::prune_d_node`]).
    ///
    /// # Panics
    ///
    /// For an equal parameter with identicals (`DCM2_equal_size_util`, task B.4), and for the panics of the prunes.
    pub(crate) fn prune_equal_parameter_bonds(&mut self, d: Id<DNode>) {
        if self.d_nodes[d].flags & D_EQUAL_PARAMETER == 0 {
            return;
        }
        let [g1, g2] = self.d_ends_of(d);
        let count = usize::try_from(self.g_nodes[g1].bond_counts.0[0]).unwrap_or(0);
        let bonds: Vec<Id<Bond>> = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g1].bonds)
            .into_iter()
            .take(count)
            .collect();
        let of_d = |s: &Self, h: Id<Bond>| -> Option<Id<DNode>> {
            let x = s.bonds[h].d_node;
            let node = &s.d_nodes[x];
            let found = s.partner(h) == g2
                && node.kind.0 == 46
                && matches!(node.equal, Some(EqualLink::Parameter { .. }))
                && s.p_node_owner(x) == d;
            found.then_some(x)
        };
        let dependence = bonds
            .iter()
            .copied()
            .find(|&h| matches!(self.d_nodes[self.bonds[h].d_node].kind.0, 15 | 24) && self.partner(h) == g2);
        if let Some(dependence) = dependence {
            for &h in &bonds {
                if let Some(x) = of_d(self, h) {
                    let pn = self
                        .equal_para_pnode(x)
                        .expect("an internal equal parameter value has the p node of its handler");
                    self.p_nodes.nodes[pn].dependence = Some(dependence);
                }
            }
            return;
        }
        let mut stack = Vec::new();
        for &h in &bonds {
            let Some(x) = of_d(self, h) else {
                continue;
            };
            let size = self
                .equal_size_of_d(x)
                .expect("an internal equal parameter value has its equal parameter");
            assert!(
                !self
                    .active_bonds(size)
                    .iter()
                    .any(|&b| self.d_nodes[self.bonds[b].d_node].flags & D_IDENTITY != 0),
                "DCM2_equal_size_util (0x486770) of an equal parameter with identicals in prune_equal_parameter_bonds \
                 (0x4078c0) comes with task B.4"
            );
            let mut push = true;
            for y in self.equal_size(size).hes.clone() {
                if y == x {
                    continue;
                }
                let owner = self.p_node_owner(y);
                let [b1, b2] = self.d_nodes[owner].bonds;
                if self.bonds[b1].passive && self.bonds[b2].passive {
                    continue;
                }
                if self.d_nodes[owner].kind.0 == 25 {
                    push = false;
                } else if owner != d {
                    push = true;
                    break;
                }
            }
            if push {
                stack.push(x);
            }
        }
        for x in stack.into_iter().rev() {
            let _ = self.prune_d_node(x, NodeStatus::Pruned);
        }
    }

    /// The two geometries of the d node `d`: the g node of the first bond (+120) and of its pair (+64). O(1).
    fn d_ends_of(&self, d: Id<DNode>) -> [Id<GNode>; 2] {
        let h1: Id<Bond> = self.d_nodes[d].bonds[0];
        let h2 = self.bonds[h1].pair.expect("a bond of a d node has a pair");
        [self.bonds[h1].g_node, self.bonds[h2].g_node]
    }
}
