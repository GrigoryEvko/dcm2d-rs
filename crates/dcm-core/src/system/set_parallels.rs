//! `DCM2_prune_set_parallels(system)` (0x4eae00), the rule of the line 2046 of `prune_overconstrained`: the walk of
//! `DCM2_set_parallels_pruner` over the PARALLEL and PERPENDICULAR bonds from the fixed nodes and the fixed rigid sets.
//!
//! The walk turns each free partner of a bond so that it is parallel (or perpendicular) to the node of the walk, and
//! continues from the partner. A bond that closes a loop, or that ends at a fixed node, is pruned if the model
//! satisfies it. At the end, each free node of the walk gets the identity transform again (geometry slot 27). Thus
//! the turns change no geometry after the rule, but the reads of the directions of the lines with no cache go to the
//! application.

use dcm_frustum::app::Application;

use super::nodes::{DNode, FixedState, GNode};
use super::rigid_freedoms::{RigidFreedoms, rigid_type};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;
use crate::model::status::NodeStatus;
use crate::model::transform::Transform2d;
use crate::numeric::identity::ParallelMode;

/// The type bits of the sets (`0x4000380`)
const SET_TYPE_BITS: u32 = 0x0400_0380;
/// The type bits of the nodes that are not geometry (`0xA703800`)
const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;
/// The type bits of the members whose direction the walk of `prune_all` tests (`0xF407A`)
const DIRECTED_MEMBER_BITS: u32 = 0x000F_407A;
/// The geometry type of a rigid set (10)
const RIGID_SET: i32 = 10;
/// The geometry type of a bi-scalable set (9), which `prune_all` does not count as a set
const BI_SCALABLE_SET: i32 = 9;
/// The key of option 10170 (`FSOLVE_ALL_OVER_RIGID`, `solve_over_rigid_sets_not_as_pre_v48`)
const SOLVE_ALL_OVER_RIGID: i32 = 10170;
/// Bit 1 of the flag word +296 of a d node: a d node that the rules skip
const D_SKIP: u32 = 2;

/// The state of `DCM2_set_parallels_pruner` (0x4e0dc0).
#[derive(Default)]
struct Pruner {
    /// The flagged g nodes (+16): the nodes of the walk, in their push sequence
    nodes: Vec<Id<GNode>>,
    /// The flagged d nodes (+1112): the bonds that the walk used, and the bonds of the dragged nodes
    d_nodes: Vec<Id<DNode>>,
    /// The count of the prunes (+2208)
    count: i32,
}

impl Pruner {
    /// `DCM2_flagged_nodes_base::push` of a g node: `true` if the node did not have the flag. O(n).
    fn push_g(&mut self, g: Id<GNode>) -> bool {
        if self.nodes.contains(&g) {
            return false;
        }
        self.nodes.push(g);
        true
    }

    /// `DCM2_flagged_nodes_base::push` of a d node. O(n).
    fn push_d(&mut self, d: Id<DNode>) {
        if !self.d_nodes.contains(&d) {
            self.d_nodes.push(d);
        }
    }
}

/// Panic for a branch of `DCM2_prune_set_parallels` that the port does not have.
fn not_ported(what: &str, address: u32) -> ! {
    panic!("{what} ({address:#x}) of DCM2_prune_set_parallels comes with task C.1gu")
}

impl<F: Application> System<F> {
    /// `DCM2_prune_set_parallels(system)` (0x4eae00): `DCM2_set_parallels_pruner::prune_all` (0x4ea990) on the
    /// unknown list of `p`. The caller does not read the result. O(n · b) in the nodes and the bonds.
    ///
    /// 1. Nothing occurs for an empty list, with no option 10170, or with no set (the type bits 0x4000380, not the
    ///    type 9) in the list.
    /// 2. Each node of the list that the user drags directly (`being_dragged_directly(false)`): its
    ///    translation-only line bond (`trans_only_line_bond(true)`) and its rotating line bond get the d flag. For a
    ///    set, the same for each member that the user drags.
    /// 3. Each node of the list with no g flag and no drag: `prune_loops` for a fixed node and for a fixed (or
    ///    effectively fixed) rigid set. For another set, `prune_loops` of the set if one of its fixed geometry members
    ///    (the type bits 0xF407A) that the user does not drag has a direction that is fixed relative to the set.
    /// 4. Each node of the list with no g flag: `prune_loops`.
    /// 5. With no "use best code": each node of the walk, from the last push, that is not fixed gets slot 27 of its
    ///    geometry (`reset_transform(false)`). For a rigid set, also each member that is not fixed.
    pub(crate) fn prune_set_parallels(&mut self, p: Id<Partition>) {
        let list = self.partitions[p].unknown;
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, list);
        if nodes.is_empty() || !self.globals.options.flag(SOLVE_ALL_OVER_RIGID) {
            return;
        }
        let has_set = nodes.iter().any(|&g| {
            let geometry = self.geometry(g);
            geometry.type_bit & SET_TYPE_BITS != 0 && geometry.kind.0 != BI_SCALABLE_SET
        });
        if !has_set {
            return;
        }
        let mut pruner = Pruner::default();
        for &g in &nodes {
            if !self.being_dragged_directly(g, false) {
                continue;
            }
            self.set_parallels_mark_drag_bonds(&mut pruner, g);
            if self.geometry(g).type_bit & SET_TYPE_BITS != 0 {
                for m in self.set_members(g) {
                    if self.being_dragged_directly(m, false) {
                        self.set_parallels_mark_drag_bonds(&mut pruner, m);
                    }
                }
            }
        }
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if pruner.nodes.contains(&g) || self.being_dragged_directly(g, false) {
                continue;
            }
            let start = self.g_nodes[g].fixed == FixedState::FIXED
                || (self.geometry(g).kind.0 == RIGID_SET && self.fixed_or_effectively_fixed_rigid_set(g))
                || (self.geometry(g).type_bit & SET_TYPE_BITS != 0 && self.set_has_fixed_directed_member(g));
            if start {
                self.prune_loops(p, &mut pruner, g);
            }
        }
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if !pruner.nodes.contains(&g) {
                self.prune_loops(p, &mut pruner, g);
            }
        }
        if self.globals.use_best_code {
            return;
        }
        while let Some(g) = pruner.nodes.pop() {
            if self.g_nodes[g].fixed != FixedState::FIXED {
                self.reset_transform(g, false);
            }
            if self.geometry(g).kind.0 == RIGID_SET {
                for m in self.set_members(g) {
                    if self.g_nodes[m].fixed != FixedState::FIXED {
                        self.reset_transform(m, false);
                    }
                }
            }
        }
    }

    /// The d flag of the translation-only line bond and of the rotating line bond of the dragged node `g` (step 2 of
    /// [`Self::prune_set_parallels`]). O(b).
    fn set_parallels_mark_drag_bonds(&self, pruner: &mut Pruner, g: Id<GNode>) {
        if let Some(d) = self.trans_only_line_bond(g, true) {
            pruner.push_d(d);
        }
        if let Some(d) = self.rotating_line_bond(g) {
            pruner.push_d(d);
        }
    }

    /// The walk of the members of the set `g` in step 3 of [`Self::prune_set_parallels`]: the first member, from the
    /// head, that is a fixed geometry (+140 is 0, no type bit of 0xA703800), that the user does not drag, and that
    /// has a type bit of 0xF407A decides. The result is `direction_fixed_relative_to_set(g, member)`. A member whose
    /// direction is not fixed relative to the set does not stop the walk. O(m).
    fn set_has_fixed_directed_member(&self, g: Id<GNode>) -> bool {
        for m in self.set_members(g) {
            let type_bit = self.geometry(m).type_bit;
            if type_bit & NOT_GEOMETRY_BITS != 0 || self.g_nodes[m].fixed != FixedState::FIXED {
                continue;
            }
            if self.being_dragged_directly(m, false) || type_bit & DIRECTED_MEMBER_BITS == 0 {
                continue;
            }
            if self.direction_fixed_relative_to_set(g, m) {
                return true;
            }
        }
        false
    }

    /// `DCM2_g_node_util::direction_fixed_relative_to_set(set, g)` (0x608ea0). Slot 117 of the set
    /// (`any_kind_of_anisotropically_scalable_set`) gives `false` for a set that is not anisotropic, and then the
    /// result is `true` with no read. O(1).
    ///
    /// # Panics
    ///
    /// For an anisotropically scalable set: the compare of the directions of the set and of `g`.
    fn direction_fixed_relative_to_set(&self, set: Id<GNode>, g: Id<GNode>) -> bool {
        let _ = g;
        if self.is_app_set(set) && self.app_set_data(set).kind.anisotropic() {
            not_ported("direction_fixed_relative_to_set of an anisotropic set", 0x60_8ea0);
        }
        true
    }

    /// `fixed_or_effectively_fixed_rigid_set(g)` (0x4cccc0) of the rigid set `g`: `false` with no fixed member (slot
    /// 87, `contains_fixed`, the count +568). Else the result is `true` if the fixed rigid freedoms of the set
    /// (slot 90, `DCM2_set_g_node::fixed_rigid_freedoms(false)`, 0x95c8d0) are a full body. O(m).
    ///
    /// The freedoms of a set that is not free (+140 is 0 or 1, an unsigned compare) come from the geometry of the
    /// set. Else each member from the head gives `DCM2_g_node::fixed_rigid_freedoms(false)` (0x5e5520): the
    /// geometry of the member (`DCM2_rigid_freedoms::add(geometry)`) if slot 94 (`unmovable(null)`) gives `true`,
    /// else no freedom. The freedoms of the members add (`DCM2_rigid_freedoms::add(freedoms)`, 0x92dae0) until a
    /// change gives a full body.
    ///
    /// # Panics
    ///
    /// For a set that is not free (the freedoms of the geometry of a set), and for a member that is a set.
    fn fixed_or_effectively_fixed_rigid_set(&self, g: Id<GNode>) -> bool {
        if self.app_set_data(g).fixed_members <= 0 {
            return false;
        }
        if (self.g_nodes[g].fixed.0 as u32) <= 1 {
            not_ported("the fixed rigid freedoms of the geometry of a set", 0x95_c8d0);
        }
        let mut rf = RigidFreedoms::new();
        let view = self.bond_globals().view;
        for m in self.set_members(g) {
            if self.is_app_set(m) {
                not_ported("the fixed rigid freedoms of a set in a set", 0x95_c8d0);
            }
            let mut member = RigidFreedoms::new();
            if self.unmovable(m) {
                self.rigid_freedoms_add(&mut member, m);
            }
            let changed = rf.add(
                member.kind,
                member.position,
                member.direction,
                self.globals.linear_accuracy,
                view.angular,
            );
            if changed && rf.kind == rigid_type::FULL {
                break;
            }
        }
        rf.kind == rigid_type::FULL
    }

    /// `DCM2_set_parallels_pruner::prune_loops(g)` (0x4e9d60). O(n · b) for the walk from `g`.
    ///
    /// 1. A set, or a member of a set (not frozen) that is not an angular geometry or whose direction is fixed
    ///    relative to its set: the set gets the g flag. If the flag is new, each member that is not frozen (+140 is
    ///    not 1) and that is not an angular geometry or whose direction is fixed relative to the set gets
    ///    `prune_loops`, and the function returns. A set that already had the flag goes on with the node.
    /// 2. A node with a type bit of 0xA703800 returns. Else the node gets the g flag, and each of its active bonds,
    ///    from the head, whose d node is a PARALLEL or a PERPENDICULAR with no d flag: the partner P (the node of the
    ///    other bond) acts.
    ///    - If P has a set S whose direction is not fixed relative to P, nothing.
    ///    - If P has no g flag, P is free, P is not a fixed rigid set, and S is none, or has no g flag, is free, and
    ///      is not a fixed rigid set: T = `DCM2_t_make_parallel(P, g, T)` (0xb1ead0), or
    ///      `DCM2_t_make_perpendicular(P, g, T)` (0xb1ee80), from the identity. The graph node of P (the set of a
    ///      member) gets slot 236 (`transform_geometry(T, true)`). The d node gets the d flag, and `prune_loops(P)`.
    ///    - Else the bond closes a loop or ends at a fixed node: with no bit 1 of +296 and a P that is not frozen,
    ///      the d node is pruned (slot 58, `prune(14)`) if slot 107 (`satisfied`) gives `true`. Each prune counts.
    ///
    /// # Panics
    ///
    /// For a SYMMETRY (40) or an AXIS_SYMMETRY (41) star d node with an active angle component (slot 303), and for
    /// "use best code" and t nodes in `transforming` (0x4e0fb0).
    fn prune_loops(&mut self, p: Id<Partition>, pruner: &mut Pruner, g: Id<GNode>) {
        let type_bit = self.geometry(g).type_bit;
        let set = if type_bit & SET_TYPE_BITS != 0 {
            Some(g)
        } else if self.g_nodes[g].fixed == FixedState::FROZEN {
            None
        } else {
            self.my_set(g)
                .filter(|&s| !self.an_angular_geometry(g) || self.direction_fixed_relative_to_set(s, g))
        };
        if let Some(s) = set
            && pruner.push_g(s)
        {
            for m in self.set_members(s) {
                if self.g_nodes[m].fixed != FixedState::FROZEN
                    && (!self.an_angular_geometry(m) || self.direction_fixed_relative_to_set(s, m))
                {
                    self.prune_loops(p, pruner, m);
                }
            }
            return;
        }
        if type_bit & NOT_GEOMETRY_BITS != 0 {
            return;
        }
        pruner.push_g(g);
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            let kind = self.d_nodes[d].kind;
            let parallel = kind == ConstraintKind::PARALLEL;
            if !parallel && kind != ConstraintKind::PERPENDICULAR {
                if matches!(kind.0, 40 | 41) && self.active_angle_component(d) && !pruner.d_nodes.contains(&d) {
                    not_ported("prune_loops of a star d node with an active angle component", 0x4e_9d60);
                }
                continue;
            }
            if pruner.d_nodes.contains(&d) {
                continue;
            }
            let partner = self.other_node(h);
            let partner_set = self.my_set(partner);
            if let Some(s) = partner_set
                && !self.direction_fixed_relative_to_set(s, partner)
            {
                continue;
            }
            let free = |s: &Self, x: Id<GNode>| {
                s.g_nodes[x].fixed != FixedState::FIXED
                    && (s.geometry(x).kind.0 != RIGID_SET || !s.fixed_or_effectively_fixed_rigid_set(x))
            };
            if !pruner.nodes.contains(&partner)
                && free(self, partner)
                && partner_set.is_none_or(|s| !pruner.nodes.contains(&s) && free(self, s))
            {
                let mut t = Transform2d::IDENTITY;
                if parallel {
                    self.t_make_parallel(partner, g, ParallelMode::Nearest, &mut t);
                } else {
                    self.t_make_perpendicular(partner, g, None, &mut t);
                }
                let graph = partner_set.unwrap_or(partner);
                if self.globals.use_best_code || self.use_t_nodes(p) {
                    not_ported("DCM2_set_parallels_pruner::transforming", 0x4e_0fb0);
                }
                self.rigidly_transform_geometry(graph, &t);
                pruner.push_d(d);
                self.prune_loops(p, pruner, partner);
                continue;
            }
            if self.d_nodes[d].flags & D_SKIP != 0 || self.g_nodes[partner].fixed == FixedState::FROZEN {
                continue;
            }
            if self.d_node_satisfied(d) && self.prune_d_node(d, NodeStatus::Pruned) {
                pruner.count += 1;
            }
        }
    }

    /// `DCM2_g_node::rigidly_transform_geometry(T)` (0x591690): slot 236 with `true` (`transform_geometry(T, true)`).
    /// For a set (0x963590), each member from the head gets its slot 236, then the geometry of the set. For a
    /// geometry (0x591660), geometry slot 38 (`apply_transform(T, true)`) if the type has no bit of 0xA703800. O(m).
    fn rigidly_transform_geometry(&mut self, g: Id<GNode>, t: &Transform2d) {
        if self.is_app_set(g) {
            for m in self.set_members(g) {
                self.rigidly_transform_geometry(m, t);
            }
        }
        if self.geometry(g).type_bit & NOT_GEOMETRY_BITS == 0 {
            let view = self.bond_globals().view;
            self.geometry_mut(g)
                .slots
                .apply(view.state, t, true, view.angular, view.epsilon, view.renorm);
        }
    }
}
