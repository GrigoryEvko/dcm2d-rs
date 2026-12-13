//! `DCM2_prune_equal_distances_defined_by_rigid_radius(unknown_list)` (0x880710), the last rule of
//! `DCM2_prune_equal_distance_consistencies` (0x8d0f00): the prune of the internal distances between concentric
//! circles (or a circle and its centre point) whose length is the difference of two rigid radii, when an earlier
//! internal distance of the same equal size or a rigid DISTANCE between the same two classes has that length.
//!
//! Measured with `gdb` in the `matrix` seed 2726: the rule runs 24 times (one call for each evaluate and
//! re-evaluate), and each call prunes two internal distances (`DCM2_d_node::prune(14)` from 0x880b25). It makes no
//! constraint loop there (`collect_constraint_loops(2)` gives `false`). With no body for the rule, the port kept the
//! two internal distances active, and the radius step of the circle 12 in the first Newton iteration had the
//! opposite sign.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{DNode, GNode, RNode, VNode};
use super::type_classes::{GComp, TypeClass};
use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::model::status::NodeStatus;

/// The constraint type of a DISTANCE (d node +236).
const DISTANCE: i32 = 0;
/// The internal status 2 of an s node (`DCM2_s_node::status`): not resolvable.
const NOT_RESOLVABLE: i32 = 2;
/// The kind argument of `collect_constraint_loops` in the rule.
const LOOP_KIND: i32 = 2;

/// `true` for the geometry types that the rule accepts at each end of an internal distance: a point (0), a circle
/// (2), or a fixed radius circle (12). The original tests `type == 12 || (type & !2) == 0`.
const fn accepted_type(kind: i32) -> bool {
    kind == 12 || kind & !2 == 0
}

/// The radius part of one end of an internal distance in [`System::prune_equal_distances_defined_by_rigid_radius`].
enum EndRadius {
    /// The class of the end is not its circle class: the end adds nothing to the difference
    None,
    /// The value of a rigid RADIUS r node (slot 320 of the circle class), and the r node
    Rigid(f64, Id<RNode>),
    /// The radius (slot 54) of the g node of a set that has the circle class (`in_set`, `gnode_in_set`)
    InSet(f64),
    /// The circle class has no rigid RADIUS and no set: the original goes to the walk of the bond items at once
    Missing,
}

impl<F: Application> System<F> {
    /// `DCM2_prune_equal_distances_defined_by_rigid_radius(unknown_list)` (0x880710) for the partition `p`. The
    /// original always gives 0, thus the function has no result. O(n·h·i) for n nodes of the unknown list, h hes
    /// nodes of each equal size, and i bond items of the class of each hes node.
    ///
    /// Each node E of the unknown list from the head, with a flag (a `DCM2_auto_reset_flag`), that is an equal size
    /// (slot 270, `equal_dist`) with no flag: E and its identicals get the flag (`set_flag_on_identicals`). With no
    /// type classes ([`Self::use_type_classes`]) or the status 2 of E (`DCM2_s_node::status`), E has no more step.
    /// Else, with the value V (0.0), the hes node H (none), and the byte R (0), each active hes node of E
    /// (`DCM2_equal_size_util::get_next_hes`) with its internal distance D, the ends A and B (D +120 → +8 → +24 and
    /// the pair), and their type classes CA and CB (`DCM2_g_node::type_class`):
    ///
    /// 1. If A and B are concentric (`DCM2_g_node::concentric`, 0x48d0f0) and each is a point or a circle: the
    ///    difference x of the radii of A and B ([`Self::rigid_radius_end`]). An end with no rigid radius and no set
    ///    goes to step 2 at once. Then with H or R: if L/100 is more than |V − |x|| (L the linear resolution), D goes
    ///    onto the prune stack and onto the loop stack, then the two r nodes. Else V becomes |x| and H becomes the hes
    ///    node, and with R, D and the r nodes go onto the stacks in the same way. With no H and no R, V becomes |x|
    ///    and H becomes the hes node.
    /// 2. Each bond item of CA (the list +104, from the head) whose d node T has its two bonds active (+52 is 0), the
    ///    class of the other item CB, the type DISTANCE, and the rigid bit (+232 bit 0): with R, E has no more step
    ///    and no prune (the jump to 0x880b69). Else with H, if L/100 is more than |V − v| (v the value of T,
    ///    `DCM2_d_node::value`): the d node of H goes onto the two stacks, then T and the two r nodes onto the loop
    ///    stack, and H becomes none. Else V becomes v. Then R becomes 1.
    ///
    /// Then each d node of the prune stack, from the top, gets slot 58 (`prune(14)`). With a loop stack that is not
    /// empty and `collect_constraint_loops(2)`, a `DCM2_constraint_loop` ("prune_equal_distances_defined_by_rigid_
    /// radius") gets the v nodes of the loop stack from the top.
    ///
    /// The original reads the item list of CA with no test of CA: a hes node with an end that has no type class
    /// makes it read a null class. The port then walks no item.
    ///
    /// # Panics
    ///
    /// For an equal size with identicals that are not equal sizes, a circle class in a set with no g node of the
    /// set in the class (the original reads a null g node), and as [`Self::prune_d_node`].
    pub(crate) fn prune_equal_distances_defined_by_rigid_radius(&mut self, p: Id<super::Partition>) {
        let unknown = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        let mut flagged: HashSet<Id<GNode>> = HashSet::new();
        for e in unknown {
            if !self.g_nodes.contains(e) || !self.is_equal_dist(e) || flagged.contains(&e) {
                continue;
            }
            self.flag_active_identicals(e, &mut flagged);
            if !self.use_type_classes() || self.s_status(e) == NOT_RESOLVABLE {
                continue;
            }
            if let Some((prunes, members)) = self.rigid_radius_stacks(e) {
                for d in prunes.into_iter().rev() {
                    let _ = self.prune_d_node(d, NodeStatus::Pruned);
                }
                if !members.is_empty() && self.collect_constraint_loops(p, LOOP_KIND) {
                    let members = members.into_iter().rev().collect();
                    self.partitions[p].plan.rigid_radius_loops.push(members);
                }
            }
        }
    }

    /// The walk of the hes nodes of the equal size `e` in [`Self::prune_equal_distances_defined_by_rigid_radius`]:
    /// the prune stack and the loop stack, each in the sequence of the pushes. `None` for the jump to 0x880b69 (a
    /// second rigid DISTANCE of the walk of the items). O(h·i).
    fn rigid_radius_stacks(&self, e: Id<GNode>) -> Option<(Vec<Id<DNode>>, Vec<VNode>)> {
        let hes: Vec<Id<DNode>> = self
            .stack_all_identicals(e)
            .into_iter()
            .flat_map(|s| {
                let es = self.equal_size(s);
                es.hes[..es.active].to_vec()
            })
            .collect();
        let tolerance = self.globals.resolutions.linear / 100.0;
        let mut value = 0.0_f64;
        let mut held: Option<Id<DNode>> = None;
        let mut rigid_seen = false;
        let mut prunes: Vec<Id<DNode>> = Vec::new();
        let mut members: Vec<VNode> = Vec::new();
        for d in hes {
            let [a, b] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
            let class_a = self.g_node_type_class(a);
            let class_b = self.g_node_type_class(b);
            let mut radii: [Option<Id<RNode>>; 2] = [None, None];
            let both_ends = accepted_type(self.geometry(a).kind.0) && accepted_type(self.geometry(b).kind.0);
            'ends: {
                if !(self.concentric(a, b) && both_ends) {
                    break 'ends;
                }
                let mut x = 0.0_f64;
                match self.rigid_radius_end(a, class_a) {
                    EndRadius::None => {}
                    EndRadius::Rigid(v, r) => {
                        x = v;
                        radii[0] = Some(r);
                    }
                    EndRadius::InSet(v) => x = v,
                    EndRadius::Missing => {
                        radii = [None, None];
                        break 'ends;
                    }
                }
                match self.rigid_radius_end(b, class_b) {
                    EndRadius::None => {}
                    EndRadius::Rigid(v, r) => {
                        x -= v;
                        radii[1] = Some(r);
                    }
                    EndRadius::InSet(v) => x -= v,
                    EndRadius::Missing => break 'ends,
                }
                let length = x.abs();
                let push = if held.is_some() || rigid_seen {
                    if tolerance > (value - length).abs() {
                        true
                    } else {
                        value = length;
                        held = Some(d);
                        rigid_seen
                    }
                } else {
                    value = length;
                    held = Some(d);
                    false
                };
                if push {
                    prunes.push(d);
                    members.push(VNode::D(d));
                    members.extend(radii.iter().flatten().map(|&r| VNode::R(r)));
                }
            }
            let Some(class_a) = class_a else {
                continue;
            };
            for &t in &self.type_classes.class(class_a).items {
                let Some(item) = self.type_classes.item(t) else {
                    continue;
                };
                let rigid = self.bonds[item.bond].d_node;
                let [h1, h2] = self.d_nodes[rigid].bonds;
                let other_class = item.partner.and_then(|q| self.type_classes.item(q)).map(|q| q.class);
                let node = &self.d_nodes[rigid];
                if self.bonds[h1].passive
                    || self.bonds[h2].passive
                    || other_class.is_none()
                    || other_class != class_b
                    || node.kind.0 != DISTANCE
                    || !node.rigid
                {
                    continue;
                }
                let v = self.solved_value(rigid);
                if rigid_seen {
                    return None;
                }
                match held {
                    Some(h) if tolerance > (value - v).abs() => {
                        prunes.push(h);
                        members.push(VNode::D(h));
                        members.push(VNode::D(rigid));
                        members.extend(radii.iter().flatten().map(|&r| VNode::R(r)));
                        held = None;
                    }
                    _ => value = v,
                }
                rigid_seen = true;
            }
        }
        Some((prunes, members))
    }

    /// The radius part of the end `g` with the type class `class` in [`Self::rigid_radius_stacks`] (decompiled lines
    /// 236 thru 285 of 0x880710). O(m·r + k) for m members of the internal freedom, r radius bonds, and k classes of
    /// the local table of a set.
    ///
    /// If `class` is the circle class of `g` (`DCM2_g_node::circle_class`, 0xb37440: only the circle type nodes have
    /// it): slot 320 of the class (`DCM2_pos_type_class::rigid_r_node(3)`, 0xb31190) gives a rigid RADIUS r node,
    /// whose value is `DCM2_dimension_data::value` of its data. With no such r node, the set of a member of the class
    /// (`DCM2_type_class::in_set`, 0xb33ae0) and the g node of that set in the class (`gnode_in_set`, 0xb33bd0) give
    /// the radius (slot 54, `circle_radius(true)`). With no set, [`EndRadius::Missing`].
    ///
    /// # Panics
    ///
    /// If the set has no g node in the class (the original reads a null g node).
    fn rigid_radius_end(&self, g: Id<GNode>, class: Option<Id<TypeClass>>) -> EndRadius {
        let Some(class) = class else {
            return EndRadius::None;
        };
        if !matches!(self.geometry(g).kind.0, 2 | 12) || self.node_class(g, GComp::CIRCLE) != Some(class) {
            return EndRadius::None;
        }
        let tt = self.type_classes.class(class).tt;
        if let Some(r) = self.pos_rigid_r_node(class, tt) {
            return EndRadius::Rigid(self.r_nodes[r].data.value(), r);
        }
        let Some(set) = self.class_in_set(class) else {
            return EndRadius::Missing;
        };
        let member = self.class_g_node_in_set(class, set).unwrap_or_else(|| {
            panic!(
                "DCM2_type_class::gnode_in_set (0xb33bd0) gives no g node of the set in \
                 DCM2_prune_equal_distances_defined_by_rigid_radius (0x880710): the original reads a null g node"
            )
        });
        let view = self.bond_globals().view;
        EndRadius::InSet(self.bond_geometry(member).radius(&view))
    }

    /// `DCM2_g_node::type_class()` (0xb39120) of `g`: the class of the component of its geometry type in the active
    /// tt of its partition. O(1).
    fn g_node_type_class(&self, g: Id<GNode>) -> Option<Id<TypeClass>> {
        self.node_class(g, GComp::of_kind(self.geometry(g).kind))
    }

    /// `DCM2_type_class::in_set()` (0xb33ae0) of `class`: the set of the first member (from the head of the list
    /// +72) that is in a set (`DCM2_g_node::my_set(false)`). O(m).
    fn class_in_set(&self, class: Id<TypeClass>) -> Option<Id<GNode>> {
        self.type_classes
            .class(class)
            .members
            .iter()
            .find_map(|&g| self.my_set(g))
    }

    /// `DCM2_type_class::gnode_in_set(set)` (0xb33bd0) of `class`: the g node of the first type node of the first
    /// class of the local table of `set` for the kind of `class` (`local_types_table`, from the head) whose type class
    /// of that kind (slot 334) is `class`. A local class with no type node is passed. O(k).
    fn class_g_node_in_set(&self, class: Id<TypeClass>, set: Id<GNode>) -> Option<Id<GNode>> {
        let kind = self.type_classes.class(class).kind();
        self.local_types_table(set, kind).into_iter().find_map(|l| {
            let &g = self.type_classes.class(l).members.first()?;
            (self.node_class(g, kind) == Some(class)).then_some(g)
        })
    }
}

#[cfg(test)]
mod tests {
    use super::accepted_type;

    /// The type test of the two ends accepts a point, a circle, and a fixed radius circle, and nothing else.
    #[test]
    fn accepted_types() {
        let accepted: Vec<i32> = (0..30).filter(|&k| accepted_type(k)).collect();
        assert_eq!(accepted, vec![0, 2, 12]);
    }
}
