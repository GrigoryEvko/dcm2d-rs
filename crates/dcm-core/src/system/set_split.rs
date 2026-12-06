//! The split functions of the resolve of a rigid set (task C.1ji): `split_off_one_point` (0x962460) and
//! `split_off_two_point` (0x965a60), which `DCM2_set_g_node::resolve` (0x966aa0) and `split_off_set` (0x966c80) call
//! for the codes 16 thru 19 of `DCM2_set_g_node::resolvable` (0x95f4e0).
//!
//! # The path of the original
//!
//! The set has one or two parts: the members with rigid bonds to geometries outside the set. Each member of a part
//! gets a split child (`DCM2_g_node::make_split_child(list)`, 0x73d1a0) and leaves the member list of the set. The
//! children go into the member list in its place, and the parents go to the unknown list. Thus the set resolves as one
//! rigid body without its parts, and each parent resolves with its bonds to the outside geometries. A marker in the
//! resolved list records the split: its compute (`position_subdiagram`, refer to `split_marker.rs`) moves the set to
//! the parents. The clean up of the resolve gives the parents back to the set (`restore_set_members`).
//!
//! - The one-point split keeps the parents free of each other. A `DCM2_one_point_marker` with the last child records
//!   it.
//! - The two-point split joins the parents of the two parts with a renormalised d node, and the children of the two
//!   parts with a second one. A `DCM2_two_point_marker` records it.
//!
//! The angle flag (the codes 17 and 19) keeps the angle bonds of a part in the set: a line with only angle bonds is
//! then a part with no child.
//!
//! Measured with `gdb` in the `wide` model of the seed 16416 (size 30, step 19): the code 16 splits the spline 10 (the
//! one member of the internal set of a whole lock with a COINCIDENT to the point 12). Then the set resolves with the
//! code 4, and the one-point marker computes two times. The model of the seed 16158 (step 20) splits a point and a
//! line with the code 18: `find_non_equivalent_between_fixed`, `replace_between_fixed_bonds_2pt(true, true)`, and two
//! renormalised d nodes of the type 0.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::midpoint::PathWalk;
use super::nodes::{Bond, DNode, FixedState, GNode};
use super::split_off::TwoPointMarker;
use super::split_one_point::OnePointMarker;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_all, move_to_list, nodes_of};
use crate::model::status::NodeStatus;

/// The bit 1 of the d node flag word +296: a d node between two fixed geometries.
const D_BETWEEN_FIXED: u32 = 2;
/// The d node type `DIRECTED_DISTANCE` of the two renormalised d nodes of a split with angles and two split parts.
const DIRECTED_DISTANCE: i32 = 43;
/// The geometry type of a rigid set.
const RIGID_SET: i32 = 10;
/// The geometry type of a scalable set.
const SCALABLE_SET: i32 = 7;
/// The key of option 10170 (`FSOLVE_ALL_OVER_RIGID`, `solve_over_rigid_sets_not_as_pre_v48`).
const SOLVE_ALL_OVER_RIGID: i32 = 10170;

/// Panic for a branch of the split of a rigid set that no measured model takes.
fn not_ported(what: &str, address: u32) -> ! {
    panic!("{what} ({address:#x}) of the split of a rigid set comes with task C.1ji")
}

/// The two parts of `split_off_two_point` (0x965a60): the parent (v68, v62), the part (v65, v64: the child, or the
/// parent if it is not split), and the split flag (v67, v66).
#[derive(Clone, Copy, Default)]
struct Part {
    /// The member of the set that the part comes from
    parent: Option<Id<GNode>>,
    /// The split child, or the parent of a line with no child
    node: Option<Id<GNode>>,
    /// The parent has a split child
    split: bool,
}

/// The temporary lists of a split: the children (v68 of the one-point split, v79 of the two-point split) and the
/// parents of the parts ("g_to_outside1" and "g_to_outside2").
#[derive(Clone, Copy)]
struct SplitLists {
    /// The split children, which go into the member list of the set
    children: Id<NodeList<GNode>>,
    /// The parents of the first part (of the one part of a one-point split)
    outside1: Id<NodeList<GNode>>,
    /// The parents of the second part
    outside2: Id<NodeList<GNode>>,
}

impl<F: Application> System<F> {
    /// Make the temporary lists of a split of the partition `p` (`DCM2_ds_g_node_list` of the dimension list). O(1).
    fn new_split_lists(&mut self, p: Id<Partition>) -> SplitLists {
        let mut list = || {
            let l = self.g_lists.insert(NodeList::new());
            self.owner.insert(l, p);
            l
        };
        SplitLists {
            children: list(),
            outside1: list(),
            outside2: list(),
        }
    }

    /// The destructors of the temporary lists of a split: the lists are empty at the end. O(1).
    fn release_split_lists(&mut self, lists: SplitLists) {
        for l in [lists.children, lists.outside1, lists.outside2] {
            debug_assert!(
                self.g_lists[l].is_empty(),
                "a temporary list of a set split is not empty"
            );
            self.owner.remove(&l);
            self.g_lists.remove(l);
        }
    }

    /// The next node after `g` in its circular list. O(1).
    fn ring_next(&self, g: Id<GNode>) -> Id<GNode> {
        self.g_nodes[g]
            .links
            .next()
            .expect("a node of a walk is in a circular list")
    }

    /// The next bond after `h` in its circular list. O(1).
    fn bond_ring_next(&self, h: Id<Bond>) -> Id<Bond> {
        self.bonds[h]
            .links
            .next()
            .expect("a bond of a walk is in a circular bond list")
    }

    /// The list field of `g` (+8). O(1).
    fn list_of(&self, g: Id<GNode>) -> Option<Id<NodeList<GNode>>> {
        self.g_nodes[g].links.list_field()
    }

    /// Slot 20 of a g node (`DCM2_g_node::move_to_list(list, null)`): `g` goes to the head of `list`. O(1).
    fn move_to_head_of(&mut self, g: Id<GNode>, list: Id<NodeList<GNode>>) {
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(list), None);
    }

    /// `DCM2_node_list::move_to_list(source, target)` (0x730b20) with slot 20 of each node. O(n).
    fn move_list_to(&mut self, source: Id<NodeList<GNode>>, target: Id<NodeList<GNode>>) {
        move_all(
            &mut self.g_nodes,
            &mut self.g_lists,
            source,
            Some(target),
            |n, l, g, t| {
                move_to_list(n, l, g, t, None);
            },
        );
    }

    /// The step of the two split functions for a frozen member `m` of a free set (+140 is 2) after its split: `m`
    /// becomes fixed if the bit 31 of its flags +488 is set, else free (`set_fixed_state(.., 6)`), and its child
    /// becomes frozen (`set_fixed_state(1, 5)`). O(1).
    fn unfreeze_split_member(&mut self, set: Id<GNode>, m: Id<GNode>, child: Id<GNode>) {
        if self.g_nodes[m].fixed != FixedState::FROZEN || self.g_nodes[set].fixed != FixedState::FREE {
            return;
        }
        let state = if self.g_nodes[m].flags & 0x8000_0000 != 0 {
            FixedState::FIXED
        } else {
            FixedState::FREE
        };
        self.set_fixed_state(m, state, 6);
        self.set_fixed_state(child, FixedState::FROZEN, 5);
    }

    /// `split_off_one_point(set, angles, R, U, D)` (0x962460) of the rigid set `set` for the code 16 (`angles` is
    /// `false`) or 17. The result is `true` if a member splits. O(m · b) in the members and their bonds.
    ///
    /// 1. The walk of the members from the head of the member list (the next member and the head are read before each
    ///    step, and the walk stops when the next member is the head). A member m splits if it is fixed (+140 is 0) and
    ///    has no active bond, or if [`Self::one_point_split_member`] gives `true`. Its split child goes to the head of
    ///    the children list, and m to the head of the list of the parents (slot 20). An ellipse m stops the removal of
    ///    the graph depths (the port keeps no graph depth). The internal d node of the test moves from m to the child
    ///    (`DCM2_d_node::move_to`, 0x409d10) and gets the flag of the walk. Then a frozen m of a free set becomes free
    ///    ([`Self::unfreeze_split_member`]).
    /// 2. With no split, the result is `false`.
    /// 3. [`Self::replace_between_fixed_bonds_1pt`], the children go into the member list of the set (0x730b20), and
    ///    [`Self::add_equivalence_bonds_between_parents`] on the parents.
    /// 4. With `angles`, each line of the parents gets a PARALLEL to its child (`make_constraint`, the bit 0x200 of
    ///    +228 has no state in the port).
    /// 5. [`Self::update_conic_and_spline_control_points`] of each parent. A scalable set (the type 7) gives each
    ///    circle of the parents an EQUAL_RADIUS to its child: no rigid set takes this step.
    /// 6. The parents go to U. The graph depths of the set have no state in the port. `update_contains_fixed` and slot
    ///    92 ([`Self::set_initialise_after_constraints`]).
    /// 7. A [`OnePointMarker`] with the last child, the kind `angles`, and the set (+536) goes to the head of R. The
    ///    set goes to U (slot 202, [`Self::move_to_unknown_list`]).
    ///
    /// # Panics
    ///
    /// For the EQUAL_RADIUS step of a scalable set, and where the called functions panic.
    pub(crate) fn set_split_off_one_point(
        &mut self,
        p: Id<Partition>,
        set: Id<GNode>,
        angles: bool,
        unknown: Id<NodeList<GNode>>,
    ) -> bool {
        let dimensions = self.partitions[p].system_dimensions;
        let members = self.set_members_list(set);
        let lists = self.new_split_lists(p);
        let mut flagged: Vec<Id<DNode>> = Vec::new();
        let mut child = None;
        let mut next = self.g_lists[members]
            .head()
            .expect("a set with the code 16 or 17 has members");
        loop {
            let m = next;
            next = self.ring_next(m);
            let head = self.g_lists[members].head();
            let (split, internal) = if self.active_bonds(m).is_empty() {
                (self.g_nodes[m].fixed == FixedState::FIXED, None)
            } else {
                self.one_point_split_member(m, angles, &flagged)
            };
            if split {
                let c = self.make_member_split_child(p, m, lists.children);
                self.move_to_head_of(m, lists.outside1);
                if let Some(d) = internal {
                    self.d_move_to(d, m, c);
                    flagged.push(d);
                }
                self.unfreeze_split_member(set, m, c);
                child = Some(c);
            }
            if head == Some(next) {
                break;
            }
        }
        let Some(child) = child else {
            self.release_split_lists(lists);
            return false;
        };
        let parents = lists.outside1;
        self.replace_between_fixed_bonds_1pt(set, parents);
        self.move_list_to(lists.children, members);
        self.add_equivalence_bonds_between_parents(parents, dimensions);
        if angles {
            for g in nodes_of(&self.g_nodes, &self.g_lists, parents) {
                if self.geometry(g).kind == GeometryKind::LINE {
                    let c = self.split_child(g).expect("a split parent has its child");
                    self.make_constraint(g, c, ConstraintKind::PARALLEL, dimensions);
                }
            }
        }
        for g in nodes_of(&self.g_nodes, &self.g_lists, parents) {
            self.update_conic_and_spline_control_points(g);
        }
        if self.geometry(set).kind.0 == SCALABLE_SET {
            not_ported(
                "the EQUAL_RADIUS of a circle of a scalable set in split_off_one_point",
                0x96_2460,
            );
        }
        self.move_list_to(parents, unknown);
        self.set_initialise_after_constraints(set);
        let marker = self.new_marker_g_node(p);
        self.split_nodes.one_point_markers.insert(
            marker,
            OnePointMarker {
                child,
                kind: i32::from(angles),
                set: Some(set),
            },
        );
        self.move_to_unknown_list(p, set, unknown);
        self.release_split_lists(lists);
        true
    }

    /// The walk of the active bonds of the member `m` in [`Self::set_split_off_one_point`] (decompiled lines 128 thru
    /// 183). The result is the split decision and the internal d node of `m` (v15). O(b) in the bonds of `m`.
    ///
    /// The decision starts as `true` for a fixed `m`. Each active bond from the head: a d node with the flag of the walk
    /// (in `flagged`) or with the bit 1 of +296 goes to the next bond, as a non-rigid bond (`non_rigid_bond`) does. A
    /// d node inside the set (slot 263, `within_set`, or a hes node (slot 76) and the same graph node at the two ends)
    /// becomes the internal d node. Each other d node is an outside bond: with `angles`, an angle (slot 204,
    /// `angle(false)`) goes to the next bond. An outside bond after the internal d node gives a split at once, else it
    /// makes the decision `true`.
    fn one_point_split_member(&self, m: Id<GNode>, angles: bool, flagged: &[Id<DNode>]) -> (bool, Option<Id<DNode>>) {
        let mut split = self.g_nodes[m].fixed == FixedState::FIXED;
        let mut internal = None;
        for h in self.active_bonds(m) {
            let d = self.bonds[h].d_node;
            if flagged.contains(&d) || self.d_nodes[d].flags & D_BETWEEN_FIXED != 0 || self.non_rigid_bond(d) {
                continue;
            }
            let [h1, h2] = self.d_nodes[d].bonds;
            let same_graph = || self.graph_node(self.bonds[h1].g_node) == self.graph_node(self.bonds[h2].g_node);
            if self.within_set(d) || (self.an_internal_equal_dimension(d) && same_graph()) {
                internal = Some(d);
                continue;
            }
            if angles && self.slot_204_angle(d) {
                continue;
            }
            if internal.is_some() {
                return (true, internal);
            }
            split = true;
        }
        (split, internal)
    }

    /// `DCM2_d_node::move_to(from, to)` (0x409d10): the bond of `d` on `from` (the first bond, then the second) moves
    /// to `to`. O(1).
    fn d_move_to(&mut self, d: Id<DNode>, from: Id<GNode>, to: Id<GNode>) {
        let [h1, h2] = self.d_nodes[d].bonds;
        if self.bonds[h1].g_node == from {
            self.move_bond_to_g_node(h1, to);
        } else if self.bonds[h2].g_node == from {
            self.move_bond_to_g_node(h2, to);
        }
    }

    /// `activate_non_equivalents_between_fixed(list, stack, gd)` (0x95d990): each node of `list` gets a flag. Then
    /// each bond of each node of `list`, from the heads, whose d node has the bit 1 of +296 and the type 6 or 7, and
    /// whose other end has no flag and is in a set (`my_set`), makes its d node active (slot 53, `make_active`). The d
    /// node goes onto `stack`. O(n · b) in the nodes of `list` and their bonds.
    fn activate_non_equivalents_between_fixed(&mut self, list: Id<NodeList<GNode>>, stack: &mut Vec<Id<DNode>>) {
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, list);
        for &g in &nodes {
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                let d = self.bonds[h].d_node;
                let partner = self.other_node(h);
                if self.d_nodes[d].flags & D_BETWEEN_FIXED != 0
                    && matches!(self.d_nodes[d].kind.0, 6 | 7)
                    && !nodes.contains(&partner)
                    && self.my_set(partner).is_some()
                {
                    self.make_active_internal(d);
                    stack.push(d);
                }
            }
        }
    }

    /// The end of the two `replace_between_fixed_bonds` functions: each d node of `stack`, from the top, becomes
    /// passive (`DCM2_d_node::make_passive`, 0x4077b0). O(s).
    fn passify_between_fixed_stack(&mut self, mut stack: Vec<Id<DNode>>) {
        while let Some(d) = stack.pop() {
            self.make_passive(d);
        }
    }

    /// `true` if neither end of the d node `d` is fixed (+140 is 0 for the two ends): the test of the two
    /// `replace_between_fixed_bonds` functions. O(1).
    fn an_end_not_fixed(&self, d: Id<DNode>) -> bool {
        self.d_nodes[d]
            .bonds
            .iter()
            .any(|&h| self.g_nodes[self.bonds[h].g_node].fixed != FixedState::FIXED)
    }

    /// `replace_between_fixed_bonds_1pt(set, list, gd)` (0x95dbe0) for the parents `list` of a one-point split. O(n ·
    /// b) in the parents and their bonds.
    ///
    /// 1. [`Self::activate_non_equivalents_between_fixed`] of `list`.
    /// 2. Each parent g, and each bond h of g from the head (the next bond and the head are read before each step, and
    ///    the walk stops when the next bond is the head): an active bond goes on only with the bit 1 of +296 of its d
    ///    node. A passive bond goes on only for the type 15 or 24 with g as the dependent (the g node of the first
    ///    bond). If an end of the d node is not fixed: a partner in `list` gives h to the child of g and the other
    ///    bond to the child of the partner. A partner in the member list of the set gives h to the child of g.
    /// 3. The d nodes of step 1 become passive, from the top of the stack.
    fn replace_between_fixed_bonds_1pt(&mut self, set: Id<GNode>, list: Id<NodeList<GNode>>) {
        let mut stack = Vec::new();
        self.activate_non_equivalents_between_fixed(list, &mut stack);
        let members = self.set_members_list(set);
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            let Some(mut h) = self.bond_lists[self.g_nodes[g].bonds].head() else {
                continue;
            };
            loop {
                let head = self.bond_lists[self.g_nodes[g].bonds].head();
                let next = self.bond_ring_next(h);
                let d = self.bonds[h].d_node;
                let go_on = if self.bonds[h].passive {
                    matches!(self.d_nodes[d].kind.0, 15 | 24) && self.bonds[self.d_nodes[d].bonds[0]].g_node == g
                } else {
                    self.d_nodes[d].flags & D_BETWEEN_FIXED != 0
                };
                if go_on && self.an_end_not_fixed(d) {
                    let partner = self.other_node(h);
                    let partner_list = self.list_of(partner);
                    if partner_list == Some(list) {
                        let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
                        let c = self.split_child(g).expect("a split parent has its child");
                        self.move_bond_to_g_node(h, c);
                        let pc = self.split_child(partner).expect("a split parent has its child");
                        self.move_bond_to_g_node(pair, pc);
                    } else if partner_list == Some(members) {
                        let c = self.split_child(g).expect("a split parent has its child");
                        self.move_bond_to_g_node(h, c);
                    }
                }
                if head == Some(next) {
                    break;
                }
                h = next;
            }
        }
        self.passify_between_fixed_stack(stack);
    }

    /// `add_equivalence_bonds_between_parents(list, D)` (0x9621d0). O(n² · b) in the parents and the walks.
    ///
    /// With two parents or more, the head H of `list` and each other parent y, from the next of H: a path from H to y
    /// (`stack_d_nodes_on_path` with the bond type 2 for a line and 1 for each other type, with no fixed limit and with
    /// the d nodes between fixed geometries) gives no change, except for two parallel lines (`DCM2_g_node::parallel`)
    /// with no path of the bond type 3: they get a PARALLEL. With no path, H and y get a COINCIDENT (two lines) or a
    /// CONCENTRIC, and slot 253 of the new d node (`add_implied_parallel(D, true, null, true, NOT_SPECIFIED, false)`).
    /// The bit 0x200 of +228 of the new d nodes has no state in the port.
    fn add_equivalence_bonds_between_parents(&mut self, list: Id<NodeList<GNode>>, dimensions: Id<NodeList<DNode>>) {
        let Some(head) = self.g_lists[list].head() else {
            return;
        };
        let mut y = self.ring_next(head);
        if y == head {
            return;
        }
        loop {
            let line = self.geometry(head).kind == GeometryKind::LINE;
            let walk = |bond_type| PathWalk {
                target: y,
                bond_type,
                a6: false,
                a7: true,
            };
            let mut stack = Vec::new();
            let mut flagged = HashSet::new();
            if self.stack_d_nodes_on_path(head, walk(if line { 2 } else { 1 }), &mut stack, &mut flagged, None) {
                flagged.clear();
                if line
                    && self.g_parallel(head, y)
                    && !self.stack_d_nodes_on_path(head, walk(3), &mut stack, &mut flagged, None)
                {
                    self.make_constraint(head, y, ConstraintKind::PARALLEL, dimensions);
                }
            } else {
                let kind = if line {
                    ConstraintKind::COINCIDENT
                } else {
                    ConstraintKind::CONCENTRIC
                };
                let d = self.make_constraint(head, y, kind, dimensions);
                self.add_implied_parallel_slot(d, dimensions, true, true, false);
            }
            y = self.ring_next(y);
            if y == head {
                break;
            }
        }
    }

    /// `update_conic_and_spline_control_points(g)` (0x95c3a0) of a split parent `g`. O(b) in the bonds of `g`.
    ///
    /// Only a point with a spline or a conic in the partition (the qword at the global data +28) and a child (`child(0)`)
    /// acts. Each bond h of the point, from the head, of the type 15 or 24 whose dependent (the g node of the first
    /// bond) is in the set of the child: slot 29 of the node data of the dependent (`set_split_control_point(g,
    /// child)`, [`Self::split_set_control_point`]), and h goes onto a stack. Then each bond of the stack, from the top,
    /// moves to the child.
    fn update_conic_and_spline_control_points(&mut self, g: Id<GNode>) {
        let p = self.partition_of(g);
        let data = &self.partitions[p].global_data;
        if self.geometry(g).kind != GeometryKind::POINT || (data.splines == 0 && data.conics == 0) {
            return;
        }
        let Some(child) = self.split_child(g).filter(|&c| c != g) else {
            return;
        };
        let mut stack = Vec::new();
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if !matches!(self.d_nodes[d].kind.0, 15 | 24) {
                continue;
            }
            let dependent = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            if self.my_set(child) == self.my_set(dependent) {
                self.split_set_control_point(h);
                stack.push(h);
            }
        }
        while let Some(h) = stack.pop() {
            self.move_bond_to_g_node(h, child);
        }
    }

    /// `true` if the member `m` has an active bond to the outside of the set for `split_off_two_point` (0x965a60,
    /// decompiled lines 133 thru 155 and 241 thru 263): a bond whose d node has no bit 1 of +296 and is not a non-rigid
    /// bond, and with `angles` not an angle (slot 204, `angle(false)`). O(b).
    fn two_point_outside_bond(&self, m: Id<GNode>, angles: bool) -> bool {
        self.active_bonds(m).into_iter().any(|h| {
            let d = self.bonds[h].d_node;
            self.d_nodes[d].flags & D_BETWEEN_FIXED == 0
                && !self.non_rigid_bond(d)
                && !(angles && self.slot_204_angle(d))
        })
    }

    /// The split of the member `m` into a part of `split_off_two_point`: the child goes to the head of `children`, and
    /// `m` to the head of `outside` (slot 20). Then [`Self::unfreeze_split_member`]. The result is the child. O(1).
    fn split_two_point_member(
        &mut self,
        p: Id<Partition>,
        set: Id<GNode>,
        m: Id<GNode>,
        children: Id<NodeList<GNode>>,
        outside: Id<NodeList<GNode>>,
    ) -> Id<GNode> {
        let c = self.make_member_split_child(p, m, children);
        self.move_to_head_of(m, outside);
        self.unfreeze_split_member(set, m, c);
        c
    }

    /// The step of a member `m` that can be the second part (decompiled `LABEL_16` after the test of the first part,
    /// and the second walk). O(1).
    ///
    /// A second part: `m` splits into it if it is splitting equivalent to its parent and the parent is split. Else a
    /// line with `angles` becomes the second part with no child, and each other member splits into a new second part.
    fn two_point_second_part(
        &mut self,
        p: Id<Partition>,
        set: Id<GNode>,
        m: Id<GNode>,
        angles: bool,
        lists: SplitLists,
        second: &mut Part,
    ) {
        if let Some(parent) = second.parent.filter(|_| second.node.is_some()) {
            if self.splitting_equivalent(m, parent) && second.split {
                self.split_two_point_member(p, set, m, lists.children, lists.outside2);
            }
        } else if angles && self.geometry(m).kind == GeometryKind::LINE {
            *second = Part {
                parent: Some(m),
                node: Some(m),
                split: false,
            };
        } else {
            let c = self.split_two_point_member(p, set, m, lists.children, lists.outside2);
            *second = Part {
                parent: Some(m),
                node: Some(c),
                split: true,
            };
        }
    }

    /// `split_off_two_point(set, angles, R, U, D)` (0x965a60) of the rigid set `set` for the code 18 (`angles` is
    /// `false`) or 19. The result is `true`. O(m · b) in the members and their bonds.
    ///
    /// 1. The first walk of the members, from the head (the next member and the head are read before each step): a
    ///    member with an outside bond ([`Self::two_point_outside_bond`]) or a fixed member (+140 is 0) is a part. With
    ///    no first part, a line with `angles` becomes the first part with no child, and each other member splits into
    ///    the first part (the list "g_to_outside1"). A member that is splitting equivalent to the parent of the first
    ///    part splits into it, if that parent is split. Else the member goes to the second part
    ///    ([`Self::two_point_second_part`], the list "g_to_outside2").
    /// 2. With no second part, a second walk: each member that is not fixed, with an outside bond with no angle test,
    ///    and that is not splitting equivalent to the parent of the first part, goes to the second part.
    /// 3. The type of the two renormalised d nodes, and their ends A and B (the heads of the lists of a split part,
    ///    else the parents): two lines give 0 (parallel), 5 (perpendicular), or 1. Two split parts with `angles` give
    ///    `DIRECTED_DISTANCE`. Else a part with no child goes into its list for a time (slot 20), and
    ///    [`Self::find_non_equivalent_between_fixed`] gives the type 6 or 7 and new ends, or the type 0.
    /// 4. [`Self::replace_between_fixed_bonds_2pt`]. R1 joins A and B, R2 joins their children (or A and B with no
    ///    child), and slot 253 of R2 (`add_implied_parallel(D, true, null, true, NOT_SPECIFIED, false)`). The ring of
    ///    `add_two_point` (0x40e510): R2 takes the partner of R1, and R1 takes R2.
    /// 5. The children go into the member list. [`Self::add_equivalence_bonds_between_parents`] of the two lists, and
    ///    the two lists go to U. `update_contains_fixed` and slot 92. A split parent gets
    ///    [`Self::update_conic_and_spline_control_points`].
    /// 6. A [`TwoPointMarker`] with R2, the two parts, and the set goes to the head of R, and the set goes to U.
    ///
    /// # Panics
    ///
    /// For the option 10170 with a rigid set and a type that is not `DIRECTED_DISTANCE` (`find_rigid_path` and
    /// `DCM2_constraint_implied`), and where the called functions panic.
    pub(crate) fn set_split_off_two_point(
        &mut self,
        p: Id<Partition>,
        set: Id<GNode>,
        angles: bool,
        unknown: Id<NodeList<GNode>>,
    ) -> bool {
        let dimensions = self.partitions[p].system_dimensions;
        let members = self.set_members_list(set);
        let lists = self.new_split_lists(p);
        let (mut first, mut second) = (Part::default(), Part::default());
        let mut next = self.g_lists[members]
            .head()
            .expect("a set with the code 18 or 19 has members");
        loop {
            let m = next;
            next = self.ring_next(m);
            let head = self.g_lists[members].head();
            if self.two_point_outside_bond(m, angles) || self.g_nodes[m].fixed == FixedState::FIXED {
                if first.node.is_none() {
                    if angles && self.geometry(m).kind == GeometryKind::LINE {
                        first = Part {
                            parent: Some(m),
                            node: Some(m),
                            split: false,
                        };
                    } else {
                        let c = self.split_two_point_member(p, set, m, lists.children, lists.outside1);
                        first = Part {
                            parent: Some(m),
                            node: Some(c),
                            split: true,
                        };
                    }
                } else if self.splitting_equivalent(m, first.parent.expect("the first part has its parent")) {
                    if first.split {
                        self.split_two_point_member(p, set, m, lists.children, lists.outside1);
                    }
                } else {
                    self.two_point_second_part(p, set, m, angles, lists, &mut second);
                }
            }
            if head == Some(next) {
                break;
            }
        }
        if second.node.is_none() {
            self.two_point_second_walk(p, set, angles, lists, first, &mut second);
        }
        let first_parent = first.parent.expect("a set with the code 18 or 19 has a first part");
        let second_parent = second.parent.expect("a set with the code 18 or 19 has a second part");
        let (kind, a, b) = self.two_point_ends(lists, first, second, angles);
        self.replace_between_fixed_bonds_2pt(set, lists, first.split, second.split);
        let a_child = if first.split {
            self.split_child(a).expect("a split parent has its child")
        } else {
            a
        };
        let b_child = if second.split {
            self.split_child(b).expect("a split parent has its child")
        } else {
            b
        };
        let r1 = self.add_renormalised_bond(a, b, dimensions, kind);
        let r2 = self.add_renormalised_bond(a_child, b_child, dimensions, kind);
        self.add_implied_parallel_slot(r2, dimensions, true, true, false);
        let ring = self.split_nodes.renormalised[&r1].partner;
        if let Some(r) = self.split_nodes.renormalised.get_mut(&r2) {
            r.partner = ring;
        }
        if let Some(r) = self.split_nodes.renormalised.get_mut(&r1) {
            r.partner = r2;
        }
        self.move_list_to(lists.children, members);
        self.add_equivalence_bonds_between_parents(lists.outside1, dimensions);
        self.add_equivalence_bonds_between_parents(lists.outside2, dimensions);
        self.move_list_to(lists.outside1, unknown);
        self.move_list_to(lists.outside2, unknown);
        self.set_initialise_after_constraints(set);
        if first.split {
            self.update_conic_and_spline_control_points(first_parent);
        }
        if second.split {
            self.update_conic_and_spline_control_points(second_parent);
        }
        self.new_two_point_marker(
            p,
            TwoPointMarker {
                split: r2,
                a: first.node.expect("the first part has its node"),
                b: second.node.expect("the second part has its node"),
                split_a: first.split,
                split_b: second.split,
                kind: i32::from(angles),
                set: Some(set),
            },
        );
        self.move_to_unknown_list(p, set, unknown);
        self.release_split_lists(lists);
        if self.globals.options.flag(SOLVE_ALL_OVER_RIGID) && self.geometry(set).kind.0 == RIGID_SET {
            self.two_point_implied_tail(r1, r2);
        }
        true
    }

    /// The tail of `split_off_two_point` (0x965a60, decompiled lines 556 thru 600) with the option 10170
    /// (`solve_over_rigid_sets_not_as_pre_v48`) for a rigid set. O(n² · b) for the search of
    /// [`Self::constraint_implied`].
    ///
    /// D is R2 if R1 is inside the set (slot 263, `within_set`), else R1. D of the type `DIRECTED_DISTANCE` gives no
    /// change. Let A and B be the g nodes of the two bonds of D. If A and B are concentric geometries
    /// (`a_concentric_geometry`) and `find_rigid_path(A, B)` gives `true`, or if [`Self::constraint_implied`] of D
    /// gives `true`, R1 and R2 get the status 14 (slot 58, `prune`), and the constraints of the partition (+2452) lose
    /// the rows of R1.
    ///
    /// # Panics
    ///
    /// Where [`Self::find_rigid_path`] and [`Self::constraint_implied`] panic.
    fn two_point_implied_tail(&mut self, r1: Id<DNode>, r2: Id<DNode>) {
        let d = if self.within_set(r1) { r2 } else { r1 };
        if self.d_nodes[d].kind.0 == DIRECTED_DISTANCE {
            return;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let (a, b) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let concentric = |s: &Self, g: Id<GNode>| super::effectively_fixed::a_concentric_geometry(s.geometry(g).kind);
        let rigid = concentric(self, a) && concentric(self, b) && self.find_rigid_path(a, b);
        if !rigid && !self.constraint_implied(d) {
            return;
        }
        self.prune_d_node(r1, NodeStatus::Pruned);
        self.prune_d_node(r2, NodeStatus::Pruned);
        let p = self.partition_of(a);
        let rows = self.d_nodes[r1].rows;
        self.partitions[p].balance_counts[1] -= rows;
    }

    /// The static `find_rigid_path(a, b)` (0x9657a0) of `split_off_two_point`: `true` if a rigid path connects the two
    /// concentric geometries `a` and `b`. O(s₁·s₂) in the symmetry bonds, each with [`Self::split_rigidly_connected`].
    ///
    /// 1. l = |p − q| (`D3U_vec2::length`), with p and q the positions of `a` and `b` (slot 169, `value(true)`, in
    ///    this order). The result is `true` if [`Self::split_rigidly_connected`] of `a`, `b`, and l gives `true`.
    /// 2. Else the active SYMMETRY bonds of `b`, then of `a` (`store_all_active(40)`, read from the top), if `b` has
    ///    one. For each bond h of `a` whose d node has an active angle and an active centre component (slots 303 and
    ///    304), with x the star partner of h and A the axis (slot 287, `symmetry_axis`): each such bond k of `b` whose
    ///    axis has the identity class (+144) of A and more than 0 gives y, the star partner of k. The result is `true`
    ///    if `rigidly_connected(x, y, l)` gives `true`.
    ///
    /// # Panics
    ///
    /// For a SYMMETRY d node with no axis or no star partner.
    fn find_rigid_path(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let view = self.bond_globals().view;
        let p = self.bond_geometry(a).value(&view);
        let q = self.bond_geometry(b).value(&view);
        let distance = (p - q).length();
        if self.split_rigidly_connected(a, b, distance) {
            return true;
        }
        let second = self.active_stack(b, ConstraintKind::SYMMETRY);
        if second.is_empty() {
            return false;
        }
        let first = self.active_stack(a, ConstraintKind::SYMMETRY);
        let active = |h: Id<Bond>| {
            let d = self.bonds[h].d_node;
            self.active_angle_component(d) && self.active_centre_component(d)
        };
        let axis_class = |h: Id<Bond>| {
            let axis = self
                .symmetry_axis(self.bonds[h].d_node)
                .expect("slot 287 of a SYMMETRY d node gives the axis of its star");
            self.g_nodes[axis].identity_class
        };
        for &h in first.iter().filter(|&&h| active(h)) {
            let x = self.star_partner(h);
            let class = axis_class(h);
            for &k in second.iter().filter(|&&k| active(k)) {
                let other = axis_class(k);
                if other > 0 && other == class && self.split_rigidly_connected(x, self.star_partner(k), distance) {
                    return true;
                }
            }
        }
        false
    }

    /// The static `rigidly_connected(a, b, l)` (0x965400): `true` if a fixed node or a member of a rigid set that is
    /// concentric to `a` has the distance l (to the linear resolution) to a node concentric to (or identical with)
    /// `b` that is fixed with it or in the same set. O(n₁·n₂) in the two stacks.
    ///
    /// 1. A node of the two that is dragged directly (`being_dragged_directly(false)`) gives `false`.
    /// 2. S₁ is [`Self::split_stack_concentric`] of `a`, read from the top. A node x of S₁ that is dragged directly
    ///    stops the walk with `false`. A node x that is fixed and not dragged (`fixed_not_dragged`), or a member of a
    ///    rigid set (the type 10), reads S₂: [`Self::split_stack_concentric`] of `b` for a concentric geometry, else
    ///    the identicals of `b` (`stack_identicals`), made once and read from the top.
    /// 3. A node y of S₂ that is dragged directly gives `false`. If x and y are fixed and not dragged, or x is in a
    ///    set that is the set of y, the result is |l − |x − y|| ≤ L (`comisd` with `setbe`, thus a NaN gives `true`),
    ///    with the positions of y and then x (slot 169), and L the linear resolution (manager globals +88).
    fn split_rigidly_connected(&self, a: Id<GNode>, b: Id<GNode>, distance: f64) -> bool {
        if self.being_dragged_directly(a, false) || self.being_dragged_directly(b, false) {
            return false;
        }
        let mut first = Vec::new();
        self.split_stack_concentric(a, &mut HashSet::new(), &mut first);
        let mut second: Option<Vec<Id<GNode>>> = None;
        for &x in first.iter().rev() {
            if self.being_dragged_directly(x, false) {
                return false;
            }
            let set = self.my_set(x);
            let rigid_set = set.is_some_and(|s| self.geometry(s).kind.0 == RIGID_SET);
            if !self.fixed_not_dragged(x) && !rigid_set {
                continue;
            }
            let list = second.get_or_insert_with(|| {
                if super::effectively_fixed::a_concentric_geometry(self.geometry(b).kind) {
                    let mut out = Vec::new();
                    self.split_stack_concentric(b, &mut HashSet::new(), &mut out);
                    out
                } else {
                    self.stack_identicals(b)
                }
            });
            for &y in list.iter().rev() {
                if self.being_dragged_directly(y, false) {
                    return false;
                }
                let fixed = self.fixed_not_dragged(x) && self.fixed_not_dragged(y);
                if fixed || (set.is_some() && self.my_set(y) == set) {
                    let view = self.bond_globals().view;
                    let q = self.bond_geometry(y).value(&view);
                    let p = self.bond_geometry(x).value(&view);
                    let gap = (distance - (p - q).length()).abs();
                    return crate::branch::jbe(gap, self.globals.resolutions.linear);
                }
            }
        }
        false
    }

    /// The static `stack_concentric(g, stack, flag)` (0x965260) of `split_off_two_point`: a node with no flag gets it,
    /// then each bond of its bond list (+168, also the passive bonds) whose d node has bit 1 of the property bits
    /// (+284) walks to the other node, and then the node goes onto the stack. Thus `g` is at the top. O(n + b) in
    /// the nodes and the bonds of the walk.
    fn split_stack_concentric(&self, g: Id<GNode>, flagged: &mut HashSet<Id<GNode>>, out: &mut Vec<Id<GNode>>) {
        if !flagged.insert(g) {
            return;
        }
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if self.d_nodes[self.bonds[h].d_node].properties & 2 != 0 {
                self.split_stack_concentric(self.other_node(h), flagged, out);
            }
        }
        out.push(g);
    }

    /// The second walk of the members of `split_off_two_point` (decompiled lines 274 thru 352) with no second part.
    /// O(m · b).
    ///
    /// The walk goes from the head of the member list (the next member and the head are read before each step). A
    /// member with an active bond that is not fixed (+140 is not 0) takes its first active bond whose d node has no
    /// bit 1 of +296 and is not a non-rigid bond. With such a bond, a member that is not splitting equivalent to the
    /// parent of the first part goes to [`Self::two_point_second_part`].
    fn two_point_second_walk(
        &mut self,
        p: Id<Partition>,
        set: Id<GNode>,
        angles: bool,
        lists: SplitLists,
        first: Part,
        second: &mut Part,
    ) {
        let members = self.set_members_list(set);
        let Some(mut next) = self.g_lists[members].head() else {
            return;
        };
        let first_parent = first.parent.expect("a set with the code 18 or 19 has a first part");
        loop {
            let m = next;
            next = self.ring_next(m);
            let head = self.g_lists[members].head();
            let bond = self.g_nodes[m].fixed != FixedState::FIXED
                && self.active_bonds(m).into_iter().any(|h| {
                    let d = self.bonds[h].d_node;
                    self.d_nodes[d].flags & D_BETWEEN_FIXED == 0 && !self.non_rigid_bond(d)
                });
            if bond && !self.splitting_equivalent(m, first_parent) {
                self.two_point_second_part(p, set, m, angles, lists, second);
            }
            if head == Some(next) {
                break;
            }
        }
    }

    /// Step 3 of [`Self::set_split_off_two_point`] (decompiled `LABEL_43` thru `LABEL_47`): the type of the two
    /// renormalised d nodes and their ends A (v77) and B (v78). O(n · b) for the search of
    /// [`Self::find_non_equivalent_between_fixed`].
    ///
    /// A is the head of "g_to_outside1" for a split first part, else its parent. B is the same for the second part.
    /// Two split parts with `angles` give `DIRECTED_DISTANCE`. Else, two lines (A and B, but the parent of the second
    /// part for a second part with no child after a split first part) give 0 if they are parallel, 5 if they are
    /// perpendicular, else 1. Else a part with no child goes to the head of its list (slot 20) for the search of
    /// `find_non_equivalent_between_fixed`, which gives the type and new ends A and B, or the type 0. Then the part
    /// with no child goes back to the head of its last list.
    fn two_point_ends(
        &mut self,
        lists: SplitLists,
        first: Part,
        second: Part,
        angles: bool,
    ) -> (i32, Id<GNode>, Id<GNode>) {
        let first_parent = first.parent.expect("a set with the code 18 or 19 has a first part");
        let second_parent = second.parent.expect("a set with the code 18 or 19 has a second part");
        let a = if first.split {
            self.g_lists[lists.outside1]
                .head()
                .expect("a split part is in its list")
        } else {
            first_parent
        };
        let b = if second.split {
            self.g_lists[lists.outside2]
                .head()
                .expect("a split part is in its list")
        } else {
            second_parent
        };
        if first.split && second.split && angles {
            return (DIRECTED_DISTANCE, a, b);
        }
        let line = |s: &Self, g: Id<GNode>| s.geometry(g).kind == GeometryKind::LINE;
        if line(self, a) && line(self, b) {
            let kind = if self.g_parallel(a, b) {
                0
            } else if self.g_perpendicular(a, b) {
                5
            } else {
                1
            };
            return (kind, a, b);
        }
        let (first_list, second_list) = (self.list_of(first_parent), self.list_of(second_parent));
        if !first.split {
            self.move_to_head_of(first_parent, lists.outside1);
        }
        if !second.split {
            self.move_to_head_of(second_parent, lists.outside2);
        }
        let (kind, a, b) = self
            .find_non_equivalent_between_fixed(lists.outside1, lists.outside2)
            .unwrap_or((0, a, b));
        if !first.split {
            let list = first_list.expect("a part with no child is in a list");
            self.move_to_head_of(first_parent, list);
        }
        if !second.split {
            let list = second_list.expect("a part with no child is in a list");
            self.move_to_head_of(second_parent, list);
        }
        (kind, a, b)
    }

    /// `DCM2_g_node::set_flag_on_identicals(flag, null, from, false)` (0x5efc50) of `g`: `g` gets the flag (it goes
    /// onto `flagged`), then each active bond of `g` from the head, other than `from`, whose d node is an identity (the
    /// bit 0 of +296) continues the walk at its other end with no flag, with the other bond as `from`. O(n · b).
    fn flag_on_identicals(&self, g: Id<GNode>, flagged: &mut Vec<Id<GNode>>, from: Option<Id<Bond>>) {
        if flagged.contains(&g) {
            return;
        }
        flagged.push(g);
        for h in self.active_bonds(g) {
            if Some(h) == from || self.d_nodes[self.bonds[h].d_node].flags & 1 == 0 {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let partner = self.bonds[pair].g_node;
            if !flagged.contains(&partner) {
                self.flag_on_identicals(partner, flagged, Some(pair));
            }
        }
    }

    /// `find_non_equivalent_between_fixed(L1, L2, &kind, &a, &b, gd)` (0x961fa0). The result is the type and the two
    /// ends, or `None`. O(n · b) in the nodes and their bonds.
    ///
    /// The nodes of L1 and their identicals get the flag F1 ([`Self::flag_on_identicals`]), and the nodes of L2 the
    /// flag F2. The walk reads the nodes of F1 from the top of its stack (`DCM2_auto_reset_flag::examine`). The first
    /// node x with a bond (all bonds from the head) whose d node has the bit 1 of +296, the type 6 or 7, and an other
    /// end y with F2 decides: the ends are the first node of L1 with the identity class (+144, more than 0) of x and
    /// the first node of L2 with the class of y. The result is `None` if one is missing.
    fn find_non_equivalent_between_fixed(
        &self,
        l1: Id<NodeList<GNode>>,
        l2: Id<NodeList<GNode>>,
    ) -> Option<(i32, Id<GNode>, Id<GNode>)> {
        let (first, second) = (
            nodes_of(&self.g_nodes, &self.g_lists, l1),
            nodes_of(&self.g_nodes, &self.g_lists, l2),
        );
        let (mut f1, mut f2) = (Vec::new(), Vec::new());
        for &g in &first {
            self.flag_on_identicals(g, &mut f1, None);
        }
        for &g in &second {
            self.flag_on_identicals(g, &mut f2, None);
        }
        for &x in f1.iter().rev() {
            let found = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[x].bonds)
                .into_iter()
                .find(|&h| {
                    let node = &self.d_nodes[self.bonds[h].d_node];
                    node.flags & D_BETWEEN_FIXED != 0
                        && matches!(node.kind.0, 6 | 7)
                        && f2.contains(&self.other_node(h))
                });
            let Some(h) = found else {
                continue;
            };
            let kind = self.d_nodes[self.bonds[h].d_node].kind.0;
            let class_of = |g: Id<GNode>| self.g_nodes[g].identity_class;
            let (cx, cy) = (class_of(self.bonds[h].g_node), class_of(self.other_node(h)));
            let b = second.iter().copied().find(|&n| class_of(n) > 0 && class_of(n) == cy);
            let a = first.iter().copied().find(|&n| class_of(n) > 0 && class_of(n) == cx);
            return a.zip(b).map(|(a, b)| (kind, a, b));
        }
        None
    }

    /// `replace_between_fixed_bonds_2pt(set, L1, s1, L2, s2, gd)` (0x95de40) for the parents L1 of the first part
    /// (split if `s1`) and L2 of the second part. O(n · b) in the parents and their bonds.
    ///
    /// 1. [`Self::activate_non_equivalents_between_fixed`] of L1, then of L2. Then each bond of each node of L1 whose d
    ///    node has the bit 1 of +296, the type 6 or 7, and an other end in L2 makes its d node active and goes onto
    ///    the stack.
    /// 2. The walk of the nodes of L1 ([`Self::replace_between_fixed_first`]), then of L2
    ///    ([`Self::replace_between_fixed_second`]).
    /// 3. The d nodes of the stack become passive, from the top.
    fn replace_between_fixed_bonds_2pt(&mut self, set: Id<GNode>, lists: SplitLists, s1: bool, s2: bool) {
        let (l1, l2) = (lists.outside1, lists.outside2);
        let mut stack = Vec::new();
        self.activate_non_equivalents_between_fixed(l1, &mut stack);
        self.activate_non_equivalents_between_fixed(l2, &mut stack);
        let second = nodes_of(&self.g_nodes, &self.g_lists, l2);
        for g in nodes_of(&self.g_nodes, &self.g_lists, l1) {
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                let d = self.bonds[h].d_node;
                if self.d_nodes[d].flags & D_BETWEEN_FIXED != 0
                    && matches!(self.d_nodes[d].kind.0, 6 | 7)
                    && second.contains(&self.other_node(h))
                {
                    self.make_active_internal(d);
                    stack.push(d);
                }
            }
        }
        let members = self.set_members_list(set);
        for g in nodes_of(&self.g_nodes, &self.g_lists, l1) {
            self.replace_between_fixed_first(g, l1, l2, members, s1, s2);
        }
        for g in nodes_of(&self.g_nodes, &self.g_lists, l2) {
            self.replace_between_fixed_second(g, l2, members, s2);
        }
        self.passify_between_fixed_stack(stack);
    }

    /// The walk of the node `g` of L1 in [`Self::replace_between_fixed_bonds_2pt`] (decompiled lines 125 thru 206).
    /// O(b) in the bonds of `g`.
    ///
    /// The walk reads the bonds from the head, with a count i against the active count n (+16). A bond whose d node
    /// has no bit 1 of +296, or whose two ends are fixed, adds 1 to i. Else, with the other end y:
    ///
    /// - y in L1: with `s1`, the bond moves to the child of `g` and the other bond to the child of y, and n is read
    ///   again. Else i increases.
    /// - y in L2: with `s1`, the bond moves to the child of `g`. With `s2`, the other bond moves to the child of y.
    ///   Then n is read again, and i does not change.
    /// - y in the member list: with `s1`, the bond moves to the child of `g`, and n is read again. Else i increases.
    /// - Each other y: i increases, and with `s1` n is read again.
    ///
    /// The walk stops when i is n or more.
    fn replace_between_fixed_first(
        &mut self,
        g: Id<GNode>,
        l1: Id<NodeList<GNode>>,
        l2: Id<NodeList<GNode>>,
        members: Id<NodeList<GNode>>,
        s1: bool,
        s2: bool,
    ) {
        let active = |s: &Self| s.g_nodes[g].bond_counts.0[0];
        let mut n = active(self);
        let Some(mut h) = self.bond_lists[self.g_nodes[g].bonds].head().filter(|_| n > 0) else {
            return;
        };
        let mut i = 0;
        loop {
            let next = self.bond_ring_next(h);
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].flags & D_BETWEEN_FIXED == 0 || !self.an_end_not_fixed(d) {
                i += 1;
            } else {
                let partner = self.other_node(h);
                let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
                let partner_list = self.list_of(partner);
                let child = |s: &Self, x: Id<GNode>| s.split_child(x).expect("a split parent has its child");
                if partner_list == Some(l1) {
                    if s1 {
                        let c = child(self, g);
                        self.move_bond_to_g_node(h, c);
                        let pc = child(self, partner);
                        self.move_bond_to_g_node(pair, pc);
                        n = active(self);
                    } else {
                        i += 1;
                    }
                } else if partner_list == Some(l2) {
                    if s1 {
                        let c = child(self, g);
                        self.move_bond_to_g_node(h, c);
                    }
                    if s2 {
                        let pc = child(self, partner);
                        self.move_bond_to_g_node(pair, pc);
                    }
                    n = active(self);
                } else if !s1 {
                    i += 1;
                } else if partner_list == Some(members) {
                    let c = child(self, g);
                    self.move_bond_to_g_node(h, c);
                    n = active(self);
                } else {
                    i += 1;
                    n = active(self);
                }
            }
            h = next;
            if i >= n {
                break;
            }
        }
    }

    /// The walk of the node `g` of L2 in [`Self::replace_between_fixed_bonds_2pt`] (decompiled lines 208 thru 274).
    /// O(b) in the bonds of `g`.
    ///
    /// The walk reads the bonds from the head, with a count i against the active count n (+16). A bond whose d node
    /// has no bit 1 of +296 adds 1 to i. Else, with the other end y and `s2`: y in L2 moves the bond to the child of
    /// `g` and the other bond to the child of y, and a y in the member list moves the bond to the child of `g`. Then n
    /// is read again. Each other bond adds 1 to i (and with `s2`, n is read again). The walk stops when i is n or
    /// more.
    fn replace_between_fixed_second(
        &mut self,
        g: Id<GNode>,
        l2: Id<NodeList<GNode>>,
        members: Id<NodeList<GNode>>,
        s2: bool,
    ) {
        let active = |s: &Self| s.g_nodes[g].bond_counts.0[0];
        let mut n = active(self);
        let Some(mut h) = self.bond_lists[self.g_nodes[g].bonds].head().filter(|_| n > 0) else {
            return;
        };
        let mut i = 0;
        loop {
            let next = self.bond_ring_next(h);
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].flags & D_BETWEEN_FIXED == 0 {
                i += 1;
            } else {
                let partner = self.other_node(h);
                let partner_list = self.list_of(partner);
                if s2 && partner_list == Some(l2) {
                    let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
                    let c = self.split_child(g).expect("a split parent has its child");
                    self.move_bond_to_g_node(h, c);
                    let pc = self.split_child(partner).expect("a split parent has its child");
                    self.move_bond_to_g_node(pair, pc);
                    n = active(self);
                } else if s2 && partner_list == Some(members) {
                    let c = self.split_child(g).expect("a split parent has its child");
                    self.move_bond_to_g_node(h, c);
                    n = active(self);
                } else {
                    i += 1;
                    if s2 && partner_list != Some(l2) {
                        n = active(self);
                    }
                }
            }
            h = next;
            if i >= n {
                break;
            }
        }
    }
}
