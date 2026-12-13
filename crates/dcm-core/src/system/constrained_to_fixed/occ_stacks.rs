//! The third loop of `DCM2_prune_rigid_dimensions(unknown_list, dimension_list, a3, globals, data)` (0x4fad80,
//! decompiled lines 470 thru 636, called at the line 2058 of `prune_overconstrained` without the byte +19), with the
//! object `DCM2_occ_to_fixed_stacks` (destructor 0x4e3080) and the analysis of one node
//! (`DCM2_constrained_to_fixed(stacks, g, second)`, the constructor 0x4daa20).
//!
//! The occ stacks live for the whole loop. They hold three stacks and one flag F of the flag controller of the global
//! data (+140):
//!
//! - The g stack (+2112): each g node of `set_int(g, n)` (0x4e3180). A g node that gets its integer with all its
//!   components fixed (`all_components_fixed`) also gets F, and for a point (a line), each active COINCIDENT
//!   (`store_all_active(6)`, from the top) to a geometry that is not a point (not a line) with all its components fixed
//!   gets F on its d node.
//! - The v stack (+3168): each v node whose integer an analysis with the stacks writes (`set_int(v, n)`, 0x4e35e0, and
//!   the inline copies in `mark_single_bond_used` and the other mark functions).
//! - The flagged stack (+1056): the nodes with F. The destructor removes F from each.
//!
//! Each analysis with the stacks writes the integer +48 of a g node through `set_int` ([`System::ctf_set_int`]), and
//! pushes each v node whose integer it writes ([`System::ctf_push_v`]). The loop reads F: a line or a circle with F
//! gets no analysis, and a point skips its COINCIDENT d nodes with F. After each analysis, `reset_geometries`
//! (0x4e36d0) of the stacks pops the g stack (the integer becomes 0, and the geometry goes back to its position) and
//! writes 0 into the integer of each node of the v stack.
//!
//! Measured with `gdb` in the recorded `matrix` seed 4137 (task C.1qg): the line branch runs 98 times. Between each
//! constructor and `reset_geometries` of the stacks, the destructor of the analysis calls `reset_help_points(false,
//! false)` (0x37fe20) on the marked d nodes of the dimension list: 194 times, on the ANGLE 38 and the d nodes 45
//! and 47.

use std::collections::HashSet;

use d3u::geom::Vec2;

use super::equivalences::EQUIVALENCES;
use super::{Ctf, comp};
use crate::construct::circle_centre::then_offset_1;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::status::NodeStatus;
use crate::model::transform::Transform2d;
use crate::system::nodes::{DNode, FixedState, GNode, VNode};
use crate::system::{Partition, System};
use dcm_frustum::app::Application;

/// The type bits of the set nodes (`0x4000380`): the scalable sets and the sets
const SET_TYPE_BITS: u32 = 0x400_0380;

/// The type bits of the nodes that are not geometry (`0xA703800`): `reset_geometries` of the stacks does not reset
/// their transforms
const NOT_GEOMETRY_BITS: u32 = 0xA70_3800;

/// The state of `DCM2_occ_to_fixed_stacks` that the port reads: the g stack, the v stack, and the flag F (the nodes of
/// the flagged stack). A stack of the original is a `Vec` with its top at the end.
#[derive(Debug, Default)]
pub(crate) struct OccStacks {
    /// The g nodes of `set_int` (+2112, the count +2128)
    g_stack: Vec<Id<GNode>>,
    /// The v nodes with an integer (+3168, the count +3184)
    v_stack: Vec<VNode>,
    /// The g nodes with the flag F
    flag_g: HashSet<Id<GNode>>,
    /// The d nodes with the flag F
    flag_d: HashSet<Id<DNode>>,
}

impl<F: Application> System<F> {
    /// The third loop of `DCM2_prune_rigid_dimensions` (0x4fad80) on the unknown list of `p`, with the occ stacks.
    /// O(n · A) for n nodes and the cost A of one analysis.
    ///
    /// The rule returns at once if the manager globals byte +235 (`preprocess_rigid_dimensions`) is clear, or if a3
    /// (the global data +128, the count of the rigid d nodes of `pre_process_constraints`,
    /// [`Partition::rigid_dimensions`]) is 0. A rigid RADIUS does not count. The loop walks the
    /// unknown list from the head. A node with a rigid d node (+232 bit 0) on one of its first (active count) bonds, or
    /// with a rigid r node on one of its first radius bonds ([`Self::rigid_bond_or_radius`]), goes on:
    ///
    /// - A line or a circle (the types 1, 2, and 12) with no flag F: `reserve_ints`, the analysis of the node
    ///   (constructor 0x4daa20 with no second node, [`Self::ctf_construct_node`]), `prune_redundant_constraints(null)`,
    ///   the destructor, and `reset_geometries` of the stacks ([`Self::occ_reset_geometries`]).
    /// - A point (the type 0): [`Self::occ_point_case`]. For each active COINCIDENT with no flag F to a line L, the rule
    ///   moves L through the point, calls `prune(14)` of the COINCIDENT, the analysis of the point and L, `unprune`, and
    ///   `reset_geometries`. The prune and the unprune move the two bonds of the COINCIDENT to the heads of their
    ///   lists, thus this branch always changes the graph.
    ///
    /// The first loop (`recurse_angle_loops` of the rigid ANGLE d nodes of lines, and `prune(14)` of the d node of
    /// `find_path_between`) and the second loop (a3 more than 2: `prune(14)` of a rigid DISTANCE of a line triangle)
    /// have no port. The measure of task C.1gk saw no change in these loops.
    ///
    /// Measured with `gdb` in the `matrix` seed 1763: the point 2 with a rigid ARC_LENGTH gives `prune_without_t_nodes`
    /// and `unprune` to its COINCIDENT to the line 9. Then the COINCIDENT is the first bond of the line 9.
    ///
    /// Measured with `gdb` in the `matrix` seeds 4137 and 2098 (task C.1qc), which differed by a few ULP in a
    /// transform: the line branch runs (98 and 38 times) with a line that has a rigid ANGLE (4137: the line 22, ANGLE
    /// 38; 2098: the line 15, ANGLE 32). The analysis turns the line with `make_angled` (0x4d4d50, `DCM2_t_l_l_a`: s =
    /// −5.0e-16 and a translation of −2.95e-15), and `reset_geometries` of the stacks puts it back with the same bits.
    ///
    /// Measured with `gdb` in the recorded `matrix` seed 4137 (task C.1qg): at the entry of each constructor with the
    /// stacks the slot 0 of the line 22 is the identity, and the analysis prunes nothing (no
    /// `DCM2_constrained_to_fixed::prune`, 0x4d8be0). The analysis turns the line 22 with `make_angled` (0x4d4d50,
    /// `DCM2_t_l_l_a`), and the stacks put it back. The destructor calls `reset_help_points(false, false)` 194 times:
    /// 46 times on the ANGLE 38, 52 times on the d node 45, and 96 times on the d node 47. Before the port of this
    /// loop, the port made none of these resets, and the base point of the line 22 differed by a few ULP after the
    /// next compute.
    ///
    /// Open (task C.1qk): the `matrix` seed 2098 differs later now, at the index 3260. The original runs the line
    /// branch 38 times (the lines 3 and 15, `gdb` at 0x4daa20), each with a reset of the help points of the d node 32.
    /// Then the callbacks `transform` of the parallel lines 1 and 2 in one compute have s = 0x3fb2bfb9111b1c38 and
    /// 0x3fb2bfb9111b1c34 in the original (4 ULP apart), and 0x3fb2bfb9111b1c38 for the two in the port. The
    /// earlier transforms of the two lines have the same bits on the two sides.
    ///
    /// # Panics
    ///
    /// For the panics of the analysis and of the prunes.
    pub(crate) fn prune_rigid_dimensions_third_loop(&mut self, p: Id<Partition>) {
        if !self.globals.backdoor.preprocess_rigid_dimensions || self.partitions[p].rigid_dimensions == 0 {
            return;
        }
        self.ctf_occ = Some(OccStacks::default());
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if !self.rigid_bond_or_radius(g) {
                continue;
            }
            let kind = self.geometry(g).kind;
            if matches!(
                kind,
                GeometryKind::LINE | GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE
            ) {
                if self.occ_flagged(g) {
                    continue;
                }
                let ctf = self.ctf_construct_node(p, g, None);
                self.ctf_prune_redundant_constraints(&ctf, &HashSet::new());
                self.ctf_destruct(&ctf);
                self.occ_reset_geometries();
            } else if kind == GeometryKind::POINT {
                assert!(
                    !self.occ_point_has_line(g),
                    "the point branch of DCM2_prune_rigid_dimensions (0x4fad80): the prune and the unprune of the \
                     COINCIDENT of a point with a rigid d node to a line come with task K.3"
                );
                self.occ_point_case(p, g);
            }
        }
        // The destructor of the stacks (0x4e3080) removes the flag F from each node of the flagged stack.
        self.ctf_occ = None;
    }

    /// The point branch of the third loop of `DCM2_prune_rigid_dimensions` (0x4fad80, decompiled lines 556 thru 627)
    /// for the point `g` of the partition `p`. O(c · A) for c COINCIDENT bonds and the cost A of one analysis.
    ///
    /// The stack S is `store_all_active(6)` of `g` (the active COINCIDENT bonds, also through the identicals). For each
    /// bond h of S, from the top, whose d node D has no flag F, and whose other node L is a line:
    ///
    /// 1. `reserve_ints`. With P the position of `g` (slot 50, `value(true)`), B the base point (slot 51) and u the
    ///    direction (slot 52 with `(true, true)`) of L, and k = (P − B) × u (`D3U_vec2::operator*`, 0xb5f1a0),
    ///    `DCM2_gm_transform(T, L)` with the translation k · (u.y, −u.x) moves L through P.
    /// 2. Slot 58 of D (`prune(14)`, [`Self::prune_d_node`]).
    /// 3. The analysis of `g` and L (the constructor 0x4daa20 with the second node L),
    ///    `prune_redundant_constraints(null)`, and the destructor.
    /// 4. Slot 203 of D (`unprune`, [`Self::unprune_d_node_any`]), then `reset_geometries` of the stacks.
    fn occ_point_case(&mut self, p: Id<Partition>, g: Id<GNode>) {
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut stack);
        for &h in stack.iter().rev() {
            let d = self.bonds[h].d_node;
            if self.ctf_occ.as_ref().is_some_and(|occ| occ.flag_d.contains(&d)) {
                continue;
            }
            let line = self.other_node(h);
            if self.geometry(line).kind != GeometryKind::LINE {
                continue;
            }
            let view = self.bond_globals().view;
            let point = self.bond_geometry(g).value(&view);
            let l = self.bond_geometry(line);
            let (base, u) = (l.line_base_point(&view), l.line_direction(&view, true, true));
            let k = (point - base).cross(u);
            let mut t = Transform2d::IDENTITY;
            t.set_translation(Vec2::new(u.y, -u.x) * k);
            self.gm_transform(line, &t);
            self.prune_d_node(d, NodeStatus::Pruned);
            let ctf = self.ctf_construct_node(p, g, Some(line));
            self.ctf_prune_redundant_constraints(&ctf, &HashSet::new());
            self.ctf_destruct(&ctf);
            self.unprune_d_node_any(d);
            self.occ_reset_geometries();
        }
    }

    /// `true` if the point `g` has an active COINCIDENT with no flag F to a line: the case of
    /// [`Self::occ_point_case`]. O(b).
    ///
    /// The point branch has a port, but it stays behind a named stop at its call site. Measured in the `matrix`
    /// profile (task C.1qk, with `DCM2_prune_rigid_radii`): with the port, the seeds 2445, 2635, 3228, 3289, and
    /// 4455 go from the stop to a difference, and none agrees. 2445 and 3228 differ at the callback
    /// `circle_allow_zero_radius` of another circle (the indexes 326 and 335), 2635 at the sequence of the
    /// `g_status` callbacks (index 518). Measured with `gdb` at the constructor 0x4daa20: in 2445 the original runs the
    /// branch 8 times (the point 12 with the line 11), its analysis prunes nothing (no `DCM2_constrained_to_fixed::
    /// prune`, 0x4d8be0), and its destructor resets the help points of the d nodes 32 and 54. In 3228 (the point 23)
    /// and 3289 (the point 21) the line of the branch is an internal line with no application pointer. In 2635 the
    /// line branch of the port makes the same analyses and the same help point resets as the original in each of 13
    /// passes, and the point branch (the point 22 with the line 27) runs 16 times in the original. The cause of the
    /// differences is not found.
    fn occ_point_has_line(&self, g: Id<GNode>) -> bool {
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut stack);
        stack.iter().any(|&h| {
            !self
                .ctf_occ
                .as_ref()
                .is_some_and(|occ| occ.flag_d.contains(&self.bonds[h].d_node))
                && self.geometry(self.other_node(h)).kind == GeometryKind::LINE
        })
    }

    /// `true` if `g` has the flag F of the occ stacks (`DCM2_occ_to_fixed_stacks::fixed`, 0x4e3850, inline in the
    /// third loop). O(1).
    fn occ_flagged(&self, g: Id<GNode>) -> bool {
        self.ctf_occ.as_ref().is_some_and(|occ| occ.flag_g.contains(&g))
    }

    /// The constructor `DCM2_constrained_to_fixed(stacks, g, second)` (0x4daa20) of the analysis of the node `g` of
    /// the partition `p`, with the occ stacks. O(b) in the bonds of the walks.
    ///
    /// The fields: the unknown list (+40) is the list of `g` (+8), the set (+56) is null, the node (+64) is `g`, and
    /// the byte +24 is 0 (no concentric set pruner). The constructor does not reset the integers of the d lists. Then:
    ///
    /// 1. A circle (the types 2 and 12): `solve_rigid_radius` ([`Self::ctf_solve_rigid_radius`]).
    /// 2. `set_int(g, 1)` (all the components), then `solve_equivalences(g)` (0x4da8f0,
    ///    [`Self::ctf_solve_equivalences_of`]).
    /// 3. With `second`: `set_int(second, 1)`, then `solve_equivalences(second)`.
    ///
    /// The d lists of the result are the dimension list and the system dimension list of `p`: the destructor reads only
    /// these two.
    fn ctf_construct_node(&mut self, p: Id<Partition>, g: Id<GNode>, second: Option<Id<GNode>>) -> Ctf {
        let partition = &self.partitions[p];
        let ctf = Ctf {
            p,
            unknown: partition.unknown,
            d_lists: [
                partition.dimensions,
                partition.system_dimensions,
                partition.dimensions,
                partition.system_dimensions,
            ],
            set: None,
            node: Some(g),
        };
        self.ctf_saved.push(Vec::new());
        if matches!(
            self.geometry(g).kind,
            GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE
        ) {
            self.ctf_solve_rigid_radius(g);
        }
        self.ctf_set_int(g, comp::ALL);
        self.ctf_solve_equivalences_of(g);
        if let Some(s) = second {
            self.ctf_set_int(s, comp::ALL);
            self.ctf_solve_equivalences_of(s);
        }
        ctf
    }

    /// `DCM2_constrained_to_fixed::solve_equivalences(g)` (0x4da8f0): `solve_equivalences_matching` of the node `g`
    /// (0x4da750, [`Self::ctf_matching_one`]) for each of the six bond types, with no stack. O(b) in the bonds of the
    /// walks.
    fn ctf_solve_equivalences_of(&mut self, g: Id<GNode>) {
        for (kind, make, component) in EQUIVALENCES {
            self.ctf_matching_one(g, kind, make, component, None);
        }
    }

    /// `DCM2_constrained_to_fixed::solve_rigid_radius()` (0x4d5460) of the circle `g` (+64). O(b) in the bonds.
    ///
    /// 1. The active radius bonds of `g` (`store_all_active_radii`, from the top): the first rigid r node (+232 bit
    ///    0, with the manager globals byte +235) gives the value V of its dimension data (`DCM2_dimension_data::value`).
    /// 2. With no such r node, and with a concentric point C (`concentric_point(g, false)`): the active DISTANCE bonds
    ///    of `g` (`store_all_active(0)`, from the top). The first rigid d node whose other node is in the identity
    ///    class of C (+144, more than 0) gives V.
    /// 3. With V: `DCM2_geometry::then_offset_1(V − r, false)` (0x5bad50) on the slot of the present state, with r the
    ///    radius of `g` (slot 54 with `true`), and `mark_single_bond_used` of the v node of V.
    fn ctf_solve_rigid_radius(&mut self, g: Id<GNode>) {
        let rigid = self.globals.backdoor.preprocess_rigid_dimensions;
        let mut found = self
            .store_all_active_radii(g)
            .into_iter()
            .rev()
            .map(|h| self.radius_bonds[h].r_node)
            .find(|&r| rigid && self.r_nodes[r].rigid)
            .map(|r| (VNode::R(r), self.r_nodes[r].data.value()));
        if found.is_none()
            && let Some(centre) = self.concentric_point(g, false)
        {
            let class = self.g_nodes[centre].identity_class;
            let mut bonds = Vec::new();
            self.store_active_bonds_of_kind(g, ConstraintKind::DISTANCE, None, &mut bonds);
            found = bonds.iter().rev().find_map(|&h| {
                let d = self.bonds[h].d_node;
                if !rigid || !self.d_nodes[d].rigid {
                    return None;
                }
                let value = self.d_nodes[d].data.value();
                let other = self.g_nodes[self.other_node(h)].identity_class;
                (other > 0 && other == class).then_some((VNode::D(d), value))
            });
        }
        let Some((v, value)) = found else {
            return;
        };
        let view = self.bond_globals().view;
        let radius = self.bond_geometry(g).radius(&view);
        let slot = self.globals.apply_state.slot();
        then_offset_1(&mut self.geometry_mut(g).slots.slots[slot], value - radius);
        match v {
            VNode::D(d) => self.ctf_mark_used(d),
            VNode::R(r) => self.ctf_mark_r_used(r),
        }
    }

    /// `DCM2_occ_to_fixed_stacks::reset_geometries()` (0x4e36d0). O(g + v) in the two stacks.
    ///
    /// The g stack, from the top: the integer +48 of each node becomes 0, and a node with none of the type bits
    /// 0xA703800 gets `DCM2_g_node::reset_transform` (0x5917c0). The members of a set (the type bits 0x4000380): the
    /// integer becomes 0, and a free member of a free set gets `reset_transform`. Then the integer of each node of the
    /// v stack becomes 0, and the v stack is empty. At last `release_ints`.
    fn occ_reset_geometries(&mut self) {
        let Some(occ) = self.ctf_occ.as_mut() else {
            return;
        };
        let g_stack = std::mem::take(&mut occ.g_stack);
        let v_stack = std::mem::take(&mut occ.v_stack);
        for &g in g_stack.iter().rev() {
            self.g_nodes[g].number = 0;
            let bits = self.geometry(g).type_bit;
            if bits & NOT_GEOMETRY_BITS == 0 {
                self.reset_transform(g, false);
            }
            if bits & SET_TYPE_BITS == 0 {
                continue;
            }
            let set_free = self.g_nodes[g].fixed != FixedState::FIXED;
            for m in self.set_members(g) {
                self.g_nodes[m].number = 0;
                if set_free && self.g_nodes[m].fixed != FixedState::FIXED {
                    self.reset_transform(m, false);
                }
            }
        }
        for v in v_stack {
            match v {
                VNode::D(d) => self.d_nodes[d].number = 0,
                VNode::R(r) => self.r_nodes[r].number = 0,
            }
        }
    }

    /// The write of the integer +48 of the g node `g` in an analysis: with the occ stacks (+48 of the analysis is not
    /// null), `DCM2_occ_to_fixed_stacks::set_int(g, value)` (0x4e3180, and its clone 0x4d0af0), else the integer
    /// only. O(b) in the active COINCIDENT bonds of `g`.
    ///
    /// `set_int` writes the integer and pushes `g` onto the g stack. Then, if `g` has no flag F and has all its
    /// components fixed (`all_components_fixed`), `g` gets F. For a point or a line, each active COINCIDENT of `g`
    /// (`store_all_active(6)`, from the top) to a geometry with another type than `g` (a point: not a point, a line:
    /// not a line) that has all its components fixed gets F on its d node.
    pub(super) fn ctf_set_int(&mut self, g: Id<GNode>, value: i32) {
        self.g_nodes[g].number = value;
        let Some(occ) = self.ctf_occ.as_mut() else {
            return;
        };
        occ.g_stack.push(g);
        if occ.flag_g.contains(&g) || !self.ctf_all_components_fixed(g) {
            return;
        }
        let kind = self.geometry(g).kind;
        let mut flagged_d = Vec::new();
        if matches!(kind, GeometryKind::POINT | GeometryKind::LINE) {
            let mut bonds = Vec::new();
            self.store_active_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut bonds);
            for &h in bonds.iter().rev() {
                let other = self.other_node(h);
                if self.geometry(other).kind != kind && self.ctf_all_components_fixed(other) {
                    flagged_d.push(self.bonds[h].d_node);
                }
            }
        }
        let occ = self.ctf_occ.as_mut().expect("the occ stacks are live");
        occ.flag_g.insert(g);
        occ.flag_d.extend(flagged_d);
    }

    /// The push of the v node `v` onto the v stack of the occ stacks (`set_int(v, n)`, 0x4e35e0, and its inline copies
    /// in the mark functions), if the analysis has the stacks. The caller writes the integer. O(1).
    pub(super) fn ctf_push_v(&mut self, v: VNode) {
        if let Some(occ) = self.ctf_occ.as_mut() {
            occ.v_stack.push(v);
        }
    }

    /// `DCM2_constrained_to_fixed::mark_single_bond_used(r, null)` (0x4d4180) for an r node: bit 0 of its integer +48,
    /// and the push onto the v stack. O(1).
    pub(super) fn ctf_mark_r_used(&mut self, r: Id<crate::system::nodes::RNode>) {
        self.r_nodes[r].number |= 1;
        self.ctf_push_v(VNode::R(r));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::constrained_to_fixed::tests::coincident_points;

    #[test]
    fn set_int_flags_a_point_with_all_its_components_and_its_coincident_to_a_fixed_point_is_not_flagged() {
        // The COINCIDENT of two points: the other node has the same type, thus its d node gets no flag.
        let (mut s, _, [a, b], d) = coincident_points();
        s.ctf_occ = Some(OccStacks::default());
        s.ctf_set_int(a, comp::ALL);
        s.ctf_set_int(b, comp::CENTRE);
        let occ = s.ctf_occ.as_ref().expect("the occ stacks");
        assert_eq!(occ.g_stack, vec![a, b]);
        assert!(occ.flag_g.contains(&a), "all the components of a are fixed");
        assert!(occ.flag_g.contains(&b), "the centre of a point is all its components");
        assert!(!occ.flag_d.contains(&d));
    }

    #[test]
    fn reset_geometries_of_the_stacks_writes_0_into_the_pushed_nodes() {
        let (mut s, _, [a, b], d) = coincident_points();
        s.ctf_occ = Some(OccStacks::default());
        s.ctf_set_int(b, comp::ALL);
        s.ctf_mark_used(d);
        s.g_nodes[a].number = 3;
        s.occ_reset_geometries();
        assert_eq!(s.g_nodes[b].number, 0);
        assert_eq!(s.d_nodes[d].number, 0);
        assert_eq!(s.g_nodes[a].number, 3, "a is not on the g stack");
        let occ = s.ctf_occ.as_ref().expect("the occ stacks");
        assert!(occ.g_stack.is_empty() && occ.v_stack.is_empty());
        assert!(
            occ.flag_g.contains(&b),
            "the flag stays until the destructor of the stacks"
        );
    }

    #[test]
    fn without_the_stacks_set_int_writes_the_integer_only() {
        let (mut s, _, [_, b], _) = coincident_points();
        s.ctf_set_int(b, comp::ALL);
        assert_eq!(s.g_nodes[b].number, comp::ALL);
        assert!(s.ctf_occ.is_none());
    }
}
