//! `DCM2_prune_part_symmetries` (0xa9b8d0, decompiled line 1915 of `prune_overconstrained`) with its sub-rules
//! (task B.4).
//!
//! The function walks `system_dimension_list` eleven times. Ten walks act on the symmetry star d nodes (the type 41,
//! `AXIS_SYMMETRY`), and the last walk acts on the type 40 (`SYMMETRY`) when the global data count +52 (the SYMMETRIC
//! constraints) is more than 4. Between the walks come `DCM2_prune_centre_part_symmetries(list, false)`,
//! `DCM2_directions_across_axes(list, null)`, and `prune_fixed_p_node_symmetries`. The result of each walk goes into
//! one result byte, which selects only the gotos of the original: the sequence of the calls does not change with it.
//! The caller ignores the result.
//!
//! The acts of the ported sub-rules are slot 268 (`DCM2_rigid_star_d_node::prune_angle_component`, 0x9cb610) of a
//! star d node. The sub-rules that can act through `intersects` (0xa92d70) or through slot 58 (`prune(14)`, 0x4145f0)
//! stop with a named panic at that call.
//!
//! Measured with `gdb` on the 183 CAD models of the baseline at the old stop of this function: refer to
//! [`System::prune_part_symmetries`].

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::{Partition, System};

/// The along bond type 3 of `store_bonds_along` (the bit 3 of the d node properties +284): the parallel set.
const ALONG_PARALLEL: u32 = 3;
/// Bit 0 of the d node flag word +296: an identity.
const D_IDENTITY: u32 = 1;

/// The result of `DCM2_g_node_util::midway_point(a, b, null, &line, null, &d)` (0x609e60) with no stack.
#[derive(Clone, Copy, Debug)]
pub(super) struct Midway {
    /// The midway point: the intersection point of the axis of the pair and the line through the two points
    pub(super) point: Id<GNode>,
    /// The line through the two points (the out argument a4)
    line: Id<GNode>,
    /// The d node of the symmetry bond of the axis of the pair (the out argument a6)
    axis_d: Id<DNode>,
}

impl<F: Application> System<F> {
    /// `DCM2_prune_part_symmetries(dimension_list, system_dimension_list, unknown_list, global_data)` (0xa9b8d0) of
    /// the partition `p`. The result is the OR of the results of the walks. The caller ignores the result. O(d·w) for
    /// d d nodes of `system_dimension_list` and the work w of one sub-rule.
    ///
    /// The walks, each on `system_dimension_list` from the head:
    ///
    /// 1. Each type 41 d node with an active first bond and slot 303 (`active_angle_component`) true: with gact,
    ///    goth (slots 282 and 283), and the axis (the node of the first bond). If gact and goth are parallel
    ///    (`DCM2_g_node::parallel`), `prune_angle_parts(gact, axis, null)`. If they are perpendicular,
    ///    `prune_angle_parts(gact, axis, star)` with the star of slot 288. Else `prune_angle_part_symmetries(gact,
    ///    goth, axis, true)`.
    /// 2. The same d nodes: b1 = `symmetry_bond(gact, axis, goth)` and b2 = `symmetry_bond(goth, axis, gact)`. If
    ///    b2 has slot 303 and b1 does not have it, `prune_angle_part_symmetries(gact, axis, goth, false)`. Else if b1
    ///    has slot 303 and b2 does not have it, `prune_angle_part_symmetries(goth, axis, gact, false)`.
    /// 3. The same d nodes: `prune_angle_part_symmetries3(gact, goth, axis)`.
    /// 4. The same d nodes: `prune_angle_part_symmetries4(d)`.
    /// 5. `DCM2_prune_centre_part_symmetries(list, false)` and `DCM2_directions_across_axes(list, null)`.
    /// 6. Each type 41 d node that is not ignored (`DCM2_d_node::ignore`), with an angular gact
    ///    (`an_angular_geometry(true)`) and slot 303: `prune_bisecting_sym_a_2` of the first star d node (+528).
    /// 7. Each type 41 d node that is not ignored, with slot 304 (`active_centre_component`):
    ///    `prune_2_double_symmetry_intersects` of the first star d node, again while it gives 1. Its result does not
    ///    go into the result byte.
    /// 8. The same d nodes: `prune_double_symmetry_intersects` of the first star d node.
    /// 9. The same d nodes: `prune_symmetry_triangles_1(gact, goth, axis)`. For a point gact (the type 0) whose
    ///    identity class (+144) is not the class of goth, also `prune_symmetry_triangles_2_(gact, goth, axis)` and
    ///    `prune_symmetry_triangles_2_(goth, gact, axis)`.
    /// 10. `prune_fixed_p_node_symmetries` ([`Self::prune_fixed_p_node_symmetries`]).
    /// 11. Each type 41 d node that is not ignored, with slot 304 and without slot 303, and a line gact: the walk of
    ///     a second axis (`second_axis_symmetry`).
    /// 12. Each type 41 d node with an active first bond that is not ignored, and a point gact: the midway point of
    ///     gact and goth (`DCM2_g_node_util::midway_point`). With a midway point M,
    ///     `prune_symmetry_from_midpoint_from_vertex(gact, goth, M)` and `(goth, gact, M)`.
    /// 13. If the global data count +52 is more than 4: each type 40 d node with slot 303 and a point gact,
    ///     `prune_angle_centre_loop1(gact, goth, axis)` and `(goth, gact, axis)`.
    ///
    /// Measured with `gdb` (a breakpoint on the entry and the return of each sub-rule, on slot 268 and slot 267 of a
    /// rigid star d node, and on the prunes 0x4145f0, 0x407d90, and 0x4144f0) in the 183 CAD models of the baseline
    /// at the old stop of this function. Each model calls the walks 1 thru 10. The midway point exists in 13 models.
    /// No model reaches the walk 11, `is_angle_symmetric`, or `prune_angle_centre_loop1`. The only act is slot 268 in
    /// `prune_angle_parts` (from 0xa8f1c4, with a null `a3`), in 26 models: for example seed 1977, with four calls
    /// of this function and one act. Each other sub-rule gives 0, and no prune of a d node occurs.
    ///
    /// # Panics
    ///
    /// At the calls of `intersects` (0xa92d70) and at the `prune(14)` (slot 58) of the sub-rules, with a named panic
    /// (task B.4). Also for the panics of [`Self::prune_fixed_p_node_symmetries`], of
    /// `prune_centre_part_symmetry_list`, and of [`Self::prune_rigid_star_angle_component`].
    pub fn prune_part_symmetries(&mut self, p: Id<Partition>) -> bool {
        let list = nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].system_dimensions);
        let stars: Vec<Id<DNode>> = list
            .iter()
            .copied()
            .filter(|&d| self.d_nodes[d].kind == ConstraintKind::AXIS_SYMMETRY)
            .collect();
        let first_active = |s: &Self, d: Id<DNode>| !s.bonds[s.d_nodes[d].bonds[0]].passive;
        let axis_of = |s: &Self, d: Id<DNode>| s.bonds[s.d_nodes[d].bonds[0]].g_node;
        let mut result = false;
        for &d in &stars {
            if !first_active(self, d) || !self.active_angle_component(d) {
                continue;
            }
            let (gact, goth, _) = self.symmetry_star_nodes(d);
            let axis = axis_of(self, d);
            result |= if self.g_parallel(gact, goth) {
                self.prune_angle_parts(gact, axis, None)
            } else if self.perpendicular(gact, goth) {
                let star = self.symmetry_star_of_d(d);
                self.prune_angle_parts(gact, axis, star)
            } else {
                self.prune_angle_part_symmetries(gact, goth, axis, true)
            };
        }
        for &d in &stars {
            if !first_active(self, d) || !self.active_angle_component(d) {
                continue;
            }
            let (gact, goth, _) = self.symmetry_star_nodes(d);
            let axis = axis_of(self, d);
            let b1 = self.symmetry_bond(gact, axis, goth, None);
            let b2 = self.symmetry_bond(goth, axis, gact, None);
            let s1 = b1.is_some_and(|x| self.active_angle_component(x));
            let s2 = b2.is_some_and(|x| self.active_angle_component(x));
            if s2 && !s1 {
                result |= self.prune_angle_part_symmetries(gact, axis, goth, false);
            } else if s1 && !s2 {
                result |= self.prune_angle_part_symmetries(goth, axis, gact, false);
            }
        }
        for &d in &stars {
            if first_active(self, d) && self.active_angle_component(d) {
                let (gact, goth, _) = self.symmetry_star_nodes(d);
                let axis = axis_of(self, d);
                result |= self.prune_angle_part_symmetries3(gact, goth, axis);
            }
        }
        for &d in &stars {
            if first_active(self, d) && self.active_angle_component(d) {
                result |= self.prune_angle_part_symmetries4(d);
            }
        }
        result |= self.prune_centre_part_symmetry_list(&list, false);
        result |= self.directions_across_axes(&stars);
        for &d in &stars {
            if !self.d_ignore(d)
                && self.an_angular_geometry_strict(self.symmetry_star_nodes(d).0)
                && self.active_angle_component(d)
            {
                result |= self.prune_bisecting_sym_a_2(self.first_star_d_node(d));
            }
        }
        for &d in &stars {
            if !self.d_ignore(d) && self.active_centre_component(d) {
                let d1 = self.first_star_d_node(d);
                while self.prune_2_double_symmetry_intersects(d1) {}
            }
        }
        for &d in &stars {
            if !self.d_ignore(d) && self.active_centre_component(d) {
                result |= self.prune_double_symmetry_intersects(self.first_star_d_node(d));
            }
        }
        for &d in &stars {
            if self.d_ignore(d) || !self.active_centre_component(d) {
                continue;
            }
            let (gact, goth, _) = self.symmetry_star_nodes(d);
            let axis = axis_of(self, d);
            result |= self.prune_symmetry_triangles_1(gact, goth, axis);
            let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
            let same = class(gact) > 0 && class(gact) == class(goth);
            if self.geometry(gact).kind == GeometryKind::POINT && !same {
                let a = self.prune_symmetry_triangles_2(gact, goth, axis);
                let b = self.prune_symmetry_triangles_2(goth, gact, axis);
                result |= a | b;
            }
        }
        result |= self.prune_fixed_p_node_symmetries(p);
        for &d in &stars {
            if !self.d_ignore(d) && self.active_centre_component(d) && !self.active_angle_component(d) {
                result |= self.second_axis_symmetry(d);
            }
        }
        for &d in &stars {
            if !first_active(self, d) || self.d_ignore(d) {
                continue;
            }
            let (gact, goth, _) = self.symmetry_star_nodes(d);
            if self.geometry(gact).kind != GeometryKind::POINT {
                continue;
            }
            if let Some(m) = self.midway_point(gact, goth) {
                let a = self.prune_symmetry_from_midpoint_from_vertex(gact, goth, m.point);
                let b = self.prune_symmetry_from_midpoint_from_vertex(goth, gact, m.point);
                result |= a | b;
            }
        }
        if list.is_empty() || self.partitions[p].global_data.symmetric <= 4 {
            return result;
        }
        for &d in &list {
            if self.d_nodes[d].kind != ConstraintKind::SYMMETRY || !self.active_angle_component(d) {
                continue;
            }
            let (gact, goth, axis) = self.symmetry_star_nodes(d);
            if self.geometry(gact).kind == GeometryKind::POINT {
                let a = self.prune_angle_centre_loop1(gact, goth, axis);
                let b = self.prune_angle_centre_loop1(goth, gact, axis);
                result |= a | b;
            }
        }
        result
    }

    /// The first star d node (+528, a SYMMETRY on gact) of the symmetry star of the star d node `d` (slot 288,
    /// `symmetry_star`). O(1).
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a symmetry star.
    fn first_star_d_node(&self, d: Id<DNode>) -> Id<DNode> {
        let star = self
            .symmetry_star_of_d(d)
            .expect("a type 41 d node is a star d node of a symmetry star (slot 288)");
        self.star_d_nodes(star)[0]
    }

    /// Slot 268 of the star d node `d` (`DCM2_rigid_star_d_node::prune_angle_component`, 0x9cb610): the prune of the
    /// angle component of its star (`DCM2_rigid_star_node::prune_angle_component`, 0x931c70). O(1).
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node, and for the panics of [`Self::prune_rigid_star_angle_component`].
    fn prune_star_angle_component(&mut self, d: Id<DNode>) {
        let star = self.star_of_d(d).expect("slot 268 of a star d node (slot 279)");
        self.prune_rigid_star_angle_component(star);
    }

    /// The SYMMETRY bonds of the parallel set of `g` (`store_bonds_along(3, 40)`, 0x5ed340) after
    /// `keep_active_angles` (0xa8edf0): the active bonds whose d node has slot 303 stay, in the same sequence. The
    /// result is from the top of the stack (the last push first), as the callers read it. O(n + b).
    fn active_angle_symmetries_along(&self, g: Id<GNode>, kind: ConstraintKind) -> Vec<Id<Bond>> {
        let mut bonds = self.store_bonds_along(g, ALONG_PARALLEL, kind);
        bonds.retain(|&h| !self.bonds[h].passive && self.active_angle_component(self.bonds[h].d_node));
        bonds.reverse();
        bonds
    }

    /// `keep_active_centres` (0xa91990) of a stack from its top: the active bonds whose d node has slot 304
    /// (`active_centre_component`) stay, in the same sequence. O(b).
    fn keep_active_centres(&self, mut bonds: Vec<Id<Bond>>) -> Vec<Id<Bond>> {
        bonds.retain(|&h| !self.bonds[h].passive && self.active_centre_component(self.bonds[h].d_node));
        bonds
    }

    /// `parallel(a, b) || perpendicular(a, b)` (0x48d0b0 and 0x48d0d0). O(1).
    fn par_or_perp(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        self.g_parallel(a, b) || self.perpendicular(a, b)
    }

    /// The identity classes (+144) of `a` and `b` are the same and more than 0. O(1).
    fn same_class(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let c = self.g_nodes[a].identity_class;
        c > 0 && c == self.g_nodes[b].identity_class
    }

    /// The static `prune_angle_parts(a1, a2, a3)` (0xa8f0b0). O(b) for b bonds of the parallel set of `a1`.
    ///
    /// For each SYMMETRY bond h of the parallel set of `a1` with an active angle component, from the top: if the
    /// star partner of h is parallel or perpendicular to `a1`, the star of the d node (slot 288) is not `a3`, the axis
    /// of the d node (slot 287) is parallel or perpendicular to `a2`, and slot 303 is true, then slot 268 of the d
    /// node and the result 1.
    ///
    /// Measured with `gdb` in the CAD seed 1977: one call with `a3` null, and slot 268 of the star itself (from
    /// 0xa8f1c4).
    fn prune_angle_parts(&mut self, a1: Id<GNode>, a2: Id<GNode>, a3: Option<Id<GNode>>) -> bool {
        let mut result = false;
        for h in self.active_angle_symmetries_along(a1, ConstraintKind::SYMMETRY) {
            if !self.par_or_perp(self.star_partner(h), a1) {
                continue;
            }
            let d = self.bonds[h].d_node;
            if a3 == self.symmetry_star_of_d(d) || !self.par_or_perp(a2, self.star_axis(d)) {
                continue;
            }
            if self.active_angle_component(d) {
                self.prune_star_angle_component(d);
                result = true;
            }
        }
        result
    }

    /// The static `prune_angle_part_symmetries(a1, a2, a3, a4)` (0xa8f5f0). O(b) for b bonds of the parallel set of
    /// `a1`.
    ///
    /// 1. The SYMMETRY bonds of the parallel set of `a1` with an active angle component, from the top. Each bond h
    ///    whose star partner is parallel or perpendicular to `a2`, and whose axis is parallel or perpendicular to
    ///    `a3`, puts its d node onto a local stack. The best d node has the largest `DCM2_rate_part(h)` (more than the
    ///    last largest, from −1, [`Self::rate_part`]).
    /// 2. With a best d node: each d node of the local stack from its top gets slot 268, except the best one if `a4`
    ///    is true. The result is 1 after one slot 268. The original makes a constraint loop
    ///    (`collect_constraint_loops(2)`): the port keeps no loop.
    fn prune_angle_part_symmetries(&mut self, a1: Id<GNode>, a2: Id<GNode>, a3: Id<GNode>, a4: bool) -> bool {
        let mut local = Vec::new();
        let mut best = None;
        let mut rate = -1.0_f64;
        for h in self.active_angle_symmetries_along(a1, ConstraintKind::SYMMETRY) {
            let d = self.bonds[h].d_node;
            if !self.par_or_perp(a2, self.star_partner(h)) || !self.par_or_perp(a3, self.star_axis(d)) {
                continue;
            }
            local.push(d);
            let r = self.rate_part(h);
            if !crate::branch::jbe(r, rate) {
                best = Some(d);
            }
            rate = r.max(rate);
        }
        let Some(best) = best else {
            return false;
        };
        let mut result = false;
        for &d in local.iter().rev() {
            if a4 && d == best {
                continue;
            }
            self.prune_star_angle_component(d);
            result = true;
        }
        result
    }

    /// `DCM2_rate_part(h)` (0x8473f0) of the symmetry bond `h` on g1 with the star partner g2. O(b) in the active
    /// bonds of g1.
    ///
    /// The sum s of the creation numbers (slot 22) of g1 and g2 is divided by 2n + 1, with n the next creation number
    /// of the manager (+36). An active bond of g1 to g2 whose d node is not the type 12 adds 50. Else a g1 or a g2
    /// that is dragged directly (`being_dragged_directly(false)`) adds 40. Else the result adds 28 minus the type of
    /// g1.
    ///
    /// # Panics
    ///
    /// For a geometry whose creation number has no port (slot 310).
    fn rate_part(&self, h: Id<Bond>) -> f64 {
        let g1 = self.bonds[h].g_node;
        let g2 = self.star_partner(h);
        let number = |g: Id<GNode>| self.creation_number(g).unwrap_or_else(|e| panic!("{e}"));
        let sum = f64::from(number(g1).wrapping_add(number(g2)));
        let n = f64::from(self.globals.geometry_counter);
        let base = sum / (n + n + 1.0);
        let bonded = self
            .active_bonds(g1)
            .into_iter()
            .any(|k| self.other_node(k) == g2 && self.d_nodes[self.bonds[k].d_node].kind.0 != 12);
        if bonded {
            return base + 50.0;
        }
        if self.being_dragged_directly(g1, false) || self.being_dragged_directly(g2, false) {
            return base + 40.0;
        }
        base + f64::from(28 - self.geometry(g1).kind.0)
    }

    /// `DCM2_g_node::store_all_active_symm(stack, axis, from)` (0xae0540) of `g`: the SYMMETRY bonds of `g` and of its
    /// identicals, in the sequence of the pushes. O(b) in the bonds of the walk.
    ///
    /// For each of the first (active count) bonds of `g` from the head, whose pair bond is not passive and whose d
    /// node is not `from`: an identity (bit 0 of +296) first gives the walk on the other node, with the d node as
    /// `from`. Then a SYMMETRY d node goes onto the stack if the identity class of the other node is not the class of
    /// `g` (more than 0), and if `axis` is null or its axis (slot 287) is parallel to `axis`.
    fn store_all_active_symm(
        &self,
        g: Id<GNode>,
        axis: Option<Id<GNode>>,
        from: Option<Id<DNode>>,
        out: &mut Vec<Id<Bond>>,
    ) {
        for h in self.active_bonds(g) {
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            let d = self.bonds[h].d_node;
            if self.bonds[pair].passive || Some(d) == from {
                continue;
            }
            let other = self.bonds[pair].g_node;
            if self.d_nodes[d].flags & D_IDENTITY != 0 {
                self.store_all_active_symm(other, axis, Some(d), out);
            }
            if !self.same_class(g, other)
                && self.d_nodes[d].kind == ConstraintKind::SYMMETRY
                && axis.is_none_or(|a| self.g_parallel(self.star_axis(d), a))
            {
                out.push(h);
            }
        }
    }

    /// `DCM2_g_node::store_all_ang_sym(g_stack, d_stack, axis)` (0xae18e0) of `g`: for a line, `store_all_ang_sym_int`
    /// (0xae1400) with `push` true and then with `push` false. The result is the pairs (g node, d node) from the top
    /// of the stacks. O(n·b) in the lines and the bonds of the walk.
    ///
    /// One pass: the lines of `store_all_par_or_perp(g, push, −1, false)` from the top give their SYMMETRY bonds
    /// (`store_all_active_symm(axis, null)`). Then, with a new flag, each bond from the top whose d node has slot 303
    /// gives the lines of `store_all_par_or_perp(partner, push, −1, false)` from the top. Each line without the flag
    /// goes onto the g stack with the d node onto the d stack, and gets the flag.
    fn store_all_ang_sym(&self, g: Id<GNode>, axis: Option<Id<GNode>>) -> Vec<(Id<GNode>, Id<DNode>)> {
        let mut out = Vec::new();
        if self.geometry(g).kind != GeometryKind::LINE {
            return out;
        }
        for push in [true, false] {
            let mut bonds = Vec::new();
            for line in self.store_all_par_or_perp(g, push, -1, false).into_iter().rev() {
                self.store_all_active_symm(line, axis, None, &mut bonds);
            }
            let mut flagged = HashSet::new();
            for &h in bonds.iter().rev() {
                let d = self.bonds[h].d_node;
                if !self.active_angle_component(d) {
                    continue;
                }
                for line in self
                    .store_all_par_or_perp(self.star_partner(h), push, -1, false)
                    .into_iter()
                    .rev()
                {
                    if flagged.insert(line) {
                        out.push((line, d));
                    }
                }
            }
        }
        out.reverse();
        out
    }

    /// The static `prune_angle_part_symmetries3(a1, a2, a3)` (0xa8fb10). O(n³·b) in the pairs of the three
    /// `store_all_ang_sym` walks.
    ///
    /// If `symmetry_bond(a1, a2, a3)` is a d node S with slot 303: for each pair (L, D) of `store_all_ang_sym(a1,
    /// null)` with the axis X of D, each line M of `store_all_ang_sym(a3, X)`, and each line N of
    /// `store_all_ang_sym(a2, X)`: the d node `symmetry_bond(L, N, M)` with a star that is not the star of S and with
    /// slot 303 goes onto a stack. Then each d node of the stack from its top gets slot 268, and the result is 1.
    fn prune_angle_part_symmetries3(&mut self, a1: Id<GNode>, a2: Id<GNode>, a3: Id<GNode>) -> bool {
        let Some(s) = self.symmetry_bond(a1, a2, a3, None) else {
            return false;
        };
        if !self.active_angle_component(s) {
            return false;
        }
        let star = self.star_of_d(s);
        let mut stack = Vec::new();
        for (line, d) in self.store_all_ang_sym(a1, None) {
            let x = self.star_axis(d);
            for (m, _) in self.store_all_ang_sym(a3, Some(x)) {
                for (n, _) in self.store_all_ang_sym(a2, Some(x)) {
                    if let Some(e) = self.symmetry_bond(line, n, m, None)
                        && self.star_of_d(e) != star
                        && self.active_angle_component(e)
                    {
                        stack.push(e);
                    }
                }
            }
        }
        let result = !stack.is_empty();
        for &e in stack.iter().rev() {
            self.prune_star_angle_component(e);
        }
        result
    }

    /// The static `prune_angle_part_symmetries4(d)` (0xa9b2e0) of the type 41 d node `d` with gact, goth, and the
    /// axis A (the node of the first bond). O(n²·b²) in the lines of the parallel set of gact and their bonds.
    ///
    /// 1. The lines of `store_all_par_or_perp(gact, true, −1, false)` from the top: each line without the flag gets
    ///    the flag on its identicals (`set_flag_on_identicals`) and goes onto the stack S.
    /// 2. For each line of S from the top, each active SYMMETRY bond h from the top whose d node has slot 303, with
    ///    its axis X and its star partner P: if X is parallel to goth and P is parallel to A, then for each line of S
    ///    from the top, each active AXIS_SYMMETRY bond from the top whose d node E has slot 303: if gact or goth of E
    ///    is parallel to X (gact first), and the other end of E is parallel to P, then slot 268 of E and the result
    ///    1.
    fn prune_angle_part_symmetries4(&mut self, d: Id<DNode>) -> bool {
        let (gact, goth, _) = self.symmetry_star_nodes(d);
        let axis = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        let mut flagged = HashSet::new();
        let mut s = Vec::new();
        for line in self.store_all_par_or_perp(gact, true, -1, false).into_iter().rev() {
            if !flagged.contains(&line) {
                self.flag_active_identicals(line, &mut flagged);
                s.push(line);
            }
        }
        s.reverse();
        let mut result = false;
        for &v in &s {
            for h in self.active_of_kind(v, ConstraintKind::SYMMETRY) {
                let x = self.star_axis(self.bonds[h].d_node);
                if !self.active_angle_component(self.bonds[h].d_node) {
                    continue;
                }
                let partner = self.star_partner(h);
                if !(self.g_parallel(x, goth) && self.g_parallel(partner, axis)) {
                    continue;
                }
                for &w in &s {
                    for k in self.active_of_kind(w, ConstraintKind::AXIS_SYMMETRY) {
                        let e = self.bonds[k].d_node;
                        if !self.active_angle_component(e) {
                            continue;
                        }
                        let (ea, eo, _) = self.symmetry_star_nodes(e);
                        let other = if self.g_parallel(ea, x) {
                            eo
                        } else if self.g_parallel(eo, x) {
                            ea
                        } else {
                            continue;
                        };
                        if self.g_parallel(other, partner) {
                            self.prune_star_angle_component(e);
                            result = true;
                        }
                    }
                }
            }
        }
        result
    }

    /// `DCM2_directions_across_axes(list, null)` (0xa99d60) on the type 41 d nodes `stars` of
    /// `system_dimension_list`. O(d·b).
    ///
    /// For each d node with an active first bond, slot 303, and an angular gact (`an_angular_geometry(true)`):
    /// `dir_across_axes(star, false)` and then `dir_across_axes(star, true)` ([`Self::dir_across_axes`]). The result
    /// is the OR of the results.
    fn directions_across_axes(&mut self, stars: &[Id<DNode>]) -> bool {
        let mut result = false;
        for &d in stars {
            if self.bonds[self.d_nodes[d].bonds[0]].passive || !self.active_angle_component(d) {
                continue;
            }
            if !self.an_angular_geometry_strict(self.symmetry_star_nodes(d).0) {
                continue;
            }
            let star = self
                .symmetry_star_of_d(d)
                .expect("a type 41 d node is a star d node of a symmetry star (slot 288)");
            let a = self.dir_across_axes(star, false);
            let b = self.dir_across_axes(star, true);
            result |= a | b;
        }
        result
    }

    /// The static `dir_across_axes(star, swap, null)` (0xa8f240) of the symmetry star `star`, with the axis A (the node
    /// of the first bond of the third star d node, +544). O(b).
    ///
    /// The end E is gact (goth if `swap`), and O is the other end. For each active SYMMETRY bond of E with an active
    /// angle component (`keep_active_angles`), from the top, with the axis X and the star partner P: if X is
    /// perpendicular to A, or X is parallel to A with a different identity class, and the class of P is not the class
    /// of O, and P is parallel to O, then slot 268 of the d node and the result 1. With a list, the original makes a
    /// PARALLEL instead: the caller gives no list.
    fn dir_across_axes(&mut self, star: Id<GNode>, swap: bool) -> bool {
        let third = self.star_d_nodes(star)[2];
        let axis = self.bonds[self.d_nodes[third].bonds[0]].g_node;
        let (gact, goth) = (self.gact_node(star), self.goth_node(star));
        let (end, other) = if swap { (goth, gact) } else { (gact, goth) };
        let mut bonds = self.active_of_kind(end, ConstraintKind::SYMMETRY);
        bonds.retain(|&h| !self.bonds[h].passive && self.active_angle_component(self.bonds[h].d_node));
        let mut result = false;
        for h in bonds {
            let d = self.bonds[h].d_node;
            let x = self.star_axis(d);
            if !self.perpendicular(x, axis) && (!self.g_parallel(x, axis) || self.same_class(x, axis)) {
                continue;
            }
            let partner = self.star_partner(h);
            if !self.same_class(partner, other) && self.g_parallel(partner, other) {
                self.prune_star_angle_component(d);
                result = true;
            }
        }
        result
    }

    /// The static `prune_bisecting_sym_a_2(d1)` (0xa926e0) of the first star d node `d1` of a symmetry star, on gact
    /// G (the node of its first bond) with the partner P (slot 277) and the axis A (slot 287). O(b).
    ///
    /// If G and P are perpendicular: for each AXIS_SYMMETRY bond h of the parallel set of G with an active centre
    /// component (`keep_active_centres`), from the top, with the d node E: if gact and goth of E are perpendicular,
    /// the other node of h is parallel to A, and E has slot 303, then slot 268 of E and the result 1.
    fn prune_bisecting_sym_a_2(&mut self, d1: Id<DNode>) -> bool {
        let g = self.bonds[self.d_nodes[d1].bonds[0]].g_node;
        let star = self.star_of_d(d1).expect("the first star d node of a symmetry star");
        let partner = self
            .star_partner_of(star, g)
            .expect("an end of a symmetry star has a partner (slot 277)");
        if !self.perpendicular(g, partner) {
            return false;
        }
        let axis = self.star_axis(d1);
        let mut bonds = self.store_bonds_along(g, ALONG_PARALLEL, ConstraintKind::AXIS_SYMMETRY);
        bonds = self.keep_active_centres(bonds);
        let mut result = false;
        for &h in bonds.iter().rev() {
            let e = self.bonds[h].d_node;
            let (ea, eo, _) = self.symmetry_star_nodes(e);
            if self.perpendicular(ea, eo) && self.g_parallel(self.other_node(h), axis) && self.active_angle_component(e)
            {
                self.prune_star_angle_component(e);
                result = true;
            }
        }
        result
    }

    /// The end G (the node of the first bond of `d1`), its star partner P (slot 277), and the axis A (slot 287) of the
    /// first star d node `d1`, for a line G. O(1).
    fn line_end_partner_axis(&self, d1: Id<DNode>) -> Option<(Id<GNode>, Id<GNode>, Id<GNode>)> {
        let g = self.bonds[self.d_nodes[d1].bonds[0]].g_node;
        if self.geometry(g).kind != GeometryKind::LINE {
            return None;
        }
        let star = self.star_of_d(d1).expect("the first star d node of a symmetry star");
        let partner = self
            .star_partner_of(star, g)
            .expect("an end of a symmetry star has a partner (slot 277)");
        Some((g, partner, self.star_axis(d1)))
    }

    /// The static `prune_2_double_symmetry_intersects(d1)` (0xa97180) of the first star d node `d1`. The result is 0
    /// in each path of the port. O(b³).
    ///
    /// For a line G with the partner P and the axis A: the first active SYMMETRY bond of G with an active centre
    /// component (from the top) whose star partner has the class of P and whose axis Y does not have the class of A.
    /// Then for each AXIS_SYMMETRY bond of A with an active centre component, with the d node E: if the class of
    /// gact of E is not the class of G or of P, each SYMMETRY bond of gact of E (also the passive ones) with an active
    /// centre component whose partner has the class of goth of E and whose axis has the class of Y goes to
    /// `intersects` (0xa92d70).
    ///
    /// # Panics
    ///
    /// At the call of `intersects`: task B.4.
    fn prune_2_double_symmetry_intersects(&self, d1: Id<DNode>) -> bool {
        let Some((g, partner, axis)) = self.line_end_partner_axis(d1) else {
            return false;
        };
        let bonds = self.keep_active_centres(self.active_of_kind(g, ConstraintKind::SYMMETRY));
        let Some(y) = bonds.iter().find_map(|&h| {
            let y = self.star_axis(self.bonds[h].d_node);
            (self.same_class(self.star_partner(h), partner) && !self.same_class(y, axis)).then_some(y)
        }) else {
            return false;
        };
        for k in self.keep_active_centres(self.active_of_kind(axis, ConstraintKind::AXIS_SYMMETRY)) {
            let (ea, eo, _) = self.symmetry_star_nodes(self.bonds[k].d_node);
            if self.same_class(ea, g) || self.same_class(ea, partner) {
                continue;
            }
            let found = self
                .keep_active_centres(self.all_bonds_stack(ea, ConstraintKind::SYMMETRY))
                .into_iter()
                .any(|e| {
                    self.same_class(self.star_partner(e), eo)
                        && self.same_class(self.star_axis(self.bonds[e].d_node), y)
                });
            assert!(
                !found,
                "intersects (0xa92d70) of prune_2_double_symmetry_intersects (0xa97180) comes with task B.4"
            );
        }
        false
    }

    /// The static `prune_double_symmetry_intersects(d1)` (0xa97890) of the first star d node `d1`. The result is 0 in
    /// each path of the port. O(b).
    ///
    /// For a line G with the partner P and the axis A: each active SYMMETRY bond of G with an active centre component
    /// whose star partner has the class of P and whose axis does not have the class of A goes to `intersects`
    /// (0xa92d70).
    ///
    /// # Panics
    ///
    /// At the call of `intersects`: task B.4.
    fn prune_double_symmetry_intersects(&self, d1: Id<DNode>) -> bool {
        let Some((g, partner, axis)) = self.line_end_partner_axis(d1) else {
            return false;
        };
        let found = self
            .keep_active_centres(self.active_of_kind(g, ConstraintKind::SYMMETRY))
            .into_iter()
            .any(|h| {
                self.same_class(self.star_partner(h), partner)
                    && !self.same_class(self.star_axis(self.bonds[h].d_node), axis)
            });
        assert!(
            !found,
            "intersects (0xa92d70) of prune_double_symmetry_intersects (0xa97890) comes with task B.4"
        );
        false
    }

    /// The static `prune_symmetry_triangles_1(a1, a2, a3)` (0xa96d20). The result is 0 in each path of the port.
    /// O(b²).
    ///
    /// For each active SYMMETRY bond of `a1` with an active centre component, with the star partner P whose class is
    /// not the class of `a2`: each active SYMMETRY bond of P with an active centre component, from the top, whose
    /// partner has the class of `a2` goes to `intersects` (0xa92d70).
    ///
    /// # Panics
    ///
    /// At the call of `intersects`: task B.4.
    fn prune_symmetry_triangles_1(&self, a1: Id<GNode>, a2: Id<GNode>, _a3: Id<GNode>) -> bool {
        for h in self.keep_active_centres(self.active_of_kind(a1, ConstraintKind::SYMMETRY)) {
            let partner = self.star_partner(h);
            if self.same_class(partner, a2) {
                continue;
            }
            let found = self
                .keep_active_centres(self.active_of_kind(partner, ConstraintKind::SYMMETRY))
                .into_iter()
                .any(|k| self.same_class(self.star_partner(k), a2));
            assert!(
                !found,
                "intersects (0xa92d70) of prune_symmetry_triangles_1 (0xa96d20) comes with task B.4"
            );
        }
        false
    }

    /// The static `prune_symmetry_triangles_2_(a1, a2, a3)` (0xa91c50). The result is 0 in each path of the port.
    /// O(b²).
    ///
    /// For each active SYMMETRY bond of `a2` with an active centre component, from the top, whose axis X is
    /// perpendicular to `a3`: with the intersection point I of `a3` and X, and the line L through the star partner
    /// and `a1` (`line_through_points(true)`), if I is coincident to L, the COINCIDENT of the partner and L gets slot
    /// 58 (`prune(14)`).
    ///
    /// # Panics
    ///
    /// At the `prune(14)`: task B.4.
    fn prune_symmetry_triangles_2(&self, a1: Id<GNode>, a2: Id<GNode>, a3: Id<GNode>) -> bool {
        for h in self.keep_active_centres(self.active_of_kind(a2, ConstraintKind::SYMMETRY)) {
            let x = self.star_axis(self.bonds[h].d_node);
            if !self.perpendicular(x, a3) {
                continue;
            }
            let Some((point, _, _)) = self.intersection_point(a3, x) else {
                continue;
            };
            if let Some(line) = self.line_through_points(self.star_partner(h), a1) {
                assert!(
                    !self.coincident_to(point, line),
                    "the prune(14) of prune_symmetry_triangles_2_ (0xa91c50) comes with task B.4"
                );
            }
        }
        false
    }

    /// Walk 11 of [`Self::prune_part_symmetries`] (0xa9bd8a thru 0xa9bf20) on the type 41 d node `d` with a line gact
    /// G, goth O, and the axis A. The result is 0 in each path of the port. O(b²).
    ///
    /// The intersection point I of G and A (else of O and A, `DCM2_g_node::intersection_point`), the second axis S of
    /// I (`find_second_axis(I, A)`: the first line of an active COINCIDENT of I, from the top, that is perpendicular
    /// to A), and the symmetries b1 = `symmetry_bond(G, S, O)` and b2 = `symmetry_bond(O, S, G)`. If one of them is not
    /// null and `is_angle_symmetric(G, O, A)` is true, b1 (else b2) gets slot 58 (`prune(14)`).
    ///
    /// # Panics
    ///
    /// At the `prune(14)`: task B.4.
    fn second_axis_symmetry(&self, d: Id<DNode>) -> bool {
        let (gact, goth, _) = self.symmetry_star_nodes(d);
        if self.geometry(gact).kind != GeometryKind::LINE {
            return false;
        }
        let axis = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        let Some((point, _, _)) = self
            .intersection_point(gact, axis)
            .or_else(|| self.intersection_point(goth, axis))
        else {
            return false;
        };
        let Some(second) = self
            .active_stack(point, ConstraintKind::COINCIDENT)
            .into_iter()
            .map(|h| self.other_node(h))
            .filter(|&g| self.geometry(g).kind == GeometryKind::LINE)
            .find(|&g| self.perpendicular(g, axis))
        else {
            return false;
        };
        let b1 = self.symmetry_bond(gact, second, goth, None);
        let b2 = self.symmetry_bond(goth, second, gact, None);
        if b1.is_none() && b2.is_none() {
            return false;
        }
        let symmetric = self
            .store_all_ang_sym(gact, Some(axis))
            .into_iter()
            .any(|(g, _)| self.same_class(g, goth));
        assert!(
            !symmetric,
            "the prune(14) of a second axis in DCM2_prune_part_symmetries (0xa9bf00) comes with task B.4"
        );
        false
    }

    /// `DCM2_g_node_util::midway_point(a, b, null, &line, null, &d)` (0x609e60) with no stack. O(b²) in the bonds of
    /// the two nodes.
    ///
    /// 1. If `a` and `b` have the same identity class (more than 0), null.
    /// 2. The line L of `line_through_points(a, b, &h1, &h2, false)` (0x5f18d0, also the passive bonds): the first
    ///    line at the other end of a COINCIDENT bond h1 of `a` (from the top) with a COINCIDENT bond h2 of `b` to its
    ///    class. With no line, null. If the two d nodes of h1 and h2 are passive (`DCM2_d_node::passive`, slot 106:
    ///    the two bonds of each one), null.
    /// 3. The axis X of `axis_of_pair(a, b, &h, null)` (0x609c80): the axis of the first bond h (from the top) of
    ///    `collect_active_symmetries(a)` whose star partner has the class of `b` or is concentric to `b`. For a line
    ///    `a` the original reads the direction of X, and without a vector it does not use it. With no bond, null.
    /// 4. The result is the intersection point of X and L (`DCM2_g_node::intersection_point`).
    pub(super) fn midway_point(&self, a: Id<GNode>, b: Id<GNode>) -> Option<Midway> {
        if self.same_class(a, b) {
            return None;
        }
        let first = self.all_bonds_stack(a, ConstraintKind::COINCIDENT);
        let second = self.all_bonds_stack(b, ConstraintKind::COINCIDENT);
        let (line, h1, h2) = first.iter().find_map(|&h| {
            let line = self.other_node(h);
            let c = self.g_nodes[line].identity_class;
            if self.geometry(line).kind != GeometryKind::LINE || second.is_empty() || c <= 0 {
                return None;
            }
            second
                .iter()
                .find(|&&k| self.g_nodes[self.other_node(k)].identity_class == c)
                .map(|&k| (line, h, k))
        })?;
        let d_passive = |h: Id<Bond>| {
            let first = self.d_nodes[self.bonds[h].d_node].bonds[0];
            let pair = self.bonds[first]
                .pair
                .expect("a bond of a d node has the other bond (+64)");
            self.bonds[first].passive && self.bonds[pair].passive
        };
        if d_passive(h1) && d_passive(h2) {
            return None;
        }
        let mut flagged = HashSet::new();
        let mut symmetries = Vec::new();
        self.collect_active_symmetries(a, &mut flagged, &mut symmetries);
        let h = symmetries.into_iter().rev().find(|&h| {
            let partner = self.star_partner(h);
            self.same_class(partner, b) || self.concentric(partner, b)
        })?;
        let axis_d = self.bonds[h].d_node;
        let axis = self.star_axis(axis_d);
        let (point, _, _) = self.intersection_point(axis, line)?;
        Some(Midway { point, line, axis_d })
    }

    /// The static `prune_symmetry_from_midpoint_from_vertex(a1, a2, a3)` (0xa8d4b0). The result is 0 in each path of
    /// the port. O(b³).
    ///
    /// For each SYMMETRY bond of `a1` (`store_all_active_symm(null, null)`), from the top, whose star partner P does not
    /// have the class of `a2`: with M1 = `midway_point(a1, P)`, M2 = `midway_point(a2, P)` (with its line L2), and M3 =
    /// `midway_point(a3, M1)` (with its line L3 and the d node D3 of its axis), if L3 is parallel to L2 and the two
    /// lines do not have the same class, D3 gets slot 58 (`prune(14)`).
    ///
    /// # Panics
    ///
    /// At the `prune(14)`: task B.4.
    fn prune_symmetry_from_midpoint_from_vertex(&self, a1: Id<GNode>, a2: Id<GNode>, a3: Id<GNode>) -> bool {
        let mut bonds = Vec::new();
        self.store_all_active_symm(a1, None, None, &mut bonds);
        for &h in bonds.iter().rev() {
            let partner = self.star_partner(h);
            if self.same_class(partner, a2) {
                continue;
            }
            let Some(m1) = self.midway_point(a1, partner) else {
                continue;
            };
            let Some(m2) = self.midway_point(a2, partner) else {
                continue;
            };
            let Some(m3) = self.midway_point(a3, m1.point) else {
                continue;
            };
            let acts = self.g_parallel(m3.line, m2.line) && !self.same_class(m3.line, m2.line);
            assert!(
                !acts,
                "the prune(14) of the d node {:?} in prune_symmetry_from_midpoint_from_vertex (0xa8d4b0) comes with \
                 task B.4",
                m3.axis_d
            );
        }
        false
    }

    /// The static `prune_angle_centre_loop1(a1, a2, a3)` (0xa8cdf0). O(b⁴) in the SYMMETRY bonds of the walk.
    ///
    /// Each active SYMMETRY bond of `a2` with the partner P (not of the class of `a1`) and a d node D with slot 303
    /// whose axis is parallel to `a3`. Each active SYMMETRY bond of P with the partner Q (not of the class of `a2`)
    /// whose d node has slot 304 and an axis Y perpendicular to `a3`. Each active SYMMETRY bond of Q with the partner R
    /// (not of the class of P) and a d node E with slot 303 whose axis is parallel to `a3`. If an active SYMMETRY bond
    /// of R has a partner of the class of `a1`, slot 304, and an axis of the class of Y, then E gets slot 268 and the
    /// result is 1. Each walk reads its stack from the top.
    fn prune_angle_centre_loop1(&mut self, a1: Id<GNode>, a2: Id<GNode>, a3: Id<GNode>) -> bool {
        let mut result = false;
        for h in self.active_of_kind(a2, ConstraintKind::SYMMETRY) {
            let p = self.star_partner(h);
            let d = self.bonds[h].d_node;
            if self.same_class(p, a1) || !self.active_angle_component(d) || !self.g_parallel(self.star_axis(d), a3) {
                continue;
            }
            for k in self.active_of_kind(p, ConstraintKind::SYMMETRY) {
                let q = self.star_partner(k);
                let dk = self.bonds[k].d_node;
                if self.same_class(q, a2) || !self.active_centre_component(dk) {
                    continue;
                }
                let y = self.star_axis(dk);
                if !self.perpendicular(y, a3) {
                    continue;
                }
                for e in self.active_of_kind(q, ConstraintKind::SYMMETRY) {
                    let r = self.star_partner(e);
                    let de = self.bonds[e].d_node;
                    if self.same_class(r, p)
                        || !self.active_angle_component(de)
                        || !self.g_parallel(self.star_axis(de), a3)
                    {
                        continue;
                    }
                    let closes = self.active_of_kind(r, ConstraintKind::SYMMETRY).into_iter().any(|f| {
                        let df = self.bonds[f].d_node;
                        self.same_class(self.star_partner(f), a1)
                            && self.active_centre_component(df)
                            && self.same_class(self.star_axis(df), y)
                    });
                    if closes {
                        self.prune_star_angle_component(de);
                        result = true;
                    }
                }
            }
        }
        result
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::list::move_to_list;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// The two shapes `ends` symmetric about the line 3 (the x axis), with the parallel classes `classes` (+148) of
    /// the two ends and the axis, and the identity classes 1, 2, and 3. The star d node of the axis (the type 41) goes
    /// into the system dimension list of the partition. The result is the system, the g nodes, and that d node.
    fn star(ends: [Shape; 2], classes: [i32; 3]) -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (a, shape) in (1..).zip([ends[0], ends[1], Shape::Line([0.0, 0.0], [1.0, 0.0])]) {
            s.app.shapes.insert(a, shape);
        }
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        for ((class, &x), parallel) in (1..).zip(&g).zip(classes) {
            s.g_nodes[x].identity_class = class;
            s.g_nodes[x].classes[0] = parallel;
        }
        s.app.dimensions.insert(10, (DType::Symmetric, 0.0));
        let d = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]).expect("a SYMMETRIC");
        s.prepare_symmetric_for_resolve(d, true);
        let d3 = s.star_d_nodes(s.d_nodes[d].star.expect("the star"))[2];
        let p = s.partition_of(g[0]);
        let list = s.partitions[p].system_dimensions;
        move_to_list(&mut s.d_nodes, &mut s.d_lists, d3, Some(list), None);
        (s, g, d3)
    }

    #[test]
    fn two_parallel_lines_prune_the_angle_component_of_their_own_star() {
        let line = |x: f64| Shape::Line([x, 0.0], [0.0, 1.0]);
        let (mut s, g, d3) = star([line(1.0), line(2.0)], [-2, -2, 2]);
        assert!(s.active_angle_component(d3));
        let p = s.partition_of(g[0]);
        assert!(s.prune_part_symmetries(p), "prune_angle_parts gives 1");
        assert!(!s.active_angle_component(d3), "slot 268 makes the component 1");
        assert!(s.active_centre_component(d3));
    }

    #[test]
    fn two_points_keep_the_components_of_their_star() {
        let (mut s, g, d3) = star([Shape::Point([0.5, 1.0]), Shape::Point([0.5, -1.0])], [0, 0, 2]);
        let p = s.partition_of(g[0]);
        assert!(!s.prune_part_symmetries(p));
        assert!(s.active_angle_component(d3) && s.active_centre_component(d3));
    }

    #[test]
    fn the_rate_of_a_part_adds_28_minus_the_type() {
        let (s, g, _) = star([Shape::Point([0.5, 1.0]), Shape::Point([0.5, -1.0])], [0, 0, 2]);
        let h = s.active_of_kind(g[0], crate::model::kinds::ConstraintKind::SYMMETRY)[0];
        let n = f64::from(s.globals.geometry_counter);
        let sum = f64::from(s.creation_number(g[0]).unwrap() + s.creation_number(g[1]).unwrap());
        assert_eq!(s.rate_part(h).to_bits(), (sum / (n + n + 1.0) + 28.0).to_bits());
    }
}
