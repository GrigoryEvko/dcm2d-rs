//! The slots of the directed d node and of its support d nodes that the solve calls after the construction.
//!
//! Measured with `gdb` in `x2_fixed_direction` (breakpoints on each slot of the two vtables): `mark_unresolvable`
//! (slot 211) from `DCM2_mark_unresolvable_directed_distances` in `prune_overconstrained`, `reset_for_compute`
//! (slot 189) two times, `set_output_status` (slot 43) from `process_statuses`, `measure_support_hp_dist` (slot
//! 167) with two `support_help_point` (slot 260 of the supports) from `satisfied` of the original DISTANCE, and
//! `update_help_points` (slot 194) from `tidy_up`. The other slots got no hit.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::{DirectedClass, not_ported};
use crate::measure::dimension_points::gm_near_point;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::nodes::{DNode, FixedState, GNode};
use crate::system::{Partition, System};

/// The slots that `DCM2_directed_d_node` (vtable 0xdb94e0) replaces in the vtable of `DCM2_d_node` (0xdb7590), read
/// with `gdb`: (slot, name, address). The destructors (slots 0 and 1) are not in the table.
pub const DIRECTED_D_OVERRIDES: [(u16, &str, u32); 14] = [
    (43, "DCM2_directed_d_node::set_output_status", 0x3f_ebd0),
    (51, "DCM2_directed_d_node::initialise", 0x41_4ae0),
    (72, "DCM2_directed_d_node::originating", 0x41_6d70),
    (80, "DCM2_directed_d_node::directed_d_node", 0x41_6d90),
    (130, "DCM2_directed_d_node::application_partner", 0x41_6da0),
    (149, "DCM2_directed_d_node::export_dependencies", 0x36_1400),
    (150, "DCM2_directed_d_node::export_class", 0x36_1d50),
    (151, "DCM2_directed_d_node::export_name", 0x41_6db0),
    (159, "DCM2_directed_d_node::originating_d", 0x41_6d80),
    (166, "DCM2_directed_d_node::directed", 0x3f_e3a0),
    (167, "DCM2_directed_d_node::measure_support_hp_dist", 0x3f_fa40),
    (189, "DCM2_directed_d_node::reset_for_compute", 0x3f_eaa0),
    (194, "DCM2_directed_d_node::update_help_points", 0x3f_ff40),
    (211, "DCM2_directed_d_node::mark_unresolvable", 0x41_4190),
];

/// The pushes of `coi_to_parallel_fixed_line` (0x403c70): the two g nodes of the g stack and the d nodes of the d
/// stack, each in the sequence of the pushes.
pub type StackPushes = ([Id<GNode>; 2], Vec<Id<DNode>>);

/// The slots that `DCM2_directed_support_d_node` (vtable 0xdb9f50) replaces, read with `gdb`: (slot, name,
/// address).
pub const SUPPORT_D_OVERRIDES: [(u16, &str, u32); 6] = [
    (72, "DCM2_directed_support_d_node::originating", 0x41_6dd0),
    (151, "DCM2_directed_support_d_node::export_name", 0x41_6df0),
    (159, "DCM2_directed_support_d_node::originating_d", 0x41_6de0),
    (260, "DCM2_directed_support_d_node::support_help_point", 0x41_6210),
    (261, "DCM2_directed_support_d_node::classify_help_point_type", 0x3f_e3b0),
    (286, "DCM2_directed_support_d_node::directed_support_d_node", 0x41_6dc0),
];

impl<F: Application> System<F> {
    /// The stop of `stop_at_override` for the two classes of a directed distance. O(k) in the rows of the tables.
    ///
    /// # Panics
    ///
    /// If the class of `d` replaces `slot` ([`DIRECTED_D_OVERRIDES`] and [`SUPPORT_D_OVERRIDES`]): task B.4 (part
    /// p).
    pub(crate) fn stop_at_directed_override(&self, d: Id<DNode>, slot: u16) {
        let table: &[(u16, &str, u32)] = match self.d_nodes[d].directed_class {
            Some(DirectedClass::Directed { .. }) => &DIRECTED_D_OVERRIDES,
            Some(DirectedClass::Support { .. }) => &SUPPORT_D_OVERRIDES,
            _ => return,
        };
        if let Some(&(_, name, address)) = table.iter().find(|o| o.0 == slot) {
            not_ported(&format!("{name} (slot {slot})"), address, "B.4 (part p)");
        }
    }

    /// The directed d node and the two supports of the directed d node `d`. O(1).
    pub(super) fn directed_parts(&self, d: Id<DNode>) -> (Id<DNode>, [Id<DNode>; 2]) {
        match self.d_nodes[d].directed_class {
            Some(DirectedClass::Directed {
                original,
                supports: [Some(s1), Some(s2)],
                ..
            }) => (original, [s1, s2]),
            other => panic!("a directed d node with two supports, not {other:?}"),
        }
    }

    /// The g nodes of the two bonds of `d`. O(1).
    fn ends_of(&self, d: Id<DNode>) -> [Id<GNode>; 2] {
        self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node)
    }

    /// `DCM2_mark_unresolvable_directed_distances(system_dimension_list)` (0x6b1dc0) of `prune_overconstrained`
    /// (0x644410, the decompiled line 1637): from the head, each directed d node (slot 166) with an active bond gets
    /// slot 211 ([`Self::mark_directed_unresolvable`]). O(d) in the d nodes, plus the walks.
    ///
    /// # Panics
    ///
    /// As [`Self::mark_directed_unresolvable`].
    pub fn mark_unresolvable_directed_distances(&mut self, p: Id<Partition>) {
        let list = self.partitions[p].system_dimensions;
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            let [h1, h2] = self.d_nodes[d].bonds;
            if self.d_is_directed(d) && !(self.bonds[h1].passive && self.bonds[h2].passive) {
                self.mark_directed_unresolvable(d);
            }
        }
    }

    /// `DCM2_directed_d_node::mark_unresolvable()` (slot 211, 0x414190). O(n + b) for the walks.
    ///
    /// With no variable of the original DISTANCE (+312): F1 = `find_fixed_in_set(L1, 3)` and the parallel class of F1
    /// and L1 (`DCM2_g_node::parallel`, [`Self::same_parallel_class`]), then the same for F2 and L2. Then
    /// `coi_to_parallel_fixed_line` of the second end of each support with F1 and F2, onto two shared stacks. Only if
    /// the two give `true`, slot 29 (`set_status`) gives the original the status `NOT_RESOLVABLE`, then each d node of
    /// the d stack from its top, and slot 29 of each g node of the g stack from its top gets the status 2. The
    /// manager of the port has no `evaluation_exit_opportunity` of its own, thus the status `NOT_RESOLVABLE` has no
    /// other effect.
    ///
    /// Measured with `gdb` in `x2_fixed_direction`: F1 and F2 are the fixed line F, the two parallel tests are true,
    /// and the first `coi_to_parallel_fixed_line` gives `false`.
    ///
    /// # Panics
    ///
    /// As the called functions.
    pub fn mark_directed_unresolvable(&mut self, d: Id<DNode>) {
        let (original, [s1, s2]) = self.directed_parts(d);
        if self.dimension_has_variable(original) {
            return;
        }
        let [l1, l2] = self.ends_of(d);
        let Some(f1) = self.find_fixed_in_set(l1, &mut Vec::new()) else {
            return;
        };
        if !self.same_parallel_class(f1, l1) {
            return;
        }
        let Some(f2) = self.find_fixed_in_set(l2, &mut Vec::new()) else {
            return;
        };
        if !self.same_parallel_class(f2, l2) {
            return;
        }
        let Some((g1, d1)) = self.coi_to_parallel_fixed_line(self.ends_of(s1)[1], f1) else {
            return;
        };
        let Some((g2, d2)) = self.coi_to_parallel_fixed_line(self.ends_of(s2)[1], f2) else {
            return;
        };
        let status = crate::model::status::NodeStatus::NotResolvable as i32;
        self.set_d_status(original, status);
        for &x in d1.iter().chain(&d2).rev() {
            self.set_d_status(x, status);
        }
        for &g in g1.iter().chain(&g2).rev() {
            self.set_node_status(g, status);
        }
    }

    /// `DCM2_g_node::find_fixed_in_set(3, flag)` (0x5f3da0): a fixed node (+140 is 0) that the d nodes with the
    /// property bit 3 (+284, PARALLEL and PERPENDICULAR) join to `g`. O(n + b) for the walk.
    ///
    /// A node with the flag gives `None`, and a fixed node gives itself. Else the node gets the flag, and the walk
    /// reads the active bonds from the head. The first partner with a result gives the result. The flag goes at the
    /// return, thus the flags mark only the nodes of the present path (`path`).
    ///
    /// With the bond type 3 and no result from the bonds, slot 13 of the node data (+120) gives the base B of the
    /// offset tree (`offset_base`, 0x2813f0 for each node data other than the offset data: the node itself). The walk
    /// goes to B, and then to each offset node of the list +192 of B ([`GNode::offsets`]). For a node that is not
    /// an offset node, B is the node, which has the flag, thus only the offset list can give a result.
    ///
    /// # Panics
    ///
    /// For an offset node: `DCM2_offset_g_node_data::offset_base` (0x769730) comes with task B.4 (part p).
    pub fn find_fixed_in_set(&self, g: Id<GNode>, path: &mut Vec<Id<GNode>>) -> Option<Id<GNode>> {
        if path.contains(&g) {
            return None;
        }
        if self.g_nodes[g].fixed == FixedState::FIXED {
            return Some(g);
        }
        path.push(g);
        let found = self.find_fixed_in_set_from(g, path);
        path.pop();
        found
    }

    /// The steps of [`Self::find_fixed_in_set`] after the flag of `g`: the bonds, then the offset tree. O(n + b).
    fn find_fixed_in_set_from(&self, g: Id<GNode>, path: &mut Vec<Id<GNode>>) -> Option<Id<GNode>> {
        for h in self.active_bonds(g) {
            if self.d_nodes[self.bonds[h].d_node].properties & (1 << 3) == 0 {
                continue;
            }
            if let Some(found) = self.find_fixed_in_set(self.partner(h), path) {
                return Some(found);
            }
        }
        if self.g_nodes[g].offset_parent.is_some() {
            not_ported(
                "DCM2_offset_g_node_data::offset_base in find_fixed_in_set",
                0x76_9730,
                "B.4 (part p)",
            );
        }
        self.g_nodes[g]
            .offsets
            .iter()
            .find_map(|&offset| self.find_fixed_in_set(offset, path))
    }

    /// `coi_to_parallel_fixed_line(g, F, &g stack, &d stack)` (0x403c70): a COINCIDENT that joins `g` to a line L
    /// with a fixed direction that is parallel to F. The result is `None` (`false`), or the pushes of the two stacks:
    /// `g` and L onto the g stack, and the d nodes onto the d stack, in the sequence of the pushes. O(b²) in the
    /// COINCIDENT bonds.
    ///
    /// The active COINCIDENT bonds of `g` (`store_all_active(6)`, 0x5ea880) come from the last push. For a partner L
    /// that is a line (each other partner gives the next bond), the direction e of L is:
    ///
    /// - With a fixed set of L (`DCM2_g_node::fixed_set`, 0x5e6aa0): slot 52 (`direction(true, true)`) of the fixed
    ///   set.
    /// - Else the active COINCIDENT bonds of L, from the last push, give the fixed points of L (the geometry type 0,
    ///   +140 is 0). The first is p1 with its d node s1. A second point p2 with the identity class (+144) of p1, if
    ///   it is more than 0, is skipped. Else e = p1 − p2 (the positions of slot 50), and s2 is its d node. If L > |e|
    ///   (the linear resolution, `comisd`, thus a NaN continues), or with less than two points, the next bond of `g`
    ///   follows. Else e = `D3U_normalise(e)`.
    ///
    /// If |e × f| > A for the direction f of F (slot 172, the angular resolution A, a NaN continues), the next bond
    /// follows. Else the pushes are `g` and L, then the COINCIDENT of `g` and L, s1, and s2 (s1 and s2 only from the
    /// fixed points), and the result is `true`.
    ///
    /// Measured with `gdb` in `x2_fixed_direction`: the point p1 has one COINCIDENT (the support with L1), and L1 has
    /// one fixed point (p1). The result is `false`.
    #[must_use]
    pub fn coi_to_parallel_fixed_line(&self, g: Id<GNode>, fixed: Id<GNode>) -> Option<StackPushes> {
        let view = self.bond_globals().view;
        let (linear, angular) = (self.globals.resolutions.linear, self.globals.resolutions.angular);
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut bonds);
        for &h in bonds.iter().rev() {
            let line = self.partner(h);
            if self.geometry(line).kind != GeometryKind::LINE {
                continue;
            }
            let mut d_pushes = vec![self.bonds[h].d_node];
            let direction = match self.fixed_set_node(line, None) {
                Some(set) => self.bond_geometry(set).direction(&view),
                None => {
                    let Some((e, s1, s2)) = self.direction_of_two_fixed_points(line, linear) else {
                        continue;
                    };
                    d_pushes.extend([s1, s2]);
                    e
                }
            };
            let f = self.bond_geometry(fixed).direction(&view);
            if direction.cross(f).abs() > angular {
                continue;
            }
            return Some(([g, line], d_pushes));
        }
        None
    }

    /// The direction of the line `line` from two of its fixed points, with the d nodes of the two points: the steps of
    /// [`Self::coi_to_parallel_fixed_line`] for a line with no fixed set. `None` for less than two points, or for two
    /// points nearer than `linear`. O(b) in the COINCIDENT bonds of the line.
    fn direction_of_two_fixed_points(&self, line: Id<GNode>, linear: f64) -> Option<(Vec2, Id<DNode>, Id<DNode>)> {
        let view = self.bond_globals().view;
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(line, ConstraintKind::COINCIDENT, None, &mut bonds);
        let mut first: Option<(Id<GNode>, Id<DNode>)> = None;
        for &q in bonds.iter().rev() {
            let p = self.partner(q);
            if self.geometry(p).kind != GeometryKind::POINT || self.g_nodes[p].fixed != FixedState::FIXED {
                continue;
            }
            let Some((p1, s1)) = first else {
                first = Some((p, self.bonds[q].d_node));
                continue;
            };
            let class = self.g_nodes[p1].identity_class;
            if class > 0 && class == self.g_nodes[p].identity_class {
                continue;
            }
            // The original reads the second point first.
            let second = self.bond_geometry(p).value(&view);
            let e = self.bond_geometry(p1).value(&view) - second;
            if linear > e.length() {
                return None;
            }
            return Some((e.normalised(), s1, self.bonds[q].d_node));
        }
        None
    }

    /// The test of `DCM2_directed_d_node::reset_for_compute(a1)` (slot 189, 0x3feaa0) after the base
    /// `DCM2_d_node::reset_for_compute` (0x3fe9c0). O(p) in the p nodes of the two ends.
    ///
    /// For the end i of the original DISTANCE (+312), with the support s of the same side (+320, then +328): if the
    /// end has a fixed p node for the original (`DCM2_g_node::parameter_node`, +248 is 0) and a fixed p node for s,
    /// the help point of the end of the original data (`enquire_help_point`) goes to the internal dimension of s
    /// (slot 21 of +136), and s gets slot 189 with `false`. Else the end does not change.
    ///
    /// # Panics
    ///
    /// For an end with the two fixed p nodes (`enquire_help_point`, slot 21 of the internal dimension, and slot 189 of
    /// the support): task B.4 (part p).
    pub fn check_directed_reset_for_compute(&self, d: Id<DNode>) {
        let (original, supports) = self.directed_parts(d);
        let fixed = |g: Id<GNode>, x: Id<DNode>| {
            self.g_parameter_node(g, x)
                .is_some_and(|p| self.p_nodes.nodes[p].fixed == FixedState::FIXED)
        };
        for (g, s) in self.ends_of(original).into_iter().zip(supports) {
            if fixed(g, original) && fixed(g, s) {
                not_ported(
                    "the help point of a fixed p node in DCM2_directed_d_node::reset_for_compute",
                    0x3f_eaa0,
                    "B.4 (part p)",
                );
            }
        }
    }

    /// `DCM2_directed_d_node::set_output_status(s, flagged)` (slot 43, 0x3febd0). The function ignores `s`. O(1).
    ///
    /// Let X be the node with the smallest internal status (`DCM2_s_node::status`, signed compares) of the directed
    /// d node, the first support (+320), the second support (+328), and +336 (null on the ported path). Slot 43 of the
    /// original DISTANCE (+312) gets `dcm_status()` of X. If that status is 5 or less, slot 29 (`set_status`) of the
    /// two ends of the original gets it. The directed d node itself does not get a public status.
    ///
    /// Measured with `gdb` in `x2_fixed_direction`: the call with 11, then
    /// `DCM2_v_node::set_output_status(original, 11)` (0xb854d0). The original DISTANCE gets four such calls, each
    /// with 11: `set_list_output_statuses` (0x648030) of the dimension list, this slot 43 in the walk of the system
    /// dimension list, `set_list_output_statuses` of the dimension list again, and
    /// `DCM2_d_node::correct_pruned_output_status` (0x4154f0, return address 0x41554d) at the end of
    /// `process_statuses`, because its two bonds are passive (`system/midpoint.rs`).
    pub fn directed_set_output_status(&mut self, d: Id<DNode>) {
        let (original, supports) = self.directed_parts(d);
        let k = super::super::edit::status_slot(self.globals.apply_state.0);
        let status = |s: &Self, x: Id<DNode>| s.d_nodes[x].s_status[k];
        let (mut best, mut lowest) = (d, status(self, d));
        for s in supports {
            if status(self, s) < lowest {
                (best, lowest) = (s, status(self, s));
            }
        }
        let s = self.d_dcm_status(best);
        self.set_d_output_status(original, s);
        if lowest <= 5 {
            for g in self.ends_of(original) {
                self.set_node_status(g, lowest);
            }
        }
    }

    /// `DCM2_directed_d_node::update_help_points()` (slot 194, 0x3fff40): the help points of the data of the
    /// original DISTANCE. An end with no help point (`help_point_available`, the type mask 0x3C107C) does not change.
    /// O(1).
    ///
    /// # Panics
    ///
    /// For an end with a help point (`support_help_point`, `set_help_point`, and `set_help_vector`): task B.4 (part
    /// p).
    pub fn directed_update_help_points(&self, d: Id<DNode>) {
        let (original, _) = self.directed_parts(d);
        let data = &self.d_nodes[original].data;
        for (k, g) in self.ends_of(original).into_iter().enumerate() {
            if crate::construct::ellipse::help_point_available_at(data, k == 0, self.geometry(g).kind) {
                not_ported(
                    "the help points of DCM2_directed_d_node::update_help_points",
                    0x3f_ff40,
                    "B.4 (part p)",
                );
            }
        }
    }

    /// `DCM2_d_node::measure_directed_distance(&m, a2, null, null)` (0x4157f0) of the original DISTANCE `d`, from
    /// slot 93 (`measure_dimension`). The result is the flag and m. O(1).
    ///
    /// With a directed d node (+272), the result of its slot 167 ([`Self::measure_support_hp_dist`]) with the
    /// direction of the record. Else [`Self::dm_measured_directed_distance`] of the two ends. The argument a2 only goes
    /// to slot 167, which does not read it, thus the two options of `satisfied` give the same measure. With the result
    /// `false`, the original does not write m, and the callers of the port do not read it.
    ///
    /// A d node with no directed d node (an internal directed dimension of the auto-dimension) gets
    /// [`Self::dm_measured_directed_distance`].
    ///
    /// # Panics
    ///
    /// For a reference line (the types 2 and 3): task B.4 (part p). Also for the panics of
    /// [`Self::dm_measured_directed_distance`].
    pub fn measure_directed_distance(&self, d: Id<DNode>) -> (bool, f64) {
        let (kind, direction) = self.d_directed_distance(d);
        if kind != super::FIXED_DIRECTION {
            not_ported(
                "measure_directed_distance with a reference line",
                0x41_57f0,
                "B.4 (part p)",
            );
        }
        match self.directed_d_node_of(d) {
            Some(directed) => self.measure_support_hp_dist(directed, direction),
            None => self.dm_measured_directed_distance(d, direction),
        }
    }

    /// `DCM2_dm_measured_directed_distance(G1, G2, data, u, &m, null, null)` (0x391320) of the d node `d` with no
    /// construction. O(1).
    ///
    /// `dm_directed_help_vectors(u, G1, G2)` ([`Self::directed_help_vectors`]) gives the flag and h1 and h2. With the
    /// flag, û = `D3U_normalise(u)` (0xb5f8e0, [`Vec2::normalised`]), m = h2 · û − h1 · û (two `operator%` and then
    /// the difference), and the dd alignment state of the data (+56) changes m as in
    /// [`Self::measure_support_hp_dist`]: 2 gives −m, 0 and 3 give |m|.
    pub fn dm_measured_directed_distance(&self, d: Id<DNode>, u: Vec2) -> (bool, f64) {
        let (measured, h1, h2) = self.directed_help_vectors(d, u);
        if !measured {
            return (false, 0.0);
        }
        let unit = u.normalised();
        let m = h2.dot(unit) - h1.dot(unit);
        let m = match self.d_nodes[d].data.dd_alignment_state {
            2 => -m,
            0 | 3 => m.abs(),
            _ => m,
        };
        (true, m)
    }

    /// `DCM2_directed_d_node::measure_support_hp_dist(&m, a2, u, null, null)` (slot 167, 0x3ffa40). O(1).
    ///
    /// 1. `chirality_changed` (0x3ff850) of a support is `false` for a type other than TANGENT.
    /// 2. q1: slot 260 of the first support (`support_help_point`, 0x416210) gives `false` with no help point
    ///    (`n_help_points` is not 1). An existing support of `constrain_to_existing_line` has the base slot 260
    ///    (0x3fe300), which always gives `false`. Then `DCM2_gm_near_point(&r, &q1, G1, L1, &f)` with G1 the first end of the
    ///    original and L1 the first end of the directed d node ([`gm_near_point`]). q2 is the same for the second
    ///    ends.
    /// 3. m = (q2 − q1) · û (`operator%`), with û = `D3U_normalise(u)` (0xb5f8e0, [`Vec2::normalised`]).
    /// 4. The dd alignment state of the original data (+56): 2 gives −m, 0 and 3 give |m|, and the other values m.
    /// 5. The result is the opposite of the flag f of the second near point. The two calls of `DCM2_gm_near_point`
    ///    write one flag (the address rsp+7, read in the disassembly), and that function (0x5ccef0) writes 0 into the
    ///    flag before the near point. Thus the flag of the first near point has no effect.
    ///
    /// Measured with `gdb` in `x2_fixed_direction`: û = (0, 1) and m = 1.0 (0x3ff0000000000000).
    ///
    /// # Panics
    ///
    /// For a TANGENT support and for a support with a help point: task B.4 (part p). With a help point of the second
    /// support, the original does not do the second call, thus the flag of the first call is the result.
    pub fn measure_support_hp_dist(&self, d: Id<DNode>, u: Vec2) -> (bool, f64) {
        let (original, supports) = self.directed_parts(d);
        let view = self.bond_globals().view;
        let linear = self.globals.resolutions.linear;
        let ends = self.ends_of(original);
        let lines = self.ends_of(d);
        let mut near = [Vec2::ZERO; 2];
        // The two calls write one flag (rsp+7 at 0x3ffc16 and 0x3ffc6e), and `DCM2_gm_near_point` writes 0 into it
        // first. Thus the flag of the second call is the result.
        let mut failed = false;
        for k in 0..2 {
            let s = supports[k];
            if self.d_nodes[s].kind == ConstraintKind::TANGENT {
                not_ported("chirality_changed of a TANGENT support", 0x3f_f850, "B.4 (part p)");
            }
            // Slot 260 of an existing support that is not a `DCM2_directed_support_d_node` is the base function
            // (0x3fe300), which gives 0.
            let own = matches!(self.d_nodes[s].directed_class, Some(DirectedClass::Support { .. }));
            if own && self.d_nodes[s].data.help_points.contains(&true) {
                not_ported(
                    "support_help_point of a support with a help point",
                    0x41_6210,
                    "B.4 (part p)",
                );
            }
            let (_, q, f) = gm_near_point(
                &self.bond_geometry(ends[k]),
                &self.bond_geometry(lines[k]),
                &view,
                linear,
            );
            near[k] = q;
            failed = f;
        }
        let m = (near[1] - near[0]).dot(u.normalised());
        let m = match self.d_nodes[original].data.dd_alignment_state {
            2 => -m,
            0 | 3 => m.abs(),
            _ => m,
        };
        (!failed, m)
    }

    /// The satisfied test (`DCM2_d_node::satisfied`, 0x40f150) of a DISTANCE with a directed record and the target
    /// `t`: slot 93 gives m through [`Self::measure_directed_distance`], and the result is L > ||m| − |t|| for the
    /// linear resolution L. Two point ends have no half space and no minimum distance root. O(1).
    ///
    /// The signed test (the decompiled lines 481 thru 490): if the type of the data (+8) is DISTANCE and the dd
    /// alignment state (+56) is 1 or 2, t' is t with the flag [`flags::NOT_NEGATIVE`](crate::model::dimension::flags)
    /// (bit 0x20 of the byte +123), else −t. Then the result also needs L > |m − t'|.
    ///
    /// Measured with `gdb` in `x2_fixed_direction`: slot 93 gives `true` and m = 1.0, and `satisfied` gives `true`.
    ///
    /// # Panics
    ///
    /// For a measure that gives `false`, and for an end that is not a point: task B.4 (part p).
    pub fn directed_distance_satisfied(&self, d: Id<DNode>, t: f64) -> bool {
        if self
            .ends_of(d)
            .iter()
            .any(|&g| self.geometry(g).kind != GeometryKind::POINT)
        {
            not_ported(
                "satisfied of a directed distance with an end that is not a point",
                0x40_f150,
                "B.4 (part p)",
            );
        }
        let (measured, m) = self.measure_directed_distance(d);
        if !measured {
            not_ported(
                "satisfied of a directed distance with no measure",
                0x40_f150,
                "B.4 (part p)",
            );
        }
        let linear = self.globals.resolutions.linear;
        let unsigned = linear > (m.abs() - t.abs()).abs();
        let data = &self.d_nodes[d].data;
        if data.kind != ConstraintKind::DISTANCE || !matches!(data.dd_alignment_state, 1 | 2) {
            return unsigned;
        }
        let target = if data.flags & crate::model::dimension::flags::NOT_NEGATIVE != 0 {
            t
        } else {
            -t
        };
        linear > (m - target).abs() && unsigned
    }
}
