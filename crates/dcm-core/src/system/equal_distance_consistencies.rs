//! `DCM2_prune_equal_distance_consistencies(unknown_list, system_dimension_list, count)` (0x8d0f00), decompiled line
//! 1682 of `prune_overconstrained`, after `DCM2_prune_overconstrained_circle_and_ellipse_cases` and one abort test.
//! The caller does not read the result.
//!
//! The function calls about 110 rules. Each rule prunes internal equal distances that other bonds make redundant.
//! The port has the frame of the function (the walks, the flags, and the dispatch by the geometry type) and the
//! rules in the table that follows. Each other rule is not ported, and the port uses the result 0 for it.
//!
//! Measured with `gdb` (task B.4, part x): a breakpoint on `DCM2_d_node::prune` (0x4145f0),
//! `DCM2_equal_dimension_handler::prune` (0x46e940), `make_passive` (0x4077b0), the three `make_constraint`
//! functions, the d node constructor (0x405980), `DCM2_g_node::set_status` (0x930f20), and the read callbacks of the
//! application frustum (0x5414a0 thru 0x542040), only in the calls of 0x8d0f00. The probe ran each generated model
//! (size 30) with an EQUAL_DISTANCE that does not agree in the baseline of the two profiles (2953 `comsol` and 3245
//! `cad` models). The rules in the table are the only rules with a hit. Each other rule changes no node and reads no
//! geometry in these models. A `comsol` model has no part child, thus no read.
//!
//! | Rule | Where | Hits (models) | Port |
//! |---|---|---|---|
//! | `DCM2_prune_equal_distance_case_1` (0x8728f0) | each line with two COINCIDENT bonds or more | 1332 prunes (108 `comsol`), 1667 prunes and 28 reads (73 `cad`) | [`System::ed_case_1`] |
//! | `DCM2_prune_equal_distance_case_29` (0x88f4f0) | each circle | 213 reads (27 `cad`) | [`System::ed_case_29`] |
//! | `DCM2_prune_equal_distance_case_p87` (0x8b2cd0) | each point of the last walk | 865 reads (89 `cad`) | [`System::ed_case_p87`] |
//! | `DCM2_prune_equal_distance_case_13` (0x8772e0) | each internal distance of `system_dimension_list` | 110 reads (5 `cad`: 8486, 17003, 18224, 18654, 19122) | [`System::ed_case_13`] |
//! | `DCM2_prune_equal_distance_case_14` (0x881a50) | the same | 92 reads in `trace_poly` (8 `cad`) | [`System::ed_case_14`], a stop at `trace_poly` |
//! | `DCM2_prune_equal_distance_case_p96` (0x8b2e90) | each point | 20 reads (3 `cad`) | [`System::ed_case_p96`] |
//! | `DCM2_prune_equal_distances_between_parallel_lines` (0x87eae0) | each equal size | 2 prunes (`cad` 11569) | [`System::ed_between_parallel_lines`] |
//! | `DCM2_prune_equal_distance_case_6` (0x874570) | each line | the `matrix` seeds 19, 57, 73, 74, 78, and 89 (task C.1ne) | `ed_case_6` (module `equal_distance_symmetric`) |
//! | `DCM2_prune_equal_distance_case_94` (0x89eda0) | each circle with a COINCIDENT bond | a `matrix` model of task C.1ne | `ed_case_94` (the same module) |
//! | `DCM2_prune_equal_distance_case_28` (0x88f160) | each circle | a `matrix` model of task C.1ne | `ed_case_28` (the same module) |
//! | `DCM2_prune_equivalent_equal_distances` (0x8c5a60) | at the start | the `matrix` seed 106 (task C.1ne) | `prune_equivalent_equal_distances` (module `equal_distance_equivalent`) |
//! | `DCM2_prune_equal_distance_case_p9` (0x88caf0) | each point | 22 prunes in the `matrix` seed 3373 (task C.1qk) | `ed_case_p9` (module `equal_distance_case_p9`) |
//!
//! The `gdb` probe of task C.1ne also found `_case_12` and `prune_eq_dist_from_eq_rad` active in the `matrix` seeds 70
//! and 74. `_case_12` has a port (`ed_case_12`, the module `equal_distance_case_12`): it prunes an internal distance
//! in the `matrix` seed 331. `prune_eq_dist_from_eq_rad` has a port in the module `priority_offset_cases`.
//!
//! The rules that no measured model reaches with a change or a read, in the sequence of the function (the ported
//! rules and the rules of the table are in the list also):
//!
//! - At the start: `DCM2_prune_equivalent_equal_distances` (0x8c5a60), `_case_26` (0x8977f0), and `_case_83`
//!   (0x89d050).
//! - With distance sizes (global data +212): `_case_12` (0x876520) for each g node whose slot 149
//!   (`external_equal_dist`) is not null, a size of the application (ported). The measure of the guard of the sizes
//!   (`assert_measured_external_size` in the module `external_equal`) finds no change of the graph there.
//! - A point: the cases p3, p8, p9, p10, p38, p40, p41, p42, p44, p45, p59, p63, p74, p75, p81, p82, p92, p96, p97,
//!   and p98.
//! - A line with the stack S of its active COINCIDENT bonds: `_case_1` (0x8728f0), `_case_3`, and
//!   `DCM2_find_equal_distance_case_5_halves` with two bonds or more, `_case_6`, `_case_7` and a walk of four
//!   perpendicular and parallel lines (decompiled lines 446 thru 742) with four bonds or more, `_case_9` with three
//!   bonds or more, `_case_15` with one bond or more, `_case_16`, `_case_20` and `_case_25` with two bonds or more, and
//!   `_case_50` and `_case_91` with four bonds or more.
//! - A circle (the types 2 and 12): `_case_47`, `_case_52`, `_case_60`, and `_case_102`. With a COINCIDENT bond: the
//!   concentric circles of the unknown list, `_case_22`, `_case_23`, `_case_24`, `_case_43`, `_case_51`, `_case_65`,
//!   `_case_66`, `_case_71`, a walk of tangent lines and equal radii if the global data has more than three circles
//!   (+12) and more than seven TANGENT constraints (+44, decompiled lines 920 thru 1228), `_case_77`, `_case_79`,
//!   `_case_84`, `_case_94`, `_case_95`, `DCM2_prune_equal_distance_from_symmetric_circles`,
//!   `_points_on_radial_lines`, `_case_lines_and_tangent_circles`, and
//!   `DCM2_prune_imply_tangents_due_to_concentric_ed_circles`. With two COINCIDENT bonds or more: `_case_17`, `_18`,
//!   `_19`, `_34`, `_37`, `_39`, `_46`, `_57`, `_61`, `_62`, `_78`, and `_88`. With four or more: `_case_8`, `_case_69`,
//!   a walk of parallel lines and star partners (decompiled lines 1272 thru 1514), `_case_21`, `_21a`, `_21b`, and
//!   `_48`, then `_case_32` with five or more and `_case_93` with eight or more. Then for each circle `_case_27`, `_28`,
//!   `_29` (ported), `_35`, `_36`, `_67`, `_80`, `_89`, `_90`, `_99`, `_101`,
//!   `DCM2_prune_equal_distance_on_tangent_circles`, and `_case_10` with four COINCIDENT bonds or more.
//! - An ellipse: `_case_21` with four COINCIDENT bonds or more.
//! - An equal size with no flag (the default type): `_case_12` (ported).
//! - After the walk: `_case_5` of the halves.
//! - Each internal equal distance of `system_dimension_list` with an active first bond: `_case_13`, `_case_14` (with
//!   no flag), `_case_30`, `_case_31`, and, if the first bond is not passive, `_case_33` of each bond, `_case_55`, and
//!   `_case_56`. Then `_case_53` for each such d node.
//! - Each point of the last walk: `_case_p73` (0x8b2650), then `_case_p87` (ported).
//! - With a set (the global data +116): the equal sizes with two hes nodes between fixed geometries or in one set,
//!   whose measured values (slot 92) agree (decompiled lines 1691 thru 1912).
//! - Each g node of the unknown list: `DCM2_prune_equal_distances_between_parallel_lines`,
//!   `DCM2_prune_mutual_symmetry_to_equal_distanced_lines`, and `DCM2_prune_imply_equal_distance_case_11` for an
//!   equal size, and `DCM2_prune_circle_on_offset_points` for a circle. Then
//!   `DCM2_prune_equal_distances_defined_by_rigid_radius` (0x880710).

use std::collections::HashSet;

use dcm_frustum::app::Application;

use d3u::geom::Vec2;

use super::equal_distance::EqualLink;
use super::nodes::{Bond, DNode, GNode};
use super::{Partition, System};
use crate::branch;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::status::NodeStatus;

/// Bit 0x20 of the flag word +296 of a d node: a fixed parameter bond
const D_FIXED_PARAMETER: u32 = 0x20;
/// Bit 0x40 of the flag word +296 of a d node: an equal parameter bond
const D_EQUAL_PARAMETER: u32 = 0x40;

/// Stop at a part of the original that the port does not have.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

impl<F: Application> System<F> {
    /// `DCM2_prune_equal_distance_consistencies(unknown_list, system_dimension_list, count)` (0x8d0f00) for the
    /// partition `p`, with the rules that the port has (refer to the module doc). The result is `true` if the sum of
    /// the results of the rules is more than 0. O(n·r) in the g nodes and the rules.
    ///
    /// With the count 0 (the EQUAL_DISTANCE count of the global data, +60) or an empty unknown list, the result is
    /// `false`.
    ///
    /// 1. The walk of the unknown list from its head, with a flag. A node with the flag does not change. Each other
    ///    node gets the rules of its geometry type, and then the flag on its identicals
    ///    (`set_flag_on_identicals`, 0x5efc50), if it is not an equal size (slot 267). An equal size gets the flag
    ///    before its rule.
    /// 2. The rules of `system_dimension_list`.
    /// 3. The walk of the unknown list with a second flag: each point with no flag gets the flag on its identicals,
    ///    then `_case_p73` and `_case_p87`.
    /// 4. The rules of the sets and of the equal sizes (refer to the module doc).
    ///
    /// # Panics
    ///
    /// As [`Self::ed_case_29`] and [`Self::ed_case_p87`].
    pub(crate) fn prune_equal_distance_consistencies(&mut self, p: Id<Partition>) -> bool {
        let unknown = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        if self.partitions[p].global_data.equal_distances == 0 || unknown.is_empty() {
            return false;
        }
        // `DCM2_prune_equivalent_equal_distances` (0x8c5a60) at the start. `_case_26` and `_case_83` come next: the
        // port has no body for them.
        let mut sum = self.prune_equivalent_equal_distances(p);
        // With distance sizes (global data +212): `_case_12` of each size of the application (slot 149,
        // `external_equal_dist`) of the unknown list, from the head (decompiled lines 369 thru 384).
        if self.partitions[p].global_data.distance_sizes > 0 {
            for &g in &unknown {
                if self.g_nodes.contains(g) && self.is_external_equal_dist(g) {
                    sum += self.ed_case_12(g);
                }
            }
        }
        let mut flagged = HashSet::new();
        for &g in &unknown {
            if flagged.contains(&g) {
                continue;
            }
            let kind = self.geometry(g).kind;
            if kind == GeometryKind::POINT {
                // `_case_p3` is the first rule of a point (decompiled line 397), then `_case_p8` (no port) and
                // `_case_p9` (line 400). The other rules between it and `_case_p96` have no port.
                sum += self.ed_case_p3(g);
                sum += self.ed_case_p9(g);
                sum += self.ed_case_p96(g);
            } else if kind == GeometryKind::LINE {
                let stack = self.active_stack(g, ConstraintKind::COINCIDENT);
                if stack.len() > 1 {
                    sum += self.ed_case_1(g, &stack);
                }
                sum += self.ed_case_6(g);
            } else if matches!(kind, GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE) {
                if !self.active_stack(g, ConstraintKind::COINCIDENT).is_empty() {
                    sum += self.ed_case_94(g);
                }
                sum += self.ed_case_28(g);
                sum += self.ed_case_29(g);
            } else if !matches!(kind, GeometryKind::POINT | GeometryKind::LINE | GeometryKind::ELLIPSE)
                && self.g_nodes[g].equal_size.is_some()
                && !self.is_external_equal_dist(g)
            {
                // The default type: slot 270 (`equal_dist`) is not null, and slot 149 is null. The flag on the
                // identicals, then `_case_12` (decompiled lines 907 thru 916).
                self.flag_active_identicals(g, &mut flagged);
                if self.is_equal_dist(g) {
                    sum += self.ed_case_12(g);
                }
            }
            if self.g_nodes[g].equal_size.is_none() {
                self.flag_active_identicals(g, &mut flagged);
            }
        }
        let system = self.partitions[p].system_dimensions;
        let mut d_flagged = HashSet::new();
        for d in nodes_of(&self.d_nodes, &self.d_lists, system) {
            if !self.an_internal_equal_distance(d) || self.bonds[self.d_nodes[d].bonds[0]].passive {
                continue;
            }
            sum += self.ed_case_13(d);
            if !d_flagged.contains(&d) {
                sum += self.ed_case_14(d, &mut d_flagged);
            }
        }
        let mut flagged = HashSet::new();
        for &g in &unknown {
            if self.geometry(g).kind != GeometryKind::POINT || flagged.contains(&g) {
                continue;
            }
            self.flag_active_identicals(g, &mut flagged);
            sum += self.ed_case_p87(g);
        }
        let mut flagged = HashSet::new();
        for &g in &unknown {
            if flagged.contains(&g) {
                continue;
            }
            self.flag_active_identicals(g, &mut flagged);
            if self.g_nodes[g].equal_size.is_some() {
                sum += self.ed_between_parallel_lines(g);
            }
        }
        // `DCM2_prune_equal_distances_defined_by_rigid_radius` (decompiled line 1938) always gives 0.
        self.prune_equal_distances_defined_by_rigid_radius(p);
        sum > 0
    }

    /// `DCM2_d_node::prune(14)` (slot 58, 0x4145f0) of an internal equal distance `d`. The result is the result of
    /// slot 58 (1). O(h) in the hes nodes of its equal size.
    ///
    /// # Panics
    ///
    /// If `d` is not an internal distance, and as [`Self::equal_handler_prune`].
    pub(crate) fn ed_prune(&mut self, d: Id<DNode>) -> bool {
        assert!(
            matches!(self.d_nodes[d].equal, Some(EqualLink::Handler { .. })),
            "slot 58 of a d node with no equal distance handler in DCM2_prune_equal_distance_consistencies (0x8d0f00) \
             comes with task B.4"
        );
        self.equal_handler_prune(d, NodeStatus::Pruned);
        true
    }

    /// `DCM2_equal_dimension_handler::prune(status)` (slot 13 of the handler, 0x46e940), which slot 58
    /// (`DCM2_d_node::prune`, 0x4145f0) of the internal distance `d` calls with a handler (+288). O(h) in the hes nodes.
    ///
    /// 1. `DCM2_equal_size::equal_d_resolved(d)` ([`Self::equal_d_resolved`]): the hes node becomes passive and gets
    ///    the plan sequence counter.
    /// 2. `make_passive` and slot 29 (`set_status(status, 0)`) of `d`. The handler gets its byte +32 (pruned).
    /// 3. With a status that is not 11: `prune_fixed_parameter_bonds` and `prune_equal_parameter_bonds`, which act only
    ///    with the bits 0x20 and 0x40 of +296.
    /// 4. `DCM2_equal_size::equal_bond_pruned` ([`Self::equal_bond_pruned`]).
    ///
    /// `DCM2_equal_parameter_handler::prune` (0x46ed40) of an internal equal parameter value calls this function, and
    /// then `update_equal_pnode` (0x40d1c0) of the d node of the bond of its p node: that is the task of the caller.
    ///
    /// # Panics
    ///
    /// For the bit 0x40 (the equal parameter bonds, task B.5), and as [`Self::equal_bond_pruned`].
    pub(crate) fn equal_handler_prune(&mut self, d: Id<DNode>, status: NodeStatus) {
        let size = self
            .equal_size_of_d(d)
            .expect("an internal equal dimension has its equal size");
        self.equal_d_resolved(d);
        self.make_passive(d);
        self.set_d_status(d, status as i32);
        if let Some(EqualLink::Handler { pruned, .. } | EqualLink::Parameter { pruned, .. }) =
            self.d_nodes[d].equal.as_mut()
        {
            *pruned = true;
        }
        if status != NodeStatus::Resolved {
            let flags = self.d_nodes[d].flags;
            if flags & D_FIXED_PARAMETER != 0 {
                self.prune_fixed_parameter_bonds(d);
            }
            if flags & D_EQUAL_PARAMETER != 0 {
                not_ported(
                    "prune_equal_parameter_bonds of an internal distance in DCM2_equal_dimension_handler::prune",
                    0x46_e940,
                    "B.5",
                );
            }
        }
        self.equal_bond_pruned(size);
    }

    /// `DCM2_equal_size::equal_bond_pruned()` (0x488d50) of the equal size `size`. O(h) in the hes nodes.
    ///
    /// The counts of `DCM2_equal_size_util` ([`Self::equal_size_util_counts`]): if the node is free (+1076) and has
    /// one active hes node (+1064), and if slot 149 (`external_equal_dist`) of the equal size of that hes node is null
    /// (the size is not a size of the application), the d node of the hes node gets slot 58 (`prune(14)`).
    ///
    /// # Panics
    ///
    /// For an equal size with identicals (task B.4).
    fn equal_bond_pruned(&mut self, size: Id<GNode>) {
        let counts = self.equal_size_util_counts(size);
        if !counts.free || counts.active_hes != 1 || self.is_external_equal_dist(size) {
            return;
        }
        let first = self.equal_size(size).hes[0];
        self.prune_d_node(first, NodeStatus::Pruned);
    }

    /// `DCM2_geometry::parallel(b)` (0x5c16c0) of the geometries of the g nodes `a` and `b`: the direction of `b`
    /// (slot 172) and then of `a`, and `true` if the angular resolution is more than the absolute value of their cross
    /// product (`comisd` with `seta`, thus `false` for a NaN). O(1), plus the reads of a part child.
    pub(super) fn geometry_parallel(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let view = self.bond_globals().view;
        let v = self.bond_geometry(b).direction(&view);
        let u = self.bond_geometry(a).direction(&view);
        self.globals.resolutions.angular > u.cross(v).abs()
    }

    /// `DCM2_g_node::any_equal_distances(a)` (0x4649b0) of `g`: the d node of the first bond of
    /// `store_all_active_equal_dist` (from the top of the stack) to a node whose identity class (+144) is more than 0
    /// and is the class of `a`. O(b) in the bonds of the identicals of `g`.
    pub(crate) fn equal_distance_to(&self, g: Id<GNode>, a: Id<GNode>) -> Option<Id<DNode>> {
        let mut stack = Vec::new();
        self.store_all_active_equal_dist(g, None, &mut stack);
        let class = self.g_nodes[a].identity_class;
        stack.iter().rev().find_map(|&h| {
            let other = self.g_nodes[self.other_node(h)].identity_class;
            (other > 0 && other == class).then_some(self.bonds[h].d_node)
        })
    }

    /// `DCM2_g_node::any_equal_distances()` (0x464930): `true` if `store_all_active_equal_dist` of `g` pushes a bond.
    /// O(b) in the bonds of the identicals of `g`.
    pub(crate) fn any_equal_distances(&self, g: Id<GNode>) -> bool {
        let mut stack = Vec::new();
        self.store_all_active_equal_dist(g, None, &mut stack);
        !stack.is_empty()
    }

    /// `DCM2_constrained_to(a, b, COINCIDENT)` (0x8c6030): `true` if an active COINCIDENT bond of `a`
    /// (`store_all_active(6)`) goes to a node with the identity class (+144, more than 0) of `b`. O(b).
    fn coincident_constrained_to(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let class = self.g_nodes[b].identity_class;
        self.active_stack(a, ConstraintKind::COINCIDENT).iter().any(|&h| {
            let other = self.g_nodes[self.other_node(h)].identity_class;
            other > 0 && other == class
        })
    }

    /// `DCM2_prune_equal_distance_case_p3(point)` (0x876310) of the point A. The result is the count of the prunes.
    /// O(e²·b) in the internal equal distances of A and the bonds of the tests.
    ///
    /// E is the stack of `store_all_active_equal_dist(null)` (0x5ead50) of A, read from its top, with two bonds or
    /// more. For each bond i of E to a point X with a line L through A and X (`line_through_points`), each other
    /// bond j of E that is active (+52 is not 1), whose d node has the class number of the d node of i, and that goes
    /// to a line M with a COINCIDENT to X (`DCM2_constrained_to(M, X, COINCIDENT)`, 0x8c6030) and perpendicular to L
    /// (`DCM2_g_node::perpendicular`, 0x48d0d0): slot 58 (`prune(14)`) of the d node of j.
    ///
    /// Measured with `gdb` in the `matrix` seed 4069: the rule prunes an internal distance in the first evaluate
    /// (`DCM2_d_node::prune` from 0x876505).
    ///
    /// # Panics
    ///
    /// As [`Self::class_number`] and the prune.
    pub(crate) fn ed_case_p3(&mut self, a: Id<GNode>) -> i32 {
        let mut e = Vec::new();
        self.store_all_active_equal_dist(a, None, &mut e);
        e.reverse();
        if e.len() <= 1 {
            return 0;
        }
        let mut count = 0;
        for (i, &hi) in e.iter().enumerate() {
            let x = self.other_node(hi);
            if self.geometry(x).kind != GeometryKind::POINT {
                continue;
            }
            let Some(l) = self.line_through_points(a, x) else {
                continue;
            };
            let di = self.bonds[hi].d_node;
            for (j, &hj) in e.iter().enumerate() {
                if j == i || self.bonds[hj].passive {
                    continue;
                }
                let dj = self.bonds[hj].d_node;
                if self.class_number(di) != self.class_number(dj) {
                    continue;
                }
                let m = self.other_node(hj);
                if self.geometry(m).kind == GeometryKind::LINE
                    && self.coincident_constrained_to(m, x)
                    && self.perpendicular(m, l)
                {
                    count += 1;
                    let _ = self.prune_d_node(dj, NodeStatus::Pruned);
                }
            }
        }
        count
    }

    /// `store_all_bonds(COINCIDENT, stack, null)` (0x5ecc80) of `g`, in the read order of the stack (the last push
    /// first). O(b).
    fn coincident_bonds(&self, g: Id<GNode>) -> Vec<Id<Bond>> {
        let mut stack = Vec::new();
        self.store_all_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut stack);
        stack.reverse();
        stack
    }

    /// The static `fixed_coi_point(g)` (0x885b60): the stack of the active COINCIDENT bonds of `g` from its top. The
    /// first other node that is not a point stops the walk with `None`. Else the result is the first `fixed_set` of a
    /// point (`DCM2_g_node::fixed_set(null, null)`). O(b·n) in the bonds and the identicals.
    fn fixed_coi_point(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        for h in self.active_stack(g, ConstraintKind::COINCIDENT) {
            let x = self.other_node(h);
            if self.geometry(x).kind != GeometryKind::POINT {
                return None;
            }
            if let Some(fixed) = self.fixed_set_node(x, None) {
                return Some(fixed);
            }
        }
        None
    }

    /// The first point of the stack `coincident` (the other nodes of its bonds, from the top) that is coincident to
    /// the line `line` (`DCM2_g_node::coincident_to(point, null, null)` of the line). O(s·b).
    fn coincident_point_of(&self, coincident: &[Id<Bond>], line: Id<GNode>) -> Option<Id<GNode>> {
        coincident
            .iter()
            .map(|&h| self.other_node(h))
            .find(|&x| self.coincident_to(line, x))
    }

    /// `DCM2_prune_equal_distance_case_29(circle)` (0x88f4f0): two tangent lines with fixed parallel directions, each
    /// with a fixed point, and two equal distances of the same class from the two tangent points to the two fixed
    /// points. The second equal distance gets slot 58 (`prune(14)`). The result is the count of the prunes. O(t²·b) in
    /// the TANGENT bonds and the COINCIDENT bonds.
    ///
    /// C is the stack of the active COINCIDENT bonds of the circle, and T the stack of its active TANGENT bonds (7),
    /// each from its top. With one COINCIDENT bond or less, the result is 0. For each bond i of T to a line L1:
    ///
    /// 1. L1 must have a fixed direction u (`DCM2_g_node::fixed_direction`, which reads the geometry of the fixed
    ///    line), a fixed point F1 (`fixed_coi_point`), and a point P1 of C that is coincident to L1.
    /// 2. Each bond j after i in T to a line L2, whose identity class is 0 or less or is not the class of L1: L2 must
    ///    have a fixed direction v, and the angular resolution must not be more than |u × v| (`comisd` with `ja` to
    ///    the next j, thus a NaN continues). Then F2 = `fixed_coi_point(L2)`, and d = F1 − F2 (the value of F2 is read
    ///    first). If ||u × d| − |v × d|| is not more than the linear resolution (`jbe`, thus a NaN continues), P2 is the
    ///    first point of C that is coincident to L2.
    /// 3. If the equal distances E1 of P1 and F1 and E2 of P2 and F2 (`any_equal_distances`) have the same class
    ///    number, E2 gets slot 58 (`prune(14)`).
    ///
    /// # Panics
    ///
    /// As [`Self::ed_prune`].
    pub(crate) fn ed_case_29(&mut self, circle: Id<GNode>) -> i32 {
        let coincident = self.active_stack(circle, ConstraintKind::COINCIDENT);
        if coincident.len() <= 1 {
            return 0;
        }
        let tangent = self.active_stack(circle, ConstraintKind::TANGENT);
        let mut count = 0;
        for (i, &hi) in tangent.iter().enumerate() {
            let l1 = self.other_node(hi);
            if self.geometry(l1).kind != GeometryKind::LINE {
                continue;
            }
            let Some(u) = self.fixed_direction(l1) else {
                continue;
            };
            let Some(f1) = self.fixed_coi_point(l1) else {
                continue;
            };
            let Some(p1) = self.coincident_point_of(&coincident, l1) else {
                continue;
            };
            for &hj in &tangent[i + 1..] {
                if self.case_29_pair(&coincident, (u, f1, p1, l1), self.other_node(hj)) {
                    count += 1;
                }
            }
        }
        count
    }

    /// Steps 2 and 3 of [`Self::ed_case_29`] for the line `l2` of a bond j. The result is `true` after a prune.
    fn case_29_pair(
        &mut self,
        coincident: &[Id<Bond>],
        (u, f1, p1, l1): (Vec2, Id<GNode>, Id<GNode>, Id<GNode>),
        l2: Id<GNode>,
    ) -> bool {
        let c2 = self.g_nodes[l2].identity_class;
        if self.geometry(l2).kind != GeometryKind::LINE || (c2 > 0 && c2 == self.g_nodes[l1].identity_class) {
            return false;
        }
        let Some(v) = self.fixed_direction(l2) else {
            return false;
        };
        let r = self.globals.resolutions;
        if !branch::jbe(r.angular, u.cross(v).abs()) {
            return false;
        }
        let Some(f2) = self.fixed_coi_point(l2) else {
            return false;
        };
        let view = self.bond_globals().view;
        let q2 = self.bond_geometry(f2).value(&view);
        let q1 = self.bond_geometry(f1).value(&view);
        let d = q1 - q2;
        if !branch::jbe((u.cross(d).abs() - v.cross(d).abs()).abs(), r.linear) {
            return false;
        }
        let Some(p2) = self.coincident_point_of(coincident, l2) else {
            return false;
        };
        let Some(e1) = self.equal_distance_to(p1, f1) else {
            return false;
        };
        let Some(e2) = self.equal_distance_to(p2, f2) else {
            return false;
        };
        if self.class_number(e2) != self.class_number(e1) {
            return false;
        }
        self.ed_prune(e2);
        true
    }

    /// The identity class (+144) of `g`. O(1).
    fn class_of(&self, g: Id<GNode>) -> i32 {
        self.g_nodes[g].identity_class
    }

    /// `true` if the identity class of `x` is more than 0 and is the class of one of `others`. O(k).
    fn shares_class(&self, x: Id<GNode>, others: &[Id<GNode>]) -> bool {
        let c = self.class_of(x);
        c > 0 && others.iter().any(|&o| self.class_of(o) == c)
    }

    /// `DCM2_prune_equal_distance_case_1(line, stack)` (0x8728f0): a parallelogram of four points with a side on the
    /// line L, whose sides have equal distances of one class. The result is the count of the prunes. O(s²·b⁵) in the
    /// COINCIDENT bonds.
    ///
    /// `stack` is the stack S of the active COINCIDENT bonds of L, from the top. The stacks of the walk come from
    /// `store_all_bonds(6)` (0x5ecc80, passive bonds also), each from its top. Thus:
    ///
    /// 1. A point P of S with an internal equal distance (`any_equal_distances`), and a line M of P whose identity class
    ///    is 0 or less or is not the class of L.
    /// 2. A node Q of S that does not have the positive class of P, with an equal distance class c of P and Q
    ///    (`equal_distance_class`, not 0).
    /// 3. A line N of Q, parallel to M (the parallel classes), that does not have the positive class of L or M. The
    ///    geometry of L must not be parallel to the geometries of M and N (`DCM2_geometry::parallel`, which reads the
    ///    directions).
    /// 4. A node R of M that does not have the positive class of P or Q, and a line K of R, parallel to L, that does not
    ///    have the positive class of L, M, or N, whose geometry is not parallel to the geometries of M and N.
    /// 5. Each node T of K that does not have the positive class of P, Q, or R, with an active COINCIDENT to N
    ///    (`DCM2_constrained_to`): [`Self::case_1_act`].
    ///
    /// # Panics
    ///
    /// As [`Self::case_1_act`].
    pub(crate) fn ed_case_1(&mut self, l: Id<GNode>, stack: &[Id<Bond>]) -> i32 {
        let mut count = 0;
        for &hp in stack {
            let pt = self.other_node(hp);
            if !self.any_equal_distances(pt) {
                continue;
            }
            for hm in self.coincident_bonds(pt) {
                let m = self.other_node(hm);
                if self.geometry(m).kind != GeometryKind::LINE || self.shares_class(m, &[l]) {
                    continue;
                }
                for &hq in stack {
                    let q = self.other_node(hq);
                    if self.shares_class(q, &[pt]) {
                        continue;
                    }
                    let size_class = self.equal_distance_to(pt, q).map_or(0, |e| self.class_number(e));
                    if size_class == 0 {
                        continue;
                    }
                    for hn in self.coincident_bonds(q) {
                        let n = self.other_node(hn);
                        if self.geometry(n).kind != GeometryKind::LINE
                            || !self.same_parallel_class(n, m)
                            || self.shares_class(n, &[l, m])
                            || self.geometry_parallel(l, m)
                            || self.geometry_parallel(l, n)
                        {
                            continue;
                        }
                        count += self.case_1_sides(size_class, [l, pt, q, m, n]);
                    }
                }
            }
        }
        count
    }

    /// Steps 4 and 5 of [`Self::ed_case_1`] for the line L, the points P and Q, and the lines M and N. The result is
    /// the count of the prunes. O(b³).
    fn case_1_sides(&mut self, size_class: i32, [l, pt, q, m, n]: [Id<GNode>; 5]) -> i32 {
        let mut count = 0;
        for hr in self.coincident_bonds(m) {
            let r = self.other_node(hr);
            if self.shares_class(r, &[pt, q]) {
                continue;
            }
            for hk in self.coincident_bonds(r) {
                let k = self.other_node(hk);
                if self.geometry(k).kind != GeometryKind::LINE
                    || !self.same_parallel_class(k, l)
                    || self.shares_class(k, &[l, m, n])
                    || self.geometry_parallel(k, m)
                    || self.geometry_parallel(k, n)
                {
                    continue;
                }
                for ht in self.coincident_bonds(k) {
                    let t = self.other_node(ht);
                    if !self.shares_class(t, &[pt, q, r]) && self.coincident_constrained_to(t, n) {
                        count += self.case_1_act(size_class, [l, pt, q, m, n, r, k, t]);
                    }
                }
            }
        }
        count
    }

    /// The prunes of [`Self::ed_case_1`] (decompiled lines 274 thru 408) for the parallelogram P, Q, T, R with the
    /// sides L (P and Q), M (P and R), N (Q and T), and K (R and T), and the class c of the equal distance of P and Q.
    /// E(X, Y) is `any_equal_distances(X, Y)`. "Prune E with B" is slot 58 (`prune(14)`) of E,
    /// `DCM2_prune_repeated_constraint(E, B, null, false, false)` (0x8e70d0), and
    /// `DCM2_prune_repeated_equal_distance(E, B, false)` (0x8e63f0). The result is the count of the prunes. O(b²).
    ///
    /// 1. If `equal_distance_with(L, K, M, N)`: B = E(P, Q). E(R, T), then E(P, R), and then E(Q, T), each with the
    ///    class c, gets the prune with B. The count increases by 1 after each of the first two prunes, and by 1 after
    ///    the third prune.
    /// 2. Else: E(R, T) with the class c gets the prune with E(P, Q) (read after the prune). Then if E(P, R) and E(Q,
    ///    T) have the same class, E(Q, T) gets the prune with E(P, R).
    /// 3. If L and M are perpendicular and `equal_distance_with(P, T, Q, R)`: E(Q, R) gets the prune with E(P, T).
    /// 4. With a line through Q and R and a line through P and T that are perpendicular: the four equal distances E(P,
    ///    Q), E(Q, T), E(P, R), and E(R, T), each with its class number (−1 for no d node). Each later d node with the
    ///    class of an earlier d node gets slot 58, and its class becomes −1.
    ///
    /// # Panics
    ///
    /// If step 3 has no E(Q, R) (the original reads a null pointer), and as [`Self::case_1_prune`].
    fn case_1_act(&mut self, size_class: i32, [l, pt, q, m, n, r, k, t]: [Id<GNode>; 8]) -> i32 {
        let mut count = 0;
        let class = |s: &Self, e: Option<Id<DNode>>| e.map(|e| s.class_number(e));
        if self.equal_distance_with(l, k, m, n) {
            let rt = self.equal_distance_to(r, t);
            let base = self.equal_distance_to(pt, q);
            if class(self, rt) == Some(size_class) {
                self.case_1_prune(rt, base);
                count += 1;
            }
            let pr = self.equal_distance_to(pt, r);
            if class(self, pr) == Some(size_class) {
                self.case_1_prune(pr, base);
                count += 1;
            }
            let qt = self.equal_distance_to(q, t);
            if class(self, qt) == Some(size_class) {
                self.case_1_prune(qt, base);
                count += 1;
            }
        } else {
            let rt = self.equal_distance_to(r, t);
            let qt = self.equal_distance_to(q, t);
            let pr = self.equal_distance_to(pt, r);
            if let Some(e) = rt.filter(|&e| self.class_number(e) == size_class) {
                let _ = self.ed_prune(e);
                let base = self.equal_distance_to(pt, q);
                self.case_1_ladders(e, base);
                count += 1;
            }
            if pr.is_some() && qt.is_some() && class(self, pr) == class(self, qt) {
                self.case_1_prune(qt, pr);
                count += 1;
            }
        }
        if self.perpendicular(l, m) && self.equal_distance_with(pt, t, q, r) {
            let qr = self
                .equal_distance_to(q, r)
                .expect("DCM2_prune_equal_distance_case_1 (0x8728f0) reads the equal distance of Q and R");
            let _ = self.ed_prune(qr);
            let base = self.equal_distance_to(pt, t);
            self.case_1_ladders(qr, base);
            count += 1;
        }
        let Some(qr_line) = self.line_through_points(q, r) else {
            return count;
        };
        let Some(pt_line) = self.line_through_points(pt, t) else {
            return count;
        };
        if !self.perpendicular(pt_line, qr_line) {
            return count;
        }
        let sides = [
            self.equal_distance_to(pt, q),
            self.equal_distance_to(q, t),
            self.equal_distance_to(pt, r),
            self.equal_distance_to(r, t),
        ];
        let mut classes = sides.map(|e| class(self, e).unwrap_or(-1));
        for a in 0..3 {
            if classes[a] == -1 {
                continue;
            }
            for b in a + 1..4 {
                if classes[a] == classes[b] {
                    if self.ed_prune(sides[b].expect("a d node with a class")) {
                        count += 1;
                    }
                    classes[b] = -1;
                }
            }
        }
        count
    }

    /// The prune of `e` with `base` in [`Self::case_1_act`]: slot 58 (`prune(14)`), then
    /// [`Self::case_1_ladders`]. O(L) in the ladders.
    ///
    /// # Panics
    ///
    /// For no `e`, and as [`Self::ed_prune`] and [`Self::case_1_ladders`].
    fn case_1_prune(&mut self, e: Option<Id<DNode>>, base: Option<Id<DNode>>) {
        let e = e.expect("a d node with a class");
        let _ = self.ed_prune(e);
        self.case_1_ladders(e, base);
    }

    /// `DCM2_prune_repeated_constraint(e, base, null, false, false)` (0x8e70d0) and
    /// `DCM2_prune_repeated_equal_distance(e, base, false)` (0x8e63f0), with `base` as the hit d node if it is not
    /// null. The byte a3 does not change `prune_equal_distance`. O(L) in the ladders.
    ///
    /// # Panics
    ///
    /// As [`Self::prune_repeated_constraint_with`] and [`Self::prune_repeated_equal_distance_with_hits`].
    fn case_1_ladders(&mut self, e: Id<DNode>, base: Option<Id<DNode>>) {
        let _ = self.prune_repeated_constraint_with(e, base, false, false);
        self.prune_repeated_equal_distance_with_hits(e, base.as_slice());
    }

    /// `DCM2_prune_equal_distance_case_p87(point)` (0x8b2cd0): for each bond of `store_all_active_equal_dist` of the
    /// point P (from the top of the stack) to a point Q with a line L through P and Q (`line_through_points`), a new
    /// flag on the identicals of P, Q, and L, and the static `prune_ed_case_p87(P, Q, L, d, flag)` (0x8866d0) with
    /// the d node of the bond ([`Self::prune_ed_case_p87`]). The result is the count of the calls whose result is
    /// not 0. O(b·w) in the bonds and the walks.
    ///
    /// # Panics
    ///
    /// As [`Self::prune_ed_case_p87`].
    pub(crate) fn ed_case_p87(&mut self, point: Id<GNode>) -> i32 {
        let mut stack = Vec::new();
        self.store_all_active_equal_dist(point, None, &mut stack);
        let mut count = 0;
        for &h in stack.iter().rev() {
            let q = self.other_node(h);
            if self.geometry(q).kind != GeometryKind::POINT {
                continue;
            }
            let Some(line) = self.line_through_points(point, q) else {
                continue;
            };
            let mut flag = HashSet::new();
            for x in [point, q, line] {
                self.flag_active_identicals(x, &mut flag);
            }
            let d = self.bonds[h].d_node;
            if self.prune_ed_case_p87(point, q, line, d, &mut flag) != 0 {
                count += 1;
            }
        }
        count
    }

    /// The static `prune_ed_case_p87(a1, a2, line, d, flag)` (0x8866d0): a ladder of parallel lines with the equal
    /// distances of its rungs. The result is the count of the prunes. O(w) in the walks of the COINCIDENT bonds.
    ///
    /// The stack of the active COINCIDENT bonds of `a1` must have two bonds or more. For each bond from the top to a
    /// line M with no flag, with a geometry that is not parallel to the geometry of `line` (`DCM2_geometry::parallel`
    /// of M and `line`, which reads the two directions):
    ///
    /// 1. M must have two active COINCIDENT bonds or more. Each other point B of M with no flag, each line N of B that
    ///    is parallel to `line` (the parallel class) with no flag, and each other point C of N with no flag, whose
    ///    identity class is 0 or less or is not the class of B.
    /// 2. A line K through `a2` and C (`line_through_points`) with no flag, parallel to M (the parallel class), whose
    ///    geometry is not parallel to the geometry of `line`.
    /// 3. If the equal distance E of B and C (`any_equal_distances`) has the class number of `d`, E gets slot 58
    ///    (`prune(14)`) and `DCM2_prune_repeated_constraint(E, d, null, false, false)` (0x8e70d0). Then B, C, N, M, and
    ///    K get the flag on their identicals, and the function calls itself for (B, C, `line`, `d`).
    ///
    /// # Panics
    ///
    /// As [`Self::ed_prune`] and [`Self::prune_repeated_constraint_with`].
    fn prune_ed_case_p87(
        &mut self,
        a1: Id<GNode>,
        a2: Id<GNode>,
        line: Id<GNode>,
        d: Id<DNode>,
        flag: &mut HashSet<Id<GNode>>,
    ) -> i32 {
        let first = self.active_stack(a1, ConstraintKind::COINCIDENT);
        if first.len() <= 1 {
            return 0;
        }
        let mut count = 0;
        for &h in &first {
            let m = self.other_node(h);
            if self.geometry(m).kind != GeometryKind::LINE || flag.contains(&m) || self.geometry_parallel(m, line) {
                continue;
            }
            let second = self.active_stack(m, ConstraintKind::COINCIDENT);
            if second.len() <= 1 {
                continue;
            }
            for &k in &second {
                let b = self.other_node(k);
                if self.geometry(b).kind != GeometryKind::POINT || flag.contains(&b) {
                    continue;
                }
                for n_bond in self.active_stack(b, ConstraintKind::COINCIDENT) {
                    let n = self.other_node(n_bond);
                    if self.geometry(n).kind != GeometryKind::LINE
                        || !self.same_parallel_class(n, line)
                        || flag.contains(&n)
                    {
                        continue;
                    }
                    for c_bond in self.active_stack(n, ConstraintKind::COINCIDENT) {
                        let c = self.other_node(c_bond);
                        count += self.p87_rung(a2, line, d, flag, [m, b, n, c]);
                    }
                }
            }
        }
        count
    }

    /// Steps 2 and 3 of [`Self::prune_ed_case_p87`] for the lines M and N and the points B and C. The result is the
    /// count of the prunes. O(w).
    fn p87_rung(
        &mut self,
        a2: Id<GNode>,
        line: Id<GNode>,
        d: Id<DNode>,
        flag: &mut HashSet<Id<GNode>>,
        [m, b, n, c]: [Id<GNode>; 4],
    ) -> i32 {
        let cc = self.g_nodes[c].identity_class;
        if self.geometry(c).kind != GeometryKind::POINT
            || (cc > 0 && cc == self.g_nodes[b].identity_class)
            || flag.contains(&c)
        {
            return 0;
        }
        let Some(k) = self.line_through_points(a2, c) else {
            return 0;
        };
        if flag.contains(&k) || !self.same_parallel_class(k, m) || self.geometry_parallel(k, line) {
            return 0;
        }
        let mut count = 0;
        if let Some(e) = self.equal_distance_to(b, c)
            && self.class_number(e) == self.class_number(d)
        {
            if self.ed_prune(e) {
                count += 1;
            }
            let _ = self.prune_repeated_constraint_with(e, Some(d), false, false);
        }
        for x in [b, c, n, m, k] {
            self.flag_active_identicals(x, flag);
        }
        count + self.prune_ed_case_p87(b, c, line, d, flag)
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::status::NodeStatus;
    use crate::system::System;
    use crate::system::equal_distance::EqualLink;
    use crate::system::test_app::{Shape, TestApp};

    /// The points (0, 0), (2, 0), and (0, 2) with the equal distance of the first two and of the first and the third.
    /// The result has the two internal distances.
    fn equal_distance() -> (
        System<TestApp>,
        [crate::model::arena::Id<crate::system::nodes::DNode>; 2],
    ) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (a, p) in (1..).zip([[0.0, 0.0], [2.0, 0.0], [0.0, 2.0]]) {
            s.app.shapes.insert(a, Shape::Point(p));
        }
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        s.app.dimensions.insert(30, (DType::EqualDistance, 0.0));
        let e = s
            .add_d4(AppPtr::from_addr(30), g[0], g[1], g[0], g[2])
            .expect("the equal distance");
        let main = s.main;
        s.process_equal_distance_constraints(main);
        let Some(EqualLink::Owner { internal, .. }) = s.d_nodes[e].equal else {
            panic!("slot 89 makes the internal distances");
        };
        (s, internal)
    }

    #[test]
    fn the_prune_of_an_internal_distance_passifies_its_hes_node() {
        let (mut s, internal) = equal_distance();
        let size = s.equal_size_of_d(internal[0]).expect("the equal size");
        let free = s.equal_size_util_counts(size).free;
        assert_eq!(s.equal_size(size).active, 2);
        assert!(s.ed_prune(internal[0]));
        assert_eq!(s.d_status(internal[0]), NodeStatus::Pruned as i32);
        let [h1, h2] = s.d_nodes[internal[0]].bonds;
        assert!(s.bonds[h1].passive && s.bonds[h2].passive);
        // `equal_bond_pruned` prunes the last internal distance of a free equal size.
        let last = if free { 0 } else { 1 };
        assert_eq!(s.equal_size(size).active, last);
        assert_eq!(s.d_status(internal[1]) == NodeStatus::Pruned as i32, free);
    }
}
