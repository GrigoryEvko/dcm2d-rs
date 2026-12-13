//! The rules of `DCM2_constraints_implied_by_equal_distances(unknown_list, system_dimension_list, count)` (0x8d03c0,
//! decompiled line 1283 of `prune_overconstrained`) that the port runs (tasks B.4 and C.1gt).
//!
//! The function runs the rules only if `system_dimension_list` is not empty. With the count 0 (the EQUAL_DISTANCE count
//! of the global data, +60), it runs only `DCM2_imply_ed_tangent_er_circles`. Else it runs each rule of the table, in
//! the sequence of the table, also after a rule that gives `true`. If a rule gives `true`, the result is `true`, else
//! the result of `DCM2_imply_ed_tangent_er_circles`. The port uses the result `false` for each rule with no port.
//!
//! Measured with `gdb` (task C.1gt): a breakpoint on each graph function, with 0x8d03c0 on the stack, in the 167 CAD
//! models of the effect file of task C.1gk (`eff-cad.tsv`, call site 0x645c0b), and the effect files of the COMSOL
//! (261 models) and `wide` (33 models of the first 10,222) profiles. A cell gives the count of the models where the
//! rule makes or prunes a node. A rule with no row acts in no measured model.
//!
//! | Rule | CAD | COMSOL | `wide` | State |
//! |---|---|---|---|---|
//! | `imply_ed_constraints_case_1` (0x8cac90): a PARALLEL | 134 | 224 | 24 | port ([`System::imply_ed_constraints_case_1`]) |
//! | `imply_midpoints_from_equal_distances` (0x8cdbd0): a MIDPOINT | 22 | 30 | 5 | port ([`System::imply_midpoints_from_equal_distances`]) |
//! | `imply_ed_constraints_from_points` (0x8ca690): a COINCIDENT | 8 | 6 | 2 | port ([`System::imply_ed_constraints_from_points`]) |
//! | `imply_ed_case_18` (0x8c0990) | 6 | 4 | 5 | port ([`System::imply_ed_case_18`]) |
//! | `DCM2_imply_missing_rectangle_edges` (0x8b5a10) | 5 | 2 | 3 | port ([`System::imply_missing_rectangle_edges`]) |
//! | `imply_ed_constraints_case_2` (0x8ce850): a constraint and a prune | 3 | 0 | 0 | port ([`System::imply_ed_constraints_case_2`]) |
//! | `imply_ed_case_9` (0x8c2040): an IDENTICAL of two lines | 1 | 0 | 0 | port ([`System::imply_ed_case_9`]) |
//! | `imply_ed_case_5` (0x8c4aa0): a merge of two equal sizes | 0 | 1 | 0 | port ([`System::imply_ed_case_5_all`]) |
//! | `imply_ed_constraints_case_23` (0x8c3510): an IDENTICAL | 0 | 0 | 0 | port ([`System::imply_ed_constraints_case_23`]) |
//! | `imply_ed_case_12` (0x8be5a0): an IDENTICAL of two points | 0 | 0 | 0 | port (`imply_ed_case_12`): the `matrix` seed 74 (the probe of task C.1ne) |
//! | `imply_ed_constraints_from_lines` (0x8ca0e0): a SYMMETRIC of two lines | 0 | 0 | 0 | port ([`System::imply_ed_constraints_from_lines`]): the `matrix` seed 1035 (task C.1og) |
//!
//! `imply_ed_case_3` (0x8c60f0), a PERPENDICULAR and a prune, has a port ([`System::imply_ed_case_3_all`]): it acts
//! in the `matrix` seeds 350 and 3373 (measured with `gdb`). `imply_ed_constraints_case_14` (0x8c8650), an internal
//! distance between a point and a concentric circle, has a port ([`System::imply_ed_constraints_case_14`]): it acts in
//! the `matrix` seed 2726 (measured with `gdb`).
//!
//! The rules with no act in the measure and no port: `imply_ed_case_4` (0x8beb60), `_8` (0x8beee0),
//! `_20` (0x8c0660), and `_25` (0x8c1390), `imply_ed_constraints_case_6` (0x8c7e70), `_22` (0x8c2af0), `_24` (0x8cabc0), `_28` (0x8ca010), `_29` (0x8c9f40), `_31` (0x8c9860), `_32`
//! (0x8c9e90), `_33` (0x8c67c0), and `_34` (0x8cfb20), `DCM2_prune_imply_equal_distance_case_1` (0x8aa2e0), `_2`
//! (0x897700), and `_12` (0x8a8f60), `imply_ed_constraints_from_circles` (0x8cb3f0), `imply_tangents_on_offset_profile`
//! (0x8c87e0), `DCM2_imply_equal_distance_rectangle_symmetries`
//! (0x8b4260), `imply_tangents_due_to_concentric_ed_circles` (0x8cf9a0), `DCM2_prune_imply_ed_equilaterals(.., 1)`
//! (0x8b4aa0), and `DCM2_imply_ed_tangent_er_circles` (0x8a69d0). These rules have no named stop (task C.1gt, open).

use std::collections::HashSet;

use dcm_frustum::app::Application;

use d3u::geom::Vec2;

use super::nodes::{Bond, DNode, GNode};
use super::type_classes::GComp;
use super::{Partition, System};
use crate::branch;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};

/// The double at 0xba0cd8: sin 45°, the cross product of two unit vectors at 45°
const SIN_45: f64 = 0.707_106_781_186_547_5;

/// The length limit of `D3U_vec2::normalise` (0xb5f710): a length that is not more than this value gives `false`.
const NORMALISE_LIMIT: f64 = 1.0e-20;

/// `D3U_vec2::normalise()` (0xb5f710): the unit vector of `v`, or `None` (the result `false`) if the scaled length
/// ([`Vec2::length`]) is not more than [`NORMALISE_LIMIT`]. A zero vector also gives `None`. O(1).
fn d3u_normalise(v: Vec2) -> Option<Vec2> {
    let len = v.length();
    (len > NORMALISE_LIMIT).then(|| Vec2::new(v.x / len, v.y / len))
}

/// The selection of `imply_ed_constraints_from_points` (0x8ca690) for one other hes d node: refer to
/// [`System::ed_from_points_select`].
#[derive(Clone, Copy)]
struct FromPointsSelection {
    /// The centre C (`v27`)
    centre: Id<GNode>,
    /// The point X that gets the COINCIDENT (`v36`)
    point: Id<GNode>,
    /// The far point F (`v34`)
    far: Id<GNode>,
    /// `true` if the test of `LABEL_20` comes first
    test: bool,
}

impl<F: Application> System<F> {
    /// The part of `DCM2_constraints_implied_by_equal_distances` (0x8d03c0) that the port runs, for the partition
    /// `p`: the result `true` starts the rules of `prune_overconstrained` again. O(n·b²) in the points of the unknown
    /// list and their DISTANCE bonds.
    ///
    /// # Panics
    ///
    /// As [`Self::imply_ed_constraints_case_1`], [`Self::imply_ed_constraints_case_2`], and
    /// [`Self::imply_ed_constraints_case_23`].
    pub(crate) fn constraints_implied_by_equal_distances(&mut self, p: Id<Partition>) -> bool {
        let list = self.partitions[p].system_dimensions;
        if nodes_of(&self.d_nodes, &self.d_lists, list).is_empty()
            || self.partitions[p].global_data.equal_distances == 0
        {
            return false;
        }
        let case_1 = self.imply_ed_constraints_case_1(p);
        let case_2 = self.imply_ed_constraints_case_2(p);
        let case_3 = self.imply_ed_case_3_all(p);
        let case_5 = self.imply_ed_case_5_all(p);
        let case_9 = self.imply_ed_case_9_all(p);
        let case_12 = self.imply_ed_case_12_all(p);
        let case_14 = self.imply_ed_constraints_case_14(p);
        let case_18 = self.imply_ed_case_18_all(p);
        let case_23 = self.imply_ed_constraints_case_23(p);
        let midpoints = self.imply_midpoints_from_equal_distances(p);
        let from_points = self.imply_ed_constraints_from_points(p);
        let from_lines = self.imply_ed_constraints_from_lines(p);
        let rectangle = self.imply_missing_rectangle_edges(p);
        case_1
            || case_2
            || case_3
            || case_5
            || case_9
            || case_12
            || case_14
            || case_18
            || case_23
            || midpoints
            || from_points
            || from_lines
            || rectangle
    }

    /// The static `imply_ed_constraints_from_lines(unknown_list, system_dimension_list, global data)` (0x8ca0e0, the
    /// call after `imply_ed_constraints_from_points` in 0x8d03c0): the SYMMETRIC of two lines A and B about a line L
    /// with equal distances of the same class to L. The result is `true` after a make. O(n·e²·b) in the lines, their
    /// equal distances, and the DISTANCE bonds of the walks to a fixed line.
    ///
    /// Each line L of the unknown list, from the head, with no flag of `set_flag_on_identicals` gets the flag with its
    /// identicals. With S the stack of `store_all_active_equal_dist(L)`, read from the top, and more than one bond in
    /// S:
    ///
    /// 1. For each bond i of S to a line A with a fixed line FA = `distance_chain_to_fixed(A)`
    ///    ([`Self::distance_chain_to_fixed`]) that is not in the identity class of L (+144, more than 0).
    /// 2. For each later bond j of S whose d node has the class number of the d node of i, to a line B:
    ///    `allowed_implication(A, B, L, SYMMETRIC)` must be `true`, A and B must not be symmetric about L
    ///    (`DCM2_g_node::symmetric`), and B must have a fixed line FB = `distance_chain_to_fixed(B)` that is not in the
    ///    identity class of L.
    /// 3. With the base points (slot 51) l of L, a of A, and b of B, and the directions (slot 52 with `(true, true)`)
    ///    u of A and w of B, in this sequence of reads: if −A > u · w (A the angular resolution), w becomes −w. With
    ///    s = (l − a) × u, t = (l − b) × w, and L the linear resolution: if (−L ≤ s or −L ≤ t) and (s ≤ L or t ≤ L),
    ///    `make_constraint(A, B, SYMMETRIC, list, L, true, null, true, NOT_SPECIFIED, 3, false)` (0x5f0ff0).
    ///
    /// The `matrix` seed 1035 runs the rule after `imply_ed_constraints_case_21` makes two IDENTICAL d nodes (task
    /// C.1og: the callbacks of `allowed_implication` at 0x5e7f20 and 0x5e7f64 from 0x8ca3b7, measured with `gdb`).
    ///
    /// # Panics
    ///
    /// As [`Self::allowed_implication_about`] and [`Self::make_symmetric_constraint`].
    pub(crate) fn imply_ed_constraints_from_lines(&mut self, p: Id<Partition>) -> bool {
        let line = |s: &Self, g: Id<GNode>| s.geometry(g).kind == GeometryKind::LINE;
        let list = self.partitions[p].system_dimensions;
        let mut flagged = HashSet::new();
        let mut result = false;
        for l in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if !line(self, l) || flagged.contains(&l) {
                continue;
            }
            self.flag_active_identicals(l, &mut flagged);
            let mut stack = Vec::new();
            self.store_all_active_equal_dist(l, None, &mut stack);
            if stack.len() <= 1 {
                continue;
            }
            stack.reverse();
            let other_class = |s: &Self, f: Id<GNode>| {
                let c = s.g_nodes[f].identity_class;
                c <= 0 || c != s.g_nodes[l].identity_class
            };
            for (i, &h1) in stack.iter().enumerate() {
                let a = self.other_node(h1);
                if !line(self, a) {
                    continue;
                }
                if !self.distance_chain_to_fixed(a).is_some_and(|f| other_class(self, f)) {
                    continue;
                }
                let class = self.class_number(self.bonds[h1].d_node);
                for &h2 in &stack[i + 1..] {
                    if self.class_number(self.bonds[h2].d_node) != class {
                        continue;
                    }
                    let b = self.other_node(h2);
                    if !line(self, b)
                        || !self.allowed_implication_about(a, b, l, ConstraintKind::SYMMETRIC)
                        || self.g_symmetric(a, b, l)
                        || !self.distance_chain_to_fixed(b).is_some_and(|f| other_class(self, f))
                    {
                        continue;
                    }
                    if self.ed_lines_symmetric_sides(l, a, b) {
                        let _ = self.make_symmetric_constraint(a, b, l, list);
                        result = true;
                    }
                }
            }
        }
        result
    }

    /// Step 3 of [`Self::imply_ed_constraints_from_lines`] for the axis `l` and the lines `a` and `b`. O(1).
    fn ed_lines_symmetric_sides(&self, l: Id<GNode>, a: Id<GNode>, b: Id<GNode>) -> bool {
        let view = self.bond_globals().view;
        let (gl, ga, gb) = (self.bond_geometry(l), self.bond_geometry(a), self.bond_geometry(b));
        let pl = gl.line_base_point(&view);
        let pa = ga.line_base_point(&view);
        let pb = gb.line_base_point(&view);
        let u = ga.line_direction(&view, true, true);
        let mut w = gb.line_direction(&view, true, true);
        let r = &self.globals.resolutions;
        if -r.angular > u.dot(w) {
            w = Vec2::new(-w.x, -w.y);
        }
        let s = (pl - pa).cross(u);
        let t = (pl - pb).cross(w);
        let linear = r.linear;
        (-linear <= s || -linear <= t) && (s <= linear || t <= linear)
    }

    /// The static `distance_chain_to_fixed(g)` (0x8c1240): the fixed set of `g` (`fixed_set(null, null)`), else the
    /// fixed set of the other line of the first active DISTANCE bond of `g` (`store_all_active(0)`, from the top) whose
    /// d node is not renormalised (slot 82), not rigid (+232 bit 0), not an internal equal distance, and has no
    /// variable (+128). O(n + b) in the identicals and the bonds.
    fn distance_chain_to_fixed(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        if let Some(fixed) = self.fixed_set_node(g, None) {
            return Some(fixed);
        }
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::DISTANCE, None, &mut stack);
        stack.into_iter().rev().find_map(|h| {
            let d = self.bonds[h].d_node;
            if self.d_directed(d)
                || self.d_nodes[d].rigid
                || self.an_internal_equal_distance(d)
                || self.dimension_has_variable(d)
            {
                return None;
            }
            let other = self.other_node(h);
            if self.geometry(other).kind != GeometryKind::LINE {
                return None;
            }
            self.fixed_set_node(other, None)
        })
    }

    /// The static `imply_ed_constraints_case_14(unknown_list, system_dimension_list)` (0x8c8650, the call after the
    /// loop of `imply_ed_case_12` in 0x8d03c0). The result is `true` if a call of [`Self::imply_ed_case_14`] makes a
    /// d node. O(n·h) calls in the nodes of the unknown list and their hes nodes.
    ///
    /// Each node E of the unknown list from the head, with a flag (a `DCM2_auto_reset_flag`), that is an equal size
    /// (slot 270, `equal_dist`) with no flag: E and its identicals get the flag (`set_flag_on_identicals`). Then each
    /// active hes node of E (`DCM2_equal_size_util::get_next_hes`) whose internal distance D has a line (the type 1)
    /// at its two ends gets `imply_ed_case_14` of the first bond of D (+120), and then of its pair (+64).
    ///
    /// The walk of the hes nodes reads the list +528 of each size from the head. A make puts its hes node at the head
    /// of the list, thus the walk does not see it, as a copy of the active hes nodes at the start of the walk.
    ///
    /// Measured with `gdb` in the `matrix` seed 2726: the rule makes the internal distances 119 and 120 between a
    /// point and a concentric circle (`make_equal_distance` from 0x8bf64e) in the first `re_evaluate`. With no body
    /// for the rule, `DCM2_prune_equal_distances_defined_by_rigid_radius` (0x880710) did not prune the internal
    /// distances 81 and 119, and the radius steps of the first Newton iteration differed.
    ///
    /// # Panics
    ///
    /// As [`Self::imply_ed_case_14`], and for an identical of an equal size that is not an equal size.
    pub(crate) fn imply_ed_constraints_case_14(&mut self, p: Id<Partition>) -> bool {
        let unknown = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        let mut flagged = HashSet::new();
        let mut result = false;
        for e in unknown {
            if !self.is_equal_dist(e) || flagged.contains(&e) {
                continue;
            }
            self.flag_active_identicals(e, &mut flagged);
            let hes: Vec<Id<DNode>> = self
                .stack_all_identicals(e)
                .into_iter()
                .flat_map(|s| {
                    let es = self.equal_size(s);
                    es.hes[..es.active].to_vec()
                })
                .collect();
            for d in hes {
                let [h1, h2] = self.d_nodes[d].bonds;
                let line = |s: &Self, h: Id<Bond>| s.geometry(s.bonds[h].g_node).kind == GeometryKind::LINE;
                if line(self, h1) && line(self, h2) {
                    result |= self.imply_ed_case_14(p, h1);
                    result |= self.imply_ed_case_14(p, h2);
                }
            }
        }
        result
    }

    /// The static `imply_ed_case_14(h, system_dimension_list)` (0x8bf430) of the bond `h` of an internal distance D
    /// between two lines. The result is `true` after a make. O(t·c·b) in the TANGENT bonds of the first line, the
    /// COINCIDENT bonds of the second line, and the bonds of the tests.
    ///
    /// L1 is the node of `h` (+8 → +24), L2 the node of its pair (+64), and S the equal size of D (slot 77). For each
    /// active TANGENT bond t of L1 (`store_all_active(7)`, from the top) to a circle C (the types 2 and 12), and each
    /// active COINCIDENT bond k of L2 (`store_all_active(6)`, from the top) to a point P (the type 0): if P and C are
    /// concentric (`DCM2_g_node::concentric`, 0x48d0f0), P is not coincident to C (`coincident_to`, 0x5f2150), and
    /// P has no equal distance of S to C (`equal_distance_with_es`, 0x464e40), then:
    ///
    /// 1. `DCM2_g_node::make_equal_distance(P, C, S, list, null)` (0x464870): an internal distance of S between P
    ///    and C with no EQUAL_DISTANCE d node, slot 39 (`just_constructed`), slot 51 (`initialise(false, true,
    ///    false)`), and slot 253 (`add_implied_parallel(list, true, null, true, NOT_SPECIFIED, false)`), which acts
    ///    only on two lines.
    /// 2. With `collect_constraint_loops(2)`: a `DCM2_constraint_loop` ("imply_ed_case_fourteen") with D, the d
    ///    nodes of t and k, `add_path(P, C, 512)`, `add_path(L1, node of t, 1024)`, `add_path(L2, node of k, 1024)`,
    ///    and the new d node.
    ///
    /// The function stops after the first make.
    ///
    /// # Panics
    ///
    /// For a d node with no equal size, and as [`Self::add_implied_parallel_slot`].
    fn imply_ed_case_14(&mut self, p: Id<Partition>, h: Id<Bond>) -> bool {
        let d = self.bonds[h].d_node;
        let first = self.bonds[h].g_node;
        let pair = self.bonds[h]
            .pair
            .expect("a bond of an internal distance has its pair (+64)");
        let second = self.bonds[pair].g_node;
        let size = self
            .equal_size_of_d(d)
            .expect("slot 77 of an internal distance gives its equal size");
        for t in self.active_stack(first, ConstraintKind::TANGENT) {
            let circle = self.other_node(t);
            if !matches!(self.geometry(circle).kind.0, 2 | 12) {
                continue;
            }
            for k in self.active_stack(second, ConstraintKind::COINCIDENT) {
                let point = self.other_node(k);
                if self.geometry(point).kind != GeometryKind::POINT
                    || !self.concentric(point, circle)
                    || self.coincident_to(point, circle)
                    || self.equal_distance_with_es(point, circle, size)
                {
                    continue;
                }
                let list = self.partitions[p].system_dimensions;
                let new = self.new_internal_distance(p, point, circle, size, None);
                self.just_constructed(new);
                self.initialise_d_node(new);
                let _ = self.add_implied_parallel_slot(new, list, true, true, false);
                if self.collect_constraint_loops(p, 2) {
                    let mut members = vec![d, self.bonds[t].d_node, self.bonds[k].d_node];
                    members.extend(self.equivalence_path(point, circle, GComp::POSITION));
                    members.extend(self.equivalence_path(first, self.bonds[t].g_node, GComp::LINE_OFFSET));
                    members.extend(self.equivalence_path(second, self.bonds[k].g_node, GComp::LINE_OFFSET));
                    members.push(new);
                    self.partitions[p].plan.ed_case_14_loops.push(members);
                }
                return true;
            }
        }
        false
    }

    /// `DCM2_g_node::equal_distance_with_es(g, es, null)` (0x464e40) of `a`: `true` if a bond of
    /// `store_all_active_equal_dist(a)` (from the top) goes to a node with an identity class (+144) more than 0 that
    /// is the class of `g`, and its d node has an equal size (slot 77) with an identity class more than 0 that is the
    /// class of `es`. O(b) in the bonds of `a` and its identicals.
    fn equal_distance_with_es(&self, a: Id<GNode>, g: Id<GNode>, es: Id<GNode>) -> bool {
        let mut stack = Vec::new();
        self.store_all_active_equal_dist(a, None, &mut stack);
        let class = self.g_nodes[g].identity_class;
        let size_class = self.g_nodes[es].identity_class;
        stack.iter().rev().any(|&h| {
            let other = self.g_nodes[self.other_node(h)].identity_class;
            other > 0
                && other == class
                && self
                    .equal_size_of_d(self.bonds[h].d_node)
                    .map(|s| self.g_nodes[s].identity_class)
                    .is_some_and(|c| c > 0 && c == size_class)
        })
    }

    /// The loop of `imply_ed_case_12` (0x8be5a0) in `DCM2_constraints_implied_by_equal_distances` (decompiled lines
    /// 336 thru 353): [`Self::imply_ed_case_12`] of each circle or ellipse (the types 2, 3, and 12) of the unknown list
    /// from its head. The walk reads the next node after the call, and stops at the head of the list. O(n) calls.
    ///
    /// # Panics
    ///
    /// As [`Self::imply_ed_case_12`].
    fn imply_ed_case_12_all(&mut self, p: Id<Partition>) -> bool {
        let unknown = self.partitions[p].unknown;
        let list = self.partitions[p].system_dimensions;
        let Some(mut g) = self.g_lists[unknown].head() else {
            return false;
        };
        let mut result = false;
        loop {
            if matches!(self.geometry(g).kind.0, 2 | 3 | 12) {
                result |= self.imply_ed_case_12(p, g, list);
            }
            let head = self.g_lists[unknown].head();
            match self.g_nodes[g].links.next() {
                Some(next) if Some(next) != head => g = next,
                _ => return result,
            }
        }
    }

    /// The static `imply_ed_case_12(C, list)` (0x8be5a0) of the curve C: the IDENTICAL of two points on C at the same
    /// equal distance from a point on C. O(c·s²) in the COINCIDENT bonds of C and the DISTANCE bonds of their points.
    ///
    /// For each active COINCIDENT bond of C (`store_all_active(6)`, from the last push) to a point A, with the stack S
    /// of the active DISTANCE bonds of A (`store_all_active(0)`, from the last push): for each bond i of S that is an
    /// internal equal distance to a point B on C (`coincident_to(B, C)`), with the line N through A and B
    /// (`line_through_points(A, B, null, null, true)`): each next bond j of S, an internal equal distance of the same
    /// equal size (slot 274: the identity class of the equal size, more than 0), to a point X that is not in the
    /// identity class of B, on C and on N, gives the IDENTICAL of X and B (`make_constraint(X, IDENTICAL, B, list,
    /// null, null, NOT_SPECIFIED, false, true)`, [`Self::make_identical`]). The result is `true` after an IDENTICAL.
    ///
    /// # Panics
    ///
    /// As [`Self::make_identical`].
    fn imply_ed_case_12(&mut self, p: Id<Partition>, curve: Id<GNode>, list: Id<NodeList<DNode>>) -> bool {
        let point = |s: &Self, g: Id<GNode>| s.geometry(g).kind == GeometryKind::POINT;
        let size_class = |s: &Self, d: Id<DNode>| {
            let size = s
                .equal_size_of_d(d)
                .expect("an internal equal distance has its equal size (slot 274)");
            s.g_nodes[size].identity_class
        };
        let mut coincident = Vec::new();
        self.store_active_bonds_of_kind(curve, ConstraintKind::COINCIDENT, None, &mut coincident);
        let mut result = false;
        // The original reads each stack from index 0 of its top pointer: the last push first.
        for h in coincident.into_iter().rev() {
            let a = self.other_node(h);
            if !point(self, a) {
                continue;
            }
            let mut distances = Vec::new();
            self.store_active_bonds_of_kind(a, ConstraintKind::DISTANCE, None, &mut distances);
            distances.reverse();
            for (i, &hi) in distances.iter().enumerate() {
                let di = self.bonds[hi].d_node;
                if !self.an_internal_equal_distance(di) {
                    continue;
                }
                let b = self.other_node(hi);
                if !point(self, b) || !self.coincident_to(b, curve) {
                    continue;
                }
                let Some(n) = self.line_through_points(a, b) else {
                    continue;
                };
                let size = size_class(self, di);
                for &hj in &distances[i + 1..] {
                    let dj = self.bonds[hj].d_node;
                    if !self.an_internal_equal_distance(dj) || size <= 0 || size_class(self, dj) != size {
                        continue;
                    }
                    let x = self.other_node(hj);
                    if !point(self, x) {
                        continue;
                    }
                    let class = self.g_nodes[x].identity_class;
                    if class > 0 && class == self.g_nodes[b].identity_class {
                        continue;
                    }
                    if self.coincident_to(x, curve) && self.coincident_to(x, n) {
                        let _ = self.make_identical(p, x, b, list);
                        result = true;
                    }
                }
            }
        }
        result
    }

    /// The loop of `imply_ed_case_3` (0x8c60f0) in `DCM2_constraints_implied_by_equal_distances` (0x8d03c0, decompiled
    /// lines 104 thru 120): [`Self::imply_ed_case_3`] of each point of the unknown list from its head. The walk reads
    /// the next node after the call, and stops at the head of the list (read again after each call). O(n) calls.
    ///
    /// # Panics
    ///
    /// As [`Self::imply_ed_case_3`].
    fn imply_ed_case_3_all(&mut self, p: Id<Partition>) -> bool {
        let unknown = self.partitions[p].unknown;
        let list = self.partitions[p].system_dimensions;
        let Some(mut g) = self.g_lists[unknown].head() else {
            return false;
        };
        let mut result = false;
        loop {
            if self.geometry(g).kind == GeometryKind::POINT {
                result |= self.imply_ed_case_3(p, g, list);
            }
            let head = self.g_lists[unknown].head();
            match self.g_nodes[g].links.next() {
                Some(next) if Some(next) != head => g = next,
                _ => return result,
            }
        }
    }

    /// The static `imply_ed_case_3(A, list)` (0x8c60f0) of the point A: the PERPENDICULAR of a line through two
    /// points of equal distances and a line at the same distance. The result is `true` after a make. O(s²·b) in the
    /// DISTANCE bonds of A and the bonds of the tests.
    ///
    /// S is the stack of the active DISTANCE bonds of A (`store_all_active(0)`, read from the top), with two bonds or
    /// more. For each bond i of S that is an internal equal distance to a point B, with the line L through A and B
    /// (`line_through_points(A, B, &h1, &h2, true)`): each other bond j of S that is active (+52 is not 1), an
    /// internal equal distance with the class number of i, and that goes to a line M with a COINCIDENT bond h3 to B
    /// (`DCM2_constrained_to(M, B, COINCIDENT)`, 0x8c6030), M not perpendicular to L, and
    /// `allowed_implication(L, M)`: `make_constraint(L, PERPENDICULAR, M, list, null, null, NOT_SPECIFIED, false,
    /// true)` (0x5f12d0, [`Self::make_pp_constraint`]), with `collect_constraint_loops(0)` the loop "imply_ed_case_3"
    /// (the d nodes of i, j, h1, h2, and h3, the paths of the positions and of the lines, and the new d node as the
    /// implied member), and slot 58 (`prune(14)`) of the d node of j.
    ///
    /// Measured with `gdb` in the `matrix` seeds 350 and 3373: the rule prunes internal distances in
    /// `prune_overconstrained` (`DCM2_d_node::prune` from `imply_ed_case_3`).
    ///
    /// # Panics
    ///
    /// As [`Self::make_pp_constraint`] and [`Self::class_number`].
    fn imply_ed_case_3(&mut self, p: Id<Partition>, a: Id<GNode>, list: Id<NodeList<DNode>>) -> bool {
        let distances = self.active_stack(a, ConstraintKind::DISTANCE);
        if distances.len() <= 1 {
            return false;
        }
        let mut result = false;
        for (i, &hi) in distances.iter().enumerate() {
            let di = self.bonds[hi].d_node;
            let b = self.other_node(hi);
            if !self.an_internal_equal_distance(di) || self.geometry(b).kind != GeometryKind::POINT {
                continue;
            }
            let Some((l, h1, h2)) = self.line_through_points_bonds(a, b) else {
                continue;
            };
            for (j, &hj) in distances.iter().enumerate() {
                if j == i || self.bonds[hj].passive {
                    continue;
                }
                let dj = self.bonds[hj].d_node;
                if !self.an_internal_equal_distance(dj) || self.class_number(di) != self.class_number(dj) {
                    continue;
                }
                let m = self.other_node(hj);
                if self.geometry(m).kind != GeometryKind::LINE {
                    continue;
                }
                let class = self.g_nodes[b].identity_class;
                let Some(h3) = self.active_stack(m, ConstraintKind::COINCIDENT).into_iter().find(|&h| {
                    let c = self.g_nodes[self.other_node(h)].identity_class;
                    c > 0 && c == class
                }) else {
                    continue;
                };
                if self.perpendicular(m, l) || !self.allowed_implication(l, m) {
                    continue;
                }
                let made = self.make_pp_constraint(p, list, l, m, false);
                if self.collect_constraint_loops(p, 0) {
                    let pair = |s: &Self, h: Id<Bond>| s.bonds[h].pair.expect("a bond of a d node has a pair");
                    let mut members = vec![
                        di,
                        dj,
                        self.bonds[h1].d_node,
                        self.bonds[h2].d_node,
                        self.bonds[h3].d_node,
                    ];
                    members.extend(self.equivalence_path(
                        self.bonds[hi].g_node,
                        self.bonds[hj].g_node,
                        GComp::POSITION,
                    ));
                    members.extend(self.equivalence_path(a, self.bonds[h1].g_node, GComp::POSITION));
                    members.extend(self.equivalence_path(b, self.bonds[h2].g_node, GComp::POSITION));
                    let (l1, l2) = (self.bonds[pair(self, h1)].g_node, self.bonds[pair(self, h2)].g_node);
                    members.extend(self.equivalence_path(l1, l2, GComp::LINE_OFFSET));
                    members.extend(self.equivalence_path(m, self.bonds[h3].g_node, GComp::LINE_OFFSET));
                    members.push(made);
                    self.partitions[p].plan.zero_triangle_loops.push(members);
                }
                let _ = self.prune_d_node(dj, crate::model::status::NodeStatus::Pruned);
                result = true;
            }
        }
        result
    }

    /// The loop of `imply_ed_case_9` (0x8c2040) in `DCM2_constraints_implied_by_equal_distances` (decompiled lines 260
    /// thru 280): [`Self::imply_ed_case_9`] of each point of the unknown list from its head. The walk reads the next
    /// node after the call, and stops at the head of the list (read again after each call). O(n) calls.
    ///
    /// # Panics
    ///
    /// As [`Self::imply_ed_case_9`].
    fn imply_ed_case_9_all(&mut self, p: Id<Partition>) -> bool {
        let unknown = self.partitions[p].unknown;
        let list = self.partitions[p].system_dimensions;
        let Some(mut g) = self.g_lists[unknown].head() else {
            return false;
        };
        let mut result = false;
        loop {
            if self.geometry(g).kind == GeometryKind::POINT {
                result |= self.imply_ed_case_9(p, g, list);
            }
            let head = self.g_lists[unknown].head();
            match self.g_nodes[g].links.next() {
                Some(next) if Some(next) != head => g = next,
                _ => return result,
            }
        }
    }

    /// The static `imply_ed_case_9(A, list)` (0x8c2040) of the point A: the IDENTICAL of two lines L and M through
    /// the points of two pairs of equal distances. O(s²·b³) in the DISTANCE and COINCIDENT bonds of the nodes of the
    /// walk.
    ///
    /// S is the stack of the active DISTANCE bonds of A (`store_all_active(0)`, read from the top). It must have two
    /// bonds or more. "In the class of" means that the identity class (+144) is more than 0 and the same.
    ///
    /// 1. For each bond i of S that is an internal equal distance (`an_internal_equal_distance`) to a point B that is
    ///    not in the class of A, with the line N through A and B (`line_through_points(A, B)`): for each next bond j of
    ///    S, an internal equal distance of the same equal size (slot 76: the class of the equal size) to a point C
    ///    that is not in the class of B, on N (`coincident_to(C, N, stack)` with the active COINCIDENT bonds of C):
    /// 2. For each COINCIDENT bond of C (the stack of step 1) to a line L perpendicular to N: for each active
    ///    COINCIDENT bond of L to a point X that is not in the class of C, and each active internal equal distance of X
    ///    to a point Y that is not in the class of X, with the line K through X and Y parallel to N
    ///    (`DCM2_g_node::parallel`): if Y has two active DISTANCE bonds or more, for each internal equal distance of Y
    ///    to a point Z that is not in the class of X, on K (`coincident_to(Z, K)`), and not in the class of B:
    /// 3. With the line M through B and Z, parallel to L and not in the class of L: if B and C are at the same side
    ///    of A along N, and X and Z at the same side of Y along K ([`Self::ed_points_same_side`]), the IDENTICAL of L
    ///    and M (`make_constraint(L, IDENTICAL, M, list, null, null, NOT_SPECIFIED, false, true)`,
    ///    [`Self::make_identical`]), and the result is `true`. The walk continues.
    ///
    /// Measured with `gdb` in the CAD model of the seed 17194: the rule makes the IDENTICAL of the lines 17 and 9
    /// (the application pointers) in each evaluation.
    ///
    /// # Panics
    ///
    /// As [`Self::make_identical`].
    fn imply_ed_case_9(&mut self, p: Id<Partition>, a: Id<GNode>, list: Id<NodeList<DNode>>) -> bool {
        let point = |s: &Self, g: Id<GNode>| s.geometry(g).kind == GeometryKind::POINT;
        let line = |s: &Self, g: Id<GNode>| s.geometry(g).kind == GeometryKind::LINE;
        let class = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        let one_class = |s: &Self, x: Id<GNode>, y: Id<GNode>| class(s, x) > 0 && class(s, x) == class(s, y);
        let size_class = |s: &Self, d: Id<DNode>| {
            let size = s
                .equal_size_of_d(d)
                .expect("an internal equal distance has its equal size (slot 76)");
            class(s, size)
        };
        let distances = self.active_stack(a, ConstraintKind::DISTANCE);
        if distances.len() <= 1 {
            return false;
        }
        let mut result = false;
        for (i, &hi) in distances.iter().enumerate() {
            let di = self.bonds[hi].d_node;
            let b = self.other_node(hi);
            if !self.an_internal_equal_distance(di) || !point(self, b) || one_class(self, a, b) {
                continue;
            }
            let Some(n) = self.line_through_points(a, b) else {
                continue;
            };
            let size = size_class(self, di);
            for &hj in &distances[i + 1..] {
                let dj = self.bonds[hj].d_node;
                if !self.an_internal_equal_distance(dj) || size <= 0 || size_class(self, dj) != size {
                    continue;
                }
                let c = self.other_node(hj);
                if !point(self, c) || one_class(self, c, b) {
                    continue;
                }
                let on_c = self.active_stack(c, ConstraintKind::COINCIDENT);
                if self.coincident_bond_in(&on_c, n).is_none() {
                    continue;
                }
                for &k in &on_c {
                    let l = self.other_node(k);
                    if line(self, l) && self.perpendicular(n, l) {
                        result |= self.imply_ed_case_9_line(p, [a, b, c, n, l], list);
                    }
                }
            }
        }
        result
    }

    /// Steps 2 and 3 of [`Self::imply_ed_case_9`] for the nodes A, B, C, N, and L. O(c·s²) in the bonds of the walk.
    fn imply_ed_case_9_line(
        &mut self,
        p: Id<Partition>,
        [a, b, c, n, l]: [Id<GNode>; 5],
        list: Id<NodeList<DNode>>,
    ) -> bool {
        let point = |s: &Self, g: Id<GNode>| s.geometry(g).kind == GeometryKind::POINT;
        let one_class = |s: &Self, x: Id<GNode>, y: Id<GNode>| {
            let k = s.g_nodes[x].identity_class;
            k > 0 && k == s.g_nodes[y].identity_class
        };
        let mut made = false;
        for k2 in self.active_stack(l, ConstraintKind::COINCIDENT) {
            let x = self.other_node(k2);
            if !point(self, x) || one_class(self, c, x) {
                continue;
            }
            for k3 in self.active_stack(x, ConstraintKind::DISTANCE) {
                let y = self.other_node(k3);
                if !self.an_internal_equal_distance(self.bonds[k3].d_node) || !point(self, y) || one_class(self, x, y) {
                    continue;
                }
                let Some(k_line) = self.line_through_points(x, y) else {
                    continue;
                };
                if !self.g_parallel(k_line, n) {
                    continue;
                }
                let of_y = self.active_stack(y, ConstraintKind::DISTANCE);
                if of_y.len() <= 1 {
                    continue;
                }
                for k4 in of_y {
                    let z = self.other_node(k4);
                    if !self.an_internal_equal_distance(self.bonds[k4].d_node)
                        || !point(self, z)
                        || one_class(self, z, x)
                        || self.coincident_bond_to(z, k_line).is_none()
                        || one_class(self, b, z)
                    {
                        continue;
                    }
                    let Some(m) = self.line_through_points(b, z) else {
                        continue;
                    };
                    if !self.g_parallel(m, l)
                        || one_class(self, m, l)
                        || !self.ed_points_same_side(a, b, c, n)
                        || !self.ed_points_same_side(y, z, x, k_line)
                    {
                        continue;
                    }
                    self.make_identical(p, l, m, list);
                    made = true;
                }
            }
        }
        made
    }

    /// The static `points_same_side(globals, A, P, Q, L)` (0x8c1f10) for the points `a`, `p`, and `q` and the line
    /// `l`: with A′, P′, and Q′ the projections (`DCM2_gm_projected_point`) of the positions (geometry slot 50,
    /// `point_value(true)`) onto L, `(P′ − A′)·(Q′ − A′)` is more than the linear resolution (`comisd` with
    /// `setnbe`, thus a NaN gives `false`). O(1).
    fn ed_points_same_side(&self, a: Id<GNode>, p: Id<GNode>, q: Id<GNode>, l: Id<GNode>) -> bool {
        let globals = self.bond_globals();
        let line = self.bond_geometry(l);
        let project = |g: Id<GNode>| {
            let position = self.bond_geometry(g).value(&globals.view);
            crate::measure::dimension_points::gm_projected_point(position, &line, &globals).0
        };
        let (pa, pp, pq) = (project(a), project(p), project(q));
        (pp - pa).dot(pq - pa) > self.globals.resolutions.linear
    }

    /// The loop of `imply_ed_case_18` (0x8c0990) in `DCM2_constraints_implied_by_equal_distances` (decompiled lines 375
    /// thru 386): each internal equal distance d node of `system_dimension_list` from the head gives
    /// [`Self::imply_ed_case_18`] with its first bond (+120), then with the pair of that bond. The walk reads the next
    /// field of the d node after the two calls, and stops at the head of the list. The result is `true` if a call
    /// gives `true`. O(d·b⁴) in the d nodes and the COINCIDENT bonds of the walk.
    ///
    /// # Panics
    ///
    /// As [`Self::imply_ed_case_18`].
    fn imply_ed_case_18_all(&mut self, p: Id<Partition>) -> bool {
        let list = self.partitions[p].system_dimensions;
        let Some(head) = self.d_lists[list].head() else {
            return false;
        };
        let mut result = false;
        let mut d = head;
        loop {
            if self.an_internal_equal_distance(d) {
                let h = self.d_nodes[d].bonds[0];
                let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
                let first = self.imply_ed_case_18(p, h, list);
                let second = self.imply_ed_case_18(p, pair, list);
                result |= first || second;
            }
            let Some(head) = self.d_lists[list].head() else {
                return result;
            };
            match self.d_nodes[d].links.next() {
                Some(next) if next != head => d = next,
                _ => return result,
            }
        }
    }

    /// The static `imply_ed_case_18(h, list)` (0x8c0990): an IDENTICAL of two lines that bound two equal distances of
    /// one rectangle. The result is `true` if the rule makes an IDENTICAL. O(b⁴) in the COINCIDENT bonds of the walk.
    ///
    /// With G the g node of `h` and F the node of its pair, two points of different identity classes (+144), and L the
    /// line through G and F (`line_through_points(F, null, null, true)`):
    ///
    /// 1. SF and SG are `store_all_active(COINCIDENT)` of F and of G. With no bond in SF, the result is `false`.
    /// 2. Each line A of SG (from the top) perpendicular to L (`DCM2_g_node::perpendicular`), and each line B of SF
    ///    perpendicular to L: each point P of `store_all_active(COINCIDENT)` of A that is not an identical of G or F,
    ///    with Q = `equal_distance_with(G, F, P)` ([`Self::equal_distance_partner`]) not an identical of G, F, or P.
    /// 3. The line through P and Q must be parallel to L (`DCM2_g_node::parallel`), of a different class. Then each line
    ///    C of `store_all_active(COINCIDENT)` of Q, parallel to B, of a different class from B, with
    ///    `allowed_implication(B, C)`.
    /// 4. With the values pG, pF, pP, and pQ (slot 50 with `true`), the direction u = `D3U_normalise(pF − pG)` and w =
    ///    `D3U_normalise(pQ − pP)`: if −A is not more than u · w, and with b and d the base point (slot 51) and the
    ///    direction (slot 52 with `(true, true)`) of A, L² ≤ ((pF − b) × d)·((pQ − b) × d): B gets an IDENTICAL to C
    ///    (`make_constraint(B, IDENTICAL, C, list, null, null, NOT_SPECIFIED, false, true)`, [`Self::make_identical`]).
    ///
    /// A and its slots 51 and 52 can read the application for a line with no cache. L and A are the resolutions.
    ///
    /// # Panics
    ///
    /// As [`Self::make_identical`].
    fn imply_ed_case_18(&mut self, p: Id<Partition>, h: Id<Bond>, list: Id<NodeList<DNode>>) -> bool {
        let class = |s: &Self, x: Id<GNode>| s.g_nodes[x].identity_class;
        let g = self.bonds[h].g_node;
        let f = self.other_node(h);
        if self.geometry(g).kind != GeometryKind::POINT || self.geometry(f).kind != GeometryKind::POINT {
            return false;
        }
        let cg = class(self, g);
        if cg > 0 && class(self, f) == cg {
            return false;
        }
        let Some(line) = self.line_through_points(g, f) else {
            return false;
        };
        let f_stack = self.active_stack(f, ConstraintKind::COINCIDENT);
        if f_stack.is_empty() {
            return false;
        }
        let g_stack = self.active_stack(g, ConstraintKind::COINCIDENT);
        let mut result = false;
        for &ha in &g_stack {
            let a = self.other_node(ha);
            if self.geometry(a).kind != GeometryKind::LINE || !self.perpendicular(a, line) {
                continue;
            }
            for &hb in &f_stack {
                let b = self.other_node(hb);
                if self.geometry(b).kind != GeometryKind::LINE || !self.perpendicular(b, line) {
                    continue;
                }
                for ha2 in self.active_stack(a, ConstraintKind::COINCIDENT) {
                    let pt = self.other_node(ha2);
                    let cp = class(self, pt);
                    if self.geometry(pt).kind != GeometryKind::POINT
                        || (cp > 0 && (cp == class(self, g) || cp == class(self, f)))
                    {
                        continue;
                    }
                    let Some(q) = self.equal_distance_partner(g, f, pt) else {
                        continue;
                    };
                    let cq = class(self, q);
                    if cq > 0 && (cq == class(self, g) || cq == class(self, f)) {
                        continue;
                    }
                    let cp = class(self, pt);
                    if cq == cp && cp > 0 {
                        continue;
                    }
                    let Some(pq) = self.line_through_points(pt, q) else {
                        continue;
                    };
                    let cl = class(self, pq);
                    if !self.g_parallel(pq, line) || (cl > 0 && cl == class(self, line)) {
                        continue;
                    }
                    for hc in self.active_stack(q, ConstraintKind::COINCIDENT) {
                        let c = self.other_node(hc);
                        if self.geometry(c).kind != GeometryKind::LINE || !self.g_parallel(c, b) {
                            continue;
                        }
                        let cc = class(self, c);
                        if (cc > 0 && cc == class(self, b)) || !self.allowed_implication(b, c) {
                            continue;
                        }
                        if self.ed_case_18_bounds(a, [g, f, pt, q]) {
                            self.make_identical(p, b, c, list);
                            result = true;
                        }
                    }
                }
            }
        }
        result
    }

    /// The geometric test of step 4 of [`Self::imply_ed_case_18`] for the line A and the points G, F, P, and Q. O(1),
    /// plus the reads of a line with no cache.
    fn ed_case_18_bounds(&self, a: Id<GNode>, [g, f, pt, q]: [Id<GNode>; 4]) -> bool {
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        let value = |x: Id<GNode>| self.bond_geometry(x).value(&view);
        let (pg, pf, pp, pq) = (value(g), value(f), value(pt), value(q));
        let u = (pf - pg).normalised();
        let w = (pq - pp).normalised();
        if -r.angular > u.dot(w) {
            return false;
        }
        let geometry = self.bond_geometry(a);
        let base = geometry.line_base_point(&view);
        let d = geometry.line_direction(&view, true, true);
        let s1 = (pf - base).cross(d);
        let s2 = (pq - base).cross(d) * s1;
        r.linear * r.linear <= s2
    }

    /// `DCM2_g_node::equal_distance_with(f, pt, null, null)` (0x464aa0) of `g`: with D the d node of
    /// `any_equal_distances(g, f)` ([`Self::equal_distance_to`]), the node at the other end of the first bond of
    /// `store_all_active_equal_dist(pt)` (from the top of the stack) whose equal size (slot 76, then the g node of its
    /// bond) has the identity class (+144, more than 0) of the equal size of D. `None` if D or the bond does not
    /// exist. O(b) in the equal distance bonds of `g` and `pt`.
    fn equal_distance_partner(&self, g: Id<GNode>, f: Id<GNode>, pt: Id<GNode>) -> Option<Id<GNode>> {
        let d = self.equal_distance_to(g, f)?;
        let size_class = |d: Id<DNode>| {
            let size = self
                .equal_size_of_d(d)
                .expect("an internal equal distance has its equal size (slot 76)");
            self.g_nodes[size].identity_class
        };
        let class = size_class(d);
        let mut stack = Vec::new();
        self.store_all_active_equal_dist(pt, None, &mut stack);
        stack.into_iter().rev().find_map(|h| {
            let c = size_class(self.bonds[h].d_node);
            (c > 0 && c == class).then(|| self.other_node(h))
        })
    }

    /// The static `imply_ed_constraints_from_points(unknown_list, system_dimension_list, global data)` (0x8ca690): a
    /// COINCIDENT between two points of two equal distances that share an end, on the line of the first distance.
    /// O(n·b·h) in the points of the unknown list, their equal distance bonds, and the hes nodes of each equal size.
    ///
    /// Each point G of the unknown list from its head, with no flag (a flag on the identicals of each such point):
    ///
    /// 1. `DCM2_prune_imply_equal_distance_case_5(G, list)` ([`Self::prune_imply_equal_distance_case_5`]).
    /// 2. S is `store_all_active_equal_dist` of G. With two bonds or more, each bond of S from the top
    ///    ([`Self::ed_from_points_point`]).
    /// 3. The result is `true` if step 2 makes a COINCIDENT, or if step 1 gives more than 0.
    ///
    /// The walk reads the next field of the node after its steps, and stops at the head of the list. The original
    /// reads the head again after step 2 of a point.
    ///
    /// # Panics
    ///
    /// As [`Self::prune_imply_equal_distance_case_5`], [`Self::active_hes_of`], and [`Self::make_constraint`].
    pub(crate) fn imply_ed_constraints_from_points(&mut self, p: Id<Partition>) -> bool {
        let unknown = self.partitions[p].unknown;
        let list = self.partitions[p].system_dimensions;
        let Some(mut head) = self.g_lists[unknown].head() else {
            return false;
        };
        let mut flagged = HashSet::new();
        let mut result = false;
        let mut g = head;
        loop {
            if self.geometry(g).kind == GeometryKind::POINT && !flagged.contains(&g) {
                self.flag_active_identicals(g, &mut flagged);
                let pruned = self.prune_imply_equal_distance_case_5(g);
                let mut stack = Vec::new();
                self.store_all_active_equal_dist(g, None, &mut stack);
                stack.reverse();
                let made = stack.len() > 1 && self.ed_from_points_point(g, &stack, list);
                result |= made || pruned > 0;
                match self.g_lists[unknown].head() {
                    Some(h) => head = h,
                    None => return result,
                }
            }
            match self.g_nodes[g].links.next() {
                Some(next) if next != head => g = next,
                _ => return result,
            }
        }
    }

    /// Step 2 of [`Self::imply_ed_constraints_from_points`] for the point G and its equal distance stack `stack` (from
    /// the top). The result is `true` if the step makes a COINCIDENT. O(b·h) in the stack and the hes nodes.
    ///
    /// For each bond i of the stack to a point Q, with a line L through G and Q (`line_through_points(Q, null, null,
    /// true)`), and for each other d node D of the active hes nodes of the equal size of i (slot 77), with the ends A
    /// (the first bond) and B, and E the g node of i: the classes (+144) of A, B, Q, and G select a centre C, a point
    /// X, and a far point F ([`Self::ed_from_points_select`]). Then X must be on L (`DCM2_g_node::coincident_to`), and
    /// X and F at the same side of C (`DCM2_eq_dist_points_on_same_side(C, X, F)`, [`eq_dist_points_on_same_side`]):
    /// then `make_constraint(X, F, COINCIDENT, list, null, true, null, true, NOT_SPECIFIED, 3, false)` (0x5f0ff0).
    fn ed_from_points_point(&mut self, g: Id<GNode>, stack: &[Id<Bond>], list: Id<NodeList<DNode>>) -> bool {
        let mut made = false;
        for &h in stack {
            let q = self.other_node(h);
            if self.geometry(q).kind != GeometryKind::POINT {
                continue;
            }
            let Some(line) = self.line_through_points(g, q) else {
                continue;
            };
            let d = self.bonds[h].d_node;
            let e = self.bonds[h].g_node;
            for other in self.active_hes_of(d) {
                if other == d {
                    continue;
                }
                let [a, b] = self.hes_ends(other);
                let Some(FromPointsSelection {
                    centre,
                    point: x,
                    far,
                    test,
                }) = self.ed_from_points_select(g, q, e, a, b)
                else {
                    continue;
                };
                if test {
                    let cx = self.g_nodes[x].identity_class;
                    if self.geometry(x).kind != GeometryKind::POINT
                        || (cx > 0 && cx == self.g_nodes[far].identity_class)
                    {
                        continue;
                    }
                }
                if self.coincident_to(x, line) && self.eq_dist_points_on_same_side(centre, x, far) {
                    self.make_constraint(x, far, ConstraintKind::COINCIDENT, list);
                    made = true;
                }
            }
        }
        made
    }

    /// The selection of `imply_ed_constraints_from_points` (0x8ca690, decompiled lines 120 thru 210) for the point G,
    /// the other end Q of its bond, the g node E of the bond, and the ends A and B of the other hes d node: (C, X, F,
    /// t), or `None`. With t, X must be a point whose class (+144) is 0 or less or is not the class of F (`LABEL_20`).
    /// Without t, the code goes to the test of the line directly (`LABEL_23`). O(1).
    ///
    /// With cA, cB, cQ, and cG the classes:
    ///
    /// - cA ≤ 0: with cB > 0 and cB = cQ: (Q, A, E, t). With cB > 0, cB ≠ cQ, and cG = cB: (G, A, Q, t).
    /// - cA > 0 and cA = cQ: (Q, B, E, t).
    /// - cA > 0, cA ≠ cQ, and cB ≤ 0: with cA = cG and a point B, (G, B, Q, no t).
    /// - cA > 0, cA ≠ cQ, and cB > 0: (Q, A, E, t) if cQ = cB, else (G, B, Q, t) if cA = cG, else (G, A, Q, t) if
    ///   cG = cB.
    fn ed_from_points_select(
        &self,
        g: Id<GNode>,
        q: Id<GNode>,
        e: Id<GNode>,
        a: Id<GNode>,
        b: Id<GNode>,
    ) -> Option<FromPointsSelection> {
        let class = |x: Id<GNode>| self.g_nodes[x].identity_class;
        let pick = |centre, point, far, test| FromPointsSelection {
            centre,
            point,
            far,
            test,
        };
        let (ca, cb, cq, cg) = (class(a), class(b), class(q), class(g));
        if ca <= 0 {
            if cb <= 0 {
                return None;
            }
            if cb == cq {
                return Some(pick(q, a, e, true));
            }
            return (cg == cb).then(|| pick(g, a, q, true));
        }
        if ca == cq {
            return Some(pick(q, b, e, true));
        }
        if cb <= 0 {
            return (ca == cg && self.geometry(b).kind == GeometryKind::POINT).then(|| pick(g, b, q, false));
        }
        if cq == cb {
            return Some(pick(q, a, e, true));
        }
        if ca == cg {
            return Some(pick(g, b, q, true));
        }
        (cg == cb).then(|| pick(g, a, q, true))
    }

    /// `DCM2_eq_dist_points_on_same_side(a1, a2, a3)` (0x5c9260) of the geometries of three g nodes: `true` if a2 and
    /// a3 are on one ray from a1. O(1).
    ///
    /// u = v(a2) − v(a1) and w = v(a3) − v(a1), with v the value (slot 169 with `true`, a1 read two times). With
    /// `D3U_vec2::normalise` of u and w (each must give `true`), the result is `2L ≤ |u|`, `2L ≤ |w|`, `|û × ŵ| ≤ A`,
    /// and `û · ŵ > 0`, with the lengths before the normalise. L and A are the resolutions (+88 and +96 of the
    /// manager globals of a1).
    fn eq_dist_points_on_same_side(&self, a1: Id<GNode>, a2: Id<GNode>, a3: Id<GNode>) -> bool {
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        let u = self.bond_geometry(a2).value(&view) - self.bond_geometry(a1).value(&view);
        let w = self.bond_geometry(a3).value(&view) - self.bond_geometry(a1).value(&view);
        let (lu, lw) = (u.length(), w.length());
        let (Some(un), Some(wn)) = (d3u_normalise(u), d3u_normalise(w)) else {
            return false;
        };
        let two = r.linear + r.linear;
        two <= lu && two <= lw && un.cross(wn).abs() <= r.angular && un.dot(wn) > 0.0
    }

    /// `DCM2_prune_imply_equal_distance_case_5(g, list)` (0x8a2bd0) with a list: the search for two equal distances of
    /// a parallelogram of equal distances whose two other sides have different equal size classes. The result is the
    /// number of merges. O(b⁶) in the equal distance and COINCIDENT bonds of the walk.
    ///
    /// With G = `g`, each bond of `store_all_active_equal_dist(G)` from the top, to a point P with a line L1 through G
    /// and P (D1 is the d node of the bond), and with two bonds or more of `store_all_active_equal_dist(P)`:
    ///
    /// 1. Each bond k of P (from the top) to a point Q, if P is not an identical of G, with a line L2 through P and Q
    ///    of a different class from L1, and two COINCIDENT bonds or more of Q: each COINCIDENT of Q to a line M of a
    ///    class other than L2 and L1, with two COINCIDENT bonds or more.
    /// 2. Each COINCIDENT of M to a point R that is not an identical of Q, P, or G. Each equal distance bond j of R
    ///    (D3 its d node) to a point S, not an identical of Q, P, or G: the line L3 through R and S must be parallel
    ///    to L1, of a class other than L1, L2, and M, and the equal sizes of D1 and D3 must have one class (+144).
    /// 3. With two equal distance bonds or more of S, each bond of S to a point T, not an identical of R, Q, P, or G:
    ///    the line L4 through S and T parallel to L2 (a class other than L2, L1, M, and L3), and the line L5 through
    ///    G and T parallel to M (a class other than M, L1, L2, L3, and L4). Then two merges (slot 368 of the equal
    ///    size, `make_equal(e, null, null)`, [`Self::equal_dist_make_equal`]): the size of the d node of the bond of T
    ///    goes into the size of the d node of k if their classes (+544) are different, and the size of the d node
    ///    `any_equal_distances` (G, T) goes into that of (Q, R) if the two exist and have different classes.
    ///
    /// After each match of step 3, a passive first bond (+52 is 1) of D1 stops the search of P, and of D3 stops the
    /// search of j. At the end of each loop below step 1, a passive first bond of D1 also stops the search of P.
    ///
    /// # Panics
    ///
    /// As [`Self::equal_dist_make_equal`].
    fn prune_imply_equal_distance_case_5(&mut self, g: Id<GNode>) -> i32 {
        let point = |s: &Self, x: Id<GNode>| s.geometry(x).kind == GeometryKind::POINT;
        let class = |s: &Self, x: Id<GNode>| s.g_nodes[x].identity_class;
        let one_of = |s: &Self, x: Id<GNode>, set: &[Id<GNode>]| {
            let c = class(s, x);
            c > 0 && set.iter().any(|&n| class(s, n) == c)
        };
        let equal_stack = |s: &Self, x: Id<GNode>| {
            let mut stack = Vec::new();
            s.store_all_active_equal_dist(x, None, &mut stack);
            stack.reverse();
            stack
        };
        let size_of = |s: &Self, d: Id<DNode>| {
            s.equal_size_of_d(d)
                .expect("an internal equal distance has its equal size (slot 77)")
        };
        let passive = |s: &Self, d: Id<DNode>| s.bonds[s.d_nodes[d].bonds[0]].passive;
        let mut merges = 0;
        // Slot 368 of the size of `d1` with the size of `d2` (`make_equal(e2, null, null)`), for two classes (+544).
        let mut merge = |s: &mut Self, d1: Id<DNode>, d2: Id<DNode>| {
            let (e1, e2) = (size_of(s, d1), size_of(s, d2));
            if s.equal_size(e1).class != s.equal_size(e2).class {
                let _ = s.equal_dist_make_equal(e1, e2, None, None);
                merges += 1;
            }
        };
        for h1 in equal_stack(self, g) {
            let p = self.other_node(h1);
            if !point(self, p) {
                continue;
            }
            let Some(l1) = self.line_through_points(g, p) else {
                continue;
            };
            let d1 = self.bonds[h1].d_node;
            let p_stack = equal_stack(self, p);
            if p_stack.len() <= 1 {
                continue;
            }
            'k: for &hk in &p_stack {
                let q = self.other_node(hk);
                let cp = class(self, p);
                if !point(self, q) || (cp > 0 && cp == class(self, g)) {
                    continue;
                }
                let Some(l2) = self.line_through_points(p, q) else {
                    continue;
                };
                let c2 = class(self, l2);
                if c2 > 0 && class(self, l1) == c2 {
                    continue;
                }
                let dk = self.bonds[hk].d_node;
                let q_stack = self.active_stack(q, ConstraintKind::COINCIDENT);
                if q_stack.len() <= 1 {
                    continue;
                }
                for &hm in &q_stack {
                    let m = self.other_node(hm);
                    if self.geometry(m).kind != GeometryKind::LINE || one_of(self, m, &[l2, l1]) {
                        continue;
                    }
                    let m_stack = self.active_stack(m, ConstraintKind::COINCIDENT);
                    if m_stack.len() <= 1 {
                        continue;
                    }
                    for &hr in &m_stack {
                        let r = self.other_node(hr);
                        if !point(self, r) || one_of(self, r, &[q, p, g]) {
                            continue;
                        }
                        'j: for hj in equal_stack(self, r) {
                            let s = self.other_node(hj);
                            if !point(self, s) || one_of(self, s, &[q, p, g]) {
                                continue;
                            }
                            let Some(l3) = self.line_through_points(r, s) else {
                                continue;
                            };
                            if !self.g_parallel(l3, l1) || one_of(self, l3, &[l1, l2, m]) {
                                continue;
                            }
                            let d3 = self.bonds[hj].d_node;
                            let c = class(self, size_of(self, d1));
                            if c <= 0 || c != class(self, size_of(self, d3)) {
                                continue;
                            }
                            let s_stack = equal_stack(self, s);
                            if s_stack.len() <= 1 {
                                continue;
                            }
                            for &ht in &s_stack {
                                let t = self.other_node(ht);
                                if !point(self, t) || one_of(self, t, &[r, q, p, g]) {
                                    continue;
                                }
                                let Some(l4) = self.line_through_points(s, t) else {
                                    continue;
                                };
                                if !self.g_parallel(l4, l2) || one_of(self, l4, &[l2, l1, m, l3]) {
                                    continue;
                                }
                                let Some(l5) = self.line_through_points(g, t) else {
                                    continue;
                                };
                                if !self.g_parallel(l5, m) || one_of(self, l5, &[m, l1, l2, l3, l4]) {
                                    continue;
                                }
                                let dt = self.bonds[ht].d_node;
                                let qr = self.equal_distance_to(q, r);
                                let gt = self.equal_distance_to(g, t);
                                merge(self, dk, dt);
                                if let (Some(x), Some(y)) = (qr, gt) {
                                    merge(self, x, y);
                                }
                                if passive(self, d1) {
                                    break 'k;
                                }
                                if passive(self, d3) {
                                    continue 'j;
                                }
                            }
                            if passive(self, d1) {
                                break 'k;
                            }
                        }
                        if passive(self, d1) {
                            break 'k;
                        }
                    }
                    if passive(self, d1) {
                        break 'k;
                    }
                }
                if passive(self, d1) {
                    break 'k;
                }
            }
        }
        merges
    }

    /// The static `imply_ed_constraints_case_23(unknown_list, system_dimension_list, count, global data)` (0x8c3510):
    /// an IDENTICAL of a point and the two other ends of two perpendicular equal distances whose third side has a
    /// fixed direction that is not at 45°. O(n·b²) in the points of the unknown list and their DISTANCE bonds.
    ///
    /// With a count (the EQUAL_DISTANCE count of the global data, +60) of 0 or less, the result is `false`. Else each
    /// point G of the unknown list from its head, with no flag (a flag on the identicals of each such point):
    ///
    /// 1. S is the active DISTANCE stack of G (`store_all_active(0)`). With two bonds or more, each bond i of S from
    ///    the top: its d node must be an internal equal distance, its other node Q a point, a line L1 must go through
    ///    G and Q (`line_through_points(Q, null, null, true)`), and L1 must have a fixed direction u
    ///    (`DCM2_g_node::fixed_direction`, which reads the geometry of the fixed line).
    /// 2. Then the first bond j after i in S: an internal equal distance of the class number of i, to a point R
    ///    whose identity class (+144) is 0 or less, or is not the class of Q. A line L2 through G and R must be
    ///    perpendicular to L1, a line L3 through Q and R must have a fixed direction v, and the angular resolution must
    ///    not be more than `||u * v| − sin 45°|` (`comisd` with `ja` to the next j, thus a NaN acts).
    /// 3. For such a j: if G and Q have the same identity class (more than 0), only R gets an IDENTICAL to G, and only
    ///    if R has another class. Else Q gets an IDENTICAL to G (`make_constraint` of the type 8 in
    ///    `system_dimension_list`), and then R, if R does not have the class of G after the first IDENTICAL.
    ///
    /// The result is `true` if the rule makes an IDENTICAL.
    ///
    /// # Panics
    ///
    /// As [`Self::make_identical`] and [`Self::class_number`].
    pub(crate) fn imply_ed_constraints_case_23(&mut self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.equal_distances <= 0 {
            return false;
        }
        let list = self.partitions[p].system_dimensions;
        let mut flagged = HashSet::new();
        let mut result = false;
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if self.geometry(g).kind != GeometryKind::POINT || flagged.contains(&g) {
                continue;
            }
            self.flag_active_identicals(g, &mut flagged);
            let mut stack = Vec::new();
            self.store_active_bonds_of_kind(g, ConstraintKind::DISTANCE, None, &mut stack);
            stack.reverse();
            if stack.len() > 1 && self.case_23_point(p, g, &stack, list) {
                result = true;
            }
        }
        result
    }

    /// The bonds i of step 1 of [`Self::imply_ed_constraints_case_23`] for the point `g` and its DISTANCE stack
    /// `stack` (from the top), with the acts of step 3. The result is the result of the point. O(b²) in the stack.
    fn case_23_point(&mut self, p: Id<Partition>, g: Id<GNode>, stack: &[Id<Bond>], list: Id<NodeList<DNode>>) -> bool {
        let class = |s: &Self, x: Id<GNode>| s.g_nodes[x].identity_class;
        let mut acted = false;
        for (i, &hi) in stack.iter().enumerate() {
            let di = self.bonds[hi].d_node;
            if !self.an_internal_equal_distance(di) {
                continue;
            }
            let q = self.other_node(hi);
            if self.geometry(q).kind != GeometryKind::POINT {
                continue;
            }
            let Some(l1) = self.line_through_points(g, q) else {
                continue;
            };
            let Some(u) = self.fixed_direction(l1) else {
                continue;
            };
            let Some(r) = self.case_23_partner(g, q, (di, l1, u), &stack[i + 1..]) else {
                continue;
            };
            let cg = class(self, g);
            if cg > 0 && cg == class(self, q) {
                if class(self, r) != cg {
                    self.make_identical(p, g, r, list);
                    acted = true;
                }
                continue;
            }
            self.make_identical(p, g, q, list);
            let cg = class(self, g);
            if cg <= 0 || class(self, r) != cg {
                self.make_identical(p, g, r, list);
            }
            acted = true;
        }
        acted
    }

    /// Step 2 of [`Self::imply_ed_constraints_case_23`]: the point R of the first bond of `rest` that acts with the
    /// bond i (its d node `di`, the line L1 through G and Q, and the fixed direction u of L1). O(b) in `rest`.
    fn case_23_partner(
        &self,
        g: Id<GNode>,
        q: Id<GNode>,
        (di, l1, u): (Id<DNode>, Id<GNode>, Vec2),
        rest: &[Id<Bond>],
    ) -> Option<Id<GNode>> {
        let angular = self.globals.resolutions.angular;
        let number = self.class_number(di);
        rest.iter()
            .map(|&hj| (self.bonds[hj].d_node, self.other_node(hj)))
            .find_map(|(dj, r)| {
                if !self.an_internal_equal_distance(dj) || self.class_number(dj) != number {
                    return None;
                }
                let cr = self.g_nodes[r].identity_class;
                if self.geometry(r).kind != GeometryKind::POINT || (cr > 0 && cr == self.g_nodes[q].identity_class) {
                    return None;
                }
                let l2 = self.line_through_points(g, r)?;
                if !self.perpendicular(l2, l1) {
                    return None;
                }
                let l3 = self.line_through_points(q, r)?;
                let v = self.fixed_direction(l3)?;
                branch::jbe(angular, (u.cross(v).abs() - SIN_45).abs()).then_some(r)
            })
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::kinds::ConstraintKind;
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};

    /// The points G = (0, 0), Q = (2, 0), and R = (0, 2), with the equal distance of (G, Q) and (G, R). The line L1
    /// (5) goes through G and Q, L2 (6) through G and R, and L3 (7) through Q and R with the direction `third`. L1 and
    /// L3 are fixed, and L2 is perpendicular to L1 (the parallel classes 3 and −3). The result has the g nodes G, Q,
    /// R, L1, L2, and L3.
    fn right_angle(third: [f64; 2]) -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let shapes = [
            Shape::Point([0.0, 0.0]),
            Shape::Point([2.0, 0.0]),
            Shape::Point([0.0, 2.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Line([0.0, 0.0], [0.0, 1.0]),
            Shape::Line([2.0, 0.0], third),
        ];
        for (a, shape) in (1..).zip(shapes) {
            s.app.shapes.insert(a, shape);
        }
        let g: Vec<_> = (1..=6).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        for (ad, point, line) in [(20, 0, 3), (21, 1, 3), (22, 0, 4), (23, 2, 4), (24, 1, 5), (25, 2, 5)] {
            s.app.dimensions.insert(ad, (DType::Coincident, 0.0));
            let c = s.add_d(AppPtr::from_addr(ad), g[point], g[line]).expect("a COINCIDENT");
            s.activate(c);
        }
        s.app.dimensions.insert(30, (DType::EqualDistance, 0.0));
        s.add_d4(AppPtr::from_addr(30), g[0], g[1], g[0], g[2])
            .expect("the equal distance");
        let main = s.main;
        s.process_equal_distance_constraints(main);
        s.partitions[main].global_data.equal_distances = 1;
        for (class, &x) in (1..).zip(&g) {
            s.g_nodes[x].identity_class = class;
        }
        s.g_nodes[g[3]].classes[0] = 3;
        s.g_nodes[g[4]].classes[0] = -3;
        s.g_nodes[g[5]].classes[0] = 4;
        s.fix(g[3]);
        s.fix(g[5]);
        (s, g)
    }

    /// The number of active bonds of the point `g` to a d node of the type `kind`.
    fn count(s: &System<TestApp>, g: Id<GNode>, kind: ConstraintKind) -> usize {
        let mut stack = Vec::new();
        s.store_active_bonds_of_kind(g, kind, None, &mut stack);
        stack.len()
    }

    #[test]
    fn a_third_side_at_45_degrees_makes_no_identical() {
        let (mut s, g) = right_angle([-1.0, 1.0]);
        let main = s.main;
        assert_eq!(
            count(&s, g[0], ConstraintKind::DISTANCE),
            2,
            "the two internal equal distances of G"
        );
        let before = count(&s, g[0], ConstraintKind::COINCIDENT);
        assert!(!s.imply_ed_constraints_case_23(main));
        assert_eq!(count(&s, g[0], ConstraintKind::COINCIDENT), before);
    }

    #[test]
    fn a_third_side_that_is_not_at_45_degrees_makes_the_two_identicals() {
        let (mut s, g) = right_angle([-1.0, 2.0]);
        let main = s.main;
        let d_nodes = s.d_nodes.len();
        assert!(s.imply_ed_constraints_case_23(main));
        assert_eq!(
            s.d_nodes.len(),
            d_nodes + 2,
            "an IDENTICAL of G and Q, and one of G and R"
        );
        let class = |x: Id<GNode>| s.g_nodes[x].identity_class;
        assert_eq!([class(g[1]), class(g[2])], [class(g[0]); 2]);
    }

    #[test]
    fn no_equal_distance_count_gives_false() {
        let (mut s, _) = right_angle([-1.0, 2.0]);
        let main = s.main;
        s.partitions[main].global_data.equal_distances = 0;
        assert!(!s.imply_ed_constraints_case_23(main));
    }
}
