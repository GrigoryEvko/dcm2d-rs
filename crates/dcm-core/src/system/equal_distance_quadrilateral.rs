//! `imply_ed_constraints_case_1(system_dimension_list, global data)` (0x8cac90), the first rule of
//! `DCM2_constraints_implied_by_equal_distances` (0x8d03c0): a quadrilateral of four points with two opposite sides of
//! one equal size can imply a PARALLEL of two of its lines.
//!
//! Measured with `gdb` before this port (the guard of task B.4): in the generated models of 10 seeds of the profile
//! `comsol` (1290, 1351, 2136, 2853, 3013, 4028, 10641, 13267, 14641, and 17917), this rule makes a PARALLEL and
//! gives `true`. `DCM2_prune_equal_distance_case_1` (0x8728f0) then prunes an equal distance in the same prune.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::{DNode, GNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

/// The result of `quadrilateral_case` that makes a PARALLEL of the two side lines
const PARALLEL_SIDES: i32 = 2;
/// The result of `quadrilateral_case` that makes a PARALLEL of the two lines of the equal distances
const PARALLEL_PAIRS: i32 = 3;

/// The points and the lines of one candidate of [`System::imply_ed_constraints_case_1`]
#[derive(Clone, Copy)]
struct Quad {
    /// The ends v4 and v5 of the first hes node
    first: [Id<GNode>; 2],
    /// The ends v8 and v9 of the second hes node
    second: [Id<GNode>; 2],
    /// The line v26 through v4 and v5
    l1: Id<GNode>,
    /// The line v25 through v8 and v9
    l2: Id<GNode>,
}

impl<F: Application> System<F> {
    /// `imply_ed_constraints_case_1(system_dimension_list, global data)` (0x8cac90) for the partition `p`. The result
    /// is `true` if the rule makes a PARALLEL. O(d·h²·b²) in the d nodes of the list, the active hes nodes, and the
    /// COINCIDENT bonds of their ends.
    ///
    /// The walk of `system_dimension_list` (+144) from its head. Each internal equal distance whose equal size (the
    /// node of the bond of its hes node, slot 76) has no flag: the equal size gets the flag on its identicals. For each
    /// active hes node (v4, v5) (`DCM2_equal_size_util::get_next_hes`) and each later active hes node (v8, v9) (a copy
    /// of the util continues after the first node):
    ///
    /// 1. The four ends are points. No identity class (+144, more than 0) joins v4 and v5, v8 and v9, or an end of the
    ///    first pair and an end of the second pair. The line v26 goes through v4 and v5, and v25 through v8 and v9
    ///    (`DCM2_g_node::line_through_points`, 0x5f18d0). No identity class joins v26 and v25.
    /// 2. v24 and v23 are the lines through v4 and v8 and through v4 and v9, and v22 and v14 through v5 and v8 and
    ///    through v5 and v9. One of v24 and v23, and one of v22 and v14, must not be null.
    /// 3. With v24 and v14 not joined: if v24 and v14 are parallel (the parallel class) and
    ///    `distances_block_paralellogram(v4, v5, v8, v9, v26, v14, v25, v24)` ([`Self::distances_block_paralellogram`]),
    ///    the rule goes to the next pair. Else [`Self::quadrilateral_case`] with the sides v24 and v14
    ///    ([`Self::quadrilateral_parallel`]).
    /// 4. With v23 and v22 not joined, and not parallel or not `distances_block_paralellogram(v4, v5, v9, v8, v26,
    ///    v22, v25, v23)`: [`Self::quadrilateral_case`] with v9 and v8 in the opposite sequence and the sides v23 and
    ///    v22.
    ///
    /// # Panics
    ///
    /// For an equal size with identicals, and as [`Self::distances_block_paralellogram`] and
    /// [`Self::quadrilateral_parallel`].
    pub(crate) fn imply_ed_constraints_case_1(&mut self, p: Id<Partition>) -> bool {
        let list = self.partitions[p].system_dimensions;
        let mut flagged = HashSet::new();
        let mut result = false;
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            if !self.an_internal_equal_distance(d) {
                continue;
            }
            let Some(size) = self.equal_size_of_d(d) else {
                continue;
            };
            if flagged.contains(&size) {
                continue;
            }
            self.flag_active_identicals(size, &mut flagged);
            let _ = self.equal_size_util_counts(size);
            let es = self.equal_size(size);
            let hes: Vec<Id<DNode>> = es.hes[..es.active].to_vec();
            let mut made = false;
            for (i, &e1) in hes.iter().enumerate() {
                let Some((first, l1)) = self.quadrilateral_side(e1) else {
                    continue;
                };
                for &e2 in &hes[i + 1..] {
                    let Some((second, l2)) = self.quadrilateral_side(e2) else {
                        continue;
                    };
                    made |= self.quadrilateral_pair(p, Quad { first, second, l1, l2 });
                }
            }
            result |= made;
        }
        result
    }

    /// The ends of the hes node `e` and the line through them, if the two ends are points with no joined identity
    /// class. O(b²).
    fn quadrilateral_side(&self, e: Id<DNode>) -> Option<([Id<GNode>; 2], Id<GNode>)> {
        let ends = self.d_nodes[e].bonds.map(|h| self.bonds[h].g_node);
        if ends.iter().any(|&g| self.geometry(g).kind != GeometryKind::POINT) {
            return None;
        }
        let line = self.line_through_points(ends[0], ends[1])?;
        (!self.identity_joined(ends[0], ends[1])).then_some((ends, line))
    }

    /// `true` if `a` has an identity class more than 0, and `b` has the same class. O(1).
    fn identity_joined(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let c = self.g_nodes[a].identity_class;
        c > 0 && c == self.g_nodes[b].identity_class
    }

    /// Steps 1 (the second part) thru 4 of [`Self::imply_ed_constraints_case_1`] for one pair of hes nodes. The result
    /// is `true` if a PARALLEL is made. O(b²).
    fn quadrilateral_pair(&mut self, p: Id<Partition>, q: Quad) -> bool {
        let ([v4, v5], [v8, v9]) = (q.first, q.second);
        if [v4, v5]
            .iter()
            .any(|&x| self.identity_joined(x, v8) || self.identity_joined(x, v9))
            || self.identity_joined(q.l1, q.l2)
        {
            return false;
        }
        let (v24, v23) = (self.line_through_points(v4, v8), self.line_through_points(v4, v9));
        if v24.is_none() && v23.is_none() {
            return false;
        }
        let (v22, v14) = (self.line_through_points(v5, v8), self.line_through_points(v5, v9));
        if v22.is_none() && v14.is_none() {
            return false;
        }
        let mut made = false;
        if let (Some(a), Some(b)) = (v24, v14)
            && !self.identity_joined(a, b)
        {
            // `jmp loc_8CAE28` (0x8cb24b): a blocked parallelogram goes to the next pair.
            if self.same_parallel_class(a, b)
                && self.distances_block_paralellogram([v4, v5, v8, v9], [q.l1, b, q.l2, a])
            {
                return made;
            }
            made |= self.quadrilateral_parallel(p, [v4, v5, v8, v9], q, [a, b]);
        }
        if let (Some(a), Some(b)) = (v23, v22)
            && !self.identity_joined(a, b)
            && !(self.same_parallel_class(a, b)
                && self.distances_block_paralellogram([v4, v5, v9, v8], [q.l1, b, q.l2, a]))
        {
            made |= self.quadrilateral_parallel(p, [v4, v5, v9, v8], q, [a, b]);
        }
        made
    }

    /// [`Self::quadrilateral_case`] of the points, the lines l1 and l2 of `q`, and the sides, and its PARALLEL. The
    /// result is `true` if the PARALLEL is made. O(b) plus the reads.
    ///
    /// The result 2 gives the PARALLEL of the two sides, and the result 3 the PARALLEL of l1 and l2. Each needs
    /// `DCM2_g_node::allowed_implication` (0x5e6f50) of the two lines, and the two lines must not be perpendicular.
    /// The PARALLEL comes from `DCM2_g_node::make_constraint(PARALLEL, b, system_dimension_list, null, null,
    /// NOT_SPECIFIED, false, true)` (0x5f12d0) on the first line ([`Self::make_implied_parallel`]).
    ///
    /// # Panics
    ///
    /// As [`Self::make_implied_parallel`].
    fn quadrilateral_parallel(
        &mut self,
        p: Id<Partition>,
        points: [Id<GNode>; 4],
        q: Quad,
        [a, b]: [Id<GNode>; 2],
    ) -> bool {
        let lines = match self.quadrilateral_case(points, [q.l1, q.l2, a, b]) {
            PARALLEL_SIDES => [a, b],
            PARALLEL_PAIRS => [q.l1, q.l2],
            _ => return false,
        };
        if !self.allowed_implication(lines[0], lines[1]) || self.perpendicular(lines[0], lines[1]) {
            return false;
        }
        self.make_implied_parallel(p, lines[0], lines[1]);
        true
    }

    /// The static `quadrilateral_case(a1, a2, a3, a4, l1, l2, s1, s2)` (0x8c1de0) of the points a1 thru a4, the lines
    /// l1 and l2 of the equal distances, and the side lines s1 and s2. O(1) plus the reads.
    ///
    /// - l1 and l2 parallel (the parallel class), s1 and s2 parallel: 4.
    /// - l1 and l2 parallel, s1 and s2 not parallel: 0 for `DCM2_st_ed_quad_bow_tie(s1, a1, a3, s2, a2, a4)`, else 2.
    /// - l1 and l2 not parallel: 0 if s1 and s2 are not parallel or for `DCM2_st_ed_quad_bow_tie(l1, a1, a2, l2, a3,
    ///   a4)`. Else 1 for `DCM2_st_ed_quad_trapezium(s1, s2, l1, l2)`, and else 3.
    fn quadrilateral_case(&self, [a1, a2, a3, a4]: [Id<GNode>; 4], [l1, l2, s1, s2]: [Id<GNode>; 4]) -> i32 {
        if self.same_parallel_class(l1, l2) {
            if self.same_parallel_class(s1, s2) {
                return 4;
            }
            return if self.st_ed_quad_bow_tie([s1, a1, a3, s2, a2, a4]) {
                0
            } else {
                PARALLEL_SIDES
            };
        }
        if !self.same_parallel_class(s1, s2) || self.st_ed_quad_bow_tie([l1, a1, a2, l2, a3, a4]) {
            return 0;
        }
        if self.st_ed_quad_trapezium(s1, l1, l2) {
            1
        } else {
            PARALLEL_PAIRS
        }
    }

    /// `DCM2_st_ed_quad_bow_tie(m, a, b, n, c, d)` (0xa861e0) of the lines m and n and the points a, b, c, d. O(1).
    ///
    /// With no intersection x of m and n (`DCM2_lines_intersect`, which reads m and then n), the result is `false`.
    /// Else the reads of b and then a (slot 169): if 0 > (a − x)·(b − x) (`comisd` with `ja`, thus a NaN continues),
    /// the result is `true`. Else the reads of d and then c, and the result is (c − x)·(d − x) < 0.
    fn st_ed_quad_bow_tie(&self, [m, a, b, n, c, d]: [Id<GNode>; 6]) -> bool {
        let view = self.bond_globals().view;
        let Some(x) = crate::construct::midstar::lines_intersect(&self.bond_geometry(m), &self.bond_geometry(n), &view)
        else {
            return false;
        };
        let value = |g: Id<GNode>| self.bond_geometry(g).value(&view);
        let pb = value(b) - x;
        let pa = value(a) - x;
        if 0.0 > pa.dot(pb) {
            return true;
        }
        let pd = value(d) - x;
        let pc = value(c) - x;
        pc.dot(pd) < 0.0
    }

    /// `DCM2_st_ed_quad_trapezium(s1, s2, l1, l2)` (0xa86300). The second side s2 is not read. O(1).
    ///
    /// The reads: the direction of s1 (slot 52, `(true, true)`) turned to n = (d.y, −d.x), then the directions u of l1
    /// and v of l2. With the angular resolution A: A > |u × v| gives `false`. A negative u·n (or v·n) turns u (or v)
    /// to the opposite direction. With c1 = u × n and c2 = v × n: A > |c1| or A > |c2| gives `false`. Else the result
    /// is 0 > c1·c2. Each compare is `comisd` with `ja` or `setnbe`, thus a NaN does not give `false`.
    fn st_ed_quad_trapezium(&self, s1: Id<GNode>, l1: Id<GNode>, l2: Id<GNode>) -> bool {
        let view = self.bond_globals().view;
        let dir = |g: Id<GNode>| self.bond_geometry(g).line_direction(&view, true, true);
        let d = dir(s1);
        let n = d3u::geom::Vec2::new(d.y, -d.x);
        let mut u = dir(l1);
        let mut v = dir(l2);
        let angular = self.globals.resolutions.angular;
        if angular > u.cross(v).abs() {
            return false;
        }
        if 0.0 > u.dot(n) {
            u = -u;
        }
        if 0.0 > v.dot(n) {
            v = -v;
        }
        let c1 = u.cross(n);
        let c2 = v.cross(n);
        if angular > c1.abs() || angular > c2.abs() {
            return false;
        }
        0.0 > c1 * c2
    }

    /// `DCM2_g_node::make_constraint(PARALLEL, b, list, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0) on the
    /// line `a`, with `list` the system dimension list of `p`. The result is the new d node. O(n) in the g nodes of the
    /// partition.
    ///
    /// The type 4 calls `make_constraint(a, b, PARALLEL, list, null, true, null, true, NOT_SPECIFIED, 3, false)`
    /// (0x5f0ff0): the d node constructor at the head of the list, slot 39 (`just_constructed`), and slot 51
    /// (`initialise`) with slot 210 (`update_type_classes`). Then `update_parallel_class(b, +148 of a)` (0x5e2850). The
    /// alignment is not specified, thus `DCM2_pp_alignment_handler::add_constraint` does not occur.
    ///
    /// # Panics
    ///
    /// As [`Self::update_parallel_class`] and [`Self::update_type_classes_of_new_d`].
    pub(crate) fn make_implied_parallel(&mut self, p: Id<Partition>, a: Id<GNode>, b: Id<GNode>) -> Id<DNode> {
        let list = self.partitions[p].system_dimensions;
        let d = self.make_constraint(a, b, ConstraintKind::PARALLEL, list);
        self.update_type_classes_of_new_d(p, d);
        let class = self.g_nodes[a].classes[0];
        self.update_parallel_class(p, b, class);
        d
    }
}
