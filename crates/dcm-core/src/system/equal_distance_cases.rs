//! The rules of `DCM2_prune_equal_distance_consistencies` (0x8d0f00) that a gdb census found active in the
//! generated `cad` models, after the first port of the frame (refer to the module `equal_distance_consistencies`):
//!
//! - `DCM2_prune_equal_distance_case_13` (0x8772e0), for each internal distance of `system_dimension_list`.
//! - `DCM2_prune_equal_distance_case_14` (0x881a50), for the same d nodes, until its call of `trace_poly`.
//! - `DCM2_prune_equal_distance_case_p96` (0x8b2e90), for each point of the first walk.
//! - The collection step of `DCM2_prune_equal_distances_between_parallel_lines` (0x87eae0), for each equal size.
//!
//! The recursion budget of the system (+2672) decreases by 1148 for each level of
//! `prune_equal_distance_case_p96_rec`. It does not become negative for the graphs of the port.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use d3u::geom::Vec2;

use super::System;
use super::nodes::{Bond, DNode, GNode};
use crate::branch;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};

/// Stop at a part of the original that the port does not have.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// The pair of a unit of `get_start_unit` (0x8724c0): a parallel class and a unit direction.
type Unit = (i32, Vec2);

/// The state that the calls of `trace_poly` (0x87d690) share
struct PolyWalk<'a> {
    /// The flag F: the visited lines and points
    lines: &'a mut HashSet<Id<GNode>>,
    /// The flag G: the identicals of the four corners of the first two sides
    corners: &'a HashSet<Id<GNode>>,
    /// The stack T of the d nodes of the equal distances of the sides
    stack: &'a mut Vec<Id<DNode>>,
    /// The count n of the sides
    sides: &'a mut i32,
}

/// The next step of `trace_poly` after a corner
enum Corner {
    /// The walk got back to the corners G: the result is `true`
    Closed,
    /// The next point D of the line K
    NextPoint,
    /// The next point C of the line N
    NextStart,
}

impl<F: Application> System<F> {
    /// The two g nodes of the bonds of `d`: the node of the first bond (+120) and the node of its pair. O(1).
    pub(crate) fn hes_ends(&self, d: Id<DNode>) -> [Id<GNode>; 2] {
        self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node)
    }

    /// The d nodes of the active hes nodes of the equal size of `d` (`DCM2_equal_size_util::get_next_hes`, from the
    /// head of the list +528), or an empty list with no equal size. O(h).
    ///
    /// # Panics
    ///
    /// For an equal size with identicals, as [`Self::equal_size_util_counts`].
    pub(crate) fn active_hes_of(&self, d: Id<DNode>) -> Vec<Id<DNode>> {
        let Some(size) = self.equal_size_of_d(d) else {
            return Vec::new();
        };
        let _ = self.equal_size_util_counts(size);
        let es = self.equal_size(size);
        es.hes[..es.active].to_vec()
    }

    /// The identity class (+144) of `g`. O(1).
    fn identity_of(&self, g: Id<GNode>) -> i32 {
        self.g_nodes[g].identity_class
    }

    /// `true` if `a` has an identity class more than 0, and `b` has the same class. O(1).
    fn joined_identity(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let c = self.identity_of(a);
        c > 0 && c == self.identity_of(b)
    }

    /// The static `get_start_unit(d, &class, &unit)` (0x8724c0) of the internal distance `d` with the ends g1 and g2.
    /// `None` is the result 0. O(b) in the COINCIDENT bonds, plus one read of a line direction.
    ///
    /// 1. A circle (the type 2) or an alias 3 (`class_alias`, slot 3) at one end gives `None`.
    /// 2. Two points: the line L through g1 and g2 (`line_through_points`) gives its parallel class (+148) and its
    ///    direction (slot 52, `line_direction(true, true)`). No line gives `None`.
    /// 3. A line g1, or else a line g2: −(its parallel class), and its direction d turned to (d.y, −d.x).
    /// 4. Else `None`.
    fn ed_start_unit(&self, d: Id<DNode>) -> Option<Unit> {
        let [g1, g2] = self.hes_ends(d);
        let (k1, k2) = (self.geometry(g1).kind, self.geometry(g2).kind);
        let alias = |k: GeometryKind| k.class_alias() == GeometryKind::ELLIPSE;
        if k1 == GeometryKind::CIRCLE || k2 == GeometryKind::CIRCLE || alias(k1) || alias(k2) {
            return None;
        }
        let view = self.bond_globals().view;
        if k1 == GeometryKind::POINT && k2 == GeometryKind::POINT {
            let line = self.line_through_points(g1, g2)?;
            let class = self.g_nodes[line].classes[0];
            return Some((class, self.bond_geometry(line).line_direction(&view, true, true)));
        }
        let line = if k1 == GeometryKind::LINE {
            g1
        } else if k2 == GeometryKind::LINE {
            g2
        } else {
            return None;
        };
        let class = self.g_nodes[line].classes[0].wrapping_neg();
        let u = self.bond_geometry(line).line_direction(&view, true, true);
        Some((class, Vec2::new(u.y, -u.x)))
    }

    /// The test of `get_next_ref_unit` and `get_next_copy_unit` for the other node `x` of a bond of `a`, with the
    /// class `class`: a line `x` with the parallel class −`class`, else a line `a` with −`class`, else the line through
    /// `a` and `x` with `class`. O(b).
    fn unit_end_agrees(&self, a: Id<GNode>, x: Id<GNode>, class: i32) -> bool {
        let negative = class.wrapping_neg();
        if self.geometry(x).kind == GeometryKind::LINE {
            negative == self.g_nodes[x].classes[0]
        } else if self.geometry(a).kind == GeometryKind::LINE {
            negative == self.g_nodes[a].classes[0]
        } else {
            self.line_through_points(a, x)
                .is_some_and(|l| class == self.g_nodes[l].classes[0])
        }
    }

    /// The static `get_next_ref_unit(a, b, class, &size, &x)` (0x871640): the first bond of
    /// `store_all_active_equal_dist` of `a` (from the top) to a node x that does not have the positive identity class
    /// of `b` and that agrees with `class` ([`Self::unit_end_agrees`]). The result is the equal size of its d node (slot
    /// 77) and x. O(b²).
    fn ed_next_ref_unit(&self, a: Id<GNode>, b: Id<GNode>, class: i32) -> Option<(Id<GNode>, Id<GNode>)> {
        let mut stack = Vec::new();
        self.store_all_active_equal_dist(a, None, &mut stack);
        stack.iter().rev().find_map(|&h| {
            let x = self.other_node(h);
            if self.joined_identity(x, b) || !self.unit_end_agrees(a, x, class) {
                return None;
            }
            self.equal_size_of_d(self.bonds[h].d_node).map(|size| (size, x))
        })
    }

    /// The static `get_next_copy_unit(a, b, class, size, &x)` (0x8717f0): the first bond of
    /// `store_all_active_equal_dist` of `a` (from the top) whose d node has an equal size with the positive identity
    /// class of `size`, to a node x that does not have the positive identity class of `b` and that agrees with `class`.
    /// O(b²).
    fn ed_next_copy_unit(&self, a: Id<GNode>, b: Id<GNode>, class: i32, size: Id<GNode>) -> Option<Id<GNode>> {
        let mut stack = Vec::new();
        self.store_all_active_equal_dist(a, None, &mut stack);
        stack.iter().rev().find_map(|&h| {
            let own = self.equal_size_of_d(self.bonds[h].d_node)?;
            let x = self.other_node(h);
            let agrees =
                self.joined_identity(own, size) && !self.joined_identity(x, b) && self.unit_end_agrees(a, x, class);
            agrees.then_some(x)
        })
    }

    /// The static `ok_for_case_13(a, b, c)` (0x871520). O(b²) in the COINCIDENT bonds.
    ///
    /// - Two lines or more: `true`.
    /// - One line M: the line through the two other nodes (in the sequence a, b, c) is perpendicular to M.
    /// - No line: the lines through a and b and through a and c have the same parallel class.
    fn ok_for_case_13(&self, a: Id<GNode>, b: Id<GNode>, c: Id<GNode>) -> bool {
        let line = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::LINE;
        let lines = [a, b, c].iter().filter(|&&g| line(g)).count();
        if lines > 1 {
            return true;
        }
        let (m, p, q) = if line(a) {
            (a, b, c)
        } else if line(b) {
            (b, a, c)
        } else if line(c) {
            (c, a, b)
        } else {
            let (Some(l1), Some(l2)) = (self.line_through_points(a, b), self.line_through_points(a, c)) else {
                return false;
            };
            return self.same_parallel_class(l1, l2);
        };
        self.line_through_points(p, q).is_some_and(|l| self.perpendicular(l, m))
    }

    /// `DCM2_st_ed_case_13(a1, a2, a3, u, b1, b2, b3, v)` (0xa864d0): the positions (slot 169, `value(true)`) of
    /// the six geometries, in this sequence, along `u` and `v` (`D3U_vec2::operator%`). With the dot products
    /// x1..x3 and y1..y3, each pair must be in the same sequence on the two axes. O(1), plus the reads.
    ///
    /// The two first tests are `comisd 0, t` with `ja` to the result 0, thus a NaN continues. The last test is
    /// `comisd t, 0` with `setnbe`.
    fn st_ed_case_13(&self, a: [Id<GNode>; 3], u: Vec2, b: [Id<GNode>; 3], v: Vec2) -> bool {
        let view = self.bond_globals().view;
        let along = |g: Id<GNode>, w: Vec2| self.bond_geometry(g).value(&view).dot(w);
        let [x1, x2, x3] = a.map(|g| along(g, u));
        let [y1, y2, y3] = b.map(|g| along(g, v));
        let first = (x1 - x2) * (x3 - x2) * ((y1 - y2) * (y3 - y2));
        if 0.0 > first {
            return false;
        }
        let second = (x3 - x1) * (x2 - x1) * ((y3 - y1) * (y2 - y1));
        if 0.0 > second {
            return false;
        }
        (x1 - x3) * (x2 - x3) * ((y1 - y3) * (y2 - y3)) > 0.0
    }

    /// `DCM2_st_ed_case_13_identical_ends(a, b, c, d)` (0xa866c0): `true` unless the four geometries are points.
    /// Else u is the unit vector from a to b (`D3U_normalise`), v from c to d, and the result is −(angular
    /// resolution) ≤ u·v (`ucomisd` with `setbe`, thus `true` for a NaN). The reads go in the sequence a, b, c, d.
    /// O(1).
    fn st_ed_case_13_identical_ends(&self, [a, b, c, d]: [Id<GNode>; 4]) -> bool {
        if [a, b, c, d]
            .iter()
            .any(|&g| self.geometry(g).kind != GeometryKind::POINT)
        {
            return true;
        }
        let view = self.bond_globals().view;
        let value = |g: Id<GNode>| self.bond_geometry(g).value(&view);
        let pa = value(a);
        let pb = value(b);
        let u = (pb - pa).normalised();
        let pc = value(c);
        let pd = value(d);
        let v = (pd - pc).normalised();
        branch::jbe(-self.globals.resolutions.angular, u.dot(v))
    }

    /// `DCM2_prune_equal_distance_case_13(d)` (0x8772e0) of the internal distance `d`. The result is the count of the
    /// prunes. O(h·b²) in the hes nodes and the bonds.
    ///
    /// With the start unit (c, u) of `d` ([`Self::ed_start_unit`], else 0), for each other active hes node e of the
    /// equal size with a start unit (c′, v):
    ///
    /// 1. The reference unit: `get_next_ref_unit(g1, g2, c)` of the ends of `d`, else `(g2, g1, c)`. A is the walked
    ///    end, B the other end, the result is the equal size S and the node X.
    /// 2. The copy unit: `get_next_copy_unit(h1, h2, c′, S)` of the ends of e, else `(h2, h1, c′, S)`. C is the
    ///    walked end, D the other end, and Y the result.
    /// 3. `ok_for_case_13(B, A, X)` and `ok_for_case_13(D, C, Y)`, A and C do not have the same positive identity
    ///    class, and `DCM2_st_ed_case_13(B, A, X, u, D, C, Y, v)`.
    /// 4. The identity classes of B, D, Y, and X select one of two tests (decompiled lines 110 thru 173). In the
    ///    first test, `equal_distance_with(B, X, D, Y)` and not `equal_distance_with(B, A, D, Y)`: the equal distance
    ///    of D and Y gets slot 58 (`prune(14)`). In the second test, `st_ed_case_13_identical_ends`: the equal distance
    ///    of C and Y gets slot 58.
    ///
    /// # Panics
    ///
    /// If the selected node pair has no equal distance (the original reads a null pointer), and as
    /// [`Self::ed_prune`].
    pub(crate) fn ed_case_13(&mut self, d: Id<DNode>) -> i32 {
        let Some((c, u)) = self.ed_start_unit(d) else {
            return 0;
        };
        let mut count = 0;
        for e in self.active_hes_of(d) {
            if e == d {
                continue;
            }
            let Some((c2, v)) = self.ed_start_unit(e) else {
                continue;
            };
            let [g1, g2] = self.hes_ends(d);
            let Some((a, b, (size, x))) = self
                .ed_next_ref_unit(g1, g2, c)
                .map(|r| (g1, g2, r))
                .or_else(|| self.ed_next_ref_unit(g2, g1, c).map(|r| (g2, g1, r)))
            else {
                continue;
            };
            let [h1, h2] = self.hes_ends(e);
            let Some((cc, dd, y)) = self
                .ed_next_copy_unit(h1, h2, c2, size)
                .map(|y| (h1, h2, y))
                .or_else(|| self.ed_next_copy_unit(h2, h1, c2, size).map(|y| (h2, h1, y)))
            else {
                continue;
            };
            if !self.ok_for_case_13(b, a, x)
                || !self.ok_for_case_13(dd, cc, y)
                || self.joined_identity(a, cc)
                || !self.st_ed_case_13([b, a, x], u, [dd, cc, y], v)
            {
                continue;
            }
            count += self.case_13_act([a, b, x], [cc, dd, y]);
        }
        count
    }

    /// Step 4 of [`Self::ed_case_13`] for the nodes A, B, X and C, D, Y. The result is the count of the prunes. O(b).
    fn case_13_act(&mut self, [a, b, x]: [Id<GNode>; 3], [c, d, y]: [Id<GNode>; 3]) -> i32 {
        let (cb, cd, cy, cx) = (
            self.identity_of(b),
            self.identity_of(d),
            self.identity_of(y),
            self.identity_of(x),
        );
        let identical = if cb <= 0 {
            None
        } else if cb == cd {
            (cx > 0 && cx == cy).then_some([b, a, d, c])
        } else if cb == cy && cx > 0 && cd == cx {
            Some([b, a, y, c])
        } else {
            None
        };
        let prune = match identical {
            Some(ends) => self.st_ed_case_13_identical_ends(ends).then_some((c, y)),
            None => (self.equal_distance_with(b, x, d, y) && !self.equal_distance_with(b, a, d, y)).then_some((d, y)),
        };
        let Some((p, q)) = prune else {
            return 0;
        };
        let e = self
            .equal_distance_to(p, q)
            .expect("DCM2_prune_equal_distance_case_13 (0x8772e0) reads the equal distance of its selected pair");
        let _ = self.ed_prune(e);
        1
    }

    /// `DCM2_prune_equal_distance_case_14(d, flag)` (0x881a50) of the internal distance `d`: a polygon of parallel
    /// sides whose equal distances make the equal distances of two opposite sides redundant. The result is the count
    /// of the prunes. O(h·w) in the hes nodes and the walks of `trace_poly`.
    ///
    /// `d` and each other active hes node e of its equal size get `flag`: the frame does not call the rule again for
    /// them. The two ends P and Q of `d` must be points with a line L through them (`line_through_points`). For each
    /// e with two points R and S, and a line M through R and S with the parallel class of L:
    ///
    /// 1. G is a flag on the identicals of P, Q, R, and S, and T an empty stack of d nodes.
    /// 2. `trace_poly(P, R, F, G, T, 0, &n, L, M)` ([`Self::trace_poly`]) with a new flag F on the identicals of L and
    ///    M, and n = 0. If the result is `false`, T keeps its two bottom entries, and the rule calls `trace_poly(P, S,
    ///    ...)` with a new F and n = 0.
    /// 3. After a result `true`: k = |T| − (2n − 2). If k is more than 0, T gives pairs from its top (X, then Y). If
    ///    the equal size of X has two active hes nodes or less, X and then Y get slot 58 (`prune(14)`), and k
    ///    decreases by 2 until it is 0 or less.
    /// 4. A passive first bond of `d` or of e stops the walk.
    ///
    /// # Panics
    ///
    /// If T has an odd number of entries in step 3 (the original reads the last Y again), for an equal size with
    /// identicals, and as [`Self::ed_prune`].
    pub(crate) fn ed_case_14(&mut self, d: Id<DNode>, flag: &mut HashSet<Id<DNode>>) -> i32 {
        flag.insert(d);
        let [p, q] = self.hes_ends(d);
        if self.geometry(p).kind != GeometryKind::POINT || self.geometry(q).kind != GeometryKind::POINT {
            return 0;
        }
        let Some(l) = self.line_through_points(p, q) else {
            return 0;
        };
        let mut pruned = 0;
        for e in self.active_hes_of(d) {
            if e == d {
                continue;
            }
            flag.insert(e);
            let [r, s] = self.hes_ends(e);
            if self.geometry(r).kind != GeometryKind::POINT || self.geometry(s).kind != GeometryKind::POINT {
                continue;
            }
            let Some(m) = self.line_through_points(r, s) else {
                continue;
            };
            if !self.same_parallel_class(m, l) {
                continue;
            }
            let mut corners = HashSet::new();
            for x in [p, q, r, s] {
                self.flag_active_identicals(x, &mut corners);
            }
            let mut stack = Vec::new();
            let mut sides = 0;
            let mut traced = false;
            for (k, end) in [r, s].into_iter().enumerate() {
                if k == 1 {
                    stack.truncate(2);
                }
                sides = 0;
                let mut lines = HashSet::new();
                self.flag_active_identicals(l, &mut lines);
                self.flag_active_identicals(m, &mut lines);
                let mut walk = PolyWalk {
                    lines: &mut lines,
                    corners: &corners,
                    stack: &mut stack,
                    sides: &mut sides,
                };
                if self.trace_poly(p, end, &mut walk, 0, [l, m]) {
                    traced = true;
                    break;
                }
            }
            if traced {
                pruned += self.case_14_prune(&mut stack, sides);
            }
            let passive = |s: &Self, x: Id<DNode>| s.bonds[s.d_nodes[x].bonds[0]].passive;
            if passive(self, d) || passive(self, e) {
                break;
            }
        }
        pruned
    }

    /// Step 3 of [`Self::ed_case_14`] for the stack T and the count n of the sides. The result is the count of the
    /// prunes. O(t·h).
    fn case_14_prune(&mut self, stack: &mut Vec<Id<DNode>>, sides: i32) -> i32 {
        let size = i32::try_from(stack.len()).expect("a stack of d nodes has less than 2^31 entries");
        let mut left = size - (2 * sides - 2);
        if left <= 0 {
            return 0;
        }
        let mut pruned = 0;
        while let Some(x) = stack.pop() {
            let y = stack.pop().unwrap_or_else(|| {
                not_ported(
                    "an odd stack of DCM2_prune_equal_distance_case_14, which reads the last pair again",
                    0x88_1a50,
                    "B.4",
                )
            });
            let size = self
                .equal_size_of_d(x)
                .expect("a d node of trace_poly is an internal equal distance");
            if self.equal_size_util_counts(size).active_hes <= 2 {
                let _ = self.ed_prune(x);
                let _ = self.ed_prune(y);
                pruned += 2;
                left -= 2;
                if left <= 0 {
                    break;
                }
            }
        }
        pruned
    }

    /// The static `trace_poly(A, B, F, G, T, depth, &n, L, M)` (0x87d690): a walk of the sides of a polygon whose
    /// sides are parallel in pairs, from the side of A and B. The result is `true` if the walk gets back to the
    /// corners G. O(w) in the walks, with a recursion of the depth of the polygon.
    ///
    /// S1 is the stack of all the active bonds of A (`store_all_active`) and S2 the stack of the active COINCIDENT
    /// bonds of B, each from its top. For each COINCIDENT bond of S1 to a line N with no flag F:
    ///
    /// 1. N gets the flag F on its identicals. If the geometry of N is parallel to L or to M (`DCM2_geometry::parallel`,
    ///    which reads the two directions), the walk goes to the next bond.
    /// 2. N must have two active COINCIDENT bonds or more. K is the first line of S2 with the parallel class of N and
    ///    no flag F, whose geometry is not parallel to L or M (K gets the flag F before the reads). No K: the next
    ///    bond of S1.
    /// 3. For each point C of N (from the top) that does not have the positive identity class of A and has no flag F:
    ///    C gets the flag F, and each point D of K that does not have the positive identity class of B gives
    ///    [`Self::trace_corner`]. A result `true` is the result.
    fn trace_poly(
        &self,
        a: Id<GNode>,
        b: Id<GNode>,
        walk: &mut PolyWalk<'_>,
        depth: i32,
        ends: [Id<GNode>; 2],
    ) -> bool {
        let mut s1 = Vec::new();
        self.store_active_bonds(a, None, &mut s1);
        s1.reverse();
        let s2 = self.active_stack(b, ConstraintKind::COINCIDENT);
        let mut depth = depth;
        for &h in &s1 {
            if self.d_nodes[self.bonds[h].d_node].kind != ConstraintKind::COINCIDENT {
                continue;
            }
            let n = self.other_node(h);
            if self.geometry(n).kind != GeometryKind::LINE || walk.lines.contains(&n) {
                continue;
            }
            self.flag_active_identicals(n, walk.lines);
            if self.geometry_parallel(n, ends[0]) || self.geometry_parallel(n, ends[1]) {
                continue;
            }
            let s3 = self.active_stack(n, ConstraintKind::COINCIDENT);
            if s3.len() <= 1 {
                continue;
            }
            let Some(k) = self.trace_partner_line(&s2, n, walk, ends) else {
                continue;
            };
            let s4 = self.active_stack(k, ConstraintKind::COINCIDENT);
            for &hc in &s3 {
                let c = self.other_node(hc);
                if self.geometry(c).kind != GeometryKind::POINT || self.joined_identity(c, a) || walk.lines.contains(&c)
                {
                    continue;
                }
                self.flag_active_identicals(c, walk.lines);
                for &hd in &s4 {
                    let dd = self.other_node(hd);
                    if self.geometry(dd).kind != GeometryKind::POINT || self.joined_identity(dd, b) {
                        continue;
                    }
                    match self.trace_corner(&s1, [b, c, dd], walk, &mut depth, [n, k]) {
                        Corner::Closed => return true,
                        Corner::NextPoint => {}
                        Corner::NextStart => break,
                    }
                }
            }
        }
        false
    }

    /// Step 2 of [`Self::trace_poly`]: the line K of the stack `s2`. O(s).
    fn trace_partner_line(
        &self,
        s2: &[Id<Bond>],
        n: Id<GNode>,
        walk: &mut PolyWalk<'_>,
        ends: [Id<GNode>; 2],
    ) -> Option<Id<GNode>> {
        for &h in s2 {
            let k = self.other_node(h);
            if self.geometry(k).kind != GeometryKind::LINE || !self.same_parallel_class(k, n) || walk.lines.contains(&k)
            {
                continue;
            }
            self.flag_active_identicals(k, walk.lines);
            if self.geometry_parallel(k, ends[0]) || self.geometry_parallel(k, ends[1]) {
                continue;
            }
            return Some(k);
        }
        None
    }

    /// The corner step of [`Self::trace_poly`] for the points B, C, and D, and the lines N and K. O(w).
    ///
    /// 1. The first bond of S1 with an internal equal distance E to a node with the positive identity class of C,
    ///    whose equal size has a different active hes node H from B to D (the identity classes, in one of the two
    ///    sequences): the pair (E, H). n increases by 1.
    /// 2. If C and D have the flag G: a pair goes onto T (H, then E), and the result is [`Corner::Closed`].
    /// 3. D with the flag F gives [`Corner::NextPoint`]. Else D gets the flag F.
    /// 4. With no pair: at the depth 1, n decreases by 1 and the result is [`Corner::NextStart`]. Else the depth
    ///    increases by 1. With a pair: H and then E go onto T.
    /// 5. `trace_poly(C, D, F, G, T, depth, &n, N, K)`. A result `true` gives [`Corner::Closed`]. Else n decreases by
    ///    1, and the depth decreases by 1 (no pair) or T loses two entries from its top.
    fn trace_corner(
        &self,
        s1: &[Id<Bond>],
        [b, c, dd]: [Id<GNode>; 3],
        walk: &mut PolyWalk<'_>,
        depth: &mut i32,
        lines: [Id<GNode>; 2],
    ) -> Corner {
        let pair = self.trace_equal_pair(s1, [b, c, dd]);
        *walk.sides += 1;
        if walk.corners.contains(&c) && walk.corners.contains(&dd) {
            if let Some([e, h]) = pair {
                walk.stack.push(h);
                walk.stack.push(e);
            }
            return Corner::Closed;
        }
        if walk.lines.contains(&dd) {
            return Corner::NextPoint;
        }
        self.flag_active_identicals(dd, walk.lines);
        match pair {
            None if *depth == 1 => {
                *walk.sides -= 1;
                return Corner::NextStart;
            }
            None => *depth += 1,
            Some([e, h]) => {
                walk.stack.push(h);
                walk.stack.push(e);
            }
        }
        if self.trace_poly(c, dd, walk, *depth, lines) {
            return Corner::Closed;
        }
        *walk.sides -= 1;
        if pair.is_none() {
            *depth -= 1;
        } else {
            walk.stack.pop();
            walk.stack.pop();
        }
        Corner::NextPoint
    }

    /// Step 1 of [`Self::trace_corner`]: the pair (E, H), or `None`. O(s·h).
    ///
    /// # Panics
    ///
    /// For an equal size with identicals, as [`Self::equal_size_util_counts`].
    fn trace_equal_pair(&self, s1: &[Id<Bond>], [b, c, dd]: [Id<GNode>; 3]) -> Option<[Id<DNode>; 2]> {
        let (cb, cd) = (self.identity_of(b), self.identity_of(dd));
        s1.iter().find_map(|&h| {
            let e = self.bonds[h].d_node;
            if !self.an_internal_equal_distance(e) || !self.joined_identity(self.other_node(h), c) {
                return None;
            }
            self.active_hes_of(e).into_iter().find_map(|x| {
                if x == e {
                    return None;
                }
                let [g1, g2] = self.hes_ends(x);
                let (c1, c2) = (self.identity_of(g1), self.identity_of(g2));
                let found = c1 > 0 && c2 > 0 && ((c1 == cb && c2 == cd) || (c2 == cb && c1 == cd));
                found.then_some([e, x])
            })
        })
    }

    /// `DCM2_prune_equal_distance_case_p96(point)` (0x8b2e90). The result is the count of the prunes. O(e²·c·w) in
    /// the equal distances, the COINCIDENT bonds, and the walks.
    ///
    /// E is the stack of `store_all_active_equal_dist` of the point A, and C the stack of its active COINCIDENT bonds,
    /// each from its top. Each must have two bonds or more. For each bond i of E to a point X, and each later bond j
    /// of E to a point Y that does not have the positive identity class of X, whose d nodes have the same class
    /// number, with a line L through X and Y (`line_through_points`): for each bond of C, while bond i is active, if
    /// bond j is active and the bond goes to a line M perpendicular to L, a new flag F on the identicals of A and
    /// `prune_equal_distance_case_p96_rec(X, Y, M, F)` ([`Self::p96_rec`]). A result 1 gives slot 58 (`prune(14)`)
    /// of the d node of bond j.
    ///
    /// # Panics
    ///
    /// As [`Self::ed_prune`].
    pub(crate) fn ed_case_p96(&mut self, a: Id<GNode>) -> i32 {
        let mut e = Vec::new();
        self.store_all_active_equal_dist(a, None, &mut e);
        e.reverse();
        if e.len() <= 1 {
            return 0;
        }
        let c = self.active_stack(a, ConstraintKind::COINCIDENT);
        if c.len() <= 1 {
            return 0;
        }
        let mut count = 0;
        for (i, &hi) in e.iter().enumerate() {
            let x = self.other_node(hi);
            if self.geometry(x).kind != GeometryKind::POINT {
                continue;
            }
            for &hj in &e[i + 1..] {
                let y = self.other_node(hj);
                if self.geometry(y).kind != GeometryKind::POINT || self.joined_identity(x, y) {
                    continue;
                }
                let (di, dj) = (self.bonds[hi].d_node, self.bonds[hj].d_node);
                if self.class_number(di) != self.class_number(dj) {
                    continue;
                }
                let Some(l) = self.line_through_points(x, y) else {
                    continue;
                };
                count += self.p96_lines(a, &c, [hi, hj], [x, y, l]);
            }
        }
        count
    }

    /// The walk of the COINCIDENT bonds `c` of the point A in [`Self::ed_case_p96`] for the bonds i and j of E, the
    /// points X and Y, and the line L. The result is the count of the prunes. O(c·w).
    fn p96_lines(&mut self, a: Id<GNode>, c: &[Id<Bond>], [hi, hj]: [Id<Bond>; 2], [x, y, l]: [Id<GNode>; 3]) -> i32 {
        let mut count = 0;
        for &hk in c {
            if self.bonds[hi].passive {
                break;
            }
            if self.bonds[hj].passive {
                continue;
            }
            let m = self.other_node(hk);
            if self.geometry(m).kind != GeometryKind::LINE || !self.perpendicular(m, l) {
                continue;
            }
            let mut flag = HashSet::new();
            self.flag_active_identicals(a, &mut flag);
            if self.p96_rec(x, y, m, &mut flag) && self.ed_prune(self.bonds[hj].d_node) {
                count += 1;
            }
        }
        count
    }

    /// The static `prune_equal_distance_case_p96_rec(A, B, M, flag)` (0x885c40): a ladder of equal distances on the
    /// two sides of the line M. O(w) in the walks.
    ///
    /// 1. A or B with the flag gives `false`.
    /// 2. The reads: the base point f of M (slot 51), its direction m (slot 52, `(true, true)`), the position a of A
    ///    (slot 50), then b of B. With s = (a − f) × m and t = (b − f) × m (`D3U_vec2::operator*`) and the linear
    ///    resolution L: s and t both less than −L or both more than L give `false`.
    /// 3. A and B get the flag on their identicals. E1 and E2 are the stacks of `store_all_active_equal_dist` of A
    ///    and B, from the top. Each must have two bonds or more.
    /// 4. For each bond of E1 to a node X with no flag and a line K through A and X, and each bond of E2 to a node Y
    ///    with no flag, whose d nodes have the same class number: if X and Y have the same positive identity class,
    ///    the result is `DCM2_g_node::coincident_to(X, M)`. Else a line N through B and Y, and K parallel or
    ///    perpendicular to N, or the line through X and Y perpendicular to M: the function calls itself for (X, Y, M).
    ///    A result `true` is the result.
    fn p96_rec(&mut self, a: Id<GNode>, b: Id<GNode>, m: Id<GNode>, flag: &mut HashSet<Id<GNode>>) -> bool {
        if flag.contains(&a) || flag.contains(&b) {
            return false;
        }
        if [a, b].iter().any(|&g| self.geometry(g).kind != GeometryKind::POINT) {
            not_ported(
                "slot 50 of a geometry that is not a point in prune_equal_distance_case_p96_rec",
                0x88_5c40,
                "B.4",
            );
        }
        let view = self.bond_globals().view;
        let line = self.bond_geometry(m);
        let f = line.line_base_point(&view);
        let dir = line.line_direction(&view, true, true);
        let s = (self.bond_geometry(a).value(&view) - f).cross(dir);
        let t = (self.bond_geometry(b).value(&view) - f).cross(dir);
        let linear = self.globals.resolutions.linear;
        if (-linear > s && -linear > t) || (s > linear && t > linear) {
            return false;
        }
        self.flag_active_identicals(a, flag);
        self.flag_active_identicals(b, flag);
        let mut e1 = Vec::new();
        self.store_all_active_equal_dist(a, None, &mut e1);
        if e1.len() <= 1 {
            return false;
        }
        let mut e2 = Vec::new();
        self.store_all_active_equal_dist(b, None, &mut e2);
        if e2.len() <= 1 {
            return false;
        }
        for &h in e1.iter().rev() {
            let x = self.other_node(h);
            if flag.contains(&x) {
                continue;
            }
            let Some(k) = self.line_through_points(a, x) else {
                continue;
            };
            for &h2 in e2.iter().rev() {
                let y = self.other_node(h2);
                if flag.contains(&y)
                    || self.class_number(self.bonds[h].d_node) != self.class_number(self.bonds[h2].d_node)
                {
                    continue;
                }
                if self.joined_identity(x, y) {
                    return self.coincident_to(x, m);
                }
                let Some(n) = self.line_through_points(b, y) else {
                    continue;
                };
                let rung = self.same_parallel_class(k, n)
                    || self.perpendicular(k, n)
                    || self
                        .line_through_points(x, y)
                        .is_some_and(|xy| self.perpendicular(xy, m));
                if rung && self.p96_rec(x, y, m, flag) {
                    return true;
                }
            }
        }
        false
    }

    /// The collection step of `DCM2_prune_equal_distances_between_parallel_lines(size)` (0x87eae0, decompiled lines
    /// 1 thru 440) for the equal size `size`. O(h·b²) in the hes nodes and the COINCIDENT bonds.
    ///
    /// With two active hes nodes or more, each active hes node with the ends g1 and g2 (the first bond and its pair)
    /// can give one `DCM2_eqd_between_parallel_lines` object:
    ///
    /// - Two lines with different identity classes.
    /// - A line L and a point P (in the two sequences): the first line N of the active COINCIDENT bonds of P (from the
    ///   top) with the parallel class of L and a different identity class.
    /// - Two points P and Q with a line L through them: the first line M1 of the active COINCIDENT bonds of P that is
    ///   perpendicular to L, then the first line M2 of the bonds of Q with the parallel class of M1. M2 must have a
    ///   different identity class. The same class stops the walk of the hes nodes of this equal size.
    ///
    /// After the collection, the function sorts the objects and walks them in groups of the same pair of identity
    /// classes (the object +40). The original reads a geometry only in `calculate_fixed_distance` (0x87baf0), for an
    /// object of two points whose two lines are fixed (`fixed_set` or `eff_fixed_symmetry_axis`, 0x872370). It
    /// prunes only with `prune_ebpl` (0x87be10), for a second object of a group or for two objects of the same fixed
    /// distance. Without such objects, the steps after the collection change nothing.
    ///
    /// The port of the walk after the collection: an object whose hes node has a passive bond (its first bond or the
    /// pair) has no step. The first object of each pair of classes, if its two ends are points, gives the fixed
    /// distance of [`Self::calculate_fixed_distance`] (task C.1gt, the CAD seed 24218).
    ///
    /// # Panics
    ///
    /// For two active objects with the same pair of classes (the sort and the prunes of the group, `prune_ebpl`,
    /// 0x87be10, and `half_spaces_match`), and for two fixed distances whose difference is not more than the linear
    /// resolution (`prune_ebpl`): task B.4.
    pub(crate) fn ed_between_parallel_lines(&self, size: Id<GNode>) -> i32 {
        let es = self.equal_size(size);
        if es.active <= 1 {
            return 0;
        }
        let _ = self.equal_size_util_counts(size);
        let mut keys = Vec::new();
        let mut distances = Vec::new();
        for &d in &es.hes[..es.active] {
            let [g1, g2] = self.hes_ends(d);
            let (k1, k2) = (self.geometry(g1).kind, self.geometry(g2).kind);
            let object = match (k1, k2) {
                (GeometryKind::LINE, GeometryKind::LINE) => {
                    (self.identity_of(g1) != self.identity_of(g2)).then_some([g1, g2])
                }
                (GeometryKind::LINE, GeometryKind::POINT) => self.parallel_line_of_point(g2, g1).map(|n| [g1, n]),
                (GeometryKind::POINT, GeometryKind::LINE) => self.parallel_line_of_point(g1, g2).map(|n| [g2, n]),
                (GeometryKind::POINT, GeometryKind::POINT) => self.parallel_lines_of_points(g1, g2),
                _ => None,
            };
            let Some(lines) = object else {
                continue;
            };
            let (a, b) = (self.identity_of(lines[0]), self.identity_of(lines[1]));
            let key = (a.min(b), a.max(b));
            let [h1, h2] = self.d_nodes[d].bonds;
            if self.bonds[h1].passive || self.bonds[h2].passive {
                continue;
            }
            if keys.contains(&key) {
                not_ported(
                    "the sort and the prunes of DCM2_prune_equal_distances_between_parallel_lines",
                    0x87_eae0,
                    "B.4",
                );
            }
            keys.push(key);
            if k1 == GeometryKind::POINT && k2 == GeometryKind::POINT {
                distances.extend(self.calculate_fixed_distance(lines));
            }
        }
        let linear = self.globals.resolutions.linear;
        for (i, &x) in distances.iter().enumerate() {
            if distances[i + 1..].iter().any(|&y| branch::jbe((x - y).abs(), linear)) {
                not_ported(
                    "prune_ebpl of two equal fixed distances in DCM2_prune_equal_distances_between_parallel_lines",
                    0x87_be10,
                    "B.4",
                );
            }
        }
        0
    }

    /// `DCM2_eqd_between_parallel_lines::calculate_fixed_distance()` (0x87baf0) of an object with the lines `lines`
    /// (+24, +32): if each line has a fixed set or is [`Self::eff_fixed_symmetry_axis`], the distance of
    /// `DCM2_distance_between_lines` ([`Self::distance_between_lines`], which reads the two geometries) into +48. O(b).
    fn calculate_fixed_distance(&self, lines: [Id<GNode>; 2]) -> Option<f64> {
        let fixed = |g: Id<GNode>| self.fixed_set_node(g, None).is_some() || self.eff_fixed_symmetry_axis(g);
        if !fixed(lines[0]) || !fixed(lines[1]) {
            return None;
        }
        self.distance_between_lines(lines[0], lines[1])
    }

    /// The static `eff_fixed_symmetry_axis(g)` (0x872370): an active AXIS_SYMMETRY bond of `g` whose star (slot 324,
    /// then slot 288) has two lines with a fixed set (`gact_node` and `goth_node`). O(b).
    ///
    /// # Panics
    ///
    /// If the d node of such a bond has no star.
    fn eff_fixed_symmetry_axis(&self, g: Id<GNode>) -> bool {
        self.active_stack(g, ConstraintKind::AXIS_SYMMETRY).iter().any(|&h| {
            let d = self.bonds[h].d_node;
            let star = self
                .star_of_d(d)
                .expect("an AXIS_SYMMETRY d node has a star (slot 324 and slot 288)");
            let fixed_line =
                |x: Id<GNode>| self.geometry(x).kind == GeometryKind::LINE && self.fixed_set_node(x, None).is_some();
            fixed_line(self.gact_node(star)) && fixed_line(self.goth_node(star))
        })
    }

    /// The line and point case of [`Self::ed_between_parallel_lines`]: the first line N of the active COINCIDENT
    /// bonds of `point` with the parallel class of `line` and a different identity class. O(b).
    fn parallel_line_of_point(&self, point: Id<GNode>, line: Id<GNode>) -> Option<Id<GNode>> {
        self.active_stack(point, ConstraintKind::COINCIDENT)
            .iter()
            .map(|&h| self.other_node(h))
            .find(|&n| {
                self.geometry(n).kind == GeometryKind::LINE
                    && self.same_parallel_class(n, line)
                    && self.identity_of(line) != self.identity_of(n)
            })
    }

    /// The two points case of [`Self::ed_between_parallel_lines`]: the lines M1 and M2 of the object. If M2 has the
    /// identity class of M1, the original goes to the next hes node with no object. O(b²).
    fn parallel_lines_of_points(&self, p: Id<GNode>, q: Id<GNode>) -> Option<[Id<GNode>; 2]> {
        let l = self.line_through_points(p, q)?;
        let first_line = |g: Id<GNode>, test: &dyn Fn(Id<GNode>) -> bool| {
            self.active_stack(g, ConstraintKind::COINCIDENT)
                .iter()
                .map(|&h| self.other_node(h))
                .find(|&m| self.geometry(m).kind == GeometryKind::LINE && test(m))
        };
        let m1 = first_line(p, &|m| self.perpendicular(m, l))?;
        let m2 = first_line(q, &|m| self.same_parallel_class(m, m1))?;
        (self.identity_of(m1) != self.identity_of(m2)).then_some([m1, m2])
    }
}
