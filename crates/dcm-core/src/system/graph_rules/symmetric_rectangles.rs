//! The rectangles of `DCM2_constraints_implied_by_symmetry` (0xa7ca30, decompiled lines 1548 to 1684):
//! `DCM2_rectangle::collect_rectangles` (0xa2fb50), `complete_rectangle` (0xa2f5a0), `find_centre` (0xa2f370), and
//! `create_coi_to_side_midpoint` (0xa4bdf0) (task B.4).
//!
//! A point A with two or more SYMMETRY bonds and more than two COINCIDENT bonds to lines can be a vertex of a
//! rectangle: two perpendicular lines L1 and L2 through A, a point P1 on L1, a point P2 on L2, and a line M1 through
//! P1 parallel to L2 that meets a line M2 through P2 parallel to L1 at the fourth vertex Q. The centre of the
//! rectangle is the intersection of the axes of the symmetries of the two diagonals (A, Q) and (P1, P2), or else a
//! midway point of a diagonal. Each side of a rectangle with a centre gets a COINCIDENT between its midway point and
//! the line through the centre that is parallel to the two other sides.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::nodes::{Bond, GNode};
use crate::system::{Partition, System};

/// A `DCM2_rectangle` (0x4b0 bytes, constructor 0xa2e780) of `complete_rectangle` (0xa2f5a0): the six bonds of its
/// sides, its fourth vertex, its centre, and its two diagonals with the vertex of the lower identity class first
#[derive(Clone, Copy, Debug)]
struct Rectangle {
    /// The bonds (+0 thru +40): A to L1, A to L2, L1 to P1, L2 to P2, P1 to M1, and P2 to M2
    bonds: [Id<Bond>; 6],
    /// The fourth vertex Q (+48), the intersection point of M1 and M2
    fourth: Id<GNode>,
    /// The centre (+56), or null
    centre: Option<Id<GNode>>,
    /// The vertices of the two diagonals (+1168 thru +1192): (A, Q) at +1168 and +1184, (P1, P2) at +1176 and +1192.
    /// The vertex with the lower identity class of each diagonal is first.
    diagonals: [Id<GNode>; 4],
}

impl<F: Application> System<F> {
    /// The rectangles of `DCM2_constraints_implied_by_symmetry` (0xa7ca30, decompiled lines 1548 to 1684) on the
    /// unknown list of `p`. The result is `true` if a call of `create_coi_to_side_midpoint` made a COINCIDENT. O(n·r)
    /// for n points and the work r of `collect_rectangles`.
    ///
    /// For each point of the unknown list from the head that has no flag of the walk: if it has more than one active
    /// SYMMETRY bond (`store_all_active(40)`) and more than two active COINCIDENT bonds to lines, its identicals get
    /// the flag, and `collect_rectangles(point, stack, true, flag)` ([`Self::collect_rectangles`]) fills the stack.
    /// Then each rectangle of the stack from the top that has a centre C, with the vertices A, P1, Q, and P2 in the
    /// sequence of the sides: `create_coi_to_side_midpoint` ([`Self::create_coi_to_side_midpoint`]) of C with (A,
    /// P1, L2), (P1, Q, L1), (Q, P2, M1), and (P2, A, M2).
    ///
    /// Measured with `gdb` in the CAD model of the seed 39645: the point cn 1 calls `collect_rectangles` two times
    /// in each of five steps, and no call completes a rectangle.
    ///
    /// # Panics
    ///
    /// As [`Self::create_coi_to_side_midpoint`].
    pub(super) fn symmetric_rectangles(&mut self, p: Id<Partition>) -> bool {
        let mut flagged = HashSet::new();
        let mut made = false;
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if self.geometry(g).kind != GeometryKind::POINT || flagged.contains(&g) {
                continue;
            }
            if self.active_stack(g, ConstraintKind::SYMMETRY).len() <= 1 || self.lines_of(g, None).len() <= 2 {
                continue;
            }
            self.flag_active_identicals(g, &mut flagged);
            let rectangles = self.collect_rectangles(g, true, &flagged);
            for r in rectangles.iter().rev() {
                let Some(centre) = r.centre else {
                    continue;
                };
                let [h0, h1, _, _, h4, h5] = r.bonds;
                let a = self.bonds[h0].g_node;
                let p1 = self.bonds[h4].g_node;
                let p2 = self.bonds[h5].g_node;
                let q = r.fourth;
                for (x, y, line) in [
                    (a, p1, self.other_node(h1)),
                    (p1, q, self.other_node(h0)),
                    (q, p2, self.other_node(h4)),
                    (p2, a, self.other_node(h5)),
                ] {
                    made |= self.create_coi_to_side_midpoint(p, centre, x, y, line);
                }
            }
        }
        made
    }

    /// `DCM2_g_node::store_all_active(COINCIDENT, kind, stack, d)` (0x5eab30) of `g` with the geometry type `kind` of
    /// the other node, without the d node of `exclude`, in the read order of the original (the top first). O(n + b)
    /// in the identicals of `g`.
    fn coincident_stack_of_type(&self, g: Id<GNode>, kind: GeometryKind, exclude: Option<Id<Bond>>) -> Vec<Id<Bond>> {
        let mut stack = Vec::new();
        let exclude = exclude.map(|h| self.bonds[h].d_node);
        self.store_active_bonds_of_kind(g, ConstraintKind::COINCIDENT, exclude, &mut stack);
        stack.retain(|&h| self.geometry(self.other_node(h)).kind == kind);
        stack.reverse();
        stack
    }

    /// The active COINCIDENT bonds of `g` to lines, without the d node of `exclude`: refer to
    /// [`Self::coincident_stack_of_type`]. O(n + b).
    fn lines_of(&self, g: Id<GNode>, exclude: Option<Id<Bond>>) -> Vec<Id<Bond>> {
        self.coincident_stack_of_type(g, GeometryKind::LINE, exclude)
    }

    /// `DCM2_rectangle::collect_rectangles(a1, stack, a3, flag)` (0xa2fb50) of the point `a1`: the rectangles in the
    /// sequence of the pushes (the top last). O(l²·p²·r) for l lines through `a1`, p points on a line, and r
    /// rectangles.
    ///
    /// With S the COINCIDENT bonds of `a1` to lines (from the top): for each bond h0 of S but the last one, to the line
    /// L1, and each later bond h1 of S to a line L2 perpendicular to L1 (`DCM2_g_node::perpendicular`): each bond h2 of
    /// L1 to a point P1, and each bond h3 of L2 to a point P2 (the bonds of h0 and of h1 are not read), from the top.
    /// P1 and P2 must not have the identity class of `a1` (more than 0) nor the flag.
    ///
    /// If a rectangle of the stack has the diagonal (P1, P2) (the identity classes, the lower first) and a vertex of
    /// the other diagonal with the class of the node of h0, the pair is skipped. Else `complete_rectangle(h0, h1, h2,
    /// h3, a3)` ([`Self::complete_rectangle`]), and a rectangle goes onto the stack.
    fn collect_rectangles(&self, a1: Id<GNode>, a3: bool, flagged: &HashSet<Id<GNode>>) -> Vec<Rectangle> {
        let mut stack: Vec<Rectangle> = Vec::new();
        let lines = self.lines_of(a1, None);
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let root = class(a1);
        let usable = |g: Id<GNode>| (class(g) <= 0 || class(g) != root) && !flagged.contains(&g);
        for (i, &h0) in lines.iter().enumerate().take(lines.len().saturating_sub(1)) {
            let l1 = self.other_node(h0);
            let first = self.coincident_stack_of_type(l1, GeometryKind::POINT, Some(h0));
            for &h1 in &lines[i + 1..] {
                let l2 = self.other_node(h1);
                if !self.perpendicular(l2, l1) {
                    continue;
                }
                let second = self.coincident_stack_of_type(l2, GeometryKind::POINT, Some(h1));
                for &h2 in &first {
                    if !usable(self.other_node(h2)) || second.is_empty() {
                        continue;
                    }
                    for &h3 in &second {
                        let p2 = self.other_node(h3);
                        if !usable(p2) {
                            continue;
                        }
                        let vertex = class(self.bonds[h0].g_node);
                        let (c1, c2) = (class(self.other_node(h2)), class(p2));
                        let (low, high) = if c2 <= c1 { (c2, c1) } else { (c1, c2) };
                        let known = low > 0
                            && high > 0
                            && stack.iter().any(|r| {
                                let [d0, d1, d2, d3] = r.diagonals.map(class);
                                if d0 == low {
                                    d2 == high && vertex > 0 && (vertex == d1 || vertex == d3)
                                } else {
                                    vertex > 0 && vertex == d2 && d1 == low && d3 == high
                                }
                            });
                        if known {
                            continue;
                        }
                        if let Some(r) = self.complete_rectangle([h0, h1, h2, h3], a3) {
                            stack.push(r);
                        }
                    }
                }
            }
        }
        stack
    }

    /// `DCM2_rectangle::complete_rectangle(h0, h1, h2, h3, a5)` (0xa2f5a0), with h0 the bond of A to L1, h1 of A to
    /// L2, h2 of L1 to P1, and h3 of L2 to P2. O(m₁·m₂) in the lines through P1 and P2.
    ///
    /// 1. The COINCIDENT bonds of P1 to lines without the d node of h2, and of P2 without the d node of h3, from the
    ///    top. For each line M1 of P1 parallel to L2 (the g node of h3), each line M2 of P2 parallel to L1 (the g node
    ///    of h2): the intersection point Q of M1 and M2 (`DCM2_g_node::intersection_point`) without the identity
    ///    class of A (more than 0) gives the rectangle. With no Q, the result is null.
    /// 2. The diagonals: (A, Q) and (P1, P2), with the vertex of the lower identity class first.
    /// 3. `find_centre` ([`Self::rectangle_centre`]). The original then reads the axes through the centre
    ///    (`find_symmetry_axes`, 0xa2f420), which only `stack_dependencies` reads. Without a centre and with `a5`, the
    ///    centre is the midway point of A and Q, else of P1 and P2 (`DCM2_g_node_util::midway_point`).
    fn complete_rectangle(&self, [h0, h1, h2, h3]: [Id<Bond>; 4], a5: bool) -> Option<Rectangle> {
        let p1 = self.other_node(h2);
        let p2 = self.other_node(h3);
        let from_p1 = self.lines_of(p1, Some(h2));
        let from_p2 = self.lines_of(p2, Some(h3));
        let (l1, l2) = (self.bonds[h2].g_node, self.bonds[h3].g_node);
        let a = self.bonds[h0].g_node;
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let (h4, h5, fourth) = from_p1.iter().find_map(|&h4| {
            let m1 = self.other_node(h4);
            if !self.g_parallel(m1, l2) {
                return None;
            }
            from_p2.iter().find_map(|&h5| {
                let m2 = self.other_node(h5);
                if !self.g_parallel(m2, l1) {
                    return None;
                }
                let (q, _, _) = self.intersection_point(m1, m2)?;
                (class(q) <= 0 || class(q) != class(a)).then_some((h4, h5, q))
            })
        })?;
        let (v1, v2) = (self.bonds[h4].g_node, self.bonds[h5].g_node);
        let (d0, d2) = if class(a) > class(fourth) {
            (fourth, a)
        } else {
            (a, fourth)
        };
        let (d1, d3) = if class(v1) > class(v2) { (v2, v1) } else { (v1, v2) };
        let mut r = Rectangle {
            bonds: [h0, h1, h2, h3, h4, h5],
            fourth,
            centre: None,
            diagonals: [d0, d1, d2, d3],
        };
        r.centre = self.rectangle_centre(&r).or_else(|| {
            a5.then(|| {
                self.midway_point(a, fourth)
                    .or_else(|| self.midway_point(v1, v2))
                    .map(|m| m.point)
            })
            .flatten()
        });
        Some(r)
    }

    /// `DCM2_rectangle::find_centre()` (0xa2f370): the intersection point of the axes (slot 287) of
    /// `find_symmetry(A, Q)` and `find_symmetry(P1, P2)` ([`Self::find_symmetry`]), or null. O(b) in the SYMMETRY
    /// bonds of A and P1.
    fn rectangle_centre(&self, r: &Rectangle) -> Option<Id<GNode>> {
        let [h0, _, _, _, h4, h5] = r.bonds;
        let s1 = self.find_symmetry(self.bonds[h0].g_node, r.fourth)?;
        let s2 = self.find_symmetry(self.bonds[h4].g_node, self.bonds[h5].g_node)?;
        let [x1, x2] = [s1, s2].map(|h| self.star_axis(self.bonds[h].d_node));
        self.intersection_point(x1, x2).map(|(c, _, _)| c)
    }

    /// The static `find_symmetry(a, b)` (0xa21520): the first active SYMMETRY bond of `a` (`store_all_active(40)`,
    /// from the top) whose star partner has the identity class of `b` (more than 0), or null. O(b).
    fn find_symmetry(&self, a: Id<GNode>, b: Id<GNode>) -> Option<Id<Bond>> {
        let class = self.g_nodes[b].identity_class;
        self.active_stack(a, ConstraintKind::SYMMETRY).into_iter().find(|&h| {
            let c = self.g_nodes[self.star_partner(h)].identity_class;
            c > 0 && c == class
        })
    }

    /// The static `create_coi_to_side_midpoint(a1, a2, a3, a4, stack)` (0xa4bdf0) with the centre `a1`, the vertices
    /// `a2` and `a3` of a side, and the line `a4`. The result is `true` if the function made a COINCIDENT. O(b) in
    /// the bonds of the nodes.
    ///
    /// The midway point M of `a2` and `a3` (`DCM2_g_node_util::midway_point`), and the line N through `a1` parallel
    /// to `a4` (`DCM2_g_node::parallel_line_to`). If the two exist and N is not coincident to M
    /// (`DCM2_g_node::coincident_to`, 0x5f2150): `make_constraint(N, M, COINCIDENT, null, null, true, null, true,
    /// NOT_SPECIFIED, 3, false)` (0x5f0ff0) in the system dimension list.
    ///
    /// # Panics
    ///
    /// For a constraint loop (`collect_constraint_loops(1)`, "midpoint_rectangles", with the d nodes of
    /// `DCM2_rectangle::stack_dependencies`, 0xa2e890): task B.4. Also for a new d node that counts as alignment
    /// specified (`process_new_constraint`, task X.6).
    fn create_coi_to_side_midpoint(
        &mut self,
        p: Id<Partition>,
        a1: Id<GNode>,
        a2: Id<GNode>,
        a3: Id<GNode>,
        a4: Id<GNode>,
    ) -> bool {
        let Some(m) = self.midway_point(a2, a3) else {
            return false;
        };
        let Some((line, _)) = self.parallel_line_to(a1, a4) else {
            return false;
        };
        if self.coincident_to(line, m.point) {
            return false;
        }
        let list = self.partitions[p].system_dimensions;
        let d = self.make_triangle_constraint(line, m.point, ConstraintKind::COINCIDENT, list);
        assert!(
            !self.count_as_alignment_specified(d),
            "process_new_constraint (0x85d640) of the COINCIDENT of create_coi_to_side_midpoint (0xa4bdf0) comes \
             with task X.6"
        );
        assert!(
            !self.collect_constraint_loops(p, 1),
            "the constraint loop midpoint_rectangles of create_coi_to_side_midpoint (0xa4bdf0), with \
             DCM2_rectangle::stack_dependencies (0xa2e890), comes with task B.4"
        );
        true
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};

    /// The rectangle A (0, 0), P1 (2, 0), Q (2, 1), P2 (0, 1) with the sides L1 (A, P1), L2 (A, P2), M1 (P1, Q),
    /// and M2 (P2, Q), each vertex with a COINCIDENT to its two sides. The points have the identity classes 1 thru 4,
    /// and the lines the parallel classes 5 and −5. The result is the system and [A, P1, Q, P2, L1, L2, M1, M2].
    fn rectangle() -> (System<TestApp>, [Id<GNode>; 8]) {
        let mut app = TestApp::default();
        for (a, x, y) in [(1, 0.0, 0.0), (2, 2.0, 0.0), (3, 2.0, 1.0), (4, 0.0, 1.0)] {
            app.shapes.insert(a, Shape::Point([x, y]));
        }
        app.shapes.insert(5, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.shapes.insert(6, Shape::Line([0.0, 0.0], [0.0, 1.0]));
        app.shapes.insert(7, Shape::Line([2.0, 0.0], [0.0, 1.0]));
        app.shapes.insert(8, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3, 4, 5, 6, 7, 8].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"));
        let [a, p1, q, p2, l1, l2, m1, m2] = g;
        for (class, x) in (1..).zip([a, p1, q, p2]) {
            s.g_nodes[x].identity_class = class;
        }
        for (x, class) in [(l1, 5), (m2, 5), (l2, -5), (m1, -5)] {
            s.g_nodes[x].classes[0] = class;
        }
        for (n, (x, y)) in (10..).zip([
            (a, l1),
            (a, l2),
            (p1, l1),
            (p1, m1),
            (q, m1),
            (q, m2),
            (p2, l2),
            (p2, m2),
        ]) {
            s.app.dimensions.insert(n, (DType::Coincident, 0.0));
            s.add_d(AppPtr::from_addr(n), x, y).expect("a coincident");
        }
        (s, g)
    }

    #[test]
    fn a_vertex_with_two_perpendicular_sides_completes_its_rectangle() {
        let (s, g) = rectangle();
        let [a, p1, q, p2, ..] = g;
        let rectangles = s.collect_rectangles(a, true, &HashSet::from([a]));
        assert_eq!(rectangles.len(), 1);
        let r = rectangles[0];
        assert_eq!(r.fourth, q);
        assert_eq!(
            r.diagonals,
            [a, p1, q, p2],
            "the lower identity class first in each diagonal"
        );
        assert_eq!(r.centre, None, "no symmetry and no line through a diagonal");
    }

    #[test]
    fn a_flagged_vertex_on_a_side_gives_no_rectangle() {
        let (s, g) = rectangle();
        let [a, p1, ..] = g;
        assert!(s.collect_rectangles(a, true, &HashSet::from([a, p1])).is_empty());
    }
}
