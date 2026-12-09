//! `DCM2_subdiagram::re_order_nodes()` (0xaa94b0): the order of the g records of a subdiagram before the numeric
//! solve.
//!
//! The function has three loops on the members. Each loop starts with the model size (manager globals +88 divided by
//! +96, that is linear / angular) as its best value, and moves one member to a fixed record:
//!
//! 1. With no fixed neighbour and two or more members: the concentric geometry nearest to the centre of the box (+288)
//!    goes to the record 0.
//! 2. In the same condition: the angular geometry with the smallest angle goes to the record 1.
//! 3. With one fixed neighbour or less: the circle with the smallest radius goes to the record 2.
//!
//! To move a member, the function interchanges only the node pointers (+128) of the two records. The other fields of
//! the 144-byte records stay. With two or more fixed neighbours, no loop runs. Last, `re_order_for_foa` (0x53ce70) runs if the g2 globals
//! byte +104 (first-order analysis) is set. The port has no first-order analysis, thus that byte is 0 (measured 0
//! in `k2_over_defined_point`).
//!
//! The scenario `k2_over_defined_point` gives three calls (measured with `gdb`):
//!
//! - `resolvable` and `DCM2_subdiagram::resolve` (0x75ea10, the return address 0x75ede1) call the function on the
//!   subdiagram of the points 6 and 5, with no fixed neighbour. The two points are at the distance 0.5 from the centre
//!   (10.5, 0). The first of two equal distances stays the best, thus the order stays 6, 5.
//! - `resolvable` calls the function on the subdiagram of the point 4, with the three fixed neighbours 1, 3, and 2.
//!   No loop runs.

use dcm_frustum::app::Application;

use super::equivalence::a_concentric_type;
use super::subdiagram::Subdiagram;
use crate::measure::geometries::gm_distance_to_point_in;
use crate::system::System;
use crate::system::prepare::minsd;

/// The type bits of a set (0x4000380): the loops of `re_order_nodes` walk the members of a set (slot 26).
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// Interchange the node pointers (+128) of the g records `a` and `b`, as `re_order_nodes` (0xaa94b0) does to move a
/// member. The other fields of the two records stay. O(1).
pub(super) fn swap_nodes(s: &mut Subdiagram, a: usize, b: usize) {
    let node = s.g[a].node;
    s.g[a].node = s.g[b].node;
    s.g[b].node = node;
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::re_order_nodes()` (0xaa94b0): move members to the records 0, 1, and 2 (refer to the module
    /// text). O(n) in the members.
    ///
    /// # Panics
    ///
    /// For the panics of the projection onto an ellipse, and for a call before `estimate_size`. The angular loop is
    /// [`Self::re_order_angular`].
    pub fn re_order_nodes(&self, s: &mut Subdiagram) {
        let fixed = s.fixed.len();
        if fixed == 0 && s.g.len() > 1 {
            self.re_order_concentric(s);
            self.re_order_angular(s);
        }
        if fixed <= 1 {
            self.re_order_circles(s);
        }
        // LABEL_24 and LABEL_48: each path ends with `re_order_for_foa` if the g2 byte +104 is set.
        if self.subdiagram_solving_for_foa(s) {
            self.re_order_for_foa(s);
        }
    }

    /// `DCM2_subdiagram::re_order_for_foa()` (0x53ce70): the members that are not offset nodes (slot 12 of the node
    /// data, `offset_node`) keep their order at the start of the records, and the offset nodes follow in the opposite
    /// order (they go onto a stack, and the copy starts at its top). Only the node pointers (+128) of the records move.
    /// O(n) in the members.
    fn re_order_for_foa(&self, s: &mut Subdiagram) {
        let (mut order, mut offsets): (Vec<_>, Vec<_>) =
            s.g.iter()
                .map(|r| r.node)
                .partition(|&g| self.g_nodes[g].offset_parent.is_none());
        offsets.reverse();
        order.append(&mut offsets);
        for (record, node) in s.g.iter_mut().zip(order) {
            record.node = node;
        }
    }

    /// The model size of `re_order_nodes` (0xaa94b0): the manager globals +88 divided by +96. It is
    /// 999.99999999999989 with the default resolutions. O(1).
    fn re_order_start(&self) -> f64 {
        let r = &self.globals.resolutions;
        r.linear / r.angular
    }

    /// The first loop of `re_order_nodes` (0xaa94b0, 0xaa94e6 to 0xaa95cc): the concentric member nearest to the
    /// centre of the box (+288) goes to the record 0. O(n) in the members.
    ///
    /// The best value starts at the model size, and the index at −1. For each member with
    /// `a_concentric_geometry` (0x5913b0), `DCM2_gm_distance_to_point(centre, geometry)` (0x5c2ec0) gives d. If the
    /// best value is more than d (`cmova`), the index becomes the member. The best value becomes `minsd(d, best)`.
    /// Thus the first of two equal distances stays. If the index is more than 0, the node pointers of the record 0 and
    /// the record of the index change places.
    ///
    /// A set (the type bits 0x4000380) that is not a concentric geometry gives each concentric member of the set
    /// (slot 26, from the head) to the same test, and the index becomes the record of the set (0xaa9508 thru
    /// 0xaa977b). O(m) in the members of the sets.
    ///
    /// # Panics
    ///
    /// For the panics of [`gm_distance_to_point_in`], and if the subdiagram has no size.
    fn re_order_concentric(&self, s: &mut Subdiagram) {
        let centre = s
            .size
            .map(|size| size.centre)
            .expect("re_order_nodes (0xaa94b0) reads the centre (+288) that estimate_size (0xac2a30) writes");
        let globals = self.bond_globals();
        let mut best = self.re_order_start();
        let mut index: Option<usize> = None;
        for (i, r) in s.g.iter().enumerate() {
            let geometry = self.geometry(r.node);
            let candidates = if a_concentric_type(geometry.kind.0) {
                vec![r.node]
            } else if geometry.type_bit & SET_TYPE_BITS != 0 {
                self.set_members(r.node)
                    .into_iter()
                    .filter(|&m| a_concentric_type(self.geometry(m).kind.0))
                    .collect()
            } else {
                Vec::new()
            };
            for g in candidates {
                let d = gm_distance_to_point_in(centre, &self.bond_geometry(g), &globals);
                if best > d {
                    index = Some(i);
                }
                best = minsd(d, best);
            }
        }
        if let Some(i) = index.filter(|&i| i > 0) {
            swap_nodes(s, 0, i);
        }
    }

    /// The third loop of `re_order_nodes` (0xaa9780 to 0xaa98b6): the circle with the smallest radius goes to the
    /// record 2. O(n) in the members and their bonds.
    ///
    /// The best value starts at the model size, and the index at 0. A member of the type 2 or 12 gives slot 54 (the
    /// radius, `true`) if one of its active bonds (the first +16 bonds of the list +168, [`Self::active_bonds`]) is
    /// not `to_circle_centre` (0x61dce0).
    /// A member of the type 3 gives slot 57 (the major radius, `true`). If the best value is more than the value
    /// (`comisd` with `cmovbe`: a NaN keeps the index), the index becomes the member, and the best value becomes
    /// `minsd(value, best)`. If the index is more than 2, the node pointers of the record 2 and the record of the
    /// index change places. Thus a subdiagram with no member of these types keeps its order.
    fn re_order_circles(&self, s: &mut Subdiagram) {
        let view = self.bond_globals().view;
        let mut best = self.re_order_start();
        let mut index = 0usize;
        for (i, r) in s.g.iter().enumerate() {
            let kind = self.geometry(r.node).kind.0;
            let value = match kind {
                2 | 12 => {
                    let radius = self.bond_geometry(r.node).radius(&view);
                    if self.active_bonds(r.node).into_iter().all(|h| self.to_circle_centre(h)) {
                        continue;
                    }
                    radius
                }
                3 => self.bond_geometry(r.node).ellipse_major_radius(&view, true),
                _ => continue,
            };
            if best > value {
                index = i;
            }
            best = minsd(value, best);
        }
        if index > 2 {
            swap_nodes(s, 2, index);
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::model::arena::Id;
    use crate::numeric::subdiagram::tests::{free_angle_lines, tangent_circles};
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};
    use d3u::geom::Vec2;
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// Free points with the distances between the neighbours in `points`, with the backdoor `all_numerical`, after
    /// the preparation. The points in `fixed` are fixed. Each distance has the value 2.0, as the distance 13 of
    /// `k2_over_defined_point`.
    pub(crate) fn points(points: &[[f64; 2]], fixed: &[usize]) -> (System<TestApp>, Vec<Id<GNode>>) {
        let (mut s, g) = model(points, fixed);
        let main = s.main;
        assert!(s.evaluate_prepare(main, 1, &[]));
        (s, g)
    }

    /// The model of [`points`] before the preparation.
    fn model(points: &[[f64; 2]], fixed: &[usize]) -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut app = TestApp::default();
        app.shapes
            .extend(points.iter().zip(1..).map(|(&p, a)| (a, Shape::Point(p))));
        let dims: Vec<(usize, usize, usize)> = (1..points.len()).map(|i| (100 + i, i, i + 1)).collect();
        app.dimensions
            .extend(dims.iter().map(|&(a, ..)| (a, (DType::Distance, 2.0))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        s.globals.all_numerical = true;
        let g: Vec<Id<GNode>> = (1..=points.len())
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        for &(a, g1, g2) in &dims {
            s.add_d(AppPtr::from_addr(a), g[g1 - 1], g[g2 - 1])
                .expect("a dimension");
        }
        for &i in fixed {
            s.fix(g[i]);
        }
        (s, g)
    }

    /// The full solve of the two free points of `k2_over_defined_point`: `fix_translational_freedom` fixes the
    /// record 0, the point (11, 0). Thus the point (10, 0) moves to (9, 0), and the point (11, 0) stays. The record of
    /// the original gives this transform of the point 5 at its entry 69, with the same bits.
    #[test]
    fn the_free_points_solve_as_in_the_record() {
        let (mut s, _) = model(&[[10.0, 0.0], [11.0, 0.0]], &[]);
        s.app.take_log();
        s.re_evaluate(true, dcm_types::enums::SolvingMode::StandardSolve);
        let log = s.app.take_log();
        let start = log
            .iter()
            .position(|line| line.starts_with("transform"))
            .expect("a transform");
        // The entries 69 thru 74 of the record, with the scenario ids 5, 6, and 13 as the addresses 1, 2, and 101.
        assert_eq!(
            log[start..],
            [
                "transform(1, [[1.0, 0.0, -1.0], [-0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])",
                "g_status(0, 11, 1)",
                "new_underdefined_status(0, 16, 1)",
                "g_status(0, 11, 2)",
                "new_underdefined_status(0, 16, 2)",
                "d_status(0, 11, 101)",
            ]
        );
    }

    /// The subdiagram of a seed after `collect_members` and `estimate_size`.
    fn subdiagram(s: &System<TestApp>, seed: Id<GNode>) -> Subdiagram {
        let mut sub = Subdiagram::new(seed, false);
        sub.diagnostic = true;
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        sub
    }

    /// The two free points of `k2_over_defined_point`: (10, 0) and (11, 0) are at the same distance 0.5 from the
    /// centre (10.5, 0). The first of two equal distances stays the best, thus the record 0 stays and no loop moves a
    /// node.
    #[test]
    fn two_equal_distances_keep_the_order() {
        let (s, g) = points(&[[10.0, 0.0], [11.0, 0.0]], &[]);
        let mut sub = subdiagram(&s, g[0]);
        assert_eq!((sub.g.len(), sub.fixed.len()), (2, 0));
        assert_eq!(sub.size.map(|size| size.centre), Some(Vec2::new(10.5, 0.0)));
        let before = sub.clone();
        s.re_order_nodes(&mut sub);
        assert_eq!(sub, before);
        assert_eq!(s.re_order_start(), 1.0e-8 / (1.0e-8 / 1000.0));
    }

    /// Three free points on a line: the box is [0, 4], and the point (1, 0) is nearest to the centre (2, 0). It goes to
    /// the record 0. Only the node pointers change places: the index (+64) of each record stays.
    #[test]
    fn the_point_nearest_to_the_centre_goes_to_the_record_0() {
        let (s, g) = points(&[[0.0, 0.0], [4.0, 0.0], [1.0, 0.0]], &[]);
        // The seed is the first visit of the walk, thus it is the last record.
        let mut sub = subdiagram(&s, g[2]);
        assert_eq!((sub.g.len(), sub.fixed.len()), (3, 0));
        let k = sub
            .g
            .iter()
            .position(|r| r.node == g[2])
            .expect("the point 3 is a member");
        assert!(k > 0, "the walk puts the point 3 after the record 0");
        for (i, r) in sub.g.iter_mut().enumerate() {
            r.index = i32::try_from(i).expect("a small index") + 10;
        }
        let first = sub.g[0].node;
        s.re_order_nodes(&mut sub);
        assert_eq!((sub.g[0].node, sub.g[k].node), (g[2], first));
        let indices: Vec<i32> = sub.g.iter().map(|r| r.index).collect();
        assert_eq!(indices, [10, 11, 12]);
    }

    /// With one fixed neighbour, only the circle loop runs. Points are not in it, thus the order stays.
    #[test]
    fn one_fixed_neighbour_keeps_the_order_of_points() {
        let (s, g) = points(&[[0.0, 0.0], [4.0, 0.0], [1.0, 0.0]], &[0]);
        let mut sub = subdiagram(&s, g[1]);
        assert_eq!((sub.g.len(), sub.fixed.len()), (2, 1));
        let before = sub.clone();
        s.re_order_nodes(&mut sub);
        assert_eq!(sub, before);
    }

    /// With two or more fixed neighbours, no loop runs: the line 2 of the free angle lines is an angular member, but
    /// the order stays.
    #[test]
    fn two_fixed_neighbours_keep_the_order() {
        let (s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = subdiagram(&s, l2);
        assert_eq!(sub.fixed.len(), 2);
        let before = sub.clone();
        s.re_order_nodes(&mut sub);
        assert_eq!(sub, before);
    }

    /// With one fixed neighbour, the circle loop reads the two tangent circles, but an index of 2 or less moves no
    /// node.
    #[test]
    fn two_circles_with_one_fixed_neighbour_keep_the_order() {
        let (s, [_, c2, ..], _, _) = tangent_circles();
        let mut sub = subdiagram(&s, c2);
        sub.fixed.truncate(1);
        let before = sub.clone();
        s.re_order_nodes(&mut sub);
        assert_eq!(sub, before);
    }

    /// With no fixed neighbour, the concentric loop gives each circle the distance `||centre − c| − r|`. The circle
    /// with the smaller distance goes to the record 0.
    #[test]
    fn the_circle_nearest_to_the_centre_goes_to_the_record_0() {
        let (s, [_, c2, c3, _], _, _) = tangent_circles();
        let mut sub = subdiagram(&s, c2);
        sub.fixed.clear();
        let centre = sub.size.expect("a size").centre;
        let globals = s.bond_globals();
        let distance = |g| gm_distance_to_point_in(centre, &s.bond_geometry(g), &globals);
        let nearest = if distance(c3) < distance(c2) { c3 } else { c2 };
        s.re_order_nodes(&mut sub);
        assert_eq!(sub.g.len(), 2);
        assert_eq!(sub.g[0].node, nearest);
        assert_ne!(sub.g[1].node, nearest);
    }

    /// Four free circles in a chain of tangents, each also tangent to the fixed line. The circle loop gives the
    /// circle with the smallest radius to the record 2, if its record is after the record 2.
    #[test]
    fn the_smallest_circle_goes_to_the_record_2() {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (2, Shape::Circle([0.0, 3.0], 3.0)),
            (3, Shape::Circle([5.0, 2.0], 2.0)),
            (4, Shape::Circle([8.0, 1.0], 1.0)),
            (5, Shape::Circle([9.5, 0.5], 0.5)),
        ]);
        let pairs = [(2, 1), (3, 1), (4, 1), (5, 1), (2, 3), (3, 4), (4, 5)];
        app.dimensions
            .extend((0..pairs.len()).map(|k| (10 + k, (DType::Tangent, 0.0))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=5)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        for (k, &(g1, g2)) in pairs.iter().enumerate() {
            s.add_d(AppPtr::from_addr(10 + k), g[g1 - 1], g[g2 - 1])
                .expect("a dimension");
        }
        s.fix(g[0]);
        let main = s.main;
        assert!(s.evaluate_prepare(main, 1, &[]));
        // The seed is the first visit of the walk, thus it is the last record.
        let mut sub = subdiagram(&s, g[4]);
        assert_eq!((sub.g.len(), sub.fixed.len()), (4, 1));
        let k = sub
            .g
            .iter()
            .position(|r| r.node == g[4])
            .expect("the smallest circle is a member");
        assert_eq!(k, 3, "the walk puts the smallest circle in the last record");
        let before: Vec<Id<GNode>> = sub.g.iter().map(|r| r.node).collect();
        s.re_order_nodes(&mut sub);
        let mut expected = before;
        expected.swap(2, k);
        let after: Vec<Id<GNode>> = sub.g.iter().map(|r| r.node).collect();
        assert_eq!(after, expected);
    }

    #[test]
    #[should_panic(expected = "re_order_nodes (0xaa94b0) reads the centre (+288)")]
    fn a_subdiagram_with_no_size_stops() {
        let (s, g) = points(&[[10.0, 0.0], [11.0, 0.0]], &[]);
        let mut sub = Subdiagram::new(g[0], false);
        s.collect_members(&mut sub);
        s.re_order_nodes(&mut sub);
    }
}
