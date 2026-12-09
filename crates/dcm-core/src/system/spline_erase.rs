//! The erase of a spline and of a g node that a spline links, task B.3: `DCM2_spline_g_node_data::on_erase_g_node`
//! (slot 67 of the node data, 0x98ceb0), `DCM2_spline_g_node_data::on_erase` (slot 42 of the node data, 0x98cd00),
//! and `DCM2_spline_g_node_data::clear_arrays` (0x98cbd0).
//!
//! `DCM2_g_node::erase` (0x5fb5b0) calls slot 67 of the node data first. For a spline, `on_erase_g_node` removes the
//! links between the spline and its control points and condition points, and deletes the objects of the node data
//! (refer to `spline_on_erase_g_node`). Thus the origins step of `DCM2_g_node::erase` finds no link.
//!
//! The erase of a control point or of a condition point while its spline lives takes a different path. The origins
//! step calls `DCM2_g_node::on_erase(point)` (slot 44, 0x277140) of the spline, and that calls slot 42 of the node data
//! (0x98cd00). By reading, the base `DCM2_g_node_data::on_erase` (0x5de450) removes the point from the list of the
//! spline. Then, for a control point (the mask bit `CP_G_NODES`) or the g node of a condition, `clear_arrays(point)`
//! and slot 21 of the spline: the spline goes in the erase of the point. That path stops by name.
//!
//! `gdb` measured the 35 erases of `x2_comsol_spline`: seven `INTERP` splines with four `G_COI` conditions each, and
//! after each spline its four condition points.
//!
//! - The spline: `isolated` (0x603c50) gives 0, and the reset of `erase_node` (0x642642) erases the internal d nodes
//!   of the spline (`clean_up_nodes`, 0x640931; 10 d nodes in step 68). Then `DCM2_g_node::erase`, and
//!   `on_erase_g_node` from its first call (the return address 0x5fb5c4). `clear_arrays(null)` reads 4 control points
//!   (+328) with no g node and 4 conditions (+344): 8 calls of `remove_application_g_node` (slot 155), for each
//!   condition in the list sequence the spline loses the point, then the point loses the spline. Then the four
//!   `DCM2_ic_node::erase` (0x626db0) from the head, each with null at +112 and +120. In step 68 the spline sends only
//!   `erased_node(0, spline)`. The splines of the later erases still have the bonds of their application d nodes
//!   (for example the COINCIDENT 31) when `DCM2_g_node::erase` runs.
//! - The point: `on_erase` (0x98cd00) has no call, because the spline went first. A point with no bond is isolated.

use dcm_frustum::app::Application;

use super::System;
use super::erase::remove_first;
use super::nodes::GNode;
use crate::model::arena::Id;

impl<F: Application> System<F> {
    /// `DCM2_spline_g_node_data::on_erase_g_node()` (slot 67 of the node data, 0x98ceb0) of the g node `g`: nothing
    /// for a g node that is not a spline. O(n + c) in the control points and the conditions.
    ///
    /// 1. `clear_arrays(null)` ([`Self::clear_spline_arrays`]).
    /// 2. The list of the shape changer (+392): slot 21 of each node, then the delete. The port has no shape changer
    ///    (refer to `spline_update_int`), thus the node data +392 is null.
    /// 3. The deletes of the fast spline solver (+384), of the spline solver (+376), and of the arrays +360 (the
    ///    condition order) and +352.
    /// 4. `DCM2_ic_node::erase` (0x626db0) of each condition from the head of the list +344, then the delete of the
    ///    list. Each condition clears the field +536 of its two v nodes (+112, +120), which the port does not have
    ///    (the add stops for a condition with a v node), and leaves the list.
    ///
    /// The other parts of the node data go with the geometry at the end of [`Self::erase_g_node`].
    pub(crate) fn spline_on_erase_g_node(&mut self, g: Id<GNode>) {
        if self.geometry(g).spline.is_none() {
            return;
        }
        self.clear_spline_arrays(g, None);
        let spline = self.spline_mut(g);
        spline.fast_solver = None;
        spline.condition_order.clear();
        spline.conditions.clear();
    }

    /// `DCM2_spline_g_node_data::clear_arrays(a1)` (0x98cbd0) of the spline `g`. O(n + c) in the control points and the
    /// conditions, times the lengths of the application g lists.
    ///
    /// For each control point info (+320, the count +328), the g node of `control_point(i)` (0x987ec0, refer to
    /// [`Self::control_point`]), and then for each condition of the list +344 from the head, its g node (+104): if the
    /// g node is not null, the spline loses it (slot 155, `remove_application_g_node`), and then the g node loses the
    /// spline, unless the g node is `a1`.
    pub(crate) fn clear_spline_arrays(&mut self, g: Id<GNode>, a1: Option<Id<GNode>>) {
        let n = self.spline(g).control_nodes.len();
        let mut linked: Vec<Id<GNode>> = (0..n).filter_map(|i| self.control_point(g, i)).collect();
        linked.extend(self.spline(g).conditions.iter().filter_map(|c| c.g_node));
        for point in linked {
            remove_first(&mut self.g_nodes[g].app_g_nodes, &point);
            if Some(point) != a1 {
                remove_first(&mut self.g_nodes[point].app_g_nodes, &g);
            }
        }
    }

    /// The test of `DCM2_spline_g_node_data::on_erase(g)` (0x98cd00) of the node `a`, after the base part (0x5de450,
    /// which removes `g` from the application g list of `a`): `true` if `a` is a spline and `g` is one of its control
    /// points or condition points. Then the original calls `clear_arrays(g)` ([`Self::clear_spline_arrays`]) and slot
    /// 21 of the spline (`erase`). O(n + c) in the control points and the conditions.
    ///
    /// The control points count only with control point infos (+328) and the mask bit `CP_G_NODES` (the bit 1 of the
    /// node data byte +33): `control_point(i)` (0x987ec0, [`Self::control_point`]) of each info. Then the g node of
    /// each condition of the list +344 (`DCM2_ic_node::gnode`), from the head.
    ///
    /// # Panics
    ///
    /// As [`Self::control_point`].
    pub(crate) fn spline_links_point(&self, a: Id<GNode>, g: Id<GNode>) -> bool {
        if self.geometry(a).spline.is_none() {
            return false;
        }
        let spline = self.spline(a);
        let n = spline.control_nodes.len();
        let control = n > 0
            && spline.mask & super::spline::bits::CP_G_NODES != 0
            && (0..n).any(|i| self.control_point(a, i) == Some(g));
        control || self.spline(a).conditions.iter().any(|c| c.g_node == Some(g))
    }

    /// The origins step of `DCM2_g_node::erase` (0x5fb5b0) for a g node `g` that a conic links: stop by name. O(k) in
    /// the application g list of `g`.
    ///
    /// # Panics
    ///
    /// If a conic in the application g list of `g` has `g` as a control point: `DCM2_conic_g_node_data::on_erase`
    /// (0x30ebb0) of the conic erases the conic (task C.1et).
    pub(crate) fn stop_at_conic_on_erase(&self, g: Id<GNode>) {
        let conic = self.g_nodes[g]
            .app_g_nodes
            .iter()
            .any(|&a| self.geometry(a).conic.is_some() && self.conic_has_control_point(a, g));
        assert!(
            !conic,
            "DCM2_conic_g_node_data::on_erase (0x30ebb0) of the conic of an erased control point (clear_arrays, then \
             slot 21 of the conic) comes with task C.1et"
        );
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::*;
    use crate::system::spline_interp::{G_COI, InterpCondition};
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the points 1 thru 3 and a spline 9 with no control point. The test writes the links of the
    /// conditions.
    fn spline_and_points() -> (System<TestApp>, Id<GNode>, Vec<Id<GNode>>) {
        let mut app = TestApp::default();
        for (i, p) in [[0.0, 0.0], [1.0, 2.0], [3.0, 2.0]].into_iter().enumerate() {
            app.shapes.insert(i + 1, Shape::Point(p));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let points: Vec<_> = (1..=3)
            .map(|i| s.add_g(AppPtr::from_addr(i)).expect("a point"))
            .collect();
        let knots = [0.0, 0.0, 1.0, 1.0];
        let vectors = [[0.0, 0.0], [1.0, 1.0]];
        let data = crate::system::spline::SplineInput {
            mask: 0x5c7,
            given: crate::system::spline::bits::KNOT_VECTOR | crate::system::spline::bits::CP_VECTORS,
            rigidity: 3,
            degree: 1,
            cp_n: 2,
            knots: &knots,
            cp_vectors: &vectors,
            ..Default::default()
        };
        let g = s.add_spline_g(AppPtr::from_addr(9), &data).node.expect("a spline");
        s.app.take_log();
        (s, g, points)
    }

    #[test]
    fn clear_arrays_removes_the_links_of_the_conditions_in_the_list_sequence() {
        let (mut s, g, p) = spline_and_points();
        let conditions: Vec<InterpCondition> = p[..2]
            .iter()
            .enumerate()
            .map(|(i, &point)| InterpCondition {
                g_node: Some(point),
                ..InterpCondition::new(i as i32, G_COI)
            })
            .collect();
        s.spline_mut(g).conditions = conditions;
        for &point in &p[..2] {
            s.add_application_g_node(point, g);
            s.add_application_g_node(g, point);
        }
        s.add_application_g_node(g, p[2]);
        s.clear_spline_arrays(g, Some(p[1]));
        // The spline keeps only the link that no condition gives. The point `a1` keeps its link to the spline.
        assert_eq!(s.g_nodes[g].app_g_nodes, [p[2]]);
        assert!(s.g_nodes[p[0]].app_g_nodes.is_empty());
        assert_eq!(s.g_nodes[p[1]].app_g_nodes, [g]);
    }

    #[test]
    fn on_erase_g_node_deletes_the_conditions_and_the_links() {
        let (mut s, g, p) = spline_and_points();
        s.spline_mut(g).conditions = vec![InterpCondition {
            g_node: Some(p[0]),
            ..InterpCondition::new(0, G_COI)
        }];
        s.spline_mut(g).condition_order = vec![0];
        s.add_application_g_node(p[0], g);
        s.add_application_g_node(g, p[0]);
        s.spline_on_erase_g_node(g);
        let spline = s.spline(g);
        assert!(spline.conditions.is_empty() && spline.condition_order.is_empty() && spline.fast_solver.is_none());
        assert!(s.g_nodes[g].app_g_nodes.is_empty() && s.g_nodes[p[0]].app_g_nodes.is_empty());
        // A point is not a spline: nothing occurs.
        s.spline_on_erase_g_node(p[1]);
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn a_point_with_a_link_to_a_spline_is_not_isolated() {
        let (mut s, g, p) = spline_and_points();
        assert!(s.isolated(p[0]));
        s.add_application_g_node(p[0], g);
        assert!(!s.isolated(p[0]));
    }

    /// A point that a spline links, but that is not one of its control points or condition points: `on_erase`
    /// (0x98cd00) only removes the link, and the spline stays.
    #[test]
    fn the_erase_of_a_linked_point_that_is_not_a_control_point_keeps_the_spline() {
        let (mut s, g, p) = spline_and_points();
        s.add_application_g_node(p[0], g);
        s.add_application_g_node(g, p[0]);
        assert!(!s.spline_links_point(g, p[0]));
        s.erase_g(p[0]);
        assert!(s.g_nodes.contains(g));
        assert!(s.g_nodes[g].app_g_nodes.is_empty());
    }
}
