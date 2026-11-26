//! `DCM2_idimension_system::order_dcm()` (0x635cc0) on the node model (notes section 103.1).
//!
//! The order runs in the apply-transforms state 0. In that state each geometry read gives the cached value with no
//! transform (`DCM2_point::value(true)` and the other reads apply a transform only for a state other than 0).

use d3u::geom::Vec2;

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{DNode, GNode};
use crate::model::arena::{Arena, Id};
use crate::model::geometry::GeometryValue;
use crate::model::kinds::GeometryKind;
use crate::model::view::ApplyState;
use crate::resolve::order::{OrderNodes, d_node_criterion, g_node_criterion, order_fn, sort_in_order_dcm};

/// The facts of the g nodes for the order criterion, in the apply-transforms state 0.
struct Facts<'a>(&'a Arena<GNode>);

impl Facts<'_> {
    /// Return the cached value of a node.
    ///
    /// # Panics
    ///
    /// If the node has no cache: the criterion reads a value only for a geometry with a position.
    fn cached(&self, n: Id<GNode>) -> GeometryValue {
        self.0[n]
            .geometry
            .cached
            .expect("the order reads a value only for a geometry with a cache")
    }
}

impl OrderNodes<Id<GNode>> for Facts<'_> {
    fn fixed_state(&self, n: &Id<GNode>) -> i32 {
        self.0[*n].fixed.0
    }
    fn geometry_kind(&self, n: &Id<GNode>) -> GeometryKind {
        self.0[*n].geometry.kind
    }
    fn type_bit(&self, n: &Id<GNode>) -> u32 {
        self.0[*n].geometry.type_bit
    }
    fn bond_count(&self, n: &Id<GNode>) -> i32 {
        self.0[*n].bond_counts.0[1]
    }
    fn second_bond_count(&self, n: &Id<GNode>) -> Option<i32> {
        // The list at +176 holds the radius bonds of the r nodes. `verify_hr_list` makes it at the first r node.
        let g = &self.0[*n];
        g.radius_bonds.map(|_| g.radius_bond_counts.0[1])
    }
    fn variable_value(&self, _: &Id<GNode>) -> Option<f64> {
        None
    }
    fn set_member_count(&self, _: &Id<GNode>) -> i32 {
        unreachable!("no set reaches the order of the slice: task B.5")
    }
    fn set_mean_position(&self, _: &Id<GNode>) -> Vec2 {
        unreachable!("no set reaches the order of the slice: task B.5")
    }
    fn line_direction(&self, n: &Id<GNode>) -> Vec2 {
        match self.cached(*n) {
            // `DCM2_line::line_direction(true, true)` (0x5b9fc0): the state 0 applies no rotation, then
            // `D3U_normalise` runs again on the cached direction.
            GeometryValue::Line { direction, .. } => direction.normalised(),
            other => unreachable!("line_direction of {other:?}"),
        }
    }
    fn line_point(&self, n: &Id<GNode>) -> Vec2 {
        match self.cached(*n) {
            GeometryValue::Line { point, .. } => point,
            other => unreachable!("line_point of {other:?}"),
        }
    }
    fn pattern_values(&self, _: &Id<GNode>) -> (f64, f64) {
        unreachable!("no pattern reaches the order of the slice: task B.4")
    }
    fn pattern_member_directions(&self, _: &Id<GNode>) -> (Vec2, Vec2) {
        unreachable!("no pattern reaches the order of the slice: task B.4")
    }
    fn position(&self, n: &Id<GNode>) -> Vec2 {
        match self.cached(*n) {
            GeometryValue::Point { position } => position,
            GeometryValue::Line { point, .. } => point,
            GeometryValue::Circle { centre, .. } => centre,
        }
    }
    fn relative_translation(&self, _: &Id<GNode>) -> Vec2 {
        unreachable!("no relative transform reaches the order of the slice: task B.4")
    }
    fn radius(&self, n: &Id<GNode>) -> f64 {
        match self.cached(*n) {
            GeometryValue::Circle { radius, .. } => radius,
            other => unreachable!("radius of {other:?}"),
        }
    }
    fn ellipse_radii(&self, _: &Id<GNode>) -> (f64, f64) {
        unreachable!("no ellipse reaches the order of the slice: task B.3")
    }
    fn ellipse_direction(&self, _: &Id<GNode>) -> Vec2 {
        unreachable!("no ellipse reaches the order of the slice: task B.3")
    }
}

impl<F: Application> System<F> {
    /// `DCM2_idimension_system::order_dcm()` (0x635cc0) for a partition: the unknown list, the dimension list, then
    /// the radius list, sorted by their criteria in the apply-transforms state 0. Manager globals byte +246 is 0,
    /// thus the criteria decide and the creation numbers break the ties. O(n log n) criteria.
    ///
    /// The criterion of two r nodes (`DCM2_r_node::dcm_order_criterion_calc`, 0x93de70) is the criterion of their
    /// geometry nodes (the list +24 of the radius bond at +120).
    ///
    /// # Panics
    ///
    /// If the unknown list holds a set node (task B.5).
    pub fn order_dcm(&mut self, p: Id<super::Partition>) {
        let saved = self.globals.apply_state;
        self.globals.apply_state = ApplyState(0);
        let (r, cn_only) = (self.globals.resolutions, false);
        let unknown = self.partitions[p].unknown;
        sort_in_order_dcm(
            &mut self.g_nodes,
            &mut self.g_lists,
            unknown,
            |_, _| {},
            |nodes, a, b| {
                assert!(
                    nodes[a].geometry.type_bit & 0x0400_0380 == 0,
                    "the average value of a set comes with task B.5"
                );
                let crit = || g_node_criterion(&Facts(nodes), &a, &b, r.linear, r.angular);
                order_fn(
                    cn_only,
                    crit,
                    nodes[a].geometry.creation_number,
                    nodes[b].geometry.creation_number,
                )
            },
        );
        let dimensions = self.partitions[p].dimensions;
        let (g_nodes, bonds) = (&self.g_nodes, &self.bonds);
        let ends = |d: &DNode| (bonds[d.bonds[0]].g_node, bonds[d.bonds[1]].g_node);
        sort_in_order_dcm(
            &mut self.d_nodes,
            &mut self.d_lists,
            dimensions,
            |_, _| {},
            |nodes, a, b| {
                let (da, db) = (&nodes[a], &nodes[b]);
                let crit = || {
                    let ((a1, a2), (b1, b2)) = (ends(da), ends(db));
                    d_node_criterion((da.kind.0, db.kind.0), (&a1, &b1), (&a2, &b2), |x, y| {
                        g_node_criterion(&Facts(g_nodes), x, y, r.linear, r.angular)
                    })
                };
                order_fn(cn_only, crit, da.creation_number, db.creation_number)
            },
        );
        if let Some(radii) = self.partitions[p].radii {
            let g_nodes = &self.g_nodes;
            sort_in_order_dcm(
                &mut self.r_nodes,
                &mut self.r_lists,
                radii,
                |_, _| {},
                |nodes, a, b| {
                    let (ra, rb) = (&nodes[a], &nodes[b]);
                    let crit = || g_node_criterion(&Facts(g_nodes), &ra.g_node, &rb.g_node, r.linear, r.angular);
                    order_fn(cn_only, crit, ra.creation_number, rb.creation_number)
                },
            );
        }
        self.globals.apply_state = saved;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::list::nodes_of;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;

    #[test]
    fn order_dcm_puts_the_larger_x_first_and_keeps_the_state() {
        let mut app = TestApp::default();
        for (a, x) in [(1, 2.0), (2, 0.0), (3, 1.0)] {
            app.shapes.insert(a, Shape::Point([x, 0.0]));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        for a in 1..=3 {
            s.add_g(AppPtr::from_addr(a)).expect("a point");
        }
        s.globals.apply_state = ApplyState(1);
        let main = s.main;
        s.order_dcm(main);
        let unknown = s.partitions[main].unknown;
        let xs: Vec<f64> = nodes_of(&s.g_nodes, &s.g_lists, unknown)
            .into_iter()
            .map(|g| match s.g_nodes[g].geometry.cached {
                Some(GeometryValue::Point { position }) => position.x,
                _ => f64::NAN,
            })
            .collect();
        assert_eq!(xs, [2.0, 1.0, 0.0]);
        assert_eq!(s.globals.apply_state, ApplyState(1));
    }

    /// A system with the circles 1, 2, and 3 and the radius dimensions 11 to 14.
    fn circles(centres: [f64; 3]) -> System<TestApp> {
        let mut app = TestApp::default();
        for (a, x) in (1..=3).zip(centres) {
            app.shapes.insert(a, Shape::Circle([x, 0.0], 1.0));
        }
        for a in 11..=14 {
            app.dimensions.insert(a, (dcm_types::enums::DType::Radius, 1.0));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        for a in 1..=3 {
            s.add_g(AppPtr::from_addr(a)).expect("a circle");
        }
        s
    }

    /// Return the application pointers of the geometry nodes of a list, from the head.
    fn pointers(s: &System<TestApp>, nodes: &[Id<GNode>]) -> Vec<usize> {
        nodes.iter().map(|&g| s.g_nodes[g].geometry.app.addr()).collect()
    }

    #[test]
    fn a_circle_with_fewer_radius_bonds_comes_first() {
        let mut s = circles([0.0; 3]);
        let main = s.main;
        let unknown = s.partitions[main].unknown;
        let ids = nodes_of(&s.g_nodes, &s.g_lists, unknown);
        assert_eq!(pointers(&s, &ids), [3, 2, 1]);
        let (c3, c2) = (ids[0], ids[1]);
        s.add_r(AppPtr::from_addr(11), c3).expect("a radius");
        s.add_r(AppPtr::from_addr(12), c3).expect("a radius");
        s.add_r(AppPtr::from_addr(13), c2).expect("a radius");
        s.order_dcm(main);
        assert_eq!(pointers(&s, &nodes_of(&s.g_nodes, &s.g_lists, unknown)), [1, 2, 3]);
    }

    #[test]
    fn the_radius_list_follows_the_order_of_its_circles() {
        let mut s = circles([5.0, 0.0, 9.0]);
        let main = s.main;
        let ids = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[main].unknown);
        let (c2, c1) = (ids[1], ids[2]);
        let r1 = s.add_r(AppPtr::from_addr(11), c1).expect("a radius");
        let r2 = s.add_r(AppPtr::from_addr(12), c2).expect("a radius");
        let radii = s.partitions[main].radii.expect("a radius list");
        assert_eq!(nodes_of(&s.r_nodes, &s.r_lists, radii), [r2, r1]);
        // The circle 1 at x = 5 has the larger x, thus its r node goes to the head, as the larger point does.
        s.order_dcm(main);
        assert_eq!(nodes_of(&s.r_nodes, &s.r_lists, radii), [r1, r2]);
    }
}
