//! The help point and the help parameter of an equal distance: `DCM_equal_distance_help_point` (0x39ab20) and
//! `DCM_equal_distance_help_parameter` (0x39ab30) (task C.1ek).
//!
//! The C++ methods (0x3a5710 and 0x3a5900) write only the journal lines and call the manager. The partition functions
//! (0x632470 and 0x6324e0) ask the `DCM2_equal_dimension_d_node` of the d node. The port has the paths of a d node
//! that is not an equal distance, and of an equal distance whose first geometry is not a curve. The enquiries of the
//! equal dimension d node (`enquire_eqd_help_point`, 0x463480, and `enquire_eqd_help_parameter` for a curve,
//! 0x463970) stop by name.

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{DNode, FixedState, GNode};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};

impl<F: Application> System<F> {
    /// `DCM_equal_distance_help_point(ds, g1, g2, d, point)` (0x39ab20): the manager (0x692bc0) calls the partition
    /// function `DCM2_idimension_system::equal_distance_help_point` (0x632470) of the partition of g1. Return the
    /// point that the function writes, or `None`. O(1).
    ///
    /// Slot 228 of the d node (`equal_distance_d_node`) gives null for each class but `DCM2_equal_dimension_d_node`
    /// (the d node of `DCM_add_d4` with the type `EQUAL_DISTANCE`, 0x465250). A null result writes no point.
    ///
    /// # Panics
    ///
    /// For an equal distance: `DCM2_equal_dimension_d_node::enquire_eqd_help_point` (0x463480) refreshes the caches of
    /// the four geometries and reads the help points of the pairs (task B.4).
    #[must_use]
    pub fn equal_distance_help_point(&mut self, g1: Id<GNode>, g2: Id<GNode>, d: Id<DNode>) -> Option<(f64, f64)> {
        // Only enquire_eqd_help_point reads the two g nodes.
        let _ = (g1, g2);
        assert!(
            !self.equal_dimension_d_node(d),
            "DCM2_equal_dimension_d_node::enquire_eqd_help_point (0x463480) of DCM_equal_distance_help_point comes with \
             task B.4"
        );
        None
    }

    /// `DCM_equal_distance_help_parameter(ds, g1, g2, d, &value)` (0x39ab30): the manager (0x692c00) and the
    /// partition function `DCM2_idimension_system::equal_distance_help_parameter` (0x6324e0). Return the result and
    /// the value that the function writes. O(c) in the part children.
    ///
    /// 1. The manager takes the partitions of g1, g2, and d. If g1 and g2 are in different partitions, g1 becomes its
    ///    first part child in the partition of d if g1 is fixed (+140 is 0). Then g2 becomes its first part child in
    ///    that partition if g2 is fixed, unless g1 got a child and g2 is not fixed.
    /// 2. The partition function gives 0 for a d node of a type other than `EQUAL_DISTANCE` (+236).
    /// 3. `enquire_eqd_help_parameter` (0x463970) gives 0 for a g1 whose geometry has a class alias other than 3 (slot
    ///    3): a point, a line, or a circle.
    ///
    /// # Panics
    ///
    /// For a curve g1 (an ellipse, a parametric, or a spline) of an equal distance: the refresh and the help parameters
    /// of the equal dimension d node come with task B.4.
    #[must_use]
    pub fn equal_distance_help_parameter(&mut self, g1: Id<GNode>, g2: Id<GNode>, d: Id<DNode>) -> (i32, Option<f64>) {
        let (g1, _) = self.equal_distance_parameter_nodes(g1, g2, d);
        if self.d_nodes[d].kind != ConstraintKind::EQUAL_DISTANCE {
            return (0, None);
        }
        if self.geometry(g1).kind.class_alias() != GeometryKind::ELLIPSE {
            return (0, None);
        }
        panic!(
            "DCM2_equal_dimension_d_node::enquire_eqd_help_parameter (0x463970) of a curve comes with task B.4 (the \
             help parameters of an equal distance)"
        )
    }

    /// Step 1 of [`Self::equal_distance_help_parameter`]: the g nodes of the manager (0x692c00). O(c) in the part
    /// children.
    fn equal_distance_parameter_nodes(&self, g1: Id<GNode>, g2: Id<GNode>, d: Id<DNode>) -> (Id<GNode>, Id<GNode>) {
        let pd = self.partition_of_d(d);
        if self.partition_of(g1) == self.partition_of(g2) {
            return (g1, g2);
        }
        let in_pd = |g: Id<GNode>| {
            self.g_nodes[g]
                .part_children
                .iter()
                .copied()
                .find(|&child| self.partition_of(child) == pd)
        };
        let fixed = |g: Id<GNode>| self.g_nodes[g].fixed == FixedState::FIXED;
        let mut first = g1;
        if fixed(g1)
            && let Some(child) = in_pd(g1)
        {
            first = child;
            if !fixed(g2) {
                return (first, g2);
            }
        }
        if fixed(g2)
            && let Some(child) = in_pd(g2)
        {
            return (first, child);
        }
        (first, g2)
    }

    /// Slot 228 of a d node (`equal_distance_d_node`): `true` for a `DCM2_equal_dimension_d_node`, the d node of
    /// `EQUAL_DISTANCE` with its third and fourth geometry and its internal dimension data (+328). The base
    /// `DCM2_d_node::equal_distance_d_node` (0x287770) gives null. O(1).
    fn equal_dimension_d_node(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        node.kind == ConstraintKind::EQUAL_DISTANCE && node.internal.is_some()
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the points 1 to 4, a distance 10 between the points 1 and 2, and an equal distance 11 of the four
    /// points. Return the system, the g nodes, and the two d nodes.
    fn system() -> (System<TestApp>, Vec<Id<GNode>>, [Id<DNode>; 2]) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (a, x) in [(1, 0.0), (2, 1.0), (3, 2.0), (4, 4.0)] {
            s.app.shapes.insert(a, Shape::Point([x, 1.0]));
        }
        let g: Vec<_> = (1..=4).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        s.app.dimensions.insert(10, (DType::Distance, 1.0));
        s.app.dimensions.insert(11, (DType::EqualDistance, 0.0));
        let distance = s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a distance");
        let equal = s
            .add_d4(AppPtr::from_addr(11), g[0], g[1], g[2], g[3])
            .expect("an equal distance");
        (s, g, [distance, equal])
    }

    #[test]
    fn a_d_node_that_is_not_an_equal_distance_gives_no_help_point_and_no_help_parameter() {
        let (mut s, g, [distance, _]) = system();
        s.app.take_log();
        assert_eq!(s.equal_distance_help_point(g[0], g[1], distance), None);
        assert_eq!(s.equal_distance_help_parameter(g[0], g[1], distance), (0, None));
        assert!(s.app.take_log().is_empty(), "the two enquiries make no callback");
    }

    #[test]
    fn an_equal_distance_on_points_gives_no_help_parameter() {
        let (mut s, g, [_, equal]) = system();
        assert_eq!(s.equal_distance_help_parameter(g[0], g[1], equal), (0, None));
        assert_eq!(s.equal_distance_help_parameter(g[2], g[3], equal), (0, None));
    }

    #[test]
    #[should_panic(expected = "enquire_eqd_help_point (0x463480)")]
    fn the_help_point_of_an_equal_distance_stops() {
        let (mut s, g, [_, equal]) = system();
        let _ = s.equal_distance_help_point(g[0], g[1], equal);
    }
}
