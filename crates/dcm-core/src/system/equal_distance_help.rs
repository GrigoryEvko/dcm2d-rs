//! The help point and the help parameter of an equal distance: `DCM_equal_distance_help_point` (0x39ab20) and
//! `DCM_equal_distance_help_parameter` (0x39ab30) (task C.1ek).
//!
//! The C++ methods (0x3a5710 and 0x3a5900) write only the journal lines and call the manager. The partition functions
//! (0x632470 and 0x6324e0) ask the `DCM2_equal_dimension_d_node` of the d node: `enquire_eqd_help_point` (0x463480)
//! and `enquire_eqd_help_parameter` (0x463970).

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::System;
use super::equal_distance::EqualLink;
use super::nodes::{DNode, FixedState, GNode};
use crate::measure::dimension_points::gm_near_point_with_globals;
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
    /// The partition function gives the refresh flag `apply state == 0` (the g2 globals of the partition, global data
    /// +256, its dword +0) to `enquire_eqd_help_point`.
    ///
    /// # Panics
    ///
    /// For the panics of `enquire_eqd_help_point`: a help parameter at an end (task T.4), help objects of two kinds
    /// in the refresh of the internal help points (task B.4), and the near point.
    #[must_use]
    pub fn equal_distance_help_point(&mut self, g1: Id<GNode>, g2: Id<GNode>, d: Id<DNode>) -> Option<(f64, f64)> {
        if !self.equal_dimension_d_node(d) {
            return None;
        }
        let p = self.partition_of(g1);
        self.use_g2(p);
        let refresh = self.globals.apply_state.0 == 0;
        let v = self.enquire_eqd_help_point(d, g1, g2, refresh);
        Some((v.x, v.y))
    }

    /// `DCM2_equal_dimension_d_node::enquire_eqd_help_point(a1, a2, point, refresh)` (0x463480) of the EQUAL_DISTANCE
    /// d node `d` with the ends g1 and g2 (the bonds) and g3 and g4 (+312, +320). O(1) plus the geometry reads and the
    /// near point.
    ///
    /// 1. `DCM2_switch_to` on the g2 globals of the geometry of g1 gives 0 in the port (as in
    ///    [`Self::enquire_help_point`]), thus with `refresh`: slot 45 (`update_cache(true, true, true, 0)`) of the base
    ///    of the original (slot 62) of g1, g2, g3, and g4, in this order.
    /// 2. With the two internal d nodes (+344 and +352, after slot 89), `refresh_help_points_from_internal_bonds`
    ///    ([`Self::refresh_eqd_help_points`]).
    /// 3. With O the original (slot 62) of each end: if {a1, a2} is {O(g1), O(g2)}, in the two orders, the data of
    ///    the d node (slot 40) gives `dimension_vector(geometry of a1)` ([`Self::data_dimension_vector`]). Else if
    ///    {a1, a2} is {O(g3), O(g4)}, the internal data (+328) gives it. Else the point is (0, 0).
    /// 4. With no vector: `DCM2_gm_near_point(&q, a2, a1, &failed)` (0x5ccef0) gives the point on a1, or (0, 0) for a
    ///    failure.
    ///
    /// # Panics
    ///
    /// For a help parameter at an end (the vector of a curve, task T.4), for a help vector at one end of a refresh and
    /// a help parameter at the other (task B.4), and for the panics of the near point.
    pub(crate) fn enquire_eqd_help_point(&mut self, d: Id<DNode>, a1: Id<GNode>, a2: Id<GNode>, refresh: bool) -> Vec2 {
        let [h1, h2] = self.d_nodes[d].bonds;
        let (e1, e2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let [Some(g3), Some(g4)] = self.d_nodes[d].extra else {
            panic!("an EQUAL_DISTANCE d node has g3 and g4 at +312 and +320");
        };
        self.use_g2(self.partition_of(e1));
        if refresh {
            for g in [e1, e2, g3, g4] {
                let base = self.split_original(g);
                self.update_g_cache(base, true, 0);
            }
        }
        self.refresh_eqd_help_points(d);
        let [o1, o2, o3, o4] = [e1, e2, g3, g4].map(|g| self.split_original(g));
        let pair = |x: Id<GNode>, y: Id<GNode>| (a1 == x && a2 == y) || (a2 == x && a1 == y);
        let vector = if pair(o1, o2) {
            self.data_dimension_vector(&self.d_nodes[d].data, a1, [e1, e2])
        } else if pair(o3, o4) {
            let data = (self.d_nodes[d].internal.as_deref()).expect("an EQUAL_DISTANCE d node has its internal data");
            self.data_dimension_vector(data, a1, [g3, g4])
        } else {
            return Vec2::ZERO;
        };
        if let Some(v) = vector {
            return v;
        }
        let globals = self.bond_globals();
        let (on_a1, _, failed) = gm_near_point_with_globals(
            &self.bond_geometry(a2),
            &self.bond_geometry(a1),
            globals.linear,
            &globals,
        );
        if failed { Vec2::ZERO } else { on_a1 }
    }

    /// `DCM2_equal_dimension_d_node::refresh_help_points_from_internal_bonds()` (0x463230, 0x461c50) of the
    /// EQUAL_DISTANCE d node `d`: with its two internal d nodes I1 (+344, of g1 and g2) and I2 (+352, of g3 and g4),
    /// `refresh_external_help_points` (0x461a30, [`Self::refresh_external_help_point`]) of I1 for the data of `d` at g1
    /// (the end +32) and g2 (the end +40), then of I2 for the internal data (+328) at g3 and g4. O(1).
    fn refresh_eqd_help_points(&mut self, d: Id<DNode>) {
        let Some(EqualLink::Owner { internal: [i1, i2], .. }) = self.d_nodes[d].equal else {
            return;
        };
        let [h1, h2] = self.d_nodes[d].bonds;
        let (e1, e2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let [Some(g3), Some(g4)] = self.d_nodes[d].extra else {
            return;
        };
        for (internal, main, g, end) in [
            (i1, true, e1, 0),
            (i1, true, e2, 1),
            (i2, false, g3, 0),
            (i2, false, g4, 1),
        ] {
            self.refresh_external_help_point(d, internal, main, g, end);
        }
    }

    /// `refresh_external_help_points(I, data, g, first)` (0x461a30, static): the end E of the internal d node `I` is
    /// the end of its first bond if the original (slot 62) of the g node of that bond is the original of `g`, else
    /// the end of its second bond (`DCM2_h_node::dim_end`, 0x61dc70). If the end `end` of the data (the data of `d`
    /// with `main`, else its internal data +328) and E both have a help object, slot 28 (`set_value(help point)`) of
    /// the help object of the data gets the help object of E: a help vector gets `vector(true)` of E (0x61ab80), and
    /// a help parameter gets `parameter(true)` of E (0x61aac0), in the slot of the apply state. O(1).
    ///
    /// # Panics
    ///
    /// For a help vector and a help parameter at the two ends of the copy (task B.4).
    fn refresh_external_help_point(&mut self, d: Id<DNode>, internal: Id<DNode>, main: bool, g: Id<GNode>, end: usize) {
        let [b1, _] = self.d_nodes[internal].bonds;
        let source = usize::from(self.split_original(self.bonds[b1].g_node) != self.split_original(g));
        let state = self.globals.apply_state;
        let from = &self.d_nodes[internal].data;
        if !from.help_points[source] {
            return;
        }
        let (vector, parameter) = (
            from.vectors[source].as_ref().map(|v| v.vector(state, true)),
            from.parameters[source].as_ref().map(|q| q.help.parameter(state, true)),
        );
        let node = &mut self.d_nodes[d];
        let Some(to) = (if main {
            Some(&mut node.data)
        } else {
            node.internal.as_deref_mut()
        }) else {
            return;
        };
        if !to.help_points[end] {
            return;
        }
        match (to.vectors[end].as_mut(), to.parameters[end].as_mut(), vector, parameter) {
            (Some(v), _, Some(x), _) => v.set_value(state, x),
            (_, Some(q), _, Some(t)) => q.help.set_value(state, t),
            _ => panic!(
                "slot 28 (set_value) of a help object with a help point of a different kind in \
                 refresh_external_help_points (0x461a30) comes with task B.4"
            ),
        }
    }

    /// `DCM_equal_distance_help_parameter(ds, g1, g2, d, &value)` (0x39ab30): the manager (0x692c00) and the
    /// partition function `DCM2_idimension_system::equal_distance_help_parameter` (0x6324e0). Return the result and
    /// the value that the function writes. O(c) in the part children.
    ///
    /// 1. The manager takes the partitions of g1, g2, and d. If g1 and g2 are in different partitions, g1 becomes its
    ///    first part child in the partition of d if g1 is fixed (+140 is 0). Then g2 becomes its first part child in
    ///    that partition if g2 is fixed, unless g1 got a child and g2 is not fixed.
    /// 2. The partition function gives 0 for a d node of a type other than `EQUAL_DISTANCE` (+236).
    /// 3. `enquire_eqd_help_parameter(a1, a2, &value, refresh)` (0x463970) gives 0 for an a1 whose geometry has a class
    ///    alias other than 3 (slot 3): a point, a line, or a circle. `refresh` is `apply state == 0` of the partition
    ///    of d.
    /// 4. With `refresh`: slot 45 (`update_cache(true, true, true, 0)`) of the base of the original (slot 62) of g1,
    ///    g2, g3, and g4 of the d node. Then the refresh of the internal help points
    ///    (`refresh_help_points_from_internal_bonds`, 0x463230).
    /// 5. If {a1, a2} is the pair of the originals of g1 and g2, in the two orders, the help object of the data of
    ///    the d node at the end +32 if the g node of the first bond is a1 (no original), else +40. If it is the pair of
    ///    the originals of g3 and g4, the help object of the internal data (+328) at the end +32 if g3 is a1, else
    ///    +40. Else the result is 0.
    /// 6. With no help object, or a help object that is not a help parameter (slot 10, `am_i_a_parameter`), the
    ///    result is 0. Else the value is `parameter(true)` (slot 4) of the help parameter, and the result is 1.
    #[must_use]
    pub fn equal_distance_help_parameter(&mut self, g1: Id<GNode>, g2: Id<GNode>, d: Id<DNode>) -> (i32, Option<f64>) {
        let (a1, a2) = self.equal_distance_parameter_nodes(g1, g2, d);
        if self.d_nodes[d].kind != ConstraintKind::EQUAL_DISTANCE || !self.equal_dimension_d_node(d) {
            return (0, None);
        }
        if self.geometry(a1).kind.class_alias() != GeometryKind::ELLIPSE {
            return (0, None);
        }
        self.use_g2(self.partition_of_d(d));
        let state = self.globals.apply_state;
        let [h1, h2] = self.d_nodes[d].bonds;
        let (e1, e2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let [Some(g3), Some(g4)] = self.d_nodes[d].extra else {
            panic!("an EQUAL_DISTANCE d node has g3 and g4 at +312 and +320");
        };
        if state.0 == 0 {
            for g in [e1, e2, g3, g4] {
                let base = self.split_original(g);
                self.update_g_cache(base, true, 0);
            }
        }
        self.refresh_eqd_help_points(d);
        let [o1, o2, o3, o4] = [e1, e2, g3, g4].map(|g| self.split_original(g));
        let pair = |x: Id<GNode>, y: Id<GNode>| (a1 == x && a2 == y) || (a2 == x && a1 == y);
        let node = &self.d_nodes[d];
        let (data, end) = if pair(o1, o2) {
            (&node.data, usize::from(e1 != a1))
        } else if pair(o3, o4) {
            let data = node
                .internal
                .as_deref()
                .expect("an EQUAL_DISTANCE d node has its internal data");
            (data, usize::from(g3 != a1))
        } else {
            return (0, None);
        };
        match data.parameters[end].as_ref() {
            Some(q) if data.help_points[end] => (1, Some(q.help.parameter(state, true))),
            _ => (0, None),
        }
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
    fn the_help_point_of_an_equal_distance_of_points_is_the_near_point_on_the_first_geometry() {
        let (mut s, g, [_, equal]) = system();
        assert_eq!(s.equal_distance_help_point(g[0], g[1], equal), Some((0.0, 1.0)));
        assert_eq!(s.equal_distance_help_point(g[3], g[2], equal), Some((4.0, 1.0)));
        // A pair that is not a pair of the d node gives (0, 0).
        assert_eq!(s.equal_distance_help_point(g[0], g[2], equal), Some((0.0, 0.0)));
    }
}
