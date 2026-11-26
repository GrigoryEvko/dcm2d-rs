//! SYMMETRIC (9): the d node `DCM2_symmetric_d_node` of two geometries and an axis (task B.4).
//!
//! The d node has the usual two bonds on g1 and g2. The axis g3 is at +312, with a `DCM2_hx_node` at +304, not a
//! bond. The add on three geometries (0x642db0) measures the root of a new SYMMETRIC d node with
//! `set_symmetric_root_number` (0x401a30).

use dcm_frustum::app::Application;

use super::System;
use super::nodes::DNode;
use super::statuses::worse_d_node_status;
use crate::construct::bond::BondData;
use crate::construct::dispatch::GeometrySolver;
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::view::{ViewModelMode, view_state};

/// The bond type of a symmetry with its axis as the third end (+92 of the bond data).
const SYMMETRY_BOND: ConstraintKind = ConstraintKind(40);

impl<F: Application> System<F> {
    /// `DCM2_symmetric_d_node::activate(a1)` (slot 52, 0x4003a0). O(1).
    ///
    /// The function does not call the base `activate` (0x414b30). It counts the dimension in the global data of the
    /// partition (`count_dimension`), and then calls slot 89 (`prepare_for_resolve(a1, 0, 0)`, 0x413700) if the
    /// symmetry star (+320) is null. The port calls it as `activate(true)`: refer to
    /// [`Self::prepare_symmetric_for_resolve`].
    pub(crate) fn activate_symmetric(&mut self, d: Id<DNode>) {
        let p = self.partition_of_d(d);
        let kind = self.d_nodes[d].kind.0;
        self.partitions[p].global_data.count_dimension(kind);
        if self.d_nodes[d].star.is_none() {
            self.prepare_symmetric_for_resolve(d, true);
        }
    }

    /// `DCM2_symmetric_d_node::set_root_number(ref)` (slot 60, 0x401a30). O(1).
    ///
    /// 1. `DCM2_temp_view_model_mode(g2, globals, 0, ref == 0)` (0xb848b0): with the reference 0, the mode 0 sets
    ///    the state 11, because the manager globals byte +28 is 0. With another reference, the constructor changes
    ///    nothing. The destructor sets the old state again.
    /// 2. The bond data `DCM2_bond_data(G1, G2, dd, true, 0.0, null)` (0x2bbcb0): the geometry of the first bond
    ///    moves, and the geometry of the second bond is the partner. Then the type (+92) becomes 40, and the third end
    ///    (+48) becomes the axis (slot 287, `symmetry_axis`, gives +312).
    /// 3. `DCM2_geometry_solver(bond, null)` and `root()` (0x58def0): `root_from_one` goes to
    ///    `root_from_one_three_ended` (0x58bf00). The result is not used. A root function that calls `set_root` writes
    ///    the roots of the dimension data: lines and curves do, points and circles do not.
    ///
    /// # Panics
    ///
    /// If the d node has no axis, and for the root functions of other tasks (an ellipse: task B.3).
    pub(crate) fn set_symmetric_root_number(&mut self, d: Id<DNode>, reference: i32) {
        let axis = self.d_nodes[d].extra[0].expect("a SYMMETRIC d node has its axis at +312");
        let old = self.globals.apply_state;
        if reference == 0 {
            self.globals.apply_state = view_state(ViewModelMode(0), old, false, 0);
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let mut b = BondData::new(
            Some(self.bond_geometry(g1)),
            Some(self.bond_geometry(g2)),
            Some(self.d_nodes[d].data),
            true,
            0.0,
            None,
            self.bond_globals(),
        );
        b.kind = SYMMETRY_BOND;
        b.third = Some(self.bond_geometry(axis));
        let mut solver = GeometrySolver::new(vec![b]);
        let _ = solver.root();
        if let Some(data) = solver.bonds[0].dimension {
            self.d_nodes[d].data = data;
        }
        self.globals.apply_state = old;
    }

    /// `DCM2_symmetric_d_node::compute_output_status(s)` (slot 42, 0x401890). The result is the new public status
    /// (+216). O(1).
    ///
    /// 1. The base `DCM2_v_node::compute_output_status` (0xb85600): `DCM2_worse_d_node_status(+216, s)`.
    /// 2. With a star (+320, slot 288): the worse of the result and `DCM2_star_node::d_status` of the star
    ///    ([`star_d_status`] of its internal status).
    /// 3. The v nodes at +328 and +336 (the internal equal radius d nodes of two circles) add their `dcm_status`. The
    ///    port has no such d nodes: two points or two lines have none.
    #[must_use]
    pub fn symmetric_compute_output_status(&self, d: Id<DNode>, s: i32) -> i32 {
        let mut status = worse_d_node_status(self.d_nodes[d].status, s);
        if let Some(star) = self.d_nodes[d].star {
            status = worse_d_node_status(star_d_status(self.s_status(star)), status);
        }
        status
    }

    /// `DCM2_symmetric_d_node::satisfied(1, 0, 0)` (slot 107, 0x401960). O(1).
    ///
    /// With g1 and g2 the nodes of the two bonds and A the axis (+312): a geometry of the type 4 at g1 gives `true`.
    /// Else `DCM2_geometries_component_symmetric(g1, g2, A, +352, L, MG +96)` (0x5ca540) with the component 3 gives
    /// `DCM2_geometries_symmetric` (0x5c9eb0): for two points, `2L > |DCM2_gm_reflect(g1, A) − g2|` (`comisd` with
    /// `seta`, thus a NaN gives `false`), with L the linear resolution (manager globals +88). Then a `true` result
    /// asks slot 183 ([`Self::symmetric_pp_alignment_satisfied`]).
    ///
    /// # Panics
    ///
    /// For a component other than 3, and for two geometries that are not points: task B.4.
    #[must_use]
    pub fn symmetric_satisfied(&self, d: Id<DNode>) -> bool {
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let axis = self.d_nodes[d].extra[0].expect("a SYMMETRIC d node has its axis at +312");
        if self.geometry(g1).kind.0 == 4 {
            return true;
        }
        let (k1, k2) = (self.geometry(g1).kind, self.geometry(g2).kind);
        assert!(
            k1 == crate::model::kinds::GeometryKind::POINT && k1 == k2,
            "DCM2_geometries_symmetric (0x5c9eb0) of the types {} and {} comes with task B.4",
            k1.0,
            k2.0
        );
        let view = self.bond_globals().view;
        let p1 = self.bond_geometry(g1).value(&view);
        let reflected = super::rigid_star::gm_reflect(p1, &self.bond_geometry(axis), &view);
        let r = reflected - self.bond_geometry(g2).value(&view);
        let linear = self.globals.resolutions.linear;
        linear + linear > r.length() && self.symmetric_pp_alignment_satisfied(d)
    }

    /// `DCM2_symmetric_d_node::pp_alignment_satisfied()` (slot 183, 0x85bd40): `true` if the flag 0x40 (the
    /// alignment is specified) of the dimension data is clear. O(1).
    ///
    /// # Panics
    ///
    /// With the flag 0x40: the test of the reflected directions (`DCM2_gm_reflect_dir` and the root 1) comes with
    /// task B.4.
    #[must_use]
    pub fn symmetric_pp_alignment_satisfied(&self, d: Id<DNode>) -> bool {
        assert!(
            self.d_nodes[d].data.flags & 0x40 == 0,
            "the direction test of pp_alignment_satisfied (0x85bd40) comes with task B.4"
        );
        true
    }
}

/// `DCM2_star_node::d_status()` (0x9cd340): the public d status of an internal status of a star g node, with the
/// table `CSWTCH_288` (0xba6580, measured in the binary). A status of more than 13 gives 0. O(1).
#[must_use]
pub fn star_d_status(status: i32) -> i32 {
    const TABLE: [i32; 14] = [4, 3, 3, 3, 1, 2, 6, 7, 8, 8, 9, 11, 11, 11];
    usize::try_from(status)
        .ok()
        .and_then(|i| TABLE.get(i))
        .copied()
        .unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the geometries 1 and 2 and the line 3 (the x axis).
    fn system(first: Shape, second: Shape) -> System<TestApp> {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, first);
        s.app.shapes.insert(2, second);
        s.app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.dimensions.insert(10, (DType::Symmetric, 0.0));
        s
    }

    #[test]
    fn two_symmetric_points_keep_the_roots_of_their_data() {
        let mut s = system(Shape::Point([0.5, 1.0]), Shape::Point([1.0, -1.5]));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d = s
            .add_d3(AppPtr::from_addr(10), g[0], g[1], g[2])
            .expect("two points and an axis");
        assert_eq!(s.d_nodes[d].extra, [Some(g[2]), None]);
        assert_eq!(s.d_nodes[d].data.roots, [0, 0]);
        assert_eq!(s.g_nodes[g[0]].app_d_nodes, vec![d]);
    }

    /// A SYMMETRIC d node of the points 1 and 2 about the line 3.
    fn symmetric_points() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut s = system(Shape::Point([0.5, 1.0]), Shape::Point([1.0, -1.5]));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d = s
            .add_d3(AppPtr::from_addr(10), g[0], g[1], g[2])
            .expect("two points and an axis");
        (s, g, d)
    }

    #[test]
    fn the_root_number_of_slot_60_is_the_symmetric_one() {
        let (mut s, _, d) = symmetric_points();
        s.d_nodes[d].data.roots = [3, 5];
        s.set_root_number(d);
        // The base function (0x4013c0) writes root(1) into the two roots. 0x401a30 writes no root for points.
        assert_eq!(s.d_nodes[d].data.roots, [3, 5]);
    }

    #[test]
    fn the_activate_of_a_symmetric_d_node_counts_it_and_makes_its_star_one_time() {
        let (mut s, _, d) = symmetric_points();
        let p = s.partition_of_d(d);
        let before = s.partitions[p].global_data.symmetric;
        s.activate(d);
        assert_eq!(s.partitions[p].global_data.symmetric, before + 1);
        let star = s.d_nodes[d].star.expect("the activate makes the star");
        s.activate(d);
        assert_eq!(s.d_nodes[d].star, Some(star), "a second activate keeps the star");
        assert_eq!(s.partitions[p].global_data.symmetric, before + 2);
    }

    #[test]
    #[should_panic(expected = "the third node (+304) of the computer of constraint_solvability_state (0x540420)")]
    fn the_solvability_state_with_two_fixed_ends_stops_at_the_third_node() {
        let (mut s, g, d) = symmetric_points();
        s.fix(g[0]);
        s.fix(g[1]);
        let _ = s.constraint_solvability_state(d, 0);
    }

    #[test]
    fn the_star_d_status_follows_the_table_of_the_binary() {
        let statuses: Vec<i32> = (0..=16).map(super::star_d_status).collect();
        assert_eq!(statuses, [4, 3, 3, 3, 1, 2, 6, 7, 8, 8, 9, 11, 11, 11, 0, 0, 0]);
        assert_eq!(super::star_d_status(-1), 0);
    }

    #[test]
    fn the_output_status_of_a_symmetric_d_node_takes_the_status_of_its_star() {
        let (mut s, _, d) = symmetric_points();
        assert_eq!(s.symmetric_compute_output_status(d, 11), 11, "no star: the base status");
        s.prepare_symmetric_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the star");
        s.g_nodes[star].s_status = [13; 3];
        assert_eq!(s.symmetric_compute_output_status(d, 11), 11);
        s.g_nodes[star].s_status = [6; 3];
        assert_eq!(
            s.symmetric_compute_output_status(d, 11),
            6,
            "NOT_CONSISTENT of the star is worse"
        );
    }

    #[test]
    fn a_symmetric_d_node_is_satisfied_only_for_two_mirror_points() {
        let (mut s, g, d) = symmetric_points();
        assert!(!s.symmetric_satisfied(d));
        s.geometry_mut(g[0]).cached = Some(crate::model::geometry::GeometryValue::Point {
            position: d3u::geom::Vec2::new(1.0, 1.5),
        });
        assert!(s.symmetric_satisfied(d));
        assert!(s.symmetric_pp_alignment_satisfied(d));
    }

    #[test]
    #[should_panic(expected = "the direction test of pp_alignment_satisfied (0x85bd40)")]
    fn a_specified_alignment_stops_at_the_direction_test() {
        let (mut s, _, d) = symmetric_points();
        s.d_nodes[d].data.flags |= 0x40;
        let _ = s.symmetric_pp_alignment_satisfied(d);
    }

    #[test]
    fn the_solvability_state_with_a_free_end_is_four() {
        let (s, _, d) = symmetric_points();
        assert_eq!(s.constraint_solvability_state(d, 0), 4);
    }

    #[test]
    #[should_panic(expected = "the symmetry alignment comes with task B.4")]
    fn two_symmetric_lines_stop_at_the_symmetry_alignment() {
        let mut s = system(
            Shape::Line([0.0, 1.0], [0.6, 0.8]),
            Shape::Line([0.0, -1.0], [0.6, -0.8]),
        );
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let _ = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]);
    }
}
