//! SYMMETRIC (9): the d node `DCM2_symmetric_d_node` of two geometries and an axis (task B.4).
//!
//! The d node has the usual two bonds on g1 and g2. The axis g3 is at +312, with a `DCM2_hx_node` at +304, not a
//! bond. The add on three geometries (0x642db0) measures the root of a new SYMMETRIC d node with
//! `set_symmetric_root_number` (0x401a30).

use dcm_frustum::app::Application;

use super::System;
use super::nodes::DNode;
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
    /// symmetry star (+320) is null.
    ///
    /// # Panics
    ///
    /// At slot 89: the port has no symmetry star, thus `prepare_for_resolve` (0x413700) runs for each d node. It
    /// comes with task B.4.
    pub(crate) fn activate_symmetric(&mut self, d: Id<DNode>) {
        let p = self.partition_of_d(d);
        let kind = self.d_nodes[d].kind.0;
        self.partitions[p].global_data.count_dimension(kind);
        self.stop_at_override(d, 89);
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
    #[should_panic(expected = "DCM2_symmetric_d_node::prepare_for_resolve (0x413700, slot 89 of the type 9)")]
    fn the_activate_of_a_symmetric_d_node_counts_it_and_stops_at_its_star() {
        let (mut s, _, d) = symmetric_points();
        let p = s.partition_of_d(d);
        let before = s.partitions[p].global_data.symmetric;
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| s.activate(d)));
        assert_eq!(
            s.partitions[p].global_data.symmetric,
            before + 1,
            "count_dimension runs first"
        );
        std::panic::resume_unwind(result.expect_err("the star stops the activate"));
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
