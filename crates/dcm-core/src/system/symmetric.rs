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
    /// `DCM2_symmetric_d_node::set_root_number(ref)` (slot 60, 0x401a30). O(1).
    ///
    /// 1. `DCM2_temp_view_model_mode` with the mode 0 sets the state 11, because the manager globals byte +28 is 0.
    ///    Its destructor sets the old state again.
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
    pub(crate) fn set_symmetric_root_number(&mut self, d: Id<DNode>) {
        let axis = self.d_nodes[d].extra[0].expect("a SYMMETRIC d node has its axis at +312");
        let old = self.globals.apply_state;
        self.globals.apply_state = view_state(ViewModelMode(0), old, false, 0);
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

    use crate::system::System;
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
