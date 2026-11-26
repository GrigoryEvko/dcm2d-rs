//! MIDPOINT (14): the d node `DCM2_midpoint_d_node` of two geometries and a third point (task B.4).
//!
//! The d node has the usual two bonds on g1 and g2. The third point g3 is at +320 (slot 175, `midpoint`), with a
//! `DCM2_hx_node`, not a bond. The base `set_root_number` (0x4013c0) of a MIDPOINT d node loads its first bond with
//! the loader of this module, and the root function is `DCM2_r_p_midpoint` (0x721d20).

use dcm_frustum::app::Application;

use super::System;
use super::nodes::Bond;
use crate::construct::bond::BondData;
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;

impl<F: Application> System<F> {
    /// `DCM2_midpoint_d_node::load_into_bond(b, h, g, with_value)` (slot 326, 0x682fc0). O(1).
    ///
    /// The bond is the empty bond of the solver constructor. The loader does these steps:
    ///
    /// 1. `load_geom(G, false)` with the geometry of the g node of `h`, and `load_geom_f(F)` with the geometry of the
    ///    g node of the other bond.
    /// 2. The third end (+48) becomes the geometry of g3 (slot 175, `midpoint`, gives +320).
    /// 3. The dimension data (+16) becomes slot 40 of the d node, with no other step. Thus the sign and the alignment
    ///    of the bond keep their empty values.
    /// 4. The type (+92) becomes 14.
    ///
    /// The loader does not read `with_value`, and its result is `true`.
    ///
    /// # Panics
    ///
    /// If the d node of `h` has no third point.
    pub(crate) fn load_midpoint_into_bond(&self, h: Id<Bond>) -> (BondData, bool) {
        let g = self.bonds[h].g_node;
        let f = self.partner(h);
        let d = self.bonds[h].d_node;
        let third = self.d_nodes[d].extra[0].expect("a MIDPOINT d node has its third point at +320");
        let mut b = BondData::new(None, None, None, false, 0.0, None, self.bond_globals());
        b.load_geom(self.bond_geometry(g), false);
        b.load_geom_f(self.bond_geometry(f));
        b.third = Some(self.bond_geometry(third));
        b.dimension = Some(self.d_nodes[d].data);
        b.kind = ConstraintKind::MIDPOINT;
        (b, true)
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::kinds::ConstraintKind;
    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with a MIDPOINT d node of the geometries 1 and 2 and the point 3.
    fn system(first: Shape, second: Shape) -> (System<TestApp>, crate::model::arena::Id<crate::system::nodes::DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, first);
        s.app.shapes.insert(2, second);
        s.app.shapes.insert(3, Shape::Point([1.0, 2.0]));
        s.app.dimensions.insert(10, (DType::Midpoint, 0.0));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]).expect("a midpoint");
        (s, d)
    }

    #[test]
    fn the_loader_gives_the_third_point_and_the_type_14() {
        let (s, d) = system(Shape::Point([0.0, 0.0]), Shape::Point([4.0, 1.0]));
        let (b, ok) = s.load_into_bond(s.d_nodes[d].bonds[0], true);
        assert!(ok);
        assert_eq!(b.kind, ConstraintKind::MIDPOINT);
        assert!(b.third.is_some() && b.moving.is_some() && b.fixed.is_some());
        assert_eq!(b.dimension, Some(s.d_nodes[d].data));
    }

    #[test]
    fn the_root_number_of_two_lines_with_the_point_on_one_side_of_them_is_one() {
        let (mut s, d) = system(Shape::Line([0.0, 0.0], [1.0, 0.0]), Shape::Line([0.0, 0.0], [0.6, 0.8]));
        s.set_root_number(d);
        assert_eq!(
            s.d_nodes[d].data.roots,
            [1, 1],
            "the point (1, 2) is on one side of the two lines"
        );
    }
}
