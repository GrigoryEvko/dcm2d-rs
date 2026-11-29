//! The common line of two point distances: `common_line_for_pp_pp_translate` (0x946750, task G.7).
//!
//! `DCM2_rigid_set_g_g_root` (0x946e30) and `DCM2_rigid_set_g_g_compute` (0x2fad50) call the function for two
//! bonds of the effective type 0 (DISTANCE). A result that is not null goes to the third end (+48) of the two bonds.
//! Then `r_pp_pp_translate` and `t_pp_pp_translate` use the direction of that line.

use dcm_frustum::app::Application;

use super::not_ported;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::system::System;
use crate::system::nodes::GNode;

impl<F: Application> System<F> {
    /// `common_line_for_pp_pp_translate(g1, g2, p1, p2)` (0x946750): the line node whose geometry becomes the third
    /// end of two distance bonds, or `None` (null). `g1` and `g2` are the nodes of the two bonds, and `p1` and `p2`
    /// are their partners. O(1) for the paths of the port.
    ///
    /// The tests of the disassembly, in this order:
    ///
    /// 1. The type of `p1` (+208 → +24) is not 12 or 2 (a circle): `None` (0x9467e2).
    /// 2. The type of `p2` is not 12 or 2: `None` (0x94680a).
    /// 3. The type of `g1` is not 0 (a point): `None` (0x946826).
    /// 4. The identity class (+144) of `g2` is 0 or less, or the identity class of `g1` is a different class: `None`
    ///    (decompiled lines 92 thru 96).
    ///
    /// Measured with `gdb` in `x2_comsol_circles`: the six calls with two circle partners (two from the root, four
    /// from the compute) have `g1 == g2`, a line, thus the result is null at step 3.
    ///
    /// # Panics
    ///
    /// For a point with two circle partners in one identity class: `can_be_inverted` (0x5bbb40, which can call the
    /// application), options 1038100 and 10510, and the paths of `point_class` and `concentric_point` (task G.7).
    pub(in crate::system) fn common_line_for_pp_pp_translate(
        &self,
        g1: Id<GNode>,
        g2: Id<GNode>,
        p1: Id<GNode>,
        p2: Id<GNode>,
    ) -> Option<Id<GNode>> {
        let circle = |g: Id<GNode>| {
            let kind = self.geometry(g).kind;
            kind == GeometryKind::FIXED_RADIUS_CIRCLE || kind == GeometryKind::CIRCLE
        };
        if !circle(p1) || !circle(p2) || self.geometry(g1).kind != GeometryKind::POINT {
            return None;
        }
        let class = self.g_nodes[g2].identity_class;
        if class <= 0 || self.g_nodes[g1].identity_class != class {
            return None;
        }
        not_ported(
            "the common line of a point with two circle partners in common_line_for_pp_pp_translate (0x94682b)",
            0x94_6750,
            "G.7",
        );
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the nodes of `shapes`, in this order.
    fn nodes(shapes: &[Shape]) -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let mut ids = Vec::new();
        for (app, &shape) in (1..).zip(shapes) {
            s.app.shapes.insert(app, shape);
            ids.push(s.add_g(AppPtr::from_addr(app)).expect("add_g gives a node"));
        }
        (s, ids)
    }

    #[test]
    fn a_line_with_two_circle_partners_has_no_common_line() {
        let (s, g) = nodes(&[
            Shape::Line([0.0, 1.0], [1.0, 0.0]),
            Shape::Circle([0.0, 0.0], 1.0),
            Shape::Circle([3.0, 0.0], 1.0),
        ]);
        assert_eq!(s.common_line_for_pp_pp_translate(g[0], g[0], g[1], g[2]), None);
    }

    #[test]
    fn a_point_with_a_partner_that_is_not_a_circle_has_no_common_line() {
        let (s, g) = nodes(&[
            Shape::Point([0.0, 1.0]),
            Shape::Circle([0.0, 0.0], 1.0),
            Shape::Point([3.0, 0.0]),
        ]);
        assert_eq!(s.common_line_for_pp_pp_translate(g[0], g[0], g[1], g[2]), None);
        assert_eq!(s.common_line_for_pp_pp_translate(g[0], g[0], g[2], g[1]), None);
    }

    #[test]
    fn two_points_of_different_identity_classes_have_no_common_line() {
        let (mut s, g) = nodes(&[
            Shape::Point([0.0, 1.0]),
            Shape::Circle([0.0, 0.0], 1.0),
            Shape::Circle([3.0, 0.0], 1.0),
            Shape::Point([0.0, 2.0]),
        ]);
        // The class 0 of the second point gives null, and so does a different class of the first point.
        assert_eq!(s.common_line_for_pp_pp_translate(g[0], g[0], g[1], g[2]), None);
        s.g_nodes[g[3]].identity_class = 2;
        s.g_nodes[g[0]].identity_class = 1;
        assert_eq!(s.common_line_for_pp_pp_translate(g[0], g[3], g[1], g[2]), None);
    }

    #[test]
    #[should_panic(expected = "common_line_for_pp_pp_translate (0x94682b) (0x946750) comes with task G.7")]
    fn a_point_with_two_circle_partners_in_one_identity_class_stops() {
        let (mut s, g) = nodes(&[
            Shape::Point([0.0, 1.0]),
            Shape::Circle([0.0, 0.0], 1.0),
            Shape::Circle([3.0, 0.0], 1.0),
        ]);
        s.g_nodes[g[0]].identity_class = 1;
        let _ = s.common_line_for_pp_pp_translate(g[0], g[0], g[1], g[2]);
    }
}
