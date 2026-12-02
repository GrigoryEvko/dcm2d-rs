//! The centre test of `DCM2_g_node::resolve_level` (0x91618b thru 0x9164a6, notes section 114.3): a circle with a
//! bond to its centre and a help point on a second bond can get the level 2.

use dcm_frustum::app::Application;

use super::End;
use crate::measure::dimension_points::gm_projected_point;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::system::System;
use crate::system::nodes::{Bond, GNode};

/// The type bits (+28) of the geometries that `DCM2_parametric_projected_point` projects onto (0x91620e): the mask
/// 0xD0070.
const PARAMETRIC_TYPE_BITS: u32 = 0x000D_0070;

impl<F: Application> System<F> {
    /// The centre test of `resolve_level` for the circle `g` with the ends `e1` and `e2` (0x91618b thru 0x9164a6). The
    /// result is `true` for the level 2 (0x914cd0). With `false`, the caller goes on at 0x914e33 with the effective
    /// types. O(1).
    ///
    /// 1. The order: refer to [`Self::centre_test_order`]. With no order, the result is `false`.
    /// 2. c is slot 53 of the geometry of `g` (`circle_centre(true)`).
    /// 3. P is the g node of the pair bond (+64) of ho. If the type bits (+28) of P have no bit of 0xD0070, q is
    ///    `DCM2_gm_projected_point(c, P, null)` (0x916ce5). Else q is `DCM2_parametric_projected_point(c, t, P)`, with t
    ///    the parameter of the dimension end of the pair bond.
    /// 4. s is slot 3 (`vector(true)`) of the help object of the dimension end of ho.
    /// 5. The result is `L > (q − c) % (s − c)`, with L the linear resolution (manager globals +88) and `%` the dot
    ///    product (`D3U_vec2::operator%`, 0xb5f160). The compare is `comisd` with `jbe` to 0x914e33, thus a NaN gives
    ///    `false`.
    ///
    /// Measured with `gdb` in the four COMSOL scenarios `x2_comsol_mirror`, `x2_comsol_circles`, `x2_comsol_points`,
    /// and `x2_comsol_pattern`: ho is the bond of a COINCIDENT of a point on the circle, with the help point at that
    /// point. Thus q = s, the dot product is |q − c|² (for example 0x3fb70a3d70a3d70c in `x2_comsol_mirror`), and the
    /// result is `false`. In `x2_comsol_fillet`, P is a line (the circle 37 and the line 6), and the port gives the
    /// same bits for c, q, s, and the dot product (0x3fb70a3d70a3d70c). In `x2_comsol_model1` (step 762), the first
    /// test of the circle of the arc gives the dot product 0xbfe78e1960e6011f, thus the result is `true` (the level 2).
    /// The second test of the same circle gives 0x3fd70a3d70a3d706. The port gives the same bits for the two tests.
    ///
    /// # Panics
    ///
    /// For a parametric P: `DCM2_dim_end::parameter_value` and `DCM2_parametric_projected_point` (0x916223) come with
    /// task B.3. For a P that is not a point or a line: the projection onto a circle is not measured (task G.7).
    pub(super) fn centre_test(&self, g: Id<GNode>, e1: End, e2: End) -> bool {
        let Some(ho) = self.centre_test_order(g, e1, e2) else {
            return false;
        };
        let globals = self.bond_globals();
        let view = &globals.view;
        let c = self.bond_geometry(g).value(view);
        let pair = self.bonds[ho].pair.expect("a bond of a d node has a pair");
        let partner = self.bond_geometry(self.bonds[pair].g_node);
        assert!(
            partner.type_bit() & PARAMETRIC_TYPE_BITS == 0,
            "DCM2_parametric_projected_point (0x916223) of the centre test of resolve_level comes with task B.3"
        );
        assert!(
            matches!(partner.kind, GeometryKind::POINT | GeometryKind::LINE),
            "DCM2_gm_projected_point (0x916cf2) of the centre test of resolve_level onto the geometry type {} comes \
             with task G.7",
            partner.kind.0
        );
        let (q, _) = gm_projected_point(c, &partner, view);
        let d = self.bonds[ho].d_node;
        let i = usize::from(self.d_nodes[d].bonds[0] != ho);
        let end = self.d_nodes[d].data.vectors[i].expect("the dimension end of ho has a help vector");
        let s = end.vector(view.state, true);
        globals.linear > (q - c).dot(s - c)
    }

    /// The order of the centre test (0x91618b thru 0x9164a6): the bond ho with the help point. O(1).
    ///
    /// The code tries the bond of the stack of `e1` as hc and the bond of the stack of `e2` as ho, then the opposite
    /// order. The bond of the stack ([`Self::stack_bond`]) can be on an identical of `g`. An order passes if
    /// `would_be_to_circle_centre(hc, g)` (0x61dd10) is true and the dimension end of ho (`dim_end`) has an object at
    /// +24, a help point. The result is ho of the first order that passes, or `None`.
    ///
    /// Measured with `gdb` in the generated COMSOL model of the seed 5201 (the circle app#14 at the thirteenth
    /// `empty_unknown_list`): the DISTANCE 49 of the point app#19, an identical of the circle, and the circle app#1 has
    /// its help point at the end of app#1. Its bond of the stack is the bond of app#19, with no help point. The first
    /// order passes `would_be_to_circle_centre` but has no help point at the COINCIDENT 18, thus the compare at
    /// 0x9162c1 does not occur, and the level is 1.
    fn centre_test_order(&self, g: Id<GNode>, e1: End, e2: End) -> Option<Id<Bond>> {
        let help_point = |h: Id<Bond>| {
            let d = self.bonds[h].d_node;
            let i = usize::from(self.d_nodes[d].bonds[0] != h);
            self.d_nodes[d].data.help_points[i]
        };
        [(e1, e2), (e2, e1)].into_iter().find_map(|(c, o)| {
            let (hc, ho) = (self.stack_bond(c), self.stack_bond(o));
            (self.would_be_to_circle_centre(hc, g) && help_point(ho)).then_some(ho)
        })
    }
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::model::help_vector::VectorEnd;
    use crate::model::kinds::GeometryKind;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the free circle 1 at (0, 0) with the radius 1, the point 2 at its centre, and the point 3 at (1,
    /// 0). The CONCENTRIC 10 joins the circle and the point 2, and the COINCIDENT 11 joins the circle and the point 3,
    /// with a help point at `h` on the end of the circle. Return the system, the circle, and the ends of the two d
    /// nodes at the circle.
    fn circle_with_centre(h: [f64; 2]) -> (System<TestApp>, Id<GNode>, End, End) {
        circle_with_partner(h, Shape::Point([1.0, 0.0]), DType::Coincident)
    }

    /// The system of [`circle_with_centre`] with the shape `partner` for the geometry 3, and the type `kind` for the
    /// d node 11.
    fn circle_with_partner(h: [f64; 2], partner: Shape, kind: DType) -> (System<TestApp>, Id<GNode>, End, End) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        app.shapes.insert(3, partner);
        app.dimensions.insert(10, (DType::Concentric, 0.0));
        app.dimensions.insert(11, (kind, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let concentric = s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a concentric");
        let coincident = s.add_d(AppPtr::from_addr(11), g[0], g[2]).expect("a coincident");
        let data = &mut s.d_nodes[coincident].data;
        let mut end = VectorEnd::new(GeometryKind::CIRCLE).expect("a circle end has a help vector");
        end.new_vector(Vec2::new(h[0], h[1]));
        data.help_points[0] = true;
        data.vectors[0] = Some(end);
        let e1 = End {
            d: concentric,
            other: g[1],
        };
        let e2 = End {
            d: coincident,
            other: g[2],
        };
        (s, g[0], e1, e2)
    }

    #[test]
    fn the_centre_test_finds_the_bond_with_the_help_point_in_the_two_orders() {
        let (s, circle, e1, e2) = circle_with_centre([1.0, 0.0]);
        let [ho, _] = s.d_nodes[e2.d].bonds;
        assert_eq!(s.centre_test_order(circle, e1, e2), Some(ho));
        assert_eq!(s.centre_test_order(circle, e2, e1), Some(ho));
        // The help point and the point on the circle are on the same side of the centre: no level 2.
        assert!(!s.centre_test(circle, e1, e2));
    }

    #[test]
    fn a_help_point_opposite_the_partner_gives_the_level_2() {
        let (s, circle, e1, e2) = circle_with_centre([-1.0, 0.0]);
        assert!(s.centre_test(circle, e1, e2));
        assert!(s.centre_test(circle, e2, e1));
    }

    #[test]
    fn a_true_centre_test_gives_the_level_2_of_resolve_level() {
        // 0x9162cb jumps to 0x914cd0: the level 2, as measured in `x2_comsol_model1` (step 762).
        let (mut s, circle, e1, e2) = circle_with_centre([-1.0, 0.0]);
        let p = s.main;
        assert!(s.centre_test(circle, e1, e2));
        assert_eq!(s.level_two_bonds(p, circle, (e1, e2), false, true), 2);
        // Without want, GEN gives the level 1 before the centre test.
        assert_eq!(s.level_two_bonds(p, circle, (e1, e2), false, false), 1);
    }

    #[test]
    fn a_line_partner_gives_the_projection_of_the_centre() {
        // The projection of the centre onto the line x = 1 is (1, 0), on the side of the help point.
        let line = Shape::Line([1.0, 0.0], [0.0, 1.0]);
        let (s, circle, e1, e2) = circle_with_partner([1.0, 0.0], line, DType::Distance);
        assert!(!s.centre_test(circle, e1, e2));
        let line = Shape::Line([1.0, 0.0], [0.0, 1.0]);
        let (s, circle, e1, e2) = circle_with_partner([-1.0, 0.0], line, DType::Distance);
        assert!(s.centre_test(circle, e1, e2));
    }

    #[test]
    #[should_panic(expected = "onto the geometry type 2 comes with task G.7")]
    fn a_circle_partner_stops() {
        let partner = Shape::Circle([3.0, 0.0], 1.0);
        let (s, circle, e1, e2) = circle_with_partner([1.0, 0.0], partner, DType::Distance);
        let _ = s.centre_test(circle, e1, e2);
    }

    #[test]
    fn a_circle_with_no_help_point_gives_no_order() {
        let (mut s, circle, e1, e2) = circle_with_centre([1.0, 0.0]);
        s.d_nodes[e2.d].data.help_points[0] = false;
        assert_eq!(s.centre_test_order(circle, e1, e2), None);
        assert!(!s.centre_test(circle, e1, e2));
    }
}
