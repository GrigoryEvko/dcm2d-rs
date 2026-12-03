//! The EQUAL_RADIUS support of the compute of a node (task B.1): the case 12 of `DCM2_g_node::compute_root`
//! (0x8fe870) with `DCM2_g_misc::valid_radius` (0x5d5a20) and `DCM2_gm_make_radii_equal` (0x5c6e10).

use dcm_frustum::app::Application;

use super::not_ported;
use crate::model::arena::Id;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::system::System;
use crate::system::nodes::GNode;

impl<F: Application> System<F> {
    /// The case 12 (EQUAL_RADIUS) of `DCM2_g_node::compute_root` (0x8fe870) for the node `g` and the partner node
    /// of the support. The result is the status of the radius, which `compute_root` gives to the worse status of the
    /// radii (v9). O(1).
    ///
    /// The radius r of the partner is `circle_radius(true)` (geometry slot 54). If `valid_radius` accepts r,
    /// `DCM2_gm_make_radii_equal(g, partner)` sets the radius of `g` to r. Then the result is
    /// `DCM2_worse_non_failure(EXACT, t_status(partner))`. A radius that `valid_radius` refuses gives `FAILED`.
    ///
    /// The geometry of the zero radius test is the geometry of `g` (0x8fea33).
    ///
    /// # Panics
    ///
    /// For two circles with different inversion bits (task B.1).
    pub(super) fn equal_radius_support(&mut self, g: Id<GNode>, partner: Id<GNode>) -> TStatus {
        let view = self.bond_globals().view;
        let r = self.bond_geometry(partner).radius(&view);
        if !self.valid_radius(g, r) {
            return TStatus::Failed;
        }
        self.make_radii_equal(g, partner);
        TStatus::Exact.worse_non_failure(self.t_status(partner))
    }

    /// `DCM2_g_misc::valid_radius(geometry, r)` (0x5d5a20) of the geometry of `g`, with the linear resolution L of
    /// the system (manager globals +88). O(1), plus the frustum call.
    ///
    /// `comisd L, r` with `jbe` (0x5d5a29): L ≤ r, and also a NaN r, is valid. Then −L > r is not valid. Else the
    /// result is geometry slot 59 (`allow_zero_radius`, 0x5b16d0, [`Self::allow_zero_radius`]), which can call the
    /// frustum.
    pub(crate) fn valid_radius(&self, g: Id<GNode>, r: f64) -> bool {
        let linear = self.globals.resolutions.linear;
        if crate::branch::jbe(linear, r) {
            return true;
        }
        if -linear > r {
            return false;
        }
        self.allow_zero_radius(g)
    }

    /// `DCM2_gm_make_radii_equal(a1, a2)` (0x5c6e10) with `DCM2_t_make_radii_equal` (0xb1f220): the radius of the
    /// node `g` becomes the radius of `partner`. O(1).
    ///
    /// The identity transform gets the offset 1 `r2 − r1` (`then_offset_1`, 0xb18ac0, adds it to 0.0), with r2 and
    /// r1 from geometry slot 54 in this sequence. Then geometry slot 38 applies the transform to `g`.
    ///
    /// # Panics
    ///
    /// If the inversion bits (`DCM2_geometry::inverted`, 0x6637f0) of the two circles are different: the
    /// `toggle_inversion_flag` path comes with task B.1.
    pub(crate) fn make_radii_equal(&mut self, g: Id<GNode>, partner: Id<GNode>) {
        let view = self.bond_globals().view;
        let r2 = self.bond_geometry(partner).radius(&view);
        let r1 = self.bond_geometry(g).radius(&view);
        let mut t = Transform2d::IDENTITY;
        t.offset_1 += r2 - r1;
        self.gm_transform(g, &t);
        if self.geometry(partner).inverted() != self.geometry(g).inverted() {
            not_ported("toggle_inversion_flag of DCM2_gm_make_radii_equal", 0x5c_6e10, "B.1");
        }
    }
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;
    use dcm_types::AppPtr;

    use crate::model::arena::Id;
    use crate::model::geometry::GeometryValue;
    use crate::model::status::TStatus;
    use crate::model::view::ApplyState;
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::resolve::RESOLVED;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the state 4 and two circles with their cached values: (0, 0) with the radius 1.5, and (5, 1)
    /// with the radius 2.
    fn two_circles() -> (System<TestApp>, Id<GNode>, Id<GNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.globals.apply_state = ApplyState(4);
        let mut add = |app: usize, c: [f64; 2], r: f64| {
            s.app.shapes.insert(app, Shape::Circle(c, r));
            let g = s.add_g(AppPtr::from_addr(app)).expect("add_g gives a node");
            s.geometry_mut(g).cached = Some(GeometryValue::Circle {
                centre: Vec2::new(c[0], c[1]),
                radius: r,
            });
            s.g_nodes[g].s_status.copy_from_slice(&[RESOLVED; 3]);
            g
        };
        let g1 = add(1, [0.0, 0.0], 1.5);
        let g2 = add(2, [5.0, 1.0], 2.0);
        (s, g1, g2)
    }

    #[test]
    fn the_circle_gets_the_radius_of_its_partner() {
        let (mut s, g1, g2) = two_circles();
        assert_eq!(s.equal_radius_support(g1, g2), TStatus::Exact);
        let view = s.bond_globals().view;
        assert_eq!(s.bond_geometry(g1).radius(&view), 2.0);
        assert_eq!(s.bond_geometry(g2).radius(&view), 2.0);
    }

    #[test]
    fn a_negative_radius_is_not_valid_and_a_nan_radius_is_valid() {
        let (s, g1, _) = two_circles();
        assert!(!s.valid_radius(g1, -1.0));
        assert!(s.valid_radius(g1, 1.0));
        assert!(s.valid_radius(g1, f64::NAN));
    }

    /// A radius in [−L, L) asks `allow_zero_radius`: the test application gives the answer 2
    /// (`DCM_ALLOW_ZERO_RADIUS_DEFAULT`), thus option 10050 decides.
    #[test]
    fn a_zero_radius_is_valid_only_with_option_10050() {
        let (mut s, g1, _) = two_circles();
        for value in [0, 1] {
            let _ = s
                .globals
                .options
                .set_key(crate::options::keys::ALLOW_ZERO_RADIUS, value, || false);
            assert_eq!(s.valid_radius(g1, 0.0), value == 1);
            assert_eq!(s.valid_radius(g1, -0.5e-8), value == 1);
        }
    }
}
