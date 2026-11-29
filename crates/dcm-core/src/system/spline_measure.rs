//! The measures of a spline with no help point: `DCM2_bs2_curve::start` (0x2c7d90), which `DCM2_spline::value`
//! (slot 169, 0x5dd270, refer to `BondGeometry::value`) reads, and the branch of `DCM2_dm_measured_value` (0x38aaa0)
//! for a parametric end.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::System;
use super::nodes::GNode;
use crate::model::arena::Id;
use crate::model::spline::{BsCurve, Side};

/// `DCM2_bs2_curve::start()` (0x2c7d90) of `curve`: the point at the knot of the index +128 (the degree p), with the
/// span −1 of the `DCM2_bs2_parameter`. The span of a parameter at the start knot is the last span of the knots that
/// are equal to `knots[p]` ([`BsCurve::span_index`] with each side). O(p²) in the degree.
///
/// # Panics
///
/// For the panics of [`BsCurve::span_index`] and [`BsCurve::evaluate`].
pub(crate) fn spline_start(curve: &BsCurve) -> Vec2 {
    let t = curve.knots[curve.degree];
    let [x, y] = curve.evaluate(curve.span_index(t, Side::Lower), t, 0)[0];
    Vec2::new(x, y)
}

impl<F: Application> System<F> {
    /// `DCM2_dm_measured_value(DISTANCE, &m, origin, g)` (0x38aaa0) with a spline at one end, in any order. O(p²) in
    /// the degree.
    ///
    /// The alias (slot 3) of a spline is 3, thus the function does not take the branches of two points or of a point
    /// and a line. The type 5 is a parametric type (`type − 4 ≤ 2`) and has no offset type bit (0xF0000), thus the
    /// decompiled `LABEL_18` gives m = |`value(true)` of `origin` − `value(true)` of `g`| (slot 169, `g` read first)
    /// and the result `true`. The other end can be a point, a line (the base point), a circle or an ellipse (the
    /// centre), or a spline. The `DCM2_disable_parametric_extensions` objects have no effect on a geometry with no
    /// extension.
    ///
    /// `gdb` measured `b3_comsol_spline` (step 30, the state 11): the point (1, 2) and the spline give m =
    /// 2.23606797749979 (0x4001E3779B97F4A8).
    ///
    /// # Panics
    ///
    /// For an end of a type other than 0 thru 3, 5, and 12 (for example an offset curve): task B.3.
    pub(crate) fn spline_measured_distance(&self, origin: Id<GNode>, g: Id<GNode>) -> f64 {
        let view = self.bond_globals().view;
        let value = |x: Id<GNode>| match self.geometry(x).kind.0 {
            0..=3 | 5 | 12 => self.bond_geometry(x).value(&view),
            kind => {
                panic!("DCM2_dm_measured_value (0x38aaa0) of a spline and the geometry type {kind} comes with task B.3")
            }
        };
        let b = value(g);
        (value(origin) - b).length()
    }
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;
    use dcm_types::AppPtr;

    use crate::system::System;
    use crate::system::spline::SplineInput;
    use crate::system::spline::bits::{CP_G_NODES, KNOT_VECTOR};
    use crate::system::test_app::{Shape, TestApp};

    #[test]
    fn the_depth_key_of_the_spline_of_b3_comsol_spline_measures_from_its_start() {
        // Measured with gdb in b3_comsol_spline (step 30): the point (1, 2) and the start (0, 0) of the clamped cubic.
        let mut app = TestApp::default();
        for (i, p) in [[0.0, 0.0], [1.0, 2.0], [3.0, 2.0], [4.0, 0.0]].iter().enumerate() {
            app.shapes.insert(i + 1, Shape::Point(*p));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let points: Vec<_> = (1..=4)
            .map(|i| s.add_g(AppPtr::from_addr(i)).expect("a point"))
            .collect();
        let cp: Vec<_> = points.iter().copied().map(Some).collect();
        let data = SplineInput {
            mask: 0x3c7,
            given: KNOT_VECTOR | CP_G_NODES,
            rigidity: 3,
            degree: 3,
            cp_n: 4,
            knots: &[0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            cp_g_nodes: &cp,
            ..SplineInput::default()
        };
        let g = s.add_spline_g(AppPtr::from_addr(5), &data).node.expect("a spline");
        // `DCM2_spline::value(true)` (slot 169, 0x5dd270): measured with gdb in b3_comsol_spline (step 30), the index 3
        // and the knot 0.0 of the clamped cubic, thus the first control point.
        let view = s.bond_globals().view;
        assert_eq!(s.bond_geometry(g).value(&view), Vec2::new(0.0, 0.0));
        let m = s.spline_measured_distance(points[1], g);
        assert_eq!(m.to_bits(), 0x4001_E377_9B97_F4A8);
        assert_eq!(s.spline_measured_distance(g, points[1]).to_bits(), m.to_bits());
    }
}
