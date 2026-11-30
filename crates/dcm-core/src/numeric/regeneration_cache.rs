//! `DCM2_regeneration_cache` (0x1D8 bytes, constructor 0x8fba80, `restore` 0x8fbf50): a copy of the curve of an
//! interpolation dependent spline that a later step can put back with no regeneration.
//!
//! The cache keeps the shape only for a spline whose slot 52 of the node data (`an_interp_dependent_spline`,
//! 0x987ed0) gives `true`: the dependence `INTERP` (+40 is 1). For each other g node, the cache is empty and
//! `restore` gives `false` with no change.
//!
//! `DCM2_dependence_row::write_derivative` (0x718cb0) makes one cache for its dependent, and the state cache of a
//! subdiagram (`save_splines`, 0xaa0180) makes one for each spline member that is a regenerated parametric.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::GNode;

/// A `DCM2_regeneration_cache`.
#[derive(Clone, PartialEq, Debug)]
pub struct RegenerationCache {
    /// The g node (+0)
    pub node: Id<GNode>,
    /// The copy of the curve, or `None` for a g node that is not an interpolation dependent
    pub shape: Option<CachedShape>,
}

/// The copy of the curve of an interpolation dependent in a [`RegenerationCache`].
#[derive(Clone, PartialEq, Debug)]
pub struct CachedShape {
    /// The control points (the `DCM2_vector2` +8): slot 142 (`spline_control_point(i, false, false)`, 0x5db040) of
    /// each control point i of the node data count (+328, slot 23)
    pub points: Vec<[f64; 2]>,
    /// The knots (+312, the count at +320): slot 144 (`spline_knot(i, false)`, 0x5db000) of the n + o knots, with n
    /// the control points and o the order (slot 140, `spline_order(false)`, 0x5daf50)
    pub knots: Vec<f64>,
    /// The parameters of the interpolation conditions (+456, the count at +464): `DCM2_ic_node::parameter`
    /// (0x61ffe0) of `ic_node(i, false)` (slot 55) for i from 0
    pub parameters: Vec<f64>,
}

impl<F: Application> System<F> {
    /// `DCM2_regeneration_cache(g)` (0x8fba80). O(n + m) in the control points and the conditions.
    ///
    /// The constructor reads slot 52 of the node data of `g`. Only the override of the spline node data (+40 is 1)
    /// gives a copy. The control point i of the copy is `(w x, w y) / w` of the homogeneous point (`divpd`), or (0, 0)
    /// for a weight that is not more than 0.
    ///
    /// # Panics
    ///
    /// For the conditions of a split child (task B.3).
    #[must_use]
    pub fn regeneration_cache(&self, g: Id<GNode>) -> RegenerationCache {
        if !self.interp_dependent(g) {
            return RegenerationCache { node: g, shape: None };
        }
        let spline = self.spline(g);
        let n = spline.control_nodes.len();
        let order = spline.curve.degree + 1;
        let points = spline.curve.points[..n]
            .iter()
            .map(|&[wx, wy, w]| if w > 0.0 { [wx / w, wy / w] } else { [0.0, 0.0] })
            .collect();
        let knots = spline.curve.knots[..n + order].to_vec();
        let parameters = self.ic_parameters(g);
        RegenerationCache {
            node: g,
            shape: Some(CachedShape {
                points,
                knots,
                parameters,
            }),
        }
    }

    /// `DCM2_regeneration_cache::restore() const` (0x8fbf50): the result is slot 52 of the node data. O(n + m) in
    /// the control points and the conditions.
    ///
    /// For an interpolation dependent, slot 145 (`spline_update_control_point`, 0x5db0f0) writes each control point
    /// of the copy, slot 147 (`spline_update_knot`, 0x5db6e0) each knot, and `DCM2_ic_node::set_parameter` (0x6227b0)
    /// each parameter, in this sequence. The counts are the counts of the node data at the restore.
    ///
    /// Measured with `gdb` in the generated CAD model of seed 13592: each of the 17 calls gives `true` and writes
    /// five control points (for example (0x3fee55eae5cfd133, 0xbfe2292df8d130ab) for the point 0), the nine knots
    /// (0, 0, 0, 0, 0x3fdffc2d6dbf6b1b, 1, 1, 1, 1), and five parameters (for example 0x3fce2ff4a7abb80a over
    /// 0x3fce2ff4a7a0ddf4 for the condition 1).
    ///
    /// # Panics
    ///
    /// If the counts of the node data are not the counts of the copy (the original reads the arrays of the copy
    /// with the new counts).
    pub fn restore_regeneration_cache(&mut self, cache: &RegenerationCache) -> bool {
        let g = cache.node;
        if !self.interp_dependent(g) {
            return false;
        }
        let shape = cache
            .shape
            .as_ref()
            .expect("the cache of an interpolation dependent has a copy of the curve");
        let (n, order, m) = {
            let spline = self.spline(g);
            (
                spline.control_nodes.len(),
                spline.curve.degree + 1,
                spline.conditions.len(),
            )
        };
        assert!(
            n == shape.points.len() && n + order == shape.knots.len() && m == shape.parameters.len(),
            "DCM2_regeneration_cache::restore (0x8fbf50) with counts that are not the counts of the copy comes with \
             task N.3 (dependence row)"
        );
        for (i, &point) in shape.points.iter().enumerate() {
            self.spline_update_control_point(g, i, point);
        }
        // `DCM2_spl_2d::update_knot` (0x985fe0) writes the knot of the basis functions and of the data, and clears
        // the cache of the basis functions. The port keeps one knot vector and no cache.
        self.spline_mut(g).curve.knots[..n + order].copy_from_slice(&shape.knots);
        for (i, &t) in shape.parameters.iter().enumerate() {
            self.set_ic_parameter(g, i, t);
        }
        true
    }
}
