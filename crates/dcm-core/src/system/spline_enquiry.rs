//! The spline functions of the C interface that read or move the curve of a spline (task C.1ek):
//! `DCM_transform_spline` (0x39a710), `DCM_spline_discontinuities` (0x39a740), and `DCM_update_extensions`
//! (0x39a8d0).
//!
//! Each C function is a thunk to a method of `dimension_system`. The method writes only the journal lines, and it
//! calls the manager. The manager reads the partition of the g node (slot 224) and calls the partition function.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::enums::BsStatus;
use dcm_types::ffi;

use super::System;
use super::nodes::GNode;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::spline::BsCurve;
use crate::model::transform::Transform2d;

/// `DCM2_bs2_basis_funcs::knot_multiplicity(threshold, 3, &count, values, null, false)` (0x2c2d30) of a curve that is
/// not periodic: the distinct knot values strictly inside the parameter range whose multiplicity is `threshold` or more,
/// in the sequence of the knots. The knot type 3 selects the knots that are more than the knot p and less than the
/// knot n − p − 1. O(n) in the knots.
///
/// The walk goes through the runs of equal knots. A run ends at a different knot or at the end of the vector. The
/// compares are `comisd`: a NaN knot starts its own run and is not inside the range.
#[must_use]
pub fn interior_discontinuities(curve: &BsCurve, threshold: i32) -> Vec<f64> {
    let knots = &curve.knots;
    let n = knots.len();
    let p = curve.degree;
    let mut out = Vec::new();
    if n == 0 || n < p + 1 {
        return out;
    }
    let (lo, hi) = (knots[p], knots[n - p - 1]);
    let mut start = 0;
    for i in 1..=n {
        let value = knots[start];
        if i != n && value == knots[i] {
            continue;
        }
        let multiplicity = i32::try_from(i - start).unwrap_or(i32::MAX);
        if threshold <= multiplicity && value > lo && hi > value {
            out.push(value);
        }
        start = i;
    }
    out
}

impl<F: Application> System<F> {
    /// `DCM_transform_spline(ds, g, mat)` (0x39a710): the C++ method (0x39e190), the manager (0x68de40), and the
    /// partition function `DCM2_idimension_system::transform_spline` (0x98b950). O(n) in the control points.
    ///
    /// A null matrix gives `BAD_DATA`, and a g node that is not a spline gives `NOT_A_SPLINE`. Else
    /// `DCM2_spline::transform_curve` (0x5db190) calls `DCM2_spl_2d::transform(mat)` (0x985440) on the curve "app-spl"
    /// (+520):
    ///
    /// 1. The constructor `DCM2_transform_2d(mat, E, null, null, null)` (0xb169f0) with E at +0x68 of the globals
    ///    pointer +0xD0 of the curve (the relative resolution of the manager globals). It reads (c, s) from row 0
    ///    and normalises it with E, and it reads the translation from column 2.
    /// 2. Slot 6 of the curve, `DCM2_spl_2d::apply(T)` (0x984250): each control point (w x, w y, w) becomes
    ///    (w x', w y', w) with (x', y') = `apply(x / w, y / w)` (0xb18e00). The weights do not change.
    ///
    /// The other curves of the spline ("previous", "inter", and the computed copies) do not change, and the partition
    /// gets no reset. The C function gives `BAD_DATA` for a null g node.
    pub fn transform_spline(&mut self, g: Id<GNode>, matrix: Option<&[[f64; 3]; 3]>) -> BsStatus {
        let Some(m) = matrix else {
            return BsStatus::BadData;
        };
        if self.geometry(g).kind != GeometryKind::SPLINE {
            return BsStatus::NotASpline;
        }
        let mut t = Transform2d::IDENTITY;
        t.set_transform(
            Some(m),
            f64::INFINITY,
            self.globals.resolutions.relative,
            None,
            None,
            None,
        );
        for point in &mut self.spline_mut(g).curve.points {
            let w = point[2];
            let moved = t.apply(Vec2::new(point[0] / w, point[1] / w));
            *point = [w * moved.x, w * moved.y, w];
        }
        BsStatus::Ok
    }

    /// `DCM_spline_discontinuities(ds, g, n, &count, values)` (0x39a740): the C++ method (0x39e780), the manager
    /// (0x68df30), and the partition function `DCM2_idimension_system::spline_discontinuities` (0x98bb10). Return the
    /// status and the parameters of the discontinuities of the derivative `n`. O(n) in the knots.
    ///
    /// A g node that is not a spline gives `NOT_A_SPLINE`. An `n` that is not in 1 thru the degree (the order of slot
    /// 1120 minus 1) gives `BAD_DATA`. The C function writes the count and the values only for `OK`.
    ///
    /// - `n` = 1: the count `parametric_n_discons` (+1232) and the values (+1368) that
    ///   `update_dcm_spline_geometry` (0x5db6f0) writes with `knot_multiplicity(p, 3)` of the curve "app-spl". For a
    ///   spline that is not periodic, the function adds no start knot. Only the change of the data of the spline
    ///   changes the knots of "app-spl", thus the port computes the values again from the knots.
    /// - `n` more than 1: `DCM2_spline::spline_discontinuities(n)` (0x5dce80) calls `knot_multiplicity(p + 1 − n, 3)`
    ///   (the branch of the degree 1 has no path, because n is 1 or less there).
    ///
    /// Refer to [`interior_discontinuities`].
    ///
    /// # Panics
    ///
    /// For a periodic spline (`update_dcm_spline_geometry` adds the start knot, task B.3). The port makes no periodic
    /// spline.
    #[must_use]
    pub fn spline_discontinuities(&self, g: Id<GNode>, n: i32) -> (BsStatus, Option<Vec<f64>>) {
        if self.geometry(g).kind != GeometryKind::SPLINE {
            return (BsStatus::NotASpline, None);
        }
        let spline = self.spline(g);
        let order = i32::try_from(spline.curve.degree + 1).unwrap_or(i32::MAX);
        if n <= 0 || n >= order {
            return (BsStatus::BadData, None);
        }
        assert!(
            !spline.periodic,
            "the discontinuities of a periodic spline (update_dcm_spline_geometry, 0x5db6f0) come with task B.3"
        );
        let values = interior_discontinuities(&spline.curve, order - n);
        (BsStatus::Ok, Some(values))
    }

    /// `DCM_update_extensions(ds, g)` (0x39a8d0): the C++ method (0x3a1790), the manager (0x690480), and the partition
    /// function `DCM2_idimension_system::update_extensions(g, 0)` (0x641240). O(n) in the nodes of the reset.
    ///
    /// 1. The partition: `reset(P, true)` (the clone 0x640e30), then slot 113 of the geometry (+904) with the call
    ///    origin 0. `DCM2_geometry::update_extensions` (0x274330) gives 1. An ellipse, a parametric curve, and a
    ///    spline (the class alias 3) have `DCM2_parametric::update_extensions` (0x76ddb0): refer to the private
    ///    function `parametric_update_extensions`. Its result is 0 with no extension.
    /// 2. The manager deletes the re-evaluate checker and the dynamic checker. The C function gives 1 for a null g
    ///    node, with no other step.
    ///
    /// # Panics
    ///
    /// For a conic, and for an answer of `parametric_extension_data` that is not `DCM_PARA_EXT_NONE` (the extension
    /// objects, task B.3).
    pub fn update_extensions(&mut self, g: Id<GNode>) -> u32 {
        let p = self.partition_of(g);
        self.reset(p, true);
        let result = if self.geometry(g).kind.class_alias() == GeometryKind::ELLIPSE {
            self.parametric_update_extensions(g)
        } else {
            1
        };
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        result
    }

    /// `DCM2_parametric::update_extensions(origin 0)` (0x76ddb0) of the geometry of `g`. The result is 0 with no
    /// extension. O(1).
    ///
    /// `DCM2_gm_extension::update_extension(&ext, G, end, 0, false)` (0x5d5370) runs for the end `MIN` (+472), then
    /// for `MAX` (+480). With the call origin 0 and no extension object, the read of the extension byte +41 gives
    /// `false`, thus `DCM2_frustum_wrapper::parametric_extension_data` (0x55f270) asks the callback of the
    /// application, `parametric_extension_data(g, end)`, with the application pointer of the geometry (+40). The
    /// answer `DCM_PARA_EXT_NONE` deletes the extension object (the port has none), and the result of the end is 0.
    ///
    /// With the result 0 of the two ends, slot 188 (`update_parametric_accuracy`, 0x770480) writes the accuracy +440,
    /// and slot 200 (`update_bounds`, 0x772670) writes the bounds and the limits. The port keeps no accuracy and no
    /// bounds: it computes the accuracy from the limits when it reads it, and the limits of an ellipse and of a
    /// spline do not change. Then slot 196 (`param_cache_reset_cached_values` for a spline) clears a cache that the
    /// port does not have.
    ///
    /// # Panics
    ///
    /// For an answer that is not `DCM_PARA_EXT_NONE` (the extension objects, task B.3), and for a conic (the type 6,
    /// which the port does not make).
    fn parametric_update_extensions(&mut self, g: Id<GNode>) -> u32 {
        let geometry = self.geometry(g);
        assert!(
            geometry.kind != GeometryKind::CONIC,
            "DCM2_parametric::update_extensions (0x76ddb0) of a conic comes with the conic task"
        );
        let app = geometry.app;
        for end in [
            ffi::DCM_para_ext_end::DCM_PARA_EXT_END_MIN,
            ffi::DCM_para_ext_end::DCM_PARA_EXT_END_MAX,
        ] {
            let (kind, ..) = self.app.parametric_extension_data(app, end);
            assert!(
                kind == ffi::DCM_para_ext::DCM_PARA_EXT_NONE,
                "the extension objects of DCM2_gm_extension::update_extension (0x5d5370) come with task B.3"
            );
        }
        0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A cubic curve with the knots `knots` and the right number of control points.
    fn cubic(knots: &[f64]) -> BsCurve {
        let n = knots.len() - 4;
        BsCurve::new(3, knots.to_vec(), vec![[0.0, 0.0, 1.0]; n])
    }

    #[test]
    fn the_discontinuities_are_the_interior_knots_with_a_high_multiplicity() {
        let curve = cubic(&[0.0, 0.0, 0.0, 0.0, 0.25, 0.5, 0.5, 0.5, 0.75, 1.0, 1.0, 1.0, 1.0]);
        // The derivative 1 (the threshold p = 3): only the knot 0.5 has the multiplicity 3.
        assert_eq!(interior_discontinuities(&curve, 3), vec![0.5]);
        // The derivative 3 (the threshold 1): each distinct interior knot.
        assert_eq!(interior_discontinuities(&curve, 1), vec![0.25, 0.5, 0.75]);
        // The ends are not inside the range.
        let bezier = cubic(&[0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]);
        assert!(interior_discontinuities(&bezier, 1).is_empty());
    }

    #[test]
    fn a_nan_knot_is_not_a_discontinuity() {
        let curve = cubic(&[0.0, 0.0, 0.0, 0.0, f64::NAN, 1.0, 1.0, 1.0, 1.0]);
        assert!(interior_discontinuities(&curve, 1).is_empty());
    }
}
