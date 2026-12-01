//! The help vector path of `DCM2_dm_update_help_points(g1, g2, data, root, a5, a6)` (0x395280, task G.7, part h): the
//! update of the help vectors of a constraint between a point, a line, or a circle and a circle after a solve.
//!
//! `DCM2_d_node::update_help_data` (slot 195, 0x3fece0) calls the function with g1 and g2 the geometries of the bond
//! +120 and of its pair, the circle root +244, a5 = `true` for a solved d node, and a6 the solved value. Measured with
//! `gdb` in each call of `x2_comsol_mirror`, `x2_comsol_points`, and `x2_comsol_pattern` (the profile `comsol_batch`):
//! the types 0 and 2, a5 = `true`, the flag 0x40 of +122 clear, g1 the geometry of end 0 (+32), and the result 1 of
//! `DCM2_correct_dimension_points`. `x2_comsol_circles` and `x2_comsol_fillet` also have the types (1, 2) and (2, 2).
//! In these two scenarios only the calls before the stops of the port (44 and 8) are compared in bits.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::System;
use super::nodes::DNode;
use crate::branch::jbe;
use crate::construct::geometry::BondGeometry;
use crate::measure::correct_points::{PointTolerances, correct_dimension_points, failed_dimension_points};
use crate::measure::dimension_points::HelpVector;
use crate::model::arena::Id;
use crate::model::dimension::flags::VALUE_ARGUMENT;
use crate::model::help_vector::VectorEnd;
use crate::model::kinds::{ConstraintKind, GeometryKind};

/// Return `true` if `DCM2_new_help_point` (0x61c610) gives a help vector for a geometry of the type `kind`: the types
/// of the mask 0x2031007 that are not types of the mask 0x3C0078 of a help parameter. O(1).
#[must_use]
pub fn has_help_vector(kind: GeometryKind) -> bool {
    VectorEnd::new(kind).is_some()
}

impl<F: Application> System<F> {
    /// The help vector path of `DCM2_dm_update_help_points(g1, g2, data, +244, a1, a2)` (0x395280) for the d node
    /// `d`, with `available` the result of `DCM2_dimension_data::help_point_available` (0x386220) for g1 and g2. The
    /// flag 0x40 of the data byte +122 is clear. O(1): at most seven calls of `find_help_points`.
    ///
    /// 1. v1 and v2 are new help vectors of g1 and g2 (`DCM2_help_point(g, unmapped)`, 0x61c740). The unmapped byte
    ///    has an effect only on a help parameter.
    /// 2. With a1 = `false` (a d node that is not solved): [`failed_dimension_points`] writes v1 and v2. A result 0
    ///    changes nothing (the label 10), and another result goes to step 3.
    ///    With a1 = `true`: [`correct_dimension_points`] with the target `a2` and the tolerances of the satisfied test
    ///    (L and the linear accuracy of the g2 globals) writes v1 and v2.
    /// 3. A result other than 0 goes to the label 6 of the decompiled text. For end 0, then end 1, if the end is
    ///    available: `unlock_for_compute` (0x386470) writes 0 into +32 of the help object. Then
    ///    `DCM2_dim_end::set_help_point` (0x389850) acts if +28 and +32 of the help object are not 1: slot 28 of the
    ///    help vector (`set_value(DCM2_help_point *)`, 0x61ab80) gives [`VectorEnd::set_value`] with
    ///    `vector(true)` of v1 or v2. The base, the status, and the mask of the end do not change.
    ///
    /// Measured with `gdb` at 0x3953c6 and 0x395389: in `x2_comsol_mirror` (call 69, a point and a circle, the target
    /// 0.5) slot 0 of end 1 gets `0x40007CA4240822C7 0x3FEBC1C141BA9C80`. In `x2_comsol_circles`, call 49 (a line and
    /// a circle, the target 0) gives `0 0xBFD3333333333333`, and call 78 (two circles, the root 70) gives
    /// `0xBF80CDF6C73EEF80 0xBFA18DE5AB277F50` at the two ends.
    ///
    /// # Panics
    ///
    /// - For a geometry with no help vector at an end, and for one geometry at the two ends (`matches_fp` finds end 0
    ///   for the two geometries): task G.7.
    /// - For the result 0 of [`correct_dimension_points`]: `DCM2_get_improved_dimension_points` (0x38ed50) and the
    ///   `pgm_frustum_pointer` reads at 0x3953ec (task G.7).
    /// - For an available end with no help vector (task G.7).
    /// - For the panics of [`correct_dimension_points`] and [`failed_dimension_points`].
    pub(crate) fn update_vector_help_points(&mut self, d: Id<DNode>, available: [bool; 2], a1: bool, a2: f64) {
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        assert!(
            g1 != g2,
            "DCM2_dm_update_help_points (0x395280) with one geometry at the two ends comes with task G.7"
        );
        let data = self.d_nodes[d].data;
        let root = self.d_nodes[d].circle_roots[1];
        let globals = self.bond_globals();
        let view = globals.view;
        let tol = PointTolerances {
            linear: self.globals.resolutions.linear,
            accuracy: globals.accuracy,
            prepare_undone: self.globals.prepare_undone,
            circle_help_points: globals.circle_help_points,
        };
        let (bg1, bg2) = (self.bond_geometry(g1), self.bond_geometry(g2));
        let new = |g: &BondGeometry| {
            HelpVector::new(g.kind).unwrap_or_else(|| {
                panic!(
                    "DCM2_dm_update_help_points (0x395280) of the geometry type {} with no help vector comes with \
                     task G.7",
                    g.kind.0
                )
            })
        };
        let (mut v1, mut v2) = (new(&bg1), new(&bg2));
        if !a1 {
            // The label 10 of the decompiled text: a result 0 changes no help point.
            if failed_dimension_points(&bg1, &bg2, &data, root, &mut v1, &mut v2, &view, tol) == 0 {
                return;
            }
            self.set_vector_help_points(d, available, [v1, v2]);
            return;
        }
        let result = correct_dimension_points(&bg1, &bg2, &data, root, a2, &mut v1, &mut v2, &view, tol);
        assert!(
            result != 0,
            "DCM2_get_improved_dimension_points in DCM2_dm_update_help_points (0x395280) of the help vectors comes \
             with task G.7"
        );
        self.set_vector_help_points(d, available, [v1, v2]);
    }

    /// The label 6 of `DCM2_dm_update_help_points` (0x395280) for two help vectors: for end 0, then end 1, if the end
    /// is available, `unlock_for_compute` (0x386470) and `DCM2_dim_end::set_help_point` (0x389850) with `vector(true)`
    /// of the help vector of the end. Refer to [`Self::update_vector_help_points`]. O(1).
    ///
    /// # Panics
    ///
    /// For an available end with no help vector (task G.7).
    fn set_vector_help_points(&mut self, d: Id<DNode>, available: [bool; 2], help: [HelpVector; 2]) {
        let state = self.globals.apply_state;
        let points = help.map(|v| v.vector(state, true));
        for (i, point) in points.into_iter().enumerate() {
            if !available[i] {
                continue;
            }
            let Some(end) = self.d_nodes[d].data.vectors[i].as_mut() else {
                panic!("DCM2_dim_end::set_help_point (0x389850) of an end with no help vector comes with task G.7")
            };
            end.dword_32 = 0;
            if end.dword_28 != 1 {
                end.set_value(state, point);
            }
        }
    }

    /// `DCM2_dim_end::output()` (0x389650) of the help vector end `i` of the d node `d` after an evaluation. O(1).
    ///
    /// 1. +32 of the help object = 0. Slot 14 (`set_parametric_end(0)`, 0x619b80) of a help vector is empty.
    /// 2. Unless option 1038200 is on (the manager globals byte +32 is 0 in the port), `output_help_point_status`
    ///    (0x389420): `frustum_dimension_parameter` (0x386860) gives `false` for a type with a help vector (no
    ///    `requires_parameter`, and not an ellipse). Thus `frustum_dimension_point(first, null)` (0x3860c0) asks the
    ///    callback `dimension_point` for the geometry of the end. If |v − p| > Lg, with v = `vector(true)` of the help
    ///    vector, p the point of the application, and Lg the linear accuracy of the g2 globals of the geometry
    ///    (`comisd` with `setnbe`: a NaN gives no output), the result is 2. Then
    ///    `frustum_output_dimension_point` (0x386040) sends `dimension_point_update` with v
    ///    (`DCM2_frustum_wrapper::dimension_point_update`, 0x55e530).
    /// 3. `update_some_caches_post_evaluation` (0x5a6a10) is `true` in the port (as for a help parameter): slot 6 of
    ///    the help vector (`new_value(DCM2_help_point *)`, 0x619b00) with the help vector itself writes `vector(true)`
    ///    into the base.
    ///
    /// # Panics
    ///
    /// - For an end with no help vector (task G.7).
    /// - For an internal source (data +136) of a d node with no variable (task B.2), for the EQUAL_DISTANCE type 13
    ///   (`equal_distance_dimension_point`, task B.4), and for the PGM frustum (data +120 bit 0x20, task B.3).
    /// - For a `dimension_point` that gives no point (the debug message of 0x3860c0, task G.7).
    pub(crate) fn output_vector_end(&mut self, d: Id<DNode>, i: usize) {
        let state = self.globals.apply_state;
        let Some(end) = self.d_nodes[d].data.vectors[i].as_mut() else {
            panic!("DCM2_dim_end::output (0x389650) of an end with no help vector comes with task G.7")
        };
        end.dword_32 = 0;
        let v = end.vector(state, true);
        // A help point dimension at +136 with a help vector on the geometry of the end (slot 20, `dimension_point(null,
        // g)`, 0x380800) gives the status 0 at once: no callback.
        let sourced = self.d_nodes[d].data.vector_source[i].is_some();
        if !sourced && !self.globals.options.flag(crate::options::keys::VTK_FRUSTUM_MODE) {
            let data = &self.d_nodes[d].data;
            assert!(
                data.internal_source.is_none() || self.dimension_has_variable(d),
                "output_help_point_status (0x389420) with an internal source (+136) comes with task B.2"
            );
            assert!(
                data.kind != ConstraintKind::EQUAL_DISTANCE,
                "equal_distance_dimension_point of frustum_dimension_point (0x3860c0) comes with task B.4"
            );
            assert!(
                data.flags & VALUE_ARGUMENT == 0,
                "the PGM frustum of DCM2_frustum_wrapper::dimension_point (0x55e490) comes with task B.3"
            );
            let g_app = self.geometry(self.bonds[self.d_nodes[d].bonds[i]].g_node).app;
            let ad = self.d_nodes[d].app;
            let Some([x, y]) = self.app.dimension_point(ad, g_app) else {
                panic!(
                    "the debug message \"dimension_point should return DCM_TRUE and a position\" of \
                     frustum_dimension_point (0x3860c0) in DCM2_dim_end::output comes with task G.7"
                )
            };
            if !jbe((v - Vec2::new(x, y)).length(), self.globals.linear_accuracy) {
                self.app.dimension_point_update(ad, g_app, [v.x, v.y]);
            }
        }
        if let Some(end) = self.d_nodes[d].data.vectors[i].as_mut() {
            let base = end.vector(state, true);
            end.new_vector(base);
        }
    }
}

#[cfg(test)]
mod tests;
