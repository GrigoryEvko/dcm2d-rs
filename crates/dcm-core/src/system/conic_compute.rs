//! The regenerate and the output of a conic at the end of a solve: `DCM2_conic_g_node_data::regenerate_spline_or_conic`
//! (slot 30 of the node data, 0x310110), `apply_external_shape_change` (0x30fd90), and `output_changed_conic`
//! (0x30fa70), from `regenerate_all_splines_and_conics` (0x636040) in `tidy_up` (refer to
//! [`super::spline_regenerate`]).
//!
//! `gdb` measured the seed 295 of the `api` profile (step 28, the state 4): the free control point 2 of the flexible
//! conic has a transform that is not the identity, thus `output_changed_conic` gives `conic_changed` before the
//! `transform` callback of the point.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::System;
use super::conic::{Con2d, INTER, PREVIOUS};
use super::nodes::{FixedState, GNode};
use crate::model::arena::Id;
use crate::model::list::nodes_of;

impl Con2d {
    /// `DCM2_con_2d::identical_to_acc(mg, g2, other)` (0x2ff120) of the reference `self`: `false` if the numbers of
    /// control points differ, or if a control point i of `self` minus the control point i of `other` is longer than
    /// `lg` (the g2 globals +88, `comisd` with `ja`, thus a NaN length is not a difference). Else the result is
    /// E > |rho − rho of `other`|, with E the relative resolution (manager globals +104). O(n) in the control points.
    #[must_use]
    pub fn identical_to_acc(&self, other: &Self, relative: f64, lg: f64) -> bool {
        let n = self.curve.points.len();
        if n != other.curve.points.len() {
            return false;
        }
        let moved =
            (0..n).any(|i| (self.curve.conic_control_point(i) - other.curve.conic_control_point(i)).length() > lg);
        !moved && relative > (self.curve.rho - other.curve.rho).abs()
    }
}

impl<F: Application> System<F> {
    /// The position of the control g node `cp` of a conic: slot 169 of its geometry (`value(true)`), the cached point
    /// with the transform of the apply state. O(1).
    ///
    /// # Panics
    ///
    /// If the cache of `cp` is not a point.
    pub(crate) fn conic_control_value(&self, cp: Id<GNode>) -> Vec2 {
        match self.cached_value(cp) {
            Some(crate::model::geometry::GeometryValue::Point { position }) => self.transformed_position(cp, position),
            other => panic!("the control g node of a conic has the cache {other:?}, not a point"),
        }
    }

    /// The conic steps of `DCM2_conic_g_node_data::invert_transform` (slot 19 of the node data, 0x308690), or with
    /// `last_step` of `invert_transform_last_step` (slot 20, 0x3083b0), after the base function of
    /// `DCM2_g_node_data`. O(n) in the control points, plus the bonds of `a_regenerated_parametric`.
    ///
    /// `in_configuring_workflow` (0x63cb30) is false for the base manager, thus the shape changer is not read. If
    /// `a_regenerated_parametric(g, false)` is true, the conic of the original (slot 63) gets `DCM2_conic::undo`
    /// (0x307310), or `undo_last_step` (0x307370) with `last_step`: refer to `conic_undo`.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::a_regenerated_parametric`].
    pub fn conic_invert_transform(&mut self, g: Id<GNode>, last_step: bool) {
        if self.a_regenerated_parametric(g, false) {
            let original = self.split_original(g);
            self.conic_undo(original, if last_step { INTER } else { PREVIOUS });
        }
    }

    /// `DCM2_conic_g_node_data::regenerate_spline_or_conic(a1, a2)` (slot 30 of the node data, 0x310110) of the conic
    /// `g`: `true` for a conic that is not a regenerated parametric (`a_regenerated_parametric(false)`), else
    /// [`Self::conic_apply_external_shape_change`] of the original of `g` (slot 62, then slot 69 of its node data).
    /// O(n) in the control points.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::conic_apply_external_shape_change`].
    pub(crate) fn conic_regenerate_spline_or_conic(&mut self, g: Id<GNode>, a1: bool, a2: bool) -> bool {
        if !self.a_regenerated_parametric(g, false) {
            return true;
        }
        let original = self.split_original(g);
        self.conic_apply_external_shape_change(original, a1, a2)
    }

    /// `DCM2_conic_g_node_data::apply_external_shape_change(a1, a2)` (0x30fd90) of the conic `g`. The result is `true`.
    /// O(n) in the control points and the p nodes of `g`.
    ///
    /// 1. The rho variable (node data +40) gives its value (`DCM2_variable::value(true)`) to slot 155
    ///    (`set_bezier_rho`).
    /// 2. Each control g node that is not null (slot 33, from 0 to `conic_n_points`) gives its position (slot 169,
    ///    [`Self::conic_control_value`]) to slot 160 (`conic_update_control_point`). `a1` has no effect.
    /// 3. Slot 161 ([`Self::update_conic_geometry`]).
    /// 4. In an apply state other than 0: `DCM2_g_node::zero_transforms(flag, true, true)` (0x8fd790), refer to
    ///    [`Self::zero_all_transforms`].
    /// 5. With `a2`: [`Self::output_changed_conic`], then slot 45 of the original of `g` (`update_cache(false, true,
    ///    true, 0)`, [`Self::update_g_cache`]), and `DCM2_conic::update_shape_derived_data` (0x3068a0) of its conic.
    ///    That function only gives the parameter accuracy, the bounds, and the extensions, which the port does not keep
    ///    (the limits of a conic with no extension are 1 and 0). Then `gather_offset_tree(stack, true, false)` gives
    ///    `g` only, and each fixed p node (+248 is 0) of the p node list of `g` (slot 27, +184), from the head, gets
    ///    [`Self::update_locked_hp`].
    ///
    /// # Panics
    ///
    /// For a split conic (task C.1et), and for the stops of the called functions.
    pub(crate) fn conic_apply_external_shape_change(&mut self, g: Id<GNode>, _a1: bool, a2: bool) -> bool {
        assert!(
            self.split_original(g) == g && self.split_child(g).is_none(),
            "DCM2_conic_g_node_data::apply_external_shape_change (0x30fd90) of a split conic comes with task C.1et"
        );
        if let Some(v) = self.conic(g).rho_variable {
            let value = self.rho_value(v);
            let relative = self.globals.resolutions.relative;
            self.conic_mut(g).set_bezier_rho(value, relative);
        }
        let nodes = self.conic(g).control_nodes.clone();
        let n = self.conic(g).n_points();
        for (i, cp) in nodes.into_iter().enumerate().take(n) {
            let Some(cp) = cp else { continue };
            let p = self.conic_control_value(cp);
            self.conic_mut(g).active_mut().curve.conic_update_control_point(i, p);
        }
        self.update_conic_geometry(g);
        if self.globals.apply_state.0 != 0 {
            self.zero_all_transforms(g);
        }
        if !a2 {
            return true;
        }
        let _ = self.output_changed_conic(g);
        self.update_g_cache(g, true, 0);
        if let Some(&list) = self.p_nodes.by_g.get(&g) {
            for p in nodes_of(&self.p_nodes.nodes, &self.p_nodes.lists, list) {
                if self.p_nodes.nodes[p].fixed == FixedState::FIXED {
                    self.update_locked_hp(p);
                }
            }
        }
        true
    }

    /// `DCM2_conic_g_node_data::output_changed_conic()` (0x30fa70) of the conic `g`. O(n) in the control points.
    ///
    /// The conic changed if one of these conditions is true, in this sequence:
    ///
    /// 1. A control g node (slot 33, not null) has a transform in the apply state (`DCM2_geometry::transform`) that is
    ///    not the identity to E (manager globals +104) and Lg (g2 globals +88) (`am_i_identity`).
    /// 2. The flag 0x20 of g node +488 with a shape changer (node data +72): the port makes no shape changer.
    /// 3. The transform of the scalar freedom of the rho variable (`DCM2_scalar_freedom::transform`) has an absolute
    ///    value more than E.
    /// 4. The reference cache of the original (slot 62) is not [`Con2d::identical_to_acc`] to a new cache of its conic
    ///    (`DCM2_con_2d(conic, null)`, 0x2fecf0: [`Self::reload_con_2d`]). The states 4, 5, 8, and 13 (the mask
    ///    0x2130) use "inter" if the g2 globals byte +136 ([`super::Globals::prepare_undone`]) is clear. The other
    ///    cases use "previous".
    ///
    /// A change gives `DCM2_gm_apply_shape_change(conic, false)` (0x5c89d0): for a geometry with the application
    /// frustum (the bit 0 of +32), `conic_changed` (slot 56 of the frustum) with the application pointer of the conic.
    /// A system node has no application frustum, thus no callback.
    ///
    /// The original gives no result. The result of the port is `true` if the callback ran.
    pub(crate) fn output_changed_conic(&mut self, g: Id<GNode>) -> bool {
        let r = self.globals.resolutions;
        let (state, lg) = (self.globals.apply_state, self.globals.linear_accuracy);
        let conic = self.conic(g);
        let n = conic.n_points();
        let transformed = conic.control_nodes.iter().take(n).flatten().any(|&cp| {
            !self
                .geometry(cp)
                .slots
                .read(state, r.angular, r.relative)
                .am_i_identity(r.relative, lg)
        });
        let rho_moved = || {
            conic.rho_variable.is_some_and(|v| {
                let rho = self.g_nodes[v]
                    .rho_variable
                    .as_deref()
                    .expect("the g node is a rho variable");
                crate::model::scalar_freedom::transform(&rho.transforms, state).abs() > r.relative
            })
        };
        let shape_moved = || {
            let original = self.split_original(g);
            let inter = matches!(state.0, 4 | 5 | 8 | 13) && !self.globals.prepare_undone;
            let reference = &self.conic(original).copies[if inter { INTER } else { PREVIOUS }];
            let mut current = Con2d::new(r.relative, r.linear, r.angular);
            self.reload_con_2d(original, &mut current);
            !reference.identical_to_acc(&current, r.relative, lg)
        };
        let changed = (transformed || rho_moved() || shape_moved()) && !self.system_node(g);
        if changed {
            let app = self.geometry(g).app;
            self.send_frustum_reads();
            self.app.conic_changed(app);
        }
        changed
    }
}
