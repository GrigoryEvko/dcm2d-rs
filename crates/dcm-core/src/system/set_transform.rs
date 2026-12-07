//! Slot 236 (`transform_geometry(T, false)`) of the scalable sets (task C.1jf): the scalable set
//! (`DCM2_scalable_set_g_node::transform_geometry`, 0x73bb40) and the uni- and the bi-scalable sets
//! (`DCM2_ani_scalable_set_g_node::transform_geometry`, 0x276050).
//!
//! The two functions first restrict the scale of a copy T' of T (`restrict_scaling_on_transform`). Then:
//!
//! - The scalable set changes T' for its fixed freedoms (`modify_transform_for_fixed`, 0x737df0). Each free member
//!   gets the scale transform of T' (`scale_transform_geometry`, 0x5916e0), the set gets the base function with T',
//!   and slot 226 (`regenerate_parametrics`) walks the members.
//! - The uni- and the bi-scalable set give the base function with T' to the set. Then each free member gets the
//!   transform of the set in the slot of the state (`set_transforms_on_geometry`, 0x275a90), and slot 226 walks the
//!   members.
//!
//! The drag of a set makes internal members in an empty set (refer to the module `set_drag`), thus the jiggle of a
//! dragged set gives a set with members to these functions.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::System;
use super::compute::NOT_GEOMETRY_BITS;
use super::nodes::{FixedState, GNode};
use super::set_node::{DofDescription, SetKind};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::transform::Transform2d;
use crate::model::view::ApplyState;

/// The code (+12) of a `dof_description` that `modify_transform_for_fixed` (0x737df0) does not change.
const DOF_CODE_GENERAL: i32 = 9;

impl<F: Application> System<F> {
    /// Slot 236 of a scalable, a uni-, or a bi-scalable set g node (`transform_geometry(T, false)`). O(m) in the
    /// members, and O(m + l² + p) for the freedoms of a scalable set.
    ///
    /// # Panics
    ///
    /// As [`Self::scale_transform_geometry`],
    /// [`Self::set_scale_transform_on_geometry`], and [`Self::set_regenerate_parametrics`]. Also for an ellipse member
    /// of a scalable set (the g node data +296 of the member gets a direction of the set, task B.3).
    pub(crate) fn scalable_set_transform_geometry(&mut self, set: Id<GNode>, kind: SetKind, t: &Transform2d) {
        let mut t = *t;
        self.restrict_scaling_on_transform(set, &mut t);
        if kind == SetKind::Scalable {
            self.modify_transform_for_fixed(set, &mut t);
            for m in self.set_members(set) {
                if self.g_nodes[m].fixed == FixedState::FIXED || self.a_regenerated_parametric(m, false) {
                    continue;
                }
                self.scale_transform_geometry(m, &t);
                assert!(
                    self.geometry(m).kind != GeometryKind::ELLIPSE,
                    "the ellipse member of DCM2_scalable_set_g_node::transform_geometry (0x73bb40, the g node data \
                     +296) comes with task B.3"
                );
            }
            self.base_transform_geometry(set, &t);
            self.set_regenerate_parametrics(set);
            return;
        }
        self.base_transform_geometry(set, &t);
        let view = self.bond_globals().view;
        let s = self.geometry(set).slots.read(view.state, view.angular, view.epsilon);
        for m in self.set_members(set) {
            if self.g_nodes[m].fixed != FixedState::FIXED && !self.a_regenerated_parametric(m, false) {
                self.set_scale_transform_on_geometry(m, &s);
            }
        }
        self.set_regenerate_parametrics(set);
    }

    /// `restrict_scaling_on_transform(T')` of a scalable set (0x737b10) and of a uni- or a bi-scalable set (0x275900).
    /// O(1).
    ///
    /// The function reads the transform C of the set two times: the transform of the state (`get_transform`,
    /// [`TransformSlots::read`]), then the transform id of the state (the tables `CSWTCH_804` and `CSWTCH_1480` at
    /// 0xba1248 and 0xba1220 give the slot S(state)) into the same transform with `operator=`. After each read it calls
    /// `adjust_to_prevent_degenerate_result(C, A, 100·A, T')` (0xb1b090), with A the angular resolution (the manager
    /// globals +96). That function returns if C has a scale that is not invertible to A. Else it calls slot 14 of the
    /// scale of T' with the scale of C ([`Scale::bound_product_away_from_degeneracy`]). The scale of kind 0 changes
    /// nothing. Measured with `gdb` in the `wide` model 15111: the jiggled transform of a dragged uni-scalable set has
    /// a scale of kind 0.
    ///
    /// [`TransformSlots::read`]: crate::model::view::TransformSlots::read
    /// [`Scale::bound_product_away_from_degeneracy`]: crate::model::transform::Scale::bound_product_away_from_degeneracy
    fn restrict_scaling_on_transform(&self, set: Id<GNode>, t: &mut Transform2d) {
        let view = self.bond_globals().view;
        let angular = self.globals.resolutions.angular;
        let minimum = angular * 100.0;
        let slots = &self.geometry(set).slots;
        let adjust = |c: &Transform2d, t: &mut Transform2d| {
            if c.scale.kind() == 0 || c.scale.is_invertible(angular) {
                t.scale.bound_product_away_from_degeneracy(&c.scale, minimum);
            }
        };
        let mut c = slots.read(view.state, view.angular, view.epsilon);
        adjust(&c, t);
        c.copy_from(&slots.slots[view.state.slot()]);
        adjust(&c, t);
    }

    /// `DCM2_scalable_set_g_node::modify_transform_for_fixed(T')` (0x737df0): remove from T' the motions that the fixed
    /// members of the set do not let the set make. O(m + l² + p).
    ///
    /// R is the result of `analyse_symmetries` (the freedoms that the members leave), and F starts as {0, 0, 0, 1}.
    /// If R has a freedom, a set that is not fixed (+140 is not 0) gets F = `analyse_fixed_dofs(set, true)` and
    /// R − F (`dof_description::operator-=`, 0x968eb0, the three counts). A fixed set gets R = {0, 0, 0, 1}. Then:
    ///
    /// 1. F with the code 9 (+12): no change.
    /// 2. F and R with the same counts: T' becomes the identity.
    /// 3. R with two scales and F with one scale: with a fixed line member (`fixed_axis`, 0x734390), the translation
    ///    of T' loses its part across that line.
    /// 4. Else, if the translations or the rotations differ and the scales agree: with a fixed member
    ///    (`fixed_centre`, 0x7344b0), T' gets a translation that keeps the position of that member where the rotation
    ///    and the scale of T' put it.
    fn modify_transform_for_fixed(&self, set: Id<GNode>, t: &mut Transform2d) {
        let mut remaining = self.analyse_symmetries(set);
        let mut fixed = DofDescription {
            translations: 0,
            rotations: 0,
            scales: 0,
            word_12: 1,
        };
        if remaining.total() != 0 {
            if self.g_nodes[set].fixed == FixedState::FIXED {
                remaining = fixed;
            } else {
                fixed = self.analyse_fixed_dofs(set, true);
                remaining.translations = remaining.translations.wrapping_sub(fixed.translations);
                remaining.rotations = remaining.rotations.wrapping_sub(fixed.rotations);
                remaining.scales = remaining.scales.wrapping_sub(fixed.scales);
            }
        }
        if fixed.word_12 == DOF_CODE_GENERAL {
            return;
        }
        let translations_differ = fixed.translations != remaining.translations;
        let rotations_differ = fixed.rotations != remaining.rotations;
        if !translations_differ && !rotations_differ && fixed.scales == remaining.scales {
            t.set_identity();
            return;
        }
        if remaining.scales == 2 && fixed.scales == 1 {
            if let Some(axis) = self.set_fixed_axis(set) {
                let n = Vec2::new(axis.y, -axis.x);
                let across = t.translation().dot(n);
                t.then_translate(-(n * across));
            }
            return;
        }
        if (!rotations_differ && !translations_differ) || fixed.scales != remaining.scales {
            return;
        }
        if let Some(c) = self.set_fixed_centre(set) {
            let x = (c.y * t.s) + (c.x * t.c);
            let y = (c.y * t.c) + (c.x * (-t.s));
            let (x, y) = t.scale.apply(x, y);
            t.then_translate(c - Vec2::new(x, y));
        }
    }

    /// `DCM2_non_rigid_set::fixed_centre` (0x7344b0): the position (slot 169, `value(true)`) of the first fixed member
    /// (+140 is 0), from the head of the member list. O(m).
    pub(super) fn set_fixed_centre(&self, set: Id<GNode>) -> Option<Vec2> {
        let view = self.bond_globals().view;
        self.set_members(set)
            .into_iter()
            .find(|&m| self.g_nodes[m].fixed == FixedState::FIXED)
            .map(|m| self.bond_geometry(m).value(&view))
    }

    /// `DCM2_non_rigid_set::fixed_axis` (0x734390): the direction (slot 52 with `(true, true)`) of the first fixed line
    /// member (+140 is 0), from the head of the member list. O(m).
    pub(super) fn set_fixed_axis(&self, set: Id<GNode>) -> Option<Vec2> {
        let view = self.bond_globals().view;
        self.set_members(set)
            .into_iter()
            .find(|&m| self.g_nodes[m].fixed == FixedState::FIXED && self.geometry(m).kind == GeometryKind::LINE)
            .map(|m| self.bond_geometry(m).line_direction(&view, true, true))
    }

    /// `DCM2_g_node::scale_transform_geometry(T, false)` (0x5916e0): for a geometry type with no bit of 0xA703800,
    /// `DCM2_geometry::apply_scale_transform(T, false)` (0x5b58f0). O(1).
    ///
    /// A copy V of T loses its scale ([`Self::scale_free_copy`] with the transformed values). Then slot 38
    /// (`apply_transform(V, false)`, [`Self::gm_transform`]) applies V.
    ///
    /// # Panics
    ///
    /// As [`Self::convert_from_scale`].
    pub(crate) fn scale_transform_geometry(&mut self, g: Id<GNode>, t: &Transform2d) {
        if self.geometry(g).type_bit & NOT_GEOMETRY_BITS != 0 {
            return;
        }
        let v = self.scale_free_copy(g, t, false);
        self.gm_transform(g, &v);
    }

    /// `DCM2_g_node::set_scale_transform_on_geometry(S, false)` (0x591700): for a geometry type with no bit of
    /// 0xA703800, `DCM2_geometry::set_scale_transform(S, false)` (0x5b5990). O(1).
    ///
    /// A copy V of S loses its scale ([`Self::scale_free_copy`] with the cached values: `set_scale_transform` calls
    /// slot 39 with 1). Then the state selects the slot that gets V (`operator=`): the state 4 writes slot 0 with V ∘
    /// inverse(slot 1), the state 5 writes slot 2 with V ∘ inverse(slot 1), and each other state writes V into slot
    /// S(state).
    ///
    /// # Panics
    ///
    /// As [`Self::convert_from_scale`].
    pub(super) fn set_scale_transform_on_geometry(&mut self, g: Id<GNode>, s: &Transform2d) {
        if self.geometry(g).type_bit & NOT_GEOMETRY_BITS != 0 {
            return;
        }
        let v = self.scale_free_copy(g, s, true);
        let view = self.bond_globals().view;
        let slots = &mut self.geometry_mut(g).slots;
        let target = match view.state.0 {
            4 => Some(0),
            5 => Some(2),
            _ => None,
        };
        if let Some(k) = target {
            let mut composed = slots.slots[1].inverse(view.epsilon);
            v.compose_onto(&mut composed, view.angular, view.epsilon, false);
            slots.slots[k].copy_from(&composed);
        } else {
            slots.slots[view.state.slot()].copy_from(&v);
        }
    }

    /// The copy of a transform in `apply_scale_transform` (`untransformed` false) and `set_scale_transform`
    /// (`untransformed` true). O(1).
    ///
    /// A scale that is not the identity to the manager globals +104 (slot 17) first gets geometry slot 39
    /// (`convert_from_scale(V, untransformed)`, [`Self::convert_from_scale`]). Then the scale of the copy goes if it is
    /// the identity (`remove_scale_trf`, 0xb1a9d0).
    ///
    /// # Panics
    ///
    /// As [`Self::convert_from_scale`].
    fn scale_free_copy(&self, g: Id<GNode>, t: &Transform2d, untransformed: bool) -> Transform2d {
        let epsilon = self.bond_globals().view.epsilon;
        let mut v = *t;
        if v.scale.kind() != 0 && !v.scale.is_identity(epsilon) {
            self.convert_from_scale(g, &mut v, untransformed);
        }
        v.remove_scale_trf(epsilon);
        v
    }

    /// Geometry slot 39, `convert_from_scale(T, untransformed)`: replace the scale of T with a rigid motion that moves
    /// the geometry of `g` to the same place. O(1).
    ///
    /// The position comes from the cached value with `untransformed`, else from the value in the present state. E is
    /// the manager globals +104, A +96, and L +88.
    ///
    /// - A point (`DCM2_point::convert_from_scale`, 0x5b8350): [`Transform2d::simplify_at_point`] at the position.
    /// - A line (`DCM2_line::convert_from_scale`, 0x5b7ce0): a scale of kind 0 or 1, or a scale that is isotropic to E
    ///   (slot 18), gives [`Transform2d::simplify_at_point`] at the base point. Else
    ///   [`Transform2d::simplify_along_line`] with the base point and the direction (slot 52, normalised).
    /// - The sets and the types 11 and 13 to 15 do not change T (`DCM2_geometry::convert_from_scale`, 0x5b3510), and
    ///   the circular pattern (17) sets T to the identity.
    ///
    /// # Panics
    ///
    /// For the other types (the fixed-radius circles, the curves, the linear pattern, and the offsets):
    /// task K.5.
    fn convert_from_scale(&self, g: Id<GNode>, t: &mut Transform2d, untransformed: bool) {
        let mut view = self.bond_globals().view;
        if untransformed {
            view.state = ApplyState(0);
        }
        let geometry = self.bond_geometry(g);
        let r = self.globals.resolutions;
        match geometry.kind.0 {
            0 => t.simplify_at_point(geometry.value(&view), view.epsilon),
            1 => {
                let base = geometry.line_base_point(&view);
                if t.scale.kind() <= 1 || t.scale.is_isotropic_to(view.epsilon) {
                    t.simplify_at_point(base, view.epsilon);
                } else {
                    let direction = geometry.line_direction(&view, !untransformed, true);
                    t.simplify_along_line(base, direction, r.linear, r.angular, view.epsilon);
                }
            }
            // `DCM2_circle::convert_from_scale` (0x5b92a0): the centre (slot 53) and the radius (slot 54) in the view,
            // then `DCM2_simplify_transform::circle` with Lg (g2 globals +88).
            2 => t.simplify_circle(
                geometry.value(&view),
                geometry.radius(&view),
                self.globals.linear_accuracy,
            ),
            // `DCM2_ellipse::convert_from_scale` (0x43f600): the centre and the two radii in the view (the cached
            // values with `untransformed`), then `DCM2_simplify_transform::ellipse` with Lg.
            3 => {
                let transformed = !untransformed;
                t.simplify_ellipse(
                    geometry.ellipse_centre(&view, transformed),
                    geometry.ellipse_major_radius(&view, transformed),
                    geometry.ellipse_minor_radius(&view, transformed),
                    self.globals.linear_accuracy,
                );
            }
            7..=11 | 13..=15 => {}
            17 => t.set_identity(),
            kind => panic!("convert_from_scale (geometry slot 39) of the type {kind} comes with task K.5"),
        }
    }

    /// Slot 226 of a scalable, a uni-, or a bi-scalable set (`regenerate_parametrics`): `DCM2_set_g_node`
    /// (0x95ccd0) acts only on a free member (+140 is not 0) with `a_regenerated_parametric(false)`. The uni-scalable
    /// set (0x73a550) then calls `update_scale_direction_from_set` (0x73a350), which also acts only for such a member.
    /// O(m).
    ///
    /// # Panics
    ///
    /// For such a member: `regenerate_during_compute` and the field +296 of the member come with task B.3.
    pub(crate) fn set_regenerate_parametrics(&self, set: Id<GNode>) {
        let regenerated = self
            .set_members(set)
            .into_iter()
            .any(|m| self.g_nodes[m].fixed != FixedState::FIXED && self.a_regenerated_parametric(m, false));
        assert!(
            !regenerated,
            "regenerate_parametrics (slot 226, 0x95ccd0) of a regenerated parametric member of a scalable set comes \
             with task B.3"
        );
    }
}
