//! The rotational freedom of a line or an ellipse: `DCM2_check_if_rotating` (0x42a070), the centre of the rotation
//! (`DCM2_find_matching_rot_centre`, 0x41dd70), `line_rotates_about_para` (0x41c9e0), and the translation that
//! stays after a rotation (`DCM2_find_line_trans_dir`, 0x429780, and `DCM2_trans_remains_after_rot`, 0x429f60).
//!
//! The jiggled compute leaves a second position of each free geometry in the jiggled state (5 or 6). If the line (or
//! the major axis of the ellipse) of the normal state and of the jiggled state are not the same and not parallel, the
//! geometry rotates. A support whose centre keeps its distance to the line in the two states, and after whose
//! rotation no translation stays, is the centre of the rotation.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::matching::{normalised, perpendicular};
use crate::branch::jbe;
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::construct::identical::identical;
use crate::construct::midstar::lines_intersect;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::GeometryKind;
use crate::model::view::ApplyState;
use crate::system::System;
use crate::system::nodes::GNode;

/// The geometry types with a line: the line (1) and the ellipse (3), the test `(type & 0xFFFFFFFD) == 1`.
const fn has_line(kind: GeometryKind) -> bool {
    kind.0 & !2 == 1
}

/// The types of a support with a centre in `DCM2_find_matching_rot_centre`: 2, and 0, 3, and 12 (the bit test of
/// 0x1009 for a type of 12 or less, an unsigned compare).
fn has_rot_centre(kind: GeometryKind) -> bool {
    kind.0 == 2 || u32::try_from(kind.0).is_ok_and(|t| t <= 12 && (0x1009_u32 >> t) & 1 != 0)
}

impl<F: Application> System<F> {
    /// The view of the present g2 globals in the apply state `state`. O(1).
    fn dof_view(&self, state: ApplyState) -> ViewContext {
        let mut view = self.bond_globals().view;
        view.state = state;
        view
    }

    /// `DCM2_check_if_rotating(geometry)` (0x42a070) of the geometry of `g`: `true` if a line or an ellipse rotates in
    /// the jiggle. O(1).
    ///
    /// The types other than 1 and 3 give `false`. In the normal state (0 or 4, [`Self::at_normal_dof`]) and in the
    /// jiggled state (5 or 6, [`Self::at_jiggled_dof`]), the direction (slot 172, `direction(true, true)`) and then
    /// the position (slot 169, `value(true)`) make a `DCM2_line` (0x5c9c10). If the two lines are identical
    /// (`DCM2_geometry::identical(l1, l2, L, A, false)`), the result is `false`. Else the result is
    /// `DCM2_lines_intersect(l1, l2)` (0x5caa30): the two lines are not parallel.
    pub(super) fn check_if_rotating(&self, g: Id<GNode>) -> bool {
        if !has_line(self.geometry(g).kind) {
            return false;
        }
        let line_in = |state: ApplyState| {
            let view = self.dof_view(state);
            let geometry = self.bond_geometry(g);
            let direction = geometry.direction(&view);
            let point = geometry.value(&view);
            BondGeometry::new(GeometryKind::LINE, GeometryValue::Line { point, direction })
        };
        let normal = line_in(self.at_normal_dof());
        let jiggled = line_in(self.at_jiggled_dof());
        let view = self.dof_view(self.at_jiggled_dof());
        let r = &self.globals.resolutions;
        if identical(&normal, &jiggled, r.linear, r.angular, false, &view) {
            return false;
        }
        lines_intersect(&normal, &jiggled, &view).is_some()
    }

    /// `DCM2_find_line_values(g, state, &point, &direction)` (0x41dcb0): for a line or an ellipse, the position (slot
    /// 169) and then the direction (slot 172) in the state. Each other type gives `None`. O(1).
    fn find_line_values(&self, g: Id<GNode>, state: ApplyState) -> Option<(Vec2, Vec2)> {
        if !has_line(self.geometry(g).kind) {
            return None;
        }
        let view = self.dof_view(state);
        let geometry = self.bond_geometry(g);
        let point = geometry.value(&view);
        Some((point, geometry.direction(&view)))
    }

    /// `DCM2_find_matching_rot_centre(g, singles, &centre)` (0x41dd70): the centre of a single support that keeps its
    /// distance to the line of `g` in the jiggle. O(s) in the supports.
    ///
    /// The line values of `g` in the normal state (p0, d0) and in the jiggled state (p1, d1) give the unit normals
    /// n0 = `!normalised(d0)` and n1 = `!normalised(d1)`, with `!v = (v.y, −v.x)`. For each support from the head with
    /// a centre (the types 0, 2, 3, and 12), c is its position (slot 169) in the normal state, and
    /// `k = ||(c − p0) · n0| − |(c − p1) · n1||`. A support with `(10·A)·4 > k` (A the linear accuracy of the g2
    /// globals, +88, a NaN skips) and no translation after the rotation (not [`Self::trans_remains_after_rot`]) is a
    /// match. A match replaces the kept centre, unless a centre is kept, `L <= |centre − c|` (L the linear
    /// resolution), and the kept k is not more than this k (`jbe`, thus a NaN keeps the centre).
    pub(super) fn find_matching_rot_centre(&self, g: Id<GNode>, singles: &[Id<GNode>]) -> Option<Vec2> {
        let (p0, d0) = self.find_line_values(g, self.at_normal_dof())?;
        let (p1, d1) = self.find_line_values(g, self.at_jiggled_dof())?;
        let mut best: Option<(Vec2, f64)> = None;
        for &s in singles {
            if !has_rot_centre(self.geometry(s).kind) {
                continue;
            }
            let c = self.dof_value(s, self.at_normal_dof());
            let limit = self.globals.linear_accuracy;
            let n0 = perpendicular(normalised(d0));
            let n1 = perpendicular(normalised(d1));
            let first = (c - p0).dot(n0);
            let second = (c - p1).dot(n1).abs();
            let k = (first.abs() - second).abs();
            // `comisd (10·A)·4, k` with `jbe`: a NaN skips.
            if jbe((limit * 10.0) * 4.0, k) || self.trans_remains_after_rot(g, c) {
                continue;
            }
            let keep = best.is_some_and(|(centre, kept)| {
                jbe(self.globals.resolutions.linear, (centre - c).length()) && jbe(kept, k)
            });
            if !keep {
                best = Some((c, k));
            }
        }
        best.map(|(centre, _)| centre)
    }

    /// `DCM2_trans_remains_after_rot(geometry, centre)` (0x429f60): `|t| >= L` with t the translation of
    /// [`Self::find_line_trans_dir`] and L the linear resolution. `setnb`: a NaN gives `false`. O(1).
    pub(super) fn trans_remains_after_rot(&self, g: Id<GNode>, centre: Vec2) -> bool {
        self.find_line_trans_dir(g, centre).length().abs() >= self.globals.resolutions.linear
    }

    /// `DCM2_find_line_trans_dir(geometry, centre)` (0x429780): the translation of the point `centre` from the state
    /// 1 to the state 2 of the geometry of `g`. O(1).
    ///
    /// T1 and T2 are the transforms of the geometry in the states 1 and 2 (`DCM2_geometry::transform`). The inverse of
    /// T1 (`set_inverse` with E, the relative resolution) becomes `T2 ∘ T1⁻¹` (`DCM2_transform_2d::apply(B, A, E,
    /// false)`). The result is its displacement of `centre` (`translation(centre)`, 0xb1a740). For a line, the result
    /// becomes its part along the normal of the line: with d the direction of the line in the jiggled state (slot
    /// 52, `line_direction(true, true)`) and `u = D3U_normalise(d.y, −d.x)`, the result is `(t · u)·u`.
    ///
    /// # Panics
    ///
    /// For a transform of the state 1 with a kind-2 scale (the inverse of [`crate::model::transform::Transform2d`]).
    pub(super) fn find_line_trans_dir(&self, g: Id<GNode>, centre: Vec2) -> Vec2 {
        let r = &self.globals.resolutions;
        let geometry = self.bond_geometry(g);
        let t1 = geometry.transform(&self.dof_view(ApplyState(1)));
        let t2 = geometry.transform(&self.dof_view(ApplyState(2)));
        let mut relative = t1.inverse(r.relative);
        t2.compose_onto(&mut relative, r.angular, r.relative, false);
        let t = relative.translation_at(centre);
        if geometry.kind != GeometryKind::LINE {
            return t;
        }
        let d = geometry.line_direction(&self.dof_view(self.at_jiggled_dof()), true, true);
        let u = Vec2::new(d.y, -d.x).normalised();
        let k = t.dot(u);
        Vec2::new(k * u.x, k * u.y)
    }

    /// `line_rotates_about_para(g, singles)` (0x41c9e0): `true` if a line rotates about a parametric support. Each
    /// other type gives `false`. O(s) in the supports.
    ///
    /// The base point p (slot 51) and the direction d (slot 52 with `(true, true)`) of the line are read in the normal
    /// state (p0, d0) and then in the jiggled state (p1, d1). A support that is not a parametric curve
    /// (`DCM2_geom_is_parametric_curve`) is skipped. For each parametric support S, `store_all_bonds(S, stack,
    /// null)` gives its bonds, read from the top. For each bond, `DCM2_parameter_data` in the normal state gives
    /// q0 and u0, and in the jiggled state q1 and u1 ([`Self::parameter_data`]); a bond with no help parameter is
    /// skipped. The result is `true` for the first bond with L > ||(q0 − p0) × d0| − |(q1 − p1) × d1|| and A >
    /// ||u0 × d0| − |u1 × d1||, with L and A the linear (+88) and angular (+96) resolutions of the manager globals
    /// (`comisd` with `jbe`: a NaN does not match). A bond whose dimension data gives 1 for slot 6 (`single_geometry`)
    /// is skipped. O(s·b) for s supports and b bonds of each support.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::parameter_data`].
    pub(super) fn line_rotates_about_para(&self, g: Id<GNode>, singles: &[Id<GNode>]) -> bool {
        if self.geometry(g).kind != GeometryKind::LINE {
            return false;
        }
        let geometry = self.bond_geometry(g);
        let (normal, jiggled) = (self.at_normal_dof(), self.at_jiggled_dof());
        let line_in = |state: ApplyState| {
            let view = self.dof_view(state);
            (
                geometry.line_base_point(&view),
                geometry.line_direction(&view, true, true),
            )
        };
        let (p0, d0) = line_in(normal);
        let (p1, d1) = line_in(jiggled);
        let r = &self.globals.resolutions;
        singles.iter().filter(|&&s| self.an_alias_parametric(s)).any(|&s| {
            let mut stack = Vec::new();
            self.store_all_bonds_of_node(s, None, &mut stack);
            stack.into_iter().rev().any(|h| {
                if self.d_nodes[self.bonds[h].d_node].data.single_geometry {
                    return false;
                }
                let Some(a) = self.parameter_data(h, normal) else {
                    return false;
                };
                let Some(b) = self.parameter_data(h, jiggled) else {
                    return false;
                };
                let offsets = ((a.position - p0).cross(d0).abs() - (b.position - p1).cross(d1).abs()).abs();
                let angles = (a.direction.cross(d0).abs() - b.direction.cross(d1).abs()).abs();
                r.linear > offsets && r.angular > angles
            })
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_rotation_types_are_the_line_and_the_ellipse() {
        let kinds: Vec<i32> = (0..28).filter(|&t| has_line(GeometryKind(t))).collect();
        assert_eq!(kinds, [1, 3]);
        let centres: Vec<i32> = (-1..28).filter(|&t| has_rot_centre(GeometryKind(t))).collect();
        assert_eq!(centres, [0, 2, 3, 12]);
    }

    /// `set_rot_centre` writes the rotation, the type 1, and the centre. `set_rot_secret_centre` writes one rotation,
    /// no translation, and the two types 0, and keeps the vectors.
    #[test]
    fn the_rotation_setters_write_the_measured_fields() {
        use super::super::DofInfo;

        let mut info = DofInfo::new(GeometryKind::ELLIPSE);
        info.set_rot_well_defined();
        info.set_rot_centre(Vec2::new(2.0, 1.5));
        assert_eq!((info.rotations, info.translations, info.types), (1, 2, [1, 0]));
        assert!(info.rot_centre_set());
        info.types[1] = 3;
        info.set_rot_secret_centre();
        assert_eq!((info.rotations, info.translations, info.types), (1, 0, [0, 0]));
        assert_eq!(info.values[0], Vec2::new(2.0, 1.5));
    }

    /// The displacement of a point (0xb1a740): a translation moves each point by its vector, and the turn (c, s) =
    /// (0, 1) moves (1, 0) to (0, −1).
    #[test]
    fn the_displacement_of_a_point_is_the_moved_point_minus_the_point() {
        use crate::model::transform::Transform2d;

        let mut t = Transform2d::IDENTITY;
        t.set_translation(Vec2::new(0.25, -2.0));
        assert_eq!(t.translation_at(Vec2::new(7.0, 3.0)), Vec2::new(0.25, -2.0));
        let turn = Transform2d {
            c: 0.0,
            s: 1.0,
            ..Transform2d::IDENTITY
        };
        assert_eq!(turn.translation_at(Vec2::new(1.0, 0.0)), Vec2::new(-1.0, -1.0));
    }
}
