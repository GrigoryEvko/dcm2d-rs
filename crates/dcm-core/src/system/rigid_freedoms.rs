//! `DCM2_rigid_freedoms` (constructor 0x92cfd0): the freedoms of a rigid body that a sequence of fixed geometries
//! removes. The object keeps a kind (+40), a position (+8), and a direction (+24):
//!
//! - 0: nothing is known.
//! - 1: the direction is known (a line with no position).
//! - 2: the position is known (a point).
//! - 3: a line is known (a position on the line and its direction).
//! - 4: all the freedoms are known.
//!
//! Each `add` gives `true` if it changed the kind. The transform (+48) and the byte +104 are only written by the add of
//! a rigid set or a relative transform node. The port has the rigid set, but no relative transform node.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::System;
use super::nodes::GNode;
use super::type_classes::GComp;
use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::transform::Transform2d;

/// The rigid geometry types of `rigid_geometry_type` (0x92d3c0): the kinds of [`RigidFreedoms`] that one geometry
/// gives.
pub(crate) mod rigid_type {
    /// No freedom: the geometry adds nothing
    pub const NONE: i32 = 0;
    /// A direction (a linear pattern)
    pub const DIRECTION: i32 = 1;
    /// A position (a point, a circle, a circular pattern)
    pub const POSITION: i32 = 2;
    /// A line (a position and a direction)
    pub const LINE: i32 = 3;
    /// A full rigid body (an ellipse, a parametric curve, a conic)
    pub const FULL: i32 = 4;
}

/// The data of `DCM2_rigid_freedoms` that the analysis of a set reads.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct RigidFreedoms {
    /// The kind (+40): a value of [`rigid_type`]
    pub kind: i32,
    /// The position (+8)
    pub position: Vec2,
    /// The direction (+24)
    pub direction: Vec2,
    /// The transform (+48) with the byte +104: only the add of a rigid set to an empty object writes it
    pub transform: Option<Transform2d>,
}

impl Default for RigidFreedoms {
    fn default() -> Self {
        Self::new()
    }
}

impl RigidFreedoms {
    /// The constructor `DCM2_rigid_freedoms(globals)` (0x92cfd0): the kind 0, the position and the direction (0, 0).
    /// O(1).
    #[must_use]
    pub(crate) const fn new() -> Self {
        Self {
            kind: rigid_type::NONE,
            position: Vec2::ZERO,
            direction: Vec2::ZERO,
            transform: None,
        }
    }

    /// `DCM2_rigid_freedoms::add(other)` (0x92dae0): [`Self::add`] with the kind, the position, and the direction of
    /// `other`. The transform of `other` has no effect. O(1).
    pub(crate) fn add_freedoms(&mut self, other: &Self, linear: f64, angular: f64) -> bool {
        self.add(other.kind, other.position, other.direction, linear, angular)
    }

    /// `DCM2_rigid_freedoms::add(type, position, direction)` (0x92d730): add one rigid geometry. `linear` is the
    /// linear resolution (manager globals +88) and `angular` the angular resolution (+96). The result is `true` if
    /// the kind changed. O(1).
    ///
    /// - The kind 0 takes the type, the position (except for a direction), and the direction.
    /// - A direction (1) becomes a line with a line, and becomes full with a position or a full body. A position
    ///   replaces the position.
    /// - A position (2) becomes full with a direction, a line, or a full body (the direction is the new direction).
    ///   With a second position P, it becomes full if |P − position| is not less than `linear` (`comisd` with `jbe`,
    ///   thus a NaN also), and the direction is `normal(P − position)`, that is the normalised vector.
    /// - A line (3) becomes full with a second line that intersects it (`DCM2_ray_2d::intersects`: |d1 × d2| more
    ///   than `angular`). The intersection becomes the position. A position or a full body gives the position and
    ///   the kind 4.
    /// - A full body (4) does not change.
    pub(crate) fn add(&mut self, ty: i32, position: Vec2, direction: Vec2, linear: f64, angular: f64) -> bool {
        match self.kind {
            rigid_type::NONE => {
                self.kind = ty;
                if ty != rigid_type::DIRECTION {
                    self.position = position;
                }
                self.direction = direction;
                ty != rigid_type::NONE
            }
            rigid_type::DIRECTION => match ty {
                rigid_type::LINE => {
                    self.position = position;
                    self.direction = direction;
                    self.kind = rigid_type::LINE;
                    true
                }
                rigid_type::POSITION | rigid_type::FULL => {
                    self.position = position;
                    self.kind = rigid_type::FULL;
                    true
                }
                _ => false,
            },
            rigid_type::POSITION => match ty {
                rigid_type::DIRECTION | rigid_type::LINE | rigid_type::FULL => {
                    self.kind = rigid_type::FULL;
                    self.direction = direction;
                    true
                }
                rigid_type::POSITION => {
                    let d = position - self.position;
                    if jbe(linear, d.length()) {
                        self.kind = rigid_type::FULL;
                        self.direction = d.normalised();
                    }
                    self.kind != rigid_type::POSITION
                }
                _ => false,
            },
            rigid_type::LINE => match ty {
                rigid_type::LINE => {
                    let k = self.direction.cross(direction);
                    if k.abs() > angular {
                        let t = (position - self.position).cross(Vec2::new(direction.x / k, direction.y / k));
                        self.position = self.position + Vec2::new(t * self.direction.x, t * self.direction.y);
                        self.kind = rigid_type::FULL;
                    }
                    self.kind != rigid_type::LINE
                }
                rigid_type::POSITION | rigid_type::FULL => {
                    self.position = position;
                    self.kind = rigid_type::FULL;
                    true
                }
                _ => false,
            },
            _ => false,
        }
    }
}

/// `DCM2_rigid_freedoms::rigid_geometry_type(comp)` (0x92d3c0): the rigid type of a geometry component. O(1).
///
/// A point (512), a circle (514), and a circular pattern (520) give a position. A line (1024 and 1025) gives a line.
/// A linear pattern (1 and 9) gives a direction. The ellipse (519), the offset ellipse (647), the parametric curves,
/// the conics, and the sets give a full body. Each other component gives 0.
#[must_use]
pub(crate) const fn rigid_geometry_type(comp: i32) -> i32 {
    match comp {
        512 | 514 | 520 => rigid_type::POSITION,
        1024 | 1025 => rigid_type::LINE,
        519 | 647 | 4481 | 16385 | 16513 | 196_608 | 196_640 | 0x30040 => rigid_type::FULL,
        c if c < 512 && c & !8 == 1 => rigid_type::DIRECTION,
        c if c > 1025 && c < 4481 && c & !0x100 == 4097 => rigid_type::FULL,
        c if c > 4481 && c < 16385 && c & !0x80 == 8193 => rigid_type::FULL,
        _ => rigid_type::NONE,
    }
}

/// `DCM2_g_component::has_gm_value()` (0x562c00): `true` if the component has a position that slot 169 (`value`)
/// gives. O(1).
#[must_use]
pub(crate) const fn has_gm_value(comp: i32) -> bool {
    let other = comp & 0x200 != 0;
    match comp {
        4353 | 16513 | 16385 | 8192 | 8193 | 8321 | 16417 | 16449 | 647 | 519 | 520 | 1024 | 1025 => true,
        512..=514 => true,
        128 | 0..=2 | 0x30040 | 0x30000 | 0x30020 | 0x8000 | 0x40000 | 0x80000 | 2048 | 2073 => false,
        4..=64 if (0x1000_0000_1000_1035_u64 >> (comp - 4)) & 1 != 0 => false,
        _ => other,
    }
}

impl<F: Application> System<F> {
    /// `DCM2_rigid_freedoms::add(geometry)` (0x92ddd0): the full component of the type of the geometry of `g`
    /// (`DCM2_g_component(type)`), then `add(comp, geometry, false)` (0x92db30). O(1).
    ///
    /// With a position (`has_gm_value`), the position is slot 169 of the geometry (`value(true)`). A component with
    /// bit 0 (a line, the parametric curves, the conic, the ellipse) also reads the direction (slot 172,
    /// `direction(true, true)`). Then [`RigidFreedoms::add`] with `rigid_geometry_type(comp)`.
    ///
    /// A rigid set (the component 196608, LABEL_13 at 0x92dc3d) reads the transform of its geometry in the present
    /// state (`DCM2_geometry::transform`, 0x5b4480). Only an empty object changes: it gets the kind 4, the transform
    /// with the byte +104, and the position and the direction (−123, −456). Else the result is `false`.
    ///
    /// # Panics
    ///
    /// For a relative transform node (0x8000): the transform of its geometry comes with task K.3.
    pub(crate) fn rigid_freedoms_add(&self, rf: &mut RigidFreedoms, g: Id<GNode>) -> bool {
        let comp = i32::try_from(GComp::of_kind(self.geometry(g).kind).0).unwrap_or(i32::MAX);
        assert!(
            comp != 0x8000,
            "the transform of a relative transform node in DCM2_rigid_freedoms::add (0x92dc3d) comes with task K.3"
        );
        if comp == 196_608 {
            if rf.kind != rigid_type::NONE {
                return false;
            }
            let r = self.globals.resolutions;
            let t = self
                .geometry(g)
                .slots
                .read(self.globals.apply_state, r.angular, r.relative);
            let marker = Vec2::new(-123.0, -456.0);
            *rf = RigidFreedoms {
                kind: rigid_type::FULL,
                position: marker,
                direction: marker,
                transform: Some(t),
            };
            return true;
        }
        // The geometry is read only for a position or a direction: the geometry of a set has no value.
        let view = self.bond_globals().view;
        let position = if has_gm_value(comp) {
            self.bond_geometry(g).value(&view)
        } else {
            Vec2::ZERO
        };
        let direction = if comp & 1 != 0 || (comp == 1024 && rf.kind == rigid_type::LINE) {
            self.bond_geometry(g).direction(&view)
        } else {
            Vec2::ZERO
        };
        rf.add(
            rigid_geometry_type(comp),
            position,
            direction,
            self.globals.resolutions.linear,
            view.angular,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_rigid_types_of_the_geometry_components() {
        assert_eq!(rigid_geometry_type(512), rigid_type::POSITION);
        assert_eq!(rigid_geometry_type(1025), rigid_type::LINE);
        assert_eq!(rigid_geometry_type(514), rigid_type::POSITION);
        assert_eq!(rigid_geometry_type(519), rigid_type::FULL);
        assert_eq!(rigid_geometry_type(8193), rigid_type::FULL);
        assert_eq!(rigid_geometry_type(4353), rigid_type::FULL);
        assert_eq!(rigid_geometry_type(9), rigid_type::DIRECTION);
        assert_eq!(rigid_geometry_type(2), rigid_type::NONE);
        assert!(has_gm_value(512) && has_gm_value(1025) && has_gm_value(8193) && has_gm_value(4353));
        assert!(!has_gm_value(9) && !has_gm_value(196_608));
    }

    #[test]
    fn two_points_give_a_full_body_and_two_lines_their_intersection() {
        let mut rf = RigidFreedoms::new();
        assert!(rf.add(2, Vec2::new(1.0, 1.0), Vec2::ZERO, 1.0e-8, 1.0e-10));
        assert!(!rf.add(2, Vec2::new(1.0, 1.0), Vec2::ZERO, 1.0e-8, 1.0e-10));
        assert!(rf.add(2, Vec2::new(1.0, 4.0), Vec2::ZERO, 1.0e-8, 1.0e-10));
        assert_eq!((rf.kind, rf.direction), (rigid_type::FULL, Vec2::new(0.0, 1.0)));
        let mut rf = RigidFreedoms::new();
        rf.add(3, Vec2::new(0.0, 2.0), Vec2::new(1.0, 0.0), 1.0e-8, 1.0e-10);
        assert!(rf.add(3, Vec2::new(3.0, 0.0), Vec2::new(0.0, 1.0), 1.0e-8, 1.0e-10));
        assert_eq!(rf.position, Vec2::new(3.0, 2.0));
    }
}
