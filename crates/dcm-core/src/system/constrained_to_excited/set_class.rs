//! `DCM2_constrained_to_excited::set_class_defined` (0x4b06c0): the test of a rigid set class whose flagged member
//! classes fix the set.
//!
//! The function adds the rigid freedoms of the constrained geometries of the flagged sub classes of the members to
//! three `DCM2_rigid_freedoms` objects (one for each copy of a constrained geometry), and the rigid freedoms of the
//! members themselves to a fourth object. When the first object becomes full (the kind 4), the mating transforms of
//! the four objects give three copies of the set, which become the constrained geometry of the set class. The port
//! has the walk of the members and the adds, and a named stop at the mating transforms.
//!
//! # The measure
//!
//! Measured with `gdb` on the original in the `feat` models of the seeds 193, 3653, and 4919 (size 12): each call
//! adds one flagged direction class of a line member (the component 1: three adds of `DCM2_rigid_freedoms::add(geo,
//! comp, false)` and one add of `DCM2_rigid_freedoms::add(comp, geometry, flag)`, each from the kind 0), the first
//! object gets the kind 1, no other member has a flagged sub class, and the result is 0. No call sends a callback.
//! In the seed 193 the member and the constrained geometry of its direction class are conics: the direction is the
//! axis direction of the conic (slot 172, `DCM2_parametric::direction`, then `DCM2_conic::parametric_direction`).

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::Excited;
use super::defined::core_stop;
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::model::arena::Id;
use crate::model::view::TransformSlots;
use crate::system::System;
use crate::system::move_evaluate::G_MOVE_TRANSFORM;
use crate::system::nodes::GNode;
use crate::system::rigid_freedoms::{RigidFreedoms, has_gm_value, rigid_geometry_type, rigid_type};
use crate::system::type_classes::equivalent::GeoView;
use crate::system::type_classes::make::{n_sub_classes, sub_class};
use crate::system::type_classes::{FcState, GComp, TypeClass};

/// The components with a size (a circle, an ellipse, a pattern): `set_class_defined` skips these sub classes
const SIZE_BITS: u32 = 0x11E;
/// The value ANTI_ALIGN of `DCM2_g_node::relative_alignment` (0x3b9700)
const ANTI_ALIGN: i32 = 3;
/// The address of `set_class_defined`
const ADDRESS: u32 = 0x4b_06c0;

/// The component `comp` as the signed integer of `DCM2_g_component`. O(1).
fn comp_number(comp: GComp) -> i32 {
    i32::try_from(comp.0).unwrap_or(i32::MAX)
}

/// The position and the direction that `DCM2_rigid_freedoms::add(geo, comp, false)` (0x92de10) reads from a view for
/// the rigid type `ty` of the component: the position (slot 17 of the view) for the types 2 thru 4, and the direction
/// (slot 19) for the types 1, 3, and 4. Each other read stays (0, 0). O(1).
///
/// # Errors
///
/// For a view that has no such slot in the port.
fn view_freedoms(ty: i32, view: &GeoView) -> Result<(Vec2, Vec2), String> {
    let position = if (rigid_type::POSITION..=rigid_type::FULL).contains(&ty) {
        view.position()?
    } else {
        Vec2::ZERO
    };
    let direction = if matches!(ty, rigid_type::DIRECTION | rigid_type::LINE | rigid_type::FULL) {
        view.direction()?
    } else {
        Vec2::ZERO
    };
    Ok((position, direction))
}

/// `true` if `DCM2_rigid_freedoms::add(comp, geometry, flag)` (0x92db30) reads the direction of the geometry: a
/// component with the bit 0, or 1024 when the object has the kind 3 (a line). O(1).
const fn reads_direction(comp: i32, kind: i32) -> bool {
    comp & 1 != 0 || (comp == 1024 && kind == rigid_type::LINE)
}

impl<F: Application> System<F> {
    /// `DCM2_constrained_to_excited::set_class_defined(c)` (0x4b06c0) of the rigid set class `c` (the kind 196608).
    /// The result is `true` if the class is flagged, else `false`. O(m·k) for m members and k sub classes.
    ///
    /// 1. A flagged class (+2168 or +3264) gives `true`.
    /// 2. S is slot 228 (`set_gnode`) of the first member of `c`: the set g node itself. The four
    ///    `DCM2_rigid_freedoms` objects A, B, C (the three copies), and G (the geometries) start empty.
    /// 3. Each member m of S (slot 26, the member list from the head) with no move transform (bit 26 of +488), and
    ///    each sub class s of its type (`n_sub_classes` and `sub_class`) with no bit of 0x11E: a class T of m for s
    ///    (slot 334) in the flagged nodes +2200 or +1104. A T that includes a contradiction gives `false`. Then the
    ///    three copies of the constrained geometry of T (+72, +88, +104) go to A, B, and C
    ///    (`DCM2_rigid_freedoms::add(geo, s, false)`, 0x92de10), and an exact copy of the geometry of m with
    ///    `reset_current_transform` goes to G (`add(s, copy, flag)`, 0x92db30). The flag is set for a component with
    ///    the bit 0 if `relative_alignment` of m to the g node of the constrained geometry (+48) is ANTI_ALIGN: the
    ///    direction is negated. If an add changed A, B, C, or G, and A is full (the kind 4), the walk ends.
    /// 4. After the walk, A, B, and C must be full, else the result is `false`.
    /// 5. The mating transforms of A to G, B to A, and C to A, and the constrained geometry of the three copies of S:
    ///    a named stop.
    ///
    /// # Panics
    ///
    /// For a class T in the state 2 (the three copies of its constrained geometry are not in the port), for a member
    /// of a part child (the reads of its copy), for the errors of the views and of `relative_alignment`, and at the
    /// mating transforms (task K.5).
    pub(super) fn excited_set_class_defined(&self, x: &Excited, c: Id<TypeClass>) -> bool {
        if x.flagged(Some(c)) {
            return true;
        }
        let class = &self.type_classes.classes[c];
        let (p, tt) = (class.partition, class.tt);
        let set = class
            .members
            .first()
            .copied()
            .filter(|&g| self.is_app_set(g))
            .unwrap_or_else(|| {
                panic!("set_class_defined ({ADDRESS:#x}) reads slot 228 of the first member of a set class")
            });
        let view = self.bond_globals().view;
        let linear = self.globals.resolutions.linear;
        let mut copies = [RigidFreedoms::new(); 3];
        let mut own = RigidFreedoms::new();
        'members: for m in self.set_members(set) {
            if self.g_nodes[m].flags & G_MOVE_TRANSFORM != 0 {
                continue;
            }
            let kind = self.geometry(m).kind;
            for comp in (0..n_sub_classes(kind)).filter_map(|i| sub_class(kind, i)) {
                if comp.0 & SIZE_BITS != 0 {
                    continue;
                }
                let Some(t) = self
                    .type_classes
                    .type_class(m, comp, tt)
                    .filter(|&t| x.flagged(Some(t)))
                else {
                    continue;
                };
                let tc = &self.type_classes.classes[t];
                if tc.includes_contradiction() {
                    return false;
                }
                if tc.state != FcState::Fixed {
                    core_stop(
                        &format!(
                            "the three copies of a class in the state {:?} in set_class_defined",
                            tc.state
                        ),
                        ADDRESS,
                    );
                }
                let other = tc.constrained_geometry.unwrap_or_else(|| {
                    panic!("set_class_defined ({ADDRESS:#x}) reads the constrained geometry of a class")
                });
                let geo = self
                    .class_copy(t)
                    .unwrap_or_else(|reason| panic!("the copies of set_class_defined ({ADDRESS:#x}): {reason}"));
                let number = comp_number(comp);
                let ty = rigid_geometry_type(number);
                let (position, direction) = view_freedoms(ty, &geo)
                    .unwrap_or_else(|reason| panic!("the copies of set_class_defined ({ADDRESS:#x}): {reason}"));
                let mut added = false;
                for rf in &mut copies {
                    added |= rf.add(ty, position, direction, linear, view.angular);
                }
                let invert = comp.0 & 1 != 0
                    && self
                        .relative_alignment(p, tt, m, other)
                        .unwrap_or_else(|reason| panic!("{reason} in set_class_defined ({ADDRESS:#x})"))
                        == ANTI_ALIGN;
                added |= self.excited_add_member_freedoms(&mut own, comp, m, invert, &view, linear);
                if added && copies[0].kind == rigid_type::FULL {
                    break 'members;
                }
            }
        }
        if copies.iter().any(|rf| rf.kind != rigid_type::FULL) {
            return false;
        }
        core_stop(
            "the mating transforms and the constrained geometry of the three copies of set_class_defined",
            ADDRESS,
        )
    }

    /// `DCM2_rigid_freedoms::add(comp, copy, invert)` (0x92db30) of an exact copy of the geometry of the member `m`
    /// with `reset_current_transform` (0x5b2110) to the object `rf`. The result is `true` if the kind of `rf` changed.
    /// O(1).
    ///
    /// The position is slot 169 of the copy (`value(true)`) for a component with a position (`has_gm_value`). The
    /// direction is slot 172 (`direction(true, true)`) for a component with the bit 0, or 1024 with `rf` of the kind 3,
    /// negated with `invert`. Then `add(rigid_geometry_type(comp), position, direction)` (0x92d730).
    ///
    /// # Panics
    ///
    /// For a member of a part child (the copy reads through the frustum, task B.4), and for the sub components of a
    /// set and of a relative transform, which the members of a set do not have.
    fn excited_add_member_freedoms(
        &self,
        rf: &mut RigidFreedoms,
        comp: GComp,
        m: Id<GNode>,
        invert: bool,
        view: &ViewContext,
        linear: f64,
    ) -> bool {
        let number = comp_number(comp);
        assert!(
            !matches!(number, 0x8000 | 196_608),
            "DCM2_rigid_freedoms::add (0x92db30) of the component {number} in set_class_defined ({ADDRESS:#x})"
        );
        // The exact copy of `excited_copy` with identity transforms, borrowed: the curve of a conic stays with the
        // system, and the copy only reads.
        assert!(
            !self.geometry(m).frustum_reads,
            "the exact copy of a part child in set_class_defined ({ADDRESS:#x}) comes with task B.4"
        );
        let copy = BondGeometry {
            slots: TransformSlots::default(),
            copy: false,
            identity: None,
            ..self.bond_geometry(m)
        };
        let position = if has_gm_value(number) {
            copy.value(view)
        } else {
            Vec2::ZERO
        };
        let direction = if reads_direction(number, rf.kind) {
            let d = copy.direction(view);
            if invert { -d } else { d }
        } else {
            Vec2::ZERO
        };
        rf.add(rigid_geometry_type(number), position, direction, linear, view.angular)
    }
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;

    use super::reads_direction;
    use crate::system::rigid_freedoms::{RigidFreedoms, rigid_type};

    /// The adds of the measured calls (the `feat` seed 193): a direction (the component 1) of a line member from the
    /// kind 0 gives the kind 1 and the result 1, and the object is not full.
    #[test]
    fn a_direction_class_gives_the_kind_1() {
        let mut rf = RigidFreedoms::new();
        assert!(rf.add(rigid_type::DIRECTION, Vec2::ZERO, Vec2::new(0.0, 1.0), 1.0e-8, 1.0e-10));
        assert_eq!(rf.kind, rigid_type::DIRECTION);
        assert!(reads_direction(1, rigid_type::NONE));
        assert!(reads_direction(1025, rigid_type::NONE));
        assert!(!reads_direction(512, rigid_type::LINE));
        assert!(reads_direction(1024, rigid_type::LINE));
        assert!(!reads_direction(1024, rigid_type::POSITION));
    }
}
