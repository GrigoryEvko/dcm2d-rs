//! `DCM2_subdiagram::solve_symmetries()` (0xab5350) with `solve_symmetry_with` (0xab4e40) and `update_components`
//! (0xab4610): the step of `process_for_resolve` (0xac7e40) after `remove_equivalences`. A record with a symmetry star
//! bond (the d node type 40) moves the star partner onto the symmetric position of the record, if each fixed
//! component of the partner permits it. The move goes to each member record that shares the components of the
//! partner.
//!
//! Measured with `gdb` in the generated COMSOL model of seed 8390 (the `resolvable` after the abort 600): the original
//! writes the translation (−0.187, 0.078) into the slot 0 of the point app#49 through `update_components`, called
//! from `solve_symmetry_with` and `solve_symmetries` in `process_for_resolve`, before `jiggle_and_restart`.

use dcm_frustum::app::Application;

use super::children::{Record, index_record};
use super::components::{is_a_position_component, offset_1_component};
use super::subdiagram::Subdiagram;
use crate::construct::three_ended::t_make_angle_symmetric;
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;
use crate::model::transform::Transform2d;
use crate::system::System;
use crate::system::nodes::{GNode, VNode};

/// The type bits of a record that is not a geometry (a set or a different node): the loops skip such a record.
const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;

/// The d node type 40: the star d node of an end of a symmetry star.
const SYMMETRY_STAR_D: ConstraintKind = ConstraintKind(40);

/// The types of the mask 0x80208 (3, 9, and 19): a fixed component 3 or 4 does not stop the move.
const FIXED_3_OR_4_TYPES: u64 = 0x8_0208;

/// The types of the mask 0x180 (7 and 8): a fixed component 3 does not stop the move.
const FIXED_3_TYPES: u64 = 0x180;

/// The types of the mask 0x1004 (2 and 12): a fixed component 2 (the radius) does not stop the move.
const FIXED_2_TYPES: u64 = 0x1004;

/// The types of the mask 0x4080788: the angle component of `update_components` is 2.
const ANGLE_2_TYPES: u64 = 0x408_0788;

/// The types of the mask 0x340070 (the parametrics): `DCM2_subdiagram::angle_component` gives the angle component.
const PARAMETRIC_TYPES: u64 = 0x34_0070;

/// The types of the mask 0x10002 (1 and 16): the angle component of `update_components` is 1.
const ANGLE_1_TYPES: u64 = 0x1_0002;

/// Return `true` if the bit of the type `kind` is set in `mask` for a type of not more than `limit`. O(1).
fn type_in(kind: i32, mask: u64, limit: u32) -> bool {
    u32::try_from(kind).is_ok_and(|t| t <= limit && (mask >> t) & 1 != 0)
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::solve_symmetries()` (0xab5350). O(r·b) in the records and their bonds.
    ///
    /// 1. Each fixed record with no bit of 0xA703800 in its type bits gets `solve_symmetry_with(record, 0)`.
    /// 2. The member records 0 thru n − 2 (the last member does not occur) with no such bit get
    ///    `solve_symmetry_with(record, i + 1)`, with i + 1 the index (+64) of the record.
    ///
    /// # Panics
    ///
    /// Where [`Self::solve_symmetry_with`] panics.
    pub fn solve_symmetries(&mut self, s: &mut Subdiagram) {
        for j in 0..s.fixed.len() {
            if self.geometry(s.fixed[j].node).type_bit & NOT_GEOMETRY_BITS == 0 {
                self.solve_symmetry_with(s, Record::Fixed(j), 0);
            }
        }
        for i in 0..s.g.len().saturating_sub(1) {
            if self.geometry(s.g[i].node).type_bit & NOT_GEOMETRY_BITS == 0 {
                let index = i32::try_from(i + 1).expect("the record index fits in an i32");
                self.solve_symmetry_with(s, Record::Member(i), index);
            }
        }
    }

    /// `DCM2_subdiagram::solve_symmetry_with(record, a2)` (0xab4e40). O(b) in the bonds of the node of the record.
    ///
    /// Manager slot 21 (`configuring_state`) is the base function in the port, thus the manager is not configuring.
    /// Out of the diagnostic mode (+177), a point record (the type 0) does nothing. For each bond h of the node g of
    /// the record, from the head of its list, whose pair bond (+64) is not passive (+52 is not 1), and whose d node
    /// has a v record in `s` (slot 103, `numeric_v`) and the type 40:
    ///
    /// 1. P is the star partner of h (`DCM2_h_node::star_partner`). `DCM2_g_node::graph_node` of P is P in the port.
    ///    The index (+64) of the record of P (+296, or 0 with no record) must not be less than `a2`, and P must not be
    ///    perpendicular to g (`DCM2_g_node::perpendicular`).
    /// 2. X is the axis (slot 287 of the d node). Each fixed component c of the record of P stops the move: the
    ///    fixed type comes from the owner record of c (`ng_comp`), with the angle component of the owner for the
    ///    angle component of P. The exceptions are the components 3 and 4 of the types 3, 9, and 19, the component 3
    ///    of the types 7 and 8, and the component 2 of the types 2 and 12.
    /// 3. If P is an angular geometry (`an_angular_geometry(false)`) and the d node has an active angle component
    ///    (slot 303): `DCM2_t_make_angle_symmetric(P, g, X, root, T)` with the root 1 of the SYMMETRIC data (slot
    ///    299), and [`Self::update_components`] of P with T.
    /// 4. If the d node has an active centre component (slot 304): `DCM2_t_make_centre_symmetric(P, g, X, T)` and
    ///    [`Self::update_components`] of P with T.
    ///
    /// # Panics
    ///
    /// For a partner with no record in a fixed record (`a2` = 0): the original then reads the null record.
    pub fn solve_symmetry_with(&mut self, s: &mut Subdiagram, record: Record, a2: i32) {
        let g = s.record(record).node;
        if !s.diagnostic && self.geometry(g).kind.0 == 0 {
            return;
        }
        let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds);
        for h in bonds {
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            if self.bonds[pair].passive {
                continue;
            }
            let d = self.bonds[h].d_node;
            if !s.v.iter().any(|v| v.node == VNode::D(d)) || self.d_nodes[d].kind != SYMMETRY_STAR_D {
                continue;
            }
            let partner = self.star_partner(h);
            let Some(partner_record) = s.record_of(partner) else {
                assert!(
                    a2 > 0,
                    "solve_symmetry_with (0xab4e40) of a partner with no record reads a null record"
                );
                continue;
            };
            if s.record(partner_record).index < a2 || self.perpendicular(partner, g) {
                continue;
            }
            if self.symmetry_partner_fixed(s, partner_record) {
                continue;
            }
            let axis = self.symmetry_axis_of(d);
            if self.an_angular_geometry(partner) && self.active_angle_component(d) {
                let root = self.ctf_symmetric_root(d);
                let mut t = Transform2d::IDENTITY;
                t_make_angle_symmetric(
                    &self.bond_geometry(partner),
                    &self.bond_geometry(g),
                    &self.bond_geometry(axis),
                    root,
                    &mut t,
                    &self.bond_globals(),
                );
                self.update_components(s, partner_record, &t);
            }
            if self.active_centre_component(d) {
                let t = self.ctf_t_make_centre_symmetric(partner, g, axis);
                self.update_components(s, partner_record, &t);
            }
        }
    }

    /// Slot 287 (`symmetry_axis`) of the star d node `d` of a symmetry star: the third node of its star. O(log n).
    ///
    /// # Panics
    ///
    /// For a d node that is not a star d node of a symmetry star.
    fn symmetry_axis_of(&self, d: Id<crate::system::nodes::DNode>) -> Id<GNode> {
        let star = self
            .symmetry_star_of_d(d)
            .expect("a d node of the type 40 is a star d node of a symmetry star");
        self.star_third_node(star)
    }

    /// The component test of `solve_symmetry_with` (0xab4e40, decompiled lines 96 thru 136): `true` if a fixed
    /// component of the record of the partner stops the move. O(k) in the components.
    fn symmetry_partner_fixed(&self, s: &Subdiagram, partner: Record) -> bool {
        let r = s.record(partner);
        let kind = self.geometry(r.node).kind;
        let angle = self.subdiagram_angle_component(s, r.node);
        for c in 0..r.owners.len() {
            let owner = s.record(index_record(r.owners[c]));
            let component = if i32::try_from(c).ok() == Some(angle) {
                usize::try_from(self.subdiagram_angle_component(s, owner.node))
                    .expect("the owner of an angle component has an angle component")
            } else {
                c
            };
            if owner.fixed[component] == 0 {
                continue;
            }
            let permitted = if type_in(kind.0, FIXED_3_OR_4_TYPES, 19) {
                matches!(c, 3 | 4)
            } else if type_in(kind.0, FIXED_3_TYPES, 19) {
                c == 3
            } else if type_in(kind.0, FIXED_2_TYPES, 19) {
                c == 2
            } else {
                false
            };
            if !permitted {
                return true;
            }
        }
        false
    }

    /// `DCM2_subdiagram::update_components(P, T)` (0xab4610): each member record that shares components with the
    /// record of P moves by the parts of T for those components. O(n·k) in the member records and their components.
    ///
    /// For each member record with no bit of 0xA703800 in its type bits, R starts as the identity, and the
    /// components c go from k − 1 down to 0. A component moves only if c is less than k of P, the two records have
    /// the same owner of c (`ng_comp`), and the record has the fixed type 0 for c:
    ///
    /// - The component 0 as a position component gives `then_translate(translation(T))`, and R is complete.
    /// - The angle component (2 for the types of 0x4080788, `angle_component` for the parametrics, and 1 for the
    ///   types 1 and 16) gives `then_rotate(rotation(T))`, with `rotation` 0 if E is more than |s| and |c| of T.
    /// - The offset 1 component gives `then_offset_1(offset 1 of T)`, and the component 4 of the types 3 and 9 gives
    ///   `then_offset_2(offset 2 of T)`. The scale of R is the identity, thus the two offsets add.
    ///
    /// If R is not the identity (`am_i_identity` with E and the linear accuracy), geometry slot 38 of the record
    /// (`apply_transform(R, false)`, [`Self::gm_transform`]) applies it, and +178 becomes 1.
    pub fn update_components(&mut self, s: &mut Subdiagram, partner: Record, t: &Transform2d) {
        let p = s.record(partner).clone();
        let res = self.globals.resolutions;
        for i in 0..s.g.len() {
            let node = s.g[i].node;
            if self.geometry(node).type_bit & NOT_GEOMETRY_BITS != 0 {
                continue;
            }
            let kind = self.geometry(node).kind;
            let mut r = Transform2d::IDENTITY;
            for c in (0..s.g[i].owners.len()).rev() {
                let record = &s.g[i];
                if p.owners.len() <= c || record.owners[c] != p.owners[c] || record.fixed[c] != 0 {
                    continue;
                }
                let ci = i32::try_from(c).expect("a component fits in an i32");
                if c == 0 && is_a_position_component(kind, 0) {
                    r.then_translate(t.translation());
                    break;
                }
                let angle = if type_in(kind.0, ANGLE_2_TYPES, 26) {
                    2
                } else if type_in(kind.0, PARAMETRIC_TYPES, 26) {
                    self.subdiagram_angle_component(s, node)
                } else if type_in(kind.0, ANGLE_1_TYPES, 26) {
                    1
                } else {
                    -1
                };
                if angle == ci {
                    let rotation = if res.relative > t.s.abs() && res.relative > t.c.abs() {
                        0.0
                    } else {
                        d3u::maths::atan2(t.s, t.c)
                    };
                    r.then_rotate_angle(rotation, res.linear, res.angular, res.relative);
                } else if offset_1_component(kind) == ci {
                    r.offset_1 += t.offset_1;
                } else if matches!(kind.0, 3 | 9) && ci == 4 {
                    r.offset_2 += t.offset_2;
                }
            }
            if !r.am_i_identity(res.relative, self.globals.linear_accuracy) {
                self.gm_transform(node, &r);
                s.modified = true;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;

    use super::*;
    use crate::numeric::subdiagram::tests::circle_2_alone;

    /// The circle 2 is the only member. A translation with an offset 1 moves its free components: the offset 1 goes
    /// to the radius (component 2), and the translation to the centre (component 0). A fixed component 0 stops the
    /// translation. Then R has only the offset, and `am_i_identity` ignores the offsets: R does not apply, and +178
    /// stays clear.
    #[test]
    fn update_components_moves_the_free_components_of_the_partner() {
        let mut t = Transform2d::IDENTITY;
        t.then_translate(Vec2::new(0.5, 0.25));
        t.offset_1 = 0.125;
        for fixed in [false, true] {
            let (mut s, mut sub, _) = circle_2_alone();
            sub.params_374 = true;
            assert!(s.process_for_resolve(&mut sub, false));
            if fixed {
                sub.g[0].fixed[0] = 2;
            }
            sub.modified = false;
            let c2 = sub.g[0].node;
            let k = s.globals.apply_state.slot();
            let before = s.geometry(c2).slots.slots[k];
            let radius = s.circle_radius(c2, true);
            s.update_components(&mut sub, Record::Member(0), &t);
            let after = s.geometry(c2).slots.slots[k];
            assert_eq!(sub.modified, !fixed);
            if fixed {
                assert_eq!(after, before);
                continue;
            }
            assert_eq!(s.circle_radius(c2, true), radius + 0.125);
            assert_eq!(
                Vec2::new(after.tx - before.tx, after.ty - before.ty),
                Vec2::new(0.5, 0.25)
            );
        }
    }

    /// The identity moves nothing, and +178 stays clear.
    #[test]
    fn update_components_of_the_identity_changes_nothing() {
        let (mut s, mut sub, _) = circle_2_alone();
        sub.params_374 = true;
        assert!(s.process_for_resolve(&mut sub, false));
        sub.modified = false;
        let c2 = sub.g[0].node;
        let k = s.globals.apply_state.slot();
        let before = s.geometry(c2).slots.slots[k];
        s.update_components(&mut sub, Record::Member(0), &Transform2d::IDENTITY);
        assert!(!sub.modified);
        assert_eq!(s.geometry(c2).slots.slots[k], before);
    }
}
