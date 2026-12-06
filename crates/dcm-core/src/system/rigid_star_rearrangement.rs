//! The star rearrangements: the resolvable codes 12 (the rigid star rearrangement) and 7 (the partial star) of a g
//! node (task B.4).
//!
//! A node N with one star bond to a rigid star (a symmetry star or a pattern star) and one plain bond to a node O can
//! resolve with the plain bond moved to the image of O: the star maps O onto a node O' that the star partner P of N
//! can use as its support. The resolvable test (`rigid_star_rearrangement_resolvable`, 0x91a500) runs only with the
//! manager globals byte +19 ("use best code"), and it finds the configuration with
//! `find_rigid_star_rearrangement_configuration` (0x919b20).
//!
//! A line with a PARALLEL bond and a star bond with no active centre (`partial_star_resolvable`, 0x919740) gets the
//! code 7 if the other end of the PARALLEL has a star bond with the centre only, about the same axis, whose star
//! partner is parallel to the star partner of the line. The two tests also run only with the byte +19.

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{Bond, DNode, FixedState, GNode};
use super::type_classes::GComp;
use crate::construct::dispatch::GeometrySolver;
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::resolve::s_index::SIndexCase;

/// The resolvable code of the rigid star rearrangement.
pub const RIGID_STAR_REARRANGEMENT: i32 = 12;
/// The resolvable code of the partial star rearrangement.
pub const PARTIAL_STAR: i32 = 7;
/// The type of a star d node of a symmetry star (`SYMMETRY`).
const SYMMETRY_STAR_D: i32 = 40;
/// The type of a star d node of a pattern star.
const PATTERN_STAR_D: i32 = 42;
/// The component of a rigid star with the centre and the angle (+552).
const BOTH_COMPONENTS: i32 = 3;
/// The internal status 2 of a g node, which `identical_to_not_resolvable` rejects.
const STATUS_2: i32 = 2;

/// Panic for a path of the original that the port does not have.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// The configuration of `find_rigid_star_rearrangement_configuration` (0x919b20): the four output arguments.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct RigidStarConfiguration {
    /// The plain bond of the node (`a1`)
    pub plain: Id<Bond>,
    /// The bond of the node to the star d node (`a2`)
    pub star_bond: Id<Bond>,
    /// The image O' of the other end of the plain bond (`a3`)
    pub image: Id<GNode>,
    /// The count of the `EQUAL_RADIUS` (12) bonds of the node (`a4`)
    pub equal_radii: i32,
}

impl<F: Application> System<F> {
    /// `identical_to_not_resolvable(g, d)` (0x9172b0): `true` if `g` or a node that an active identity joins to it
    /// cannot resolve. O(n + b) in the identicals.
    ///
    /// `g` gives `true` if it is a member of a set (`my_set(false)`), if it is fixed or frozen (+140 ≤ 1), if its
    /// status is 2, if it has offset nodes (+192), if it has an active cf node, or if its list of the radius bonds
    /// (+176) has an active bond. Else each of the first (active count) bonds of +168 whose d node is not `skip` and
    /// has the identity bit (bit 0 of +296) continues the test on its other node, with that d node as `skip`.
    ///
    /// The original tests the pointer +192, which the first `add_offset` makes. The port keeps the offsets as a
    /// list, and the port tests that the list is not empty (an interpretation: the port removes no offset list).
    #[must_use]
    pub fn identical_to_not_resolvable(&self, g: Id<GNode>, skip: Option<Id<DNode>>) -> bool {
        let node = &self.g_nodes[g];
        if self.my_set(g).is_some()
            || node.fixed.0 <= FixedState::FROZEN.0
            || self.g_status(g) == STATUS_2
            || !node.offsets.is_empty()
            || self.n_active_cf(g) > 0
            || (node.radius_bonds.is_some() && node.radius_bond_counts.0[0] > 0)
        {
            return true;
        }
        self.active_bonds(g).into_iter().any(|h| {
            let d = self.bonds[h].d_node;
            Some(d) != skip
                && self.d_nodes[d].flags & 1 != 0
                && self.identical_to_not_resolvable(self.other_node(h), Some(d))
        })
    }

    /// `DCM2_g_node::find_rigid_star_rearrangement_configuration(a1, a2, a3, a4)` (0x919b20) of `g`. The result is
    /// the configuration, or `None` (the result 0). O(n + b) in the bonds of `g` and of its identicals.
    ///
    /// 1. [`Self::identical_to_not_resolvable`] of `g` gives `None`.
    /// 2. The bonds of `store_all_active(stack, null)` (0x5e85d0, `store_active_bonds`), from the top: an
    ///    `EQUAL_RADIUS` (12) counts. A rigid star d node (slot 325) is the star bond, if the component of its rigid
    ///    star (slot 280, +552) is 3 and if it is the first. Each other d node is the plain bond, if it is not a star
    ///    d node (slot 324) and if it is the first. A second star bond, a second plain bond, or a plain star d node
    ///    gives `None`. The two bonds must be found.
    /// 3. A is the end of the third star d node of the star (slot 279, +544), and `g` must not be A. O is the other
    ///    end of the plain bond, and P the star partner of `g` (slot 277), which must not be null.
    /// 4. The component of the plain bond (`DCM2_h_node::applies_to`) must have a bit in common with c, the rigid
    ///    component of `g` (`g_comp_rigid`). O and P must not have the same identity class (+144, more than 0), and
    ///    O must have no type class of c (slot 334) or one that is not the type class of P.
    /// 5. The d node D of the plain bond must have one row (slot 64), and it must not be a dimension
    ///    (`DCM2_v_node::a_dimension`), an equal size (slot 77), or a renormalised d node (slot 82). O must not be an
    ///    alias parametric.
    /// 6. A star d node of the type 40: `DCM2_axis_supported_for_laddering(A)` must be `true`. Then O becomes the
    ///    node symmetric to O about A whose star has an active centre (`symmetric_to(A, false, &d, true, false)`). The
    ///    flag F is `active_angle` of the star of the d node of that search (slot 288), or `true` with no d node.
    ///    The type 42 (a pattern star) has no port. Each other type gives `None`.
    /// 7. O must not be null, and the graph node of O must not be resolved (`DCM2_s_node::resolved`).
    /// 8. A circle (2 or 12) needs `equal_radius(P, false)`, and the type 12 then gives `None`. An ellipse needs
    ///    `equal_radius(P, false)` and `equal_minor_radius(P)`.
    /// 9. The component 514 of the bond of O (h +64) with `centre_only` of O (slot 115), the component 514 of the
    ///    plain bond with `centre_only` of P, and the same with 1025 and `angle_only` (slot 113) give `None`.
    /// 10. If the component of the plain bond has the direction (1), the rigid star of the star bond needs an active
    ///     angle, and F must be `true`.
    /// 11. If P or O is not fixed (+140), or if D is not a COINCIDENT (6) or a TANGENT (7), the result is the
    ///     configuration. Else a bond of the type of D of P (`store_all_bonds(type)`, 0x5ecc80) must go to a node
    ///     with the identity class of O (more than 0).
    ///
    /// # Panics
    ///
    /// For a star d node of the type 42 (the pattern star case, task B.4), and for the panics of `symmetric_to` (a node
    /// that is not a point or a line) and of the type classes.
    #[must_use]
    pub fn find_rigid_star_rearrangement_configuration(&self, g: Id<GNode>) -> Option<RigidStarConfiguration> {
        if self.identical_to_not_resolvable(g, None) {
            return None;
        }
        let mut stack = Vec::new();
        self.store_active_bonds(g, None, &mut stack);
        let (mut plain, mut star_bond, mut equal_radii) = (None, None, 0);
        for &h in stack.iter().rev() {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind == ConstraintKind::EQUAL_RADIUS {
                equal_radii += 1;
            } else if let Some(rigid) = self.rigid_star_data_of_d(d) {
                if rigid.component != BOTH_COMPONENTS || star_bond.is_some() {
                    return None;
                }
                star_bond = Some(h);
            } else {
                if plain.is_some() || self.star_of_d(d).is_some() {
                    return None;
                }
                plain = Some(h);
            }
        }
        let (plain, star_bond) = (plain?, star_bond?);
        let star_d = self.bonds[star_bond].d_node;
        let star = self
            .star_of_d(star_d)
            .expect("a rigid star d node is a star d node (slot 279)");
        let axis = self.star_third_node(star);
        if g == axis {
            return None;
        }
        let mut image = self.other_node(plain);
        let partner = self.star_partner_of(star, self.bonds[star_bond].g_node)?;
        let c = GComp::of_kind(self.geometry(g).kind).rigid();
        let component = self.applies_to(plain);
        if component.0 & c.0 == 0 {
            return None;
        }
        let class = self.g_nodes[image].identity_class;
        if class > 0 && class == self.g_nodes[partner].identity_class {
            return None;
        }
        // The types table 0: `prepare_for_resolve` writes 0 into the global data +216 before the resolve stage.
        if let Some(t) = self.type_classes.type_class(image, c, 0)
            && Some(t) == self.type_classes.type_class(partner, c, 0)
        {
            return None;
        }
        let d = self.bonds[plain].d_node;
        if self.d_rows(d) != 1
            || crate::numeric::cache::a_dimension(self.d_nodes[d].kind)
            || self.equal_size_of_d(d).is_some()
            || self.d_directed(d)
            || self.an_alias_parametric(image)
        {
            return None;
        }
        let mut angle = true;
        match self.d_nodes[star_d].kind.0 {
            SYMMETRY_STAR_D => {
                if !self.axis_supported_for_laddering(axis) {
                    return None;
                }
                let (found, by) = self.symmetric_to_active_centre(image, axis);
                if let Some(by) = by {
                    let rigid = self
                        .symmetry_star_of_d(by)
                        .and_then(|s| self.g_nodes[s].rigid_star)
                        .expect("the d node of symmetric_to is a star d node of a symmetry star (slot 288)");
                    angle = rigid.active_angle();
                }
                image = found?;
            }
            PATTERN_STAR_D => not_ported(
                "the pattern star case (self_patterned, patterned, actively_patterned_to) of \
                 find_rigid_star_rearrangement_configuration",
                0x91_9b20,
                "B.4",
            ),
            _ => return None,
        }
        if self.g_resolved(self.graph_node(image)) {
            return None;
        }
        let kind = self.geometry(g).kind.0;
        if matches!(kind, 2 | 12) && (!self.equal_radius_classes(g, partner) || kind == 12) {
            return None;
        }
        if kind == 3 && (!self.equal_radius_classes(g, partner) || !self.equal_minor_radius(g, partner)) {
            return None;
        }
        let pair = self.bonds[plain].pair.expect("a bond of a d node has a pair (+64)");
        let other_component = self.applies_to(pair);
        if (other_component == GComp::CIRCLE && self.centre_only(image))
            || (component == GComp::CIRCLE && self.centre_only(partner))
            || (other_component == GComp::LINE && self.angle_only(image))
            || (component == GComp::LINE && self.angle_only(partner))
        {
            return None;
        }
        if component.has_sub_component(GComp::DIRECTION) {
            let rigid = self
                .rigid_star_data_of_d(star_d)
                .expect("the star bond has a rigid star (slot 280)");
            if !rigid.active_angle() || !angle {
                return None;
            }
        }
        let configuration = RigidStarConfiguration {
            plain,
            star_bond,
            image,
            equal_radii,
        };
        let fixed = |x: Id<GNode>| self.g_nodes[x].fixed == FixedState::FIXED;
        if !fixed(partner) || !fixed(image) || !matches!(self.d_nodes[d].kind.0, 6 | 7) {
            return Some(configuration);
        }
        let image_class = self.g_nodes[image].identity_class;
        let mut bonds = Vec::new();
        self.store_all_bonds_of_kind(partner, self.d_nodes[d].kind, None, &mut bonds);
        bonds
            .iter()
            .rev()
            .any(|&h| {
                let class = self.g_nodes[self.other_node(h)].identity_class;
                class > 0 && image_class == class
            })
            .then_some(configuration)
    }

    /// `DCM2_g_node::rigid_star_rearrangement_resolvable(alt)` (0x91a500), the last call of `star_set_resolvable`
    /// (0x921840). The result is [`RIGID_STAR_REARRANGEMENT`] or 0. O(n + b) in the bonds of `g` and of its
    /// identicals.
    ///
    /// 1. The manager globals byte +19 ("use best code") 0 gives 0.
    /// 2. A node with internal freedoms (the table 0xb97c60) needs a util of its active bonds (`store_all_active`,
    ///    then `load_bonds`) that `not_resolvable` accepts and that `internally_resolvable` (slot 164) gives `true`
    ///    for, after `count_active`.
    /// 3. [`Self::find_rigid_star_rearrangement_configuration`] must find the configuration. Then the alt becomes
    ///    `g`.
    /// 4. The s index of [`Self::calculate_rigid_star_rearrangement_s_index`] must be more than the angular
    ///    resolution (the manager globals +96, `comisd` with `jbe`: a NaN gives 0).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::resolving_util_of_bonds`] and of the configuration.
    pub fn rigid_star_rearrangement_resolvable(&self, g: Id<GNode>, alt: Option<&mut Id<GNode>>) -> i32 {
        if !self.globals.use_best_code {
            return 0;
        }
        if super::resolve::internal_freedoms(self.geometry(g).kind) != 0 {
            let mut stack = Vec::new();
            self.store_active_bonds(g, None, &mut stack);
            stack.reverse();
            let u = self.resolving_util_of_bonds(g, stack);
            if self.util_not_resolvable(&u) {
                return 0;
            }
            assert!(
                !self
                    .r_nodes
                    .iter()
                    .any(|(_, r)| r.g_node == g && r.depends_on_inequality),
                "DCM2_g_node::internally_resolvable (0x8fee40) of a radius node that depends on an inequality comes \
                 with task C.1kz"
            );
            if !self.internally_resolvable(g, &u) {
                return 0;
            }
        }
        if self.find_rigid_star_rearrangement_configuration(g).is_none() {
            return 0;
        }
        if let Some(a) = alt {
            *a = g;
        }
        let s = self.calculate_rigid_star_rearrangement_s_index(g);
        if crate::branch::jbe(s, self.globals.resolutions.angular) {
            return 0;
        }
        RIGID_STAR_REARRANGEMENT
    }

    /// `DCM2_g_node::calculate_rigid_star_rearrangement_s_index()` (0x91a420). O(n + b), as the configuration.
    ///
    /// With no configuration, the result is 0.0. Else the star d node loads the star bond (slot 326,
    /// `load_into_bond(b, h, g, false)`: the star loader 0x682c30 does not read `g`), and a solver of that one bond
    /// gives `s_index(true)`. The case 4 gives 2.0, and each other case gives the value.
    ///
    /// # Panics
    ///
    /// For the panics of the loader and of `s_index_from_one`.
    #[must_use]
    pub fn calculate_rigid_star_rearrangement_s_index(&self, g: Id<GNode>) -> f64 {
        let Some(configuration) = self.find_rigid_star_rearrangement_configuration(g) else {
            return 0.0;
        };
        self.star_bond_s_index(configuration.star_bond)
    }

    /// `DCM2_g_node::rigid_star_rearrangement_resolve_level()` (0x91a310). The result is 0, 1, or 2. O(n + b) for the
    /// configuration, and the cost of two `resolvable` calls.
    ///
    /// With no configuration, the level is 0. Else the other two nodes of the star d node of the star bond
    /// (`DCM2_star_d_node::other_two_nodes`, the d node of slot 324) give the level 2 if the graph node of one of the
    /// two is resolvable (slot 165, `resolvable(null, null, true, null)`), first the first node. Else the level is 1.
    ///
    /// # Panics
    ///
    /// For the panics of the configuration and of `resolvable`.
    pub fn rigid_star_rearrangement_resolve_level(&mut self, g: Id<GNode>) -> i32 {
        let Some(configuration) = self.find_rigid_star_rearrangement_configuration(g) else {
            return 0;
        };
        self.star_bond_resolve_level(configuration.star_bond)
    }

    /// `DCM2_g_node::find_partial_star_configuration(a1, a2, a3)` (0x919490) of the line `g`. The result is the
    /// PARALLEL bond (`a1`), the star bond (`a2`), and the rigid star of the matching star d node (`a3`), or `None`.
    /// O(b) in the bonds of the other end of the PARALLEL bond.
    ///
    /// 1. `g` must have two active bonds (+168, its +16), h1 at the head and h2 after it, with not more than two rows
    ///    (slot 64) in total.
    /// 2. One of the two bonds must be a PARALLEL (4), and the other a star d node (slot 324) with no active centre
    ///    component (slot 304). The original tests h1 as the PARALLEL first.
    /// 3. A is the end of the third star d node of the star of the star bond (slot 279, +544), L the other end of the
    ///    PARALLEL bond, and P the star partner of `g` (slot 277), which can be null.
    /// 4. The first of the active bonds of L, from the head, whose d node D has the type of the star d node, an active
    ///    centre component (slot 304) and no active angle component (slot 303), a rigid star (slot 280) whose third
    ///    end is A, and a star partner of L (slot 277) that is parallel to P (`DCM2_g_node::parallel`, the parallel
    ///    class +148) gives the result.
    #[must_use]
    pub fn find_partial_star_configuration(&self, g: Id<GNode>) -> Option<(Id<Bond>, Id<Bond>, Id<GNode>)> {
        let active = self.active_bonds(g);
        let &[h1, h2] = active.as_slice() else {
            return None;
        };
        let (d1, d2) = (self.bonds[h1].d_node, self.bonds[h2].d_node);
        if self.d_rows(d1) + self.d_rows(d2) > 2 {
            return None;
        }
        let star_without_centre = |d: Id<DNode>| self.star_of_d(d).is_some() && !self.active_centre_component(d);
        let (parallel, star_bond) = if self.d_nodes[d1].kind == ConstraintKind::PARALLEL && star_without_centre(d2) {
            (h1, h2)
        } else if self.d_nodes[d2].kind == ConstraintKind::PARALLEL && star_without_centre(d1) {
            (h2, h1)
        } else {
            return None;
        };
        let star_d = self.bonds[star_bond].d_node;
        let star = self
            .star_of_d(star_d)
            .expect("the star bond has a star d node (slot 324)");
        let axis = self.star_third_node(star);
        let line = self.other_node(parallel);
        let partner = self.star_partner_of(star, g);
        for h in self.active_bonds(line) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind != self.d_nodes[star_d].kind
                || !self.active_centre_component(d)
                || self.active_angle_component(d)
            {
                continue;
            }
            let other = self
                .star_of_d(d)
                .expect("a d node with an active centre is a rigid star d node");
            if self.star_third_node(other) != axis {
                continue;
            }
            if let (Some(x), Some(p)) = (self.star_partner_of(other, line), partner)
                && self.g_parallel(x, p)
            {
                return Some((parallel, star_bond, other));
            }
        }
        None
    }

    /// `DCM2_g_node::partial_star_resolvable(alt)` (0x919740), the second call of `locally_resolvable` (0x9095e0). The
    /// result is 7 or 0. O(b), as the configuration.
    ///
    /// The manager globals byte +19 ("use best code") 0 gives 0. A line with a configuration of
    /// [`Self::find_partial_star_configuration`] gives 7, and the alt becomes `g`. Each other node gives 0.
    pub fn partial_star_resolvable(&self, g: Id<GNode>, alt: Option<&mut Id<GNode>>) -> i32 {
        if !self.globals.use_best_code
            || self.geometry(g).kind != crate::model::kinds::GeometryKind::LINE
            || self.find_partial_star_configuration(g).is_none()
        {
            return 0;
        }
        if let Some(a) = alt {
            *a = g;
        }
        PARTIAL_STAR
    }

    /// `DCM2_g_node::calculate_partial_star_s_index()` (0x9198b0): the s index of the star bond of the configuration,
    /// as [`Self::calculate_rigid_star_rearrangement_s_index`]. With no configuration, the result is 0.0. O(b).
    ///
    /// # Panics
    ///
    /// For the panics of the loader and of `s_index_from_one`.
    #[must_use]
    pub fn calculate_partial_star_s_index(&self, g: Id<GNode>) -> f64 {
        let Some((_, star_bond, _)) = self.find_partial_star_configuration(g) else {
            return 0.0;
        };
        self.star_bond_s_index(star_bond)
    }

    /// `DCM2_g_node::partial_star_resolve_level()` (0x9197a0): the level of
    /// [`Self::rigid_star_rearrangement_resolve_level`] with the star bond of the partial star configuration. O(b),
    /// and the cost of two `resolvable` calls.
    pub fn partial_star_resolve_level(&mut self, g: Id<GNode>) -> i32 {
        let Some((_, star_bond, _)) = self.find_partial_star_configuration(g) else {
            return 0;
        };
        self.star_bond_resolve_level(star_bond)
    }

    /// The s index of the star bond `h`: slot 326 of its d node (`load_into_bond(b, h, g, false)`) and
    /// `DCM2_geometry_solver(b, null).s_index(true)`. The case 4 gives 2.0, and each other case gives the value. O(1).
    fn star_bond_s_index(&self, h: Id<Bond>) -> f64 {
        let (b, _) = self.load_into_bond(h, false);
        let s = GeometrySolver::new(vec![b]).s_index(true);
        if s.case == SIndexCase::LARGE { 2.0 } else { s.value }
    }

    /// The level of the star bond `h`: the other two nodes of its star d node (`DCM2_star_d_node::other_two_nodes`)
    /// give 2 if the graph node of one of the two is resolvable (slot 165, `resolvable(null, null, true, null)`),
    /// first the first node. Else 1.
    fn star_bond_resolve_level(&mut self, h: Id<Bond>) -> i32 {
        let d = self.bonds[h].d_node;
        let star = self.star_of_d(d).expect("the star bond has a star d node (slot 324)");
        let (a, b) = self.other_two_nodes(star, d);
        for x in [a, b] {
            let node = self.graph_node(x);
            if self.resolvable(node, true, false).0 != 0 {
                return 2;
            }
        }
        1
    }

    /// `DCM2_g_node::resolve_partial_star_rearrangement(R, U)` (0x919980).
    ///
    /// # Panics
    ///
    /// Always: the port comes with task B.4.
    pub fn resolve_partial_star_rearrangement(
        &mut self,
        p: Id<super::Partition>,
        g: Id<GNode>,
        unknown: Id<crate::model::list::NodeList<GNode>>,
    ) -> bool {
        let _ = (p, g, unknown);
        not_ported("DCM2_g_node::resolve_partial_star_rearrangement", 0x91_9980, "B.4")
    }

    /// `DCM2_g_node::resolve_rigid_star_rearrangement(R, U)` (0x91a6a0).
    ///
    /// # Panics
    ///
    /// Always: the port comes with task B.4.
    pub fn resolve_rigid_star_rearrangement(
        &mut self,
        p: Id<super::Partition>,
        g: Id<GNode>,
        unknown: Id<crate::model::list::NodeList<GNode>>,
    ) -> bool {
        let _ = (p, g, unknown);
        not_ported("DCM2_g_node::resolve_rigid_star_rearrangement", 0x91_a6a0, "B.4")
    }
}

#[cfg(test)]
mod tests;
