//! The pattern analyses of step 2 of `DCM2_prune_constrained_to_fixed` for a bond of the type 42 (a star d node of a
//! pattern star): `analyse_pattern` (0x4dcb70), `analyse_linear_pattern` (0x4dbde0), `analyse_circular_pattern_pat`
//! (0x4d8510), and `analyse_circular_pattern` (0x4dc370).
//!
//! A pattern star has the two ends gact and goth and the pattern node (the third node, the type 16 or 17). The
//! components of the star are used as in a symmetry star (bit 1 the angle, bit 2 the centre of the integer +48 of its
//! star d nodes).

use super::equivalences::Make;
use super::node::BondResult;
use super::{bond_type, comp, not_ported};
use crate::construct::bond::BondData;
use crate::construct::three_ended::t_p_p_lpattern;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};
use dcm_frustum::app::Application;

/// The component mask of a centre: all the components, or the centre
const CENTRE: i32 = 3;

/// The component mask of a direction: all the components, or the direction
const DIRECTION: i32 = 5;

/// The used mark of the angle component of a star d node (bit 1 of +48)
const ANGLE_USED: i32 = 2;

/// The used mark of the centre component of a star d node (bit 2 of +48)
const CENTRE_USED: i32 = 4;

impl<F: Application> System<F> {
    /// `DCM2_constrained_to_fixed::analyse_pattern(h, identicals)` (0x4dcb70): the pattern node P of the star at the
    /// other end of `h` (slot 134 of the star, its star d node +544, and the g node of the first bond of that d node).
    /// A linear pattern P (slot 137, `linear_pattern_node`) gives 6 if it is the own node of `h`, else
    /// [`Self::ctf_analyse_linear_pattern`]. A circular pattern P (slot 138) gives
    /// [`Self::ctf_analyse_circular_pattern_pat`] if P is the own node, else [`Self::ctf_analyse_circular_pattern`].
    /// Each other node gives 0. O(1), plus the analysis.
    pub(super) fn ctf_analyse_pattern(&mut self, h: Id<Bond>, identicals: &[Id<GNode>]) -> BondResult {
        let own = self.bonds[h].g_node;
        let pattern = self
            .bond_pattern_node(h)
            .expect("analyse_pattern (0x4dcb70): a bond of the type 42 has a pattern node");
        match self.geometry(pattern).kind {
            GeometryKind::LINEAR_PATTERN if pattern == own => BondResult::Simultaneous,
            GeometryKind::LINEAR_PATTERN => self.ctf_analyse_linear_pattern(h, identicals),
            GeometryKind::CIRCULAR_PATTERN if pattern == own => self.ctf_analyse_circular_pattern_pat(h),
            GeometryKind::CIRCULAR_PATTERN => self.ctf_analyse_circular_pattern(h, identicals),
            _ => BondResult::Nothing,
        }
    }

    /// `DCM2_constrained_to_fixed::analyse_linear_pattern(h, identicals)` (0x4dbde0): the bond `h` of an end g of a
    /// linear pattern star, with the pattern node P (slot 290, `pattern_node`) and the star partner Q of g (slot 291,
    /// `pattern_star`, then `DCM2_star_node::partner`). m is the multiplier of the d node
    /// (`DCM2_pattern_d_node::multiplier`). O(n + b) for the walk of a move.
    ///
    /// 1. If the integer +48 of P or of Q is 0: 0. The angle component is done if it is not active (slot 303) or if
    ///    it is used (bit 1 of +48 of the d node), and the centre component in the same way (slot 304, bit 2).
    /// 2. A line g: 0 unless P has the components 0x81 and 5 and Q is fixed. With the full position of g (the
    ///    components 0x41): 0 if the centre is done, else `5 − DCM2_geometries_centre_patterned(g, Q, P, m)`. Else
    ///    `DCM2_t_make_centre_lpatterned` moves g.
    /// 3. Each type other than a point and a circle gives 0. Then 0 unless Q has the centre (the components 3) and P
    ///    is fixed. With no centre of g: 0 if a component is done, else `DCM2_t_make_centre_lpatterned` moves g (the
    ///    equivalences with the CONCENTRIC and the component 2, the two components used, and 1, or 5 for a failure).
    ///    With the centre of g and an open angle: 5 if `DCM2_geometries_angle_patterned(g, Q, P, m)` is false, 3 if
    ///    the centre is done, else 2 if `DCM2_geometries_centre_patterned` is true and 5 if not. With the angle done:
    ///    2 if the centre is done, else 4 or 5 from `DCM2_geometries_centre_patterned`.
    ///
    /// # Panics
    ///
    /// At `DCM2_t_make_centre_lpatterned` of a line (`t_lpos_l_lpattern`, 0x4dc028), which the port does not have
    /// (task K.3).
    pub(super) fn ctf_analyse_linear_pattern(&mut self, h: Id<Bond>, identicals: &[Id<GNode>]) -> BondResult {
        let d = self.bonds[h].d_node;
        let own = self.bonds[h].g_node;
        let star = self
            .pattern_star_of_d(d)
            .expect("analyse_linear_pattern (0x4dbde0): a d node of the type 42 has a pattern star (slot 291)");
        let pattern = self.star_third_node(star);
        let partner = self
            .star_partner_of(star, own)
            .expect("analyse_linear_pattern (0x4dbde0): an end of a pattern star has a partner");
        let n = |s: &Self, x: Id<GNode>| s.g_nodes[x].number;
        if n(self, pattern) == 0 || n(self, partner) == 0 {
            return BondResult::Nothing;
        }
        let m = self.ctf_pattern_d_multiplier(d);
        let rigid = self.ctf_rigid_star_of(d);
        let number = self.d_nodes[d].number;
        let angle_done = !rigid.active_angle() || number & ANGLE_USED != 0;
        let centre_done = !rigid.active_centre() || number & CENTRE_USED != 0;
        let centre = |s: &Self| m != 0 && s.centre_patterned(own, partner, pattern, m);
        let kind = u32::try_from(self.geometry(own).kind.0).unwrap_or(u32::MAX);
        if kind == 1 {
            if n(self, pattern) & 0x81 == 0
                || !self.ctf_all_components_fixed(partner)
                || n(self, pattern) & DIRECTION == 0
            {
                return BondResult::Nothing;
            }
            if n(self, own) & 0x41 != 0 {
                if centre_done {
                    return BondResult::Nothing;
                }
                return if centre(self) {
                    BondResult::CentreComponent
                } else {
                    BondResult::Inconsistent
                };
            }
            not_ported(
                "DCM2_t_make_centre_lpatterned of a line in analyse_linear_pattern",
                0x4d_c028,
            );
        }
        if kind & !2 != 0 || n(self, partner) & CENTRE == 0 || !self.ctf_all_components_fixed(pattern) {
            return BondResult::Nothing;
        }
        if n(self, own) & CENTRE == 0 {
            if angle_done || centre_done {
                return BondResult::Nothing;
            }
            let Some(t) = self.ctf_t_make_centre_lpatterned(own, partner, pattern, d) else {
                return BondResult::Inconsistent;
            };
            self.ctf_transform_stack(identicals, &t);
            self.ctf_matching_one(own, bond_type::CONCENTRIC, Make::Concentric, comp::CENTRE, None);
            self.ctf_mark_angle_component_used(d);
            self.ctf_mark_centre_component_used(d);
            return BondResult::Solved;
        }
        if !angle_done {
            if m != 0 && self.angle_patterned(own, partner, pattern, m, false) {
                if centre_done {
                    return BondResult::AngleComponent;
                }
                if centre(self) {
                    return BondResult::Prune;
                }
            }
            return BondResult::Inconsistent;
        }
        if centre_done {
            return BondResult::Prune;
        }
        if centre(self) {
            BondResult::CentreComponent
        } else {
            BondResult::Inconsistent
        }
    }

    /// `DCM2_t_make_centre_lpatterned(g, Q, P, data, T)` (0x7b8df0) for a point or a circle `g`: the bond data `(g, Q,
    /// data, true, 0.0, P)` with the data of the PATTERNED d node of the star of `d` (slot 300,
    /// `original_dimension_data`), then `t_p_p_lpattern` ([`t_p_p_lpattern`]). Its multiplier is slot 22 of the data
    /// with (Q, g). The result is the transform T from the identity if `t_p_p_lpattern` gives 2, else `None`. O(1).
    fn ctf_t_make_centre_lpatterned(
        &self,
        own: Id<GNode>,
        partner: Id<GNode>,
        pattern: Id<GNode>,
        d: Id<DNode>,
    ) -> Option<Transform2d> {
        let origin = self
            .pattern_star_origin(d)
            .expect("DCM2_t_make_centre_lpatterned (0x7b8df0): a pattern star has its PATTERNED d node");
        let data = self.d_nodes[origin].data;
        let globals = self.bond_globals();
        let mut b = BondData::new(
            Some(self.bond_geometry(own)),
            Some(self.bond_geometry(partner)),
            Some(data),
            true,
            0.0,
            Some(self.bond_geometry(pattern)),
            globals,
        );
        b.pattern_multiplier = self.signed_pattern_multiplier(origin, partner, own);
        let mut t = Transform2d::IDENTITY;
        (t_p_p_lpattern(&b, &mut t) == TStatus::Exact).then_some(t)
    }

    /// `DCM2_constrained_to_fixed::analyse_circular_pattern_pat(P, h, null, identicals)` (0x4d8510): the bond `h` of
    /// the circular pattern node P of its star, with the ends A (gact) and B (goth) of the star and the multiplier m of
    /// the PATTERNED d node (slot 292, `pattern_multiplier()`, the cached multiplier with no sign). O(1).
    ///
    /// 1. A closed pattern only: the integer +540 of the pattern node is 0 gives 0.
    /// 2. If A is a line (the type 1) and A and B have the direction (the components 5): with no centre of P (the
    ///    components 3), 3 if `DCM2_geometries_angle_patterned(A, B, P, m, L, A, null)`, else 5. Else with no centre of
    ///    P: 0.
    /// 3. 0 unless A and B are fixed. The angle is done if it is not active (slot 303) or used (bit 1), and the centre
    ///    in the same way (slot 304, bit 2).
    /// 4. A point A: 5 if `DCM2_geometries_centre_patterned(A, B, P, m, L, A)` is false. A line A: 5 if the angle test
    ///    or then the centre test is false. Then 4 if the angle is done, 3 if the centre is done, else 2. Each other type
    ///    gives 0.
    ///
    /// # Panics
    ///
    /// For the tests of the lines of a circular pattern (slots 179 and 180 of `DCM2_circular_pattern`, 0x5be9a0 and
    /// 0x5c4d60), which the port reads only for points: task K.3.
    fn ctf_analyse_circular_pattern_pat(&self, h: Id<Bond>) -> BondResult {
        let pattern = self.bonds[h].g_node;
        let d = self.bonds[h].d_node;
        let star = self
            .pattern_star_of_d(d)
            .expect("analyse_circular_pattern_pat (0x4d8510): a d node of the type 42 has a pattern star (slot 291)");
        let (a, b) = (self.gact_node(star), self.goth_node(star));
        if self.ctf_closed_pattern(pattern) == 0 {
            return BondResult::Nothing;
        }
        let origin = self
            .pattern_star_origin(d)
            .expect("analyse_circular_pattern_pat (0x4d8510): a pattern star has its PATTERNED d node");
        let m = self.patterned_d(origin).map_or(0, |x| x.multiplier);
        let n = |s: &Self, x: Id<GNode>| s.g_nodes[x].number;
        let kind = self.geometry(a).kind;
        let lines = kind == GeometryKind::LINE && n(self, a) & DIRECTION != 0 && n(self, b) & DIRECTION != 0;
        if n(self, pattern) & CENTRE == 0 {
            if !lines {
                return BondResult::Nothing;
            }
            return if self.ctf_circular_angle_patterned(a, b, pattern, m) {
                BondResult::AngleComponent
            } else {
                BondResult::Inconsistent
            };
        }
        if !self.ctf_all_components_fixed(a) || !self.ctf_all_components_fixed(b) {
            return BondResult::Nothing;
        }
        let rigid = self.ctf_rigid_star_of(d);
        let number = self.d_nodes[d].number;
        let angle_done = !rigid.active_angle() || number & ANGLE_USED != 0;
        let centre_done = !rigid.active_centre() || number & CENTRE_USED != 0;
        let patterned = match kind {
            GeometryKind::POINT => self.ctf_circular_centre_patterned(a, b, pattern, m),
            GeometryKind::LINE => {
                self.ctf_circular_angle_patterned(a, b, pattern, m)
                    && self.ctf_circular_centre_patterned(a, b, pattern, m)
            }
            _ => return BondResult::Nothing,
        };
        if !patterned {
            BondResult::Inconsistent
        } else if angle_done {
            BondResult::CentreComponent
        } else if centre_done {
            BondResult::AngleComponent
        } else {
            BondResult::Prune
        }
    }

    /// `DCM2_constrained_to_fixed::analyse_circular_pattern(g, h, null, identicals)` (0x4dc370): the bond `h` of an
    /// end g of a circular pattern star, with the pattern node P (slot 290, then slot 138), the star partner Q of g
    /// (`DCM2_star_node::partner`), and the multiplier m of the d node (`DCM2_pattern_d_node::multiplier`). O(1).
    ///
    /// 1. A closed pattern only: the integer +540 of the pattern node is 0 gives 0.
    /// 2. If g and Q are fixed and P has the centre (the components 3): 2 if `satisfied_with_parameter_constraints(d)`,
    ///    else 5. Else with the centre component not active (slot 304): 0. Then 0 if a component is used, or if the
    ///    angle component is not active (slot 303).
    /// 3. K is true if P has the centre and Q is fixed. A point g with K: with no component of g, the centre move
    ///    (`DCM2_t_make_centre_cpatterned`). Else 2 if g is fixed and `DCM2_geometries_centre_patterned(g, Q, P, m)`, 5
    ///    if it is false, and 0 if g is not fixed.
    /// 4. Else 0 unless g is a line and Q has the direction (the components 5). With no component of g: the angle and
    ///    the centre moves (`DCM2_t_make_angle_cpatterned`, then `DCM2_t_make_centre_cpatterned`). If g and K are
    ///    fixed: 2 if the angle test and the centre test are true, else 5. Else the direction of g gives 3 or 5 from
    ///    the angle test, and the full position of g (0x41) with K gives 4 or 5 from the centre test. Else 0.
    ///
    /// # Panics
    ///
    /// At `DCM2_t_make_centre_cpatterned` (0x4dc4ef) and `DCM2_t_make_angle_cpatterned` (0x4dc567), and at the tests of
    /// the lines of a circular pattern: task K.3.
    fn ctf_analyse_circular_pattern(&mut self, h: Id<Bond>, _identicals: &[Id<GNode>]) -> BondResult {
        let d = self.bonds[h].d_node;
        let own = self.bonds[h].g_node;
        let pattern = self
            .bond_pattern_node(h)
            .expect("analyse_circular_pattern (0x4dc370): a bond of the type 42 has a pattern node");
        let star = self
            .pattern_star_of_d(d)
            .expect("analyse_circular_pattern (0x4dc370): a d node of the type 42 has a pattern star (slot 291)");
        let partner = self
            .star_partner_of(star, own)
            .expect("analyse_circular_pattern (0x4dc370): an end of a pattern star has a partner");
        if self.ctf_closed_pattern(pattern) == 0 {
            return BondResult::Nothing;
        }
        let n = |s: &Self, x: Id<GNode>| s.g_nodes[x].number;
        let rigid = self.ctf_rigid_star_of(d);
        let number = self.d_nodes[d].number;
        let angle_used = !rigid.active_angle() || number & ANGLE_USED != 0;
        let fixed = self.ctf_all_components_fixed(own)
            && self.ctf_all_components_fixed(partner)
            && n(self, pattern) & CENTRE != 0;
        if fixed {
            return if self.ctf_satisfied_with_parameter_constraints(d) {
                BondResult::Prune
            } else {
                BondResult::Inconsistent
            };
        }
        if !rigid.active_centre() || number & CENTRE_USED != 0 || angle_used {
            return BondResult::Nothing;
        }
        let m = self.ctf_pattern_d_multiplier(d);
        let known = n(self, pattern) & CENTRE != 0 && self.ctf_all_components_fixed(partner);
        let kind = self.geometry(own).kind;
        if known && kind == GeometryKind::POINT {
            if n(self, own) == 0 {
                not_ported("DCM2_t_make_centre_cpatterned in analyse_circular_pattern", 0x4d_c4ef);
            }
            if !self.ctf_all_components_fixed(own) {
                return BondResult::Nothing;
            }
            return if self.ctf_circular_centre_patterned(own, partner, pattern, m) {
                BondResult::Prune
            } else {
                BondResult::Inconsistent
            };
        }
        if kind != GeometryKind::LINE || n(self, partner) & DIRECTION == 0 {
            return BondResult::Nothing;
        }
        let own_number = n(self, own);
        if own_number == 0 {
            not_ported("DCM2_t_make_angle_cpatterned in analyse_circular_pattern", 0x4d_c567);
        }
        if self.ctf_all_components_fixed(own) && known {
            return if self.ctf_circular_angle_patterned(own, partner, pattern, m)
                && self.ctf_circular_centre_patterned(own, partner, pattern, m)
            {
                BondResult::Prune
            } else {
                BondResult::Inconsistent
            };
        }
        if own_number & DIRECTION != 0 {
            return if self.ctf_circular_angle_patterned(own, partner, pattern, m) {
                BondResult::AngleComponent
            } else {
                BondResult::Inconsistent
            };
        }
        if own_number & 0x41 != 0 && known {
            return if self.ctf_circular_centre_patterned(own, partner, pattern, m) {
                BondResult::CentreComponent
            } else {
                BondResult::Inconsistent
            };
        }
        BondResult::Nothing
    }

    /// The integer +540 of the pattern node `pattern` (slot 138): not 0 for a closed circular pattern. O(1).
    fn ctf_closed_pattern(&self, pattern: Id<GNode>) -> i32 {
        self.g_nodes[pattern].pattern.as_ref().map_or(0, |node| node.int_540)
    }

    /// `DCM2_geometries_angle_patterned(a, b, P, m, L, A, null)` (0x5c1bc0) of a circular pattern: 0 for m = 0, else
    /// slot 179 of P. O(1).
    ///
    /// # Panics
    ///
    /// For a line `a`: the port reads slot 179 of a circular pattern only for points (task K.3).
    fn ctf_circular_angle_patterned(&self, a: Id<GNode>, b: Id<GNode>, pattern: Id<GNode>, m: i32) -> bool {
        if self.geometry(a).kind == GeometryKind::LINE {
            not_ported(
                "DCM2_circular_pattern::angle_patterned of two lines in step 2",
                0x5b_e9a0,
            );
        }
        m != 0 && self.angle_patterned(a, b, pattern, m, false)
    }

    /// `DCM2_geometries_centre_patterned(a, b, P, m, L, A)` (0x5c1bf0) of a circular pattern: 0 for m = 0, else slot
    /// 180 of P. O(1).
    ///
    /// # Panics
    ///
    /// For a line `a`: the port reads slot 180 of a circular pattern only for points (task K.3).
    fn ctf_circular_centre_patterned(&self, a: Id<GNode>, b: Id<GNode>, pattern: Id<GNode>, m: i32) -> bool {
        if self.geometry(a).kind == GeometryKind::LINE {
            not_ported(
                "DCM2_circular_pattern::centre_patterned of two lines in step 2",
                0x5c_4d60,
            );
        }
        m != 0 && self.centre_patterned(a, b, pattern, m)
    }
}
