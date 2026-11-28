//! The pattern analyses of step 2 of `DCM2_prune_constrained_to_fixed`: `analyse_pattern` (0x4dcb70) for a bond of
//! the type 42 (a star d node of a pattern star) and `analyse_linear_pattern` (0x4dbde0).
//!
//! A pattern star has the two ends gact and goth and the pattern node (the third node, the type 16 or 17). The
//! components of the star are used as in a symmetry star (bit 1 the angle, bit 2 the centre of the integer +48 of its
//! star d nodes).

use super::node::BondResult;
use super::not_ported;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::system::System;
use crate::system::nodes::{Bond, GNode};
use dcm_frustum::app::Application;

impl<F: Application> System<F> {
    /// `DCM2_constrained_to_fixed::analyse_pattern(h, identicals)` (0x4dcb70): the pattern node P of the star at the
    /// other end of `h` (slot 134 of the star, its star d node +544, and the g node of the first bond of that d node).
    /// A linear pattern P (slot 137, `linear_pattern_node`) gives 6 if it is the own node of `h`, else
    /// [`Self::ctf_analyse_linear_pattern`]. A circular pattern P (slot 138) gives `analyse_circular_pattern_pat` if P
    /// is the own node, else `analyse_circular_pattern`. Each other node gives 0. O(1), plus the analysis.
    ///
    /// # Panics
    ///
    /// At `analyse_circular_pattern_pat` (0x4d8510) and `analyse_circular_pattern` (0x4dc370), which the port does
    /// not have (task K.3).
    pub(super) fn ctf_analyse_pattern(&mut self, h: Id<Bond>, identicals: &[Id<GNode>]) -> BondResult {
        let own = self.bonds[h].g_node;
        let pattern = self
            .bond_pattern_node(h)
            .expect("analyse_pattern (0x4dcb70): a bond of the type 42 has a pattern node");
        match self.geometry(pattern).kind {
            GeometryKind::LINEAR_PATTERN if pattern == own => BondResult::Simultaneous,
            GeometryKind::LINEAR_PATTERN => self.ctf_analyse_linear_pattern(h, identicals),
            GeometryKind::CIRCULAR_PATTERN if pattern == own => {
                not_ported("analyse_circular_pattern_pat in analyse_pattern", 0x4d_8510)
            }
            GeometryKind::CIRCULAR_PATTERN => not_ported("analyse_circular_pattern in analyse_pattern", 0x4d_c370),
            _ => BondResult::Nothing,
        }
    }

    /// `DCM2_constrained_to_fixed::analyse_linear_pattern(h, identicals)` (0x4dbde0): the bond `h` of an end g of a
    /// linear pattern star, with the pattern node P (slot 290, `pattern_node`) and the star partner Q of g (slot 291,
    /// `pattern_star`, then `DCM2_star_node::partner`). O(1).
    ///
    /// 1. If the integer +48 of P or of Q is 0: 0. The angle component is done if it is not active (slot 303) or if
    ///    it is used (bit 1 of +48 of the d node), and the centre component in the same way (slot 304, bit 2).
    /// 2. A line g: 0 unless P has the components 0x81 and 5 and Q is fixed. With the full position of g (the
    ///    components 0x41): 0 if the centre is done, else `5 − DCM2_geometries_centre_patterned`. Else
    ///    `DCM2_t_make_centre_lpatterned` moves g.
    /// 3. Each type other than a point and a circle gives 0. Then 0 unless Q has the centre (the components 3) and P
    ///    is fixed. With no centre of g: 0 if a component is done, else `DCM2_t_make_centre_lpatterned` moves g. With
    ///    the centre of g: an open angle gives the test `DCM2_geometries_angle_patterned`. Else 2 if the centre is
    ///    done, and `DCM2_geometries_centre_patterned` (4 or 5) if not.
    ///
    /// The multiplier of the d node (`DCM2_pattern_d_node::multiplier`) is an argument of the pattern tests only: the
    /// port does not read it.
    ///
    /// # Panics
    ///
    /// At `DCM2_geometries_centre_patterned` (0x4dbf8c and 0x4dc011), `DCM2_geometries_angle_patterned` (0x4dc286),
    /// and `DCM2_t_make_centre_lpatterned` (0x4dc028 and 0x4dc0d6), which the port does not have (task K.3).
    pub(super) fn ctf_analyse_linear_pattern(&mut self, h: Id<Bond>, _identicals: &[Id<GNode>]) -> BondResult {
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
        let rigid = self.ctf_rigid_star_of(d);
        let number = self.d_nodes[d].number;
        let angle_done = !rigid.active_angle() || number & 2 != 0;
        let centre_done = !rigid.active_centre() || number & 4 != 0;
        let kind = u32::try_from(self.geometry(own).kind.0).unwrap_or(u32::MAX);
        if kind == 1 {
            if n(self, pattern) & 0x81 == 0 || !self.ctf_all_components_fixed(partner) || n(self, pattern) & 5 == 0 {
                return BondResult::Nothing;
            }
            if n(self, own) & 0x41 != 0 {
                if centre_done {
                    return BondResult::Nothing;
                }
                not_ported("DCM2_geometries_centre_patterned in analyse_linear_pattern", 0x4d_c011);
            }
            not_ported("DCM2_t_make_centre_lpatterned in analyse_linear_pattern", 0x4d_c028);
        }
        if kind & !2 != 0 || n(self, partner) & 3 == 0 || !self.ctf_all_components_fixed(pattern) {
            return BondResult::Nothing;
        }
        if n(self, own) & 3 == 0 {
            if angle_done || centre_done {
                return BondResult::Nothing;
            }
            not_ported("DCM2_t_make_centre_lpatterned in analyse_linear_pattern", 0x4d_c0d6);
        }
        if !angle_done {
            not_ported("DCM2_geometries_angle_patterned in analyse_linear_pattern", 0x4d_c286);
        }
        if centre_done {
            return BondResult::Prune;
        }
        not_ported("DCM2_geometries_centre_patterned in analyse_linear_pattern", 0x4d_bf8c)
    }
}
