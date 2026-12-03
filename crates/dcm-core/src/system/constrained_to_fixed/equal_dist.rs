//! The analysis of an equal size node in step 2 of `DCM2_prune_constrained_to_fixed`: `analyse_equal_dist`
//! (0x4d8c90).

use super::not_ported;
use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::{DNode, GNode};
use dcm_frustum::app::Application;

/// Bit 0 of the flag word +296 of a d node: an identity
const D_IDENTITY: u32 = 1;

impl<F: Application> System<F> {
    /// `DCM2_constrained_to_fixed::analyse_equal_dist(n, solved, used)` (0x4d8c90): the equal size node `n` and the
    /// d nodes of its active hes nodes (`DCM2_equal_size_util::get_next_hes`, from the head of the list +528). O(h)
    /// for h hes nodes.
    ///
    /// 1. s is the size (slot 377), and the size is known if bit 0 or 7 of the +48 of `n` is set. Each d node between
    ///    two fixed geometries whose measured value v (slot 92) is valid: with a known size, |s − v| > L stops the
    ///    analysis. Else the first such d node is F, and the size becomes known. Then s = v.
    /// 2. An unknown size with no such d node stops. An unknown size that becomes known gets
    ///    `DCM2_equal_scalar::set_size(s)` and `update_internal_values(false)`.
    /// 3. Each d node with no used mark (bit 0 of +48), with the ends g1 and g2: g1 goes onto `solved` if g2 alone is
    ///    fixed, g2 if g1 alone is fixed. If the two are fixed: F gets `mark_single_bond_used` and goes onto `used`, and
    ///    each other d node goes onto the stack P.
    /// 4. Each d node of P, from the top, gets slot 58 (`prune(14)`). With F, bit 7 of the +48 of `n` is set.
    ///
    /// # Panics
    ///
    /// For an equal size node with an identity bond (the util collects the equal sizes of its identicals,
    /// `stack_all_identicals`, task K.3), and for a new size of zero (a zero-valued equal size, task K.3). Also for the
    /// panics of [`Self::d_measured_value_in_present_state`],
    /// [`Self::equal_scalar_update_internal_values`], and [`Self::prg_prune_d_node`].
    pub(super) fn ctf_analyse_equal_dist(
        &mut self,
        n: Id<GNode>,
        solved: &mut Vec<Id<GNode>>,
        used: &mut Vec<Id<DNode>>,
    ) {
        if nodes_of_bonds_with_identity(self, n) {
            not_ported("DCM2_equal_size_util of an equal size with identicals", 0x48_6770);
        }
        let mut size = self.equal_scalar_size(n);
        let known = self.g_nodes[n].number & 0x81 != 0;
        let hes: Vec<Id<DNode>> = {
            let e = self.equal_size(n);
            e.hes.iter().take(e.active).copied().collect()
        };
        let linear = self.globals.resolutions.linear;
        let mut have = known;
        let mut first = None;
        for &d in &hes {
            let (g1, g2) = self.ctf_ends(d);
            if !self.ctf_all_components_fixed(g1) || !self.ctf_all_components_fixed(g2) {
                continue;
            }
            let (ok, value) = self.d_measured_value_in_present_state(d);
            if !ok {
                continue;
            }
            if have {
                if (size - value).abs() > linear {
                    return;
                }
            } else {
                first = Some(d);
            }
            have = true;
            size = value;
        }
        if !known {
            if !have {
                return;
            }
            // A size of zero is a zero-valued equal size (`mark_zero_valued_equal_sizes`, 0x483470), whose hes nodes
            // the port does not keep as the original does: in the CAD model of the seed 37122 (size 30), the original
            // has no active hes node at the calls where the port measures 0 (gdb at 0x4d8d13).
            if crate::branch::jbe(size.abs(), linear) {
                not_ported(
                    "DCM2_equal_scalar::set_size of a zero size in analyse_equal_dist (the hes nodes of a zero-valued \
                     equal size)",
                    0x4d_8e1c,
                );
            }
            // `DCM2_equal_scalar::set_size(s)` (0x47fe40): `DCM2_scalar_freedom::set_value(s, 0)` in the present state,
            // and +552 = s. Then `update_internal_values(false)` (0x483820) gives s to each d node of the hes list.
            let state = self.globals.apply_state;
            let equal = self.equal_size_mut(n);
            equal.set_value_in(state, size);
            equal.size = size;
            self.equal_scalar_update_internal_values(n, false, &|_| true);
        }
        let mut prune = Vec::new();
        for &d in &hes {
            if self.d_nodes[d].number & 1 != 0 {
                continue;
            }
            let (g1, g2) = self.ctf_ends(d);
            match (self.ctf_all_components_fixed(g1), self.ctf_all_components_fixed(g2)) {
                (false, true) => solved.push(g1),
                (true, false) => solved.push(g2),
                (true, true) if Some(d) == first => {
                    self.ctf_mark_used(d);
                    used.push(d);
                }
                (true, true) => prune.push(d),
                (false, false) => {}
            }
        }
        while let Some(d) = prune.pop() {
            self.prg_prune_d_node(d);
        }
        if first.is_some() {
            self.g_nodes[n].number |= 0x80;
        }
    }

    /// The two ends of a d node: the g node of its first bond (+120) and of the pair of that bond. O(1).
    fn ctf_ends(&self, d: Id<DNode>) -> (Id<GNode>, Id<GNode>) {
        let h = self.d_nodes[d].bonds[0];
        (self.bonds[h].g_node, self.other_node(h))
    }
}

/// `true` if a bond of `n` (active or passive) has an identity d node (bit 0 of +296). O(b).
fn nodes_of_bonds_with_identity<F: Application>(s: &System<F>, n: Id<GNode>) -> bool {
    crate::model::list::nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[n].bonds)
        .into_iter()
        .any(|h| s.d_nodes[s.bonds[h].d_node].flags & D_IDENTITY != 0)
}
