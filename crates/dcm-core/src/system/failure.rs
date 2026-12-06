//! The failure path of the compute (task K.2, with `set_uncomputed_statuses` of task S.3).
//!
//! A node that fails in the normal compute pass gets `DCM2_g_node::set_uncomputed_statuses` (slot 71, 0x931150) from
//! `compute_node` (0x64adb0). The argument is the partition byte +2786 (the jiggle mode):
//!
//! - In the post mode (option 17703 = 1, +2786 = 0), the node gets the internal status 9 (`NOT_CONSISTENT_PENDING`).
//!   Then `set_failing_statuses_post_evaluate` (0x638890) calls slot 71 again with `true` for each node with the
//!   status 9. That call gives the final status.
//! - In the pre-jiggle mode (+2786 = 1), the normal pass gives the final status at once.
//!
//! The final status is 6 (`NOT_CONSISTENT_DIMENSIONS`) when the computed supports of the node are a rigid set, 7
//! (`NOT_CONSISTENT_OTHER`) when they are not, and 8 (`NOT_CONSISTENT_UNKNOWN`) when the test cannot decide.
//!
//! The submodule `connected` holds the walks over the connected nodes (`large_all_connected`). The submodule `rig`
//! holds the rigid set test (`DCM2_rig`).

use std::collections::BTreeSet;

use dcm_frustum::app::Application;

use super::System;
use super::edit::status_slot;
use super::nodes::{Bond, DNode, GNode, RNode};
use crate::model::arena::Id;
use crate::model::list::nodes_of;

mod connected;
mod numerical;
pub(crate) mod rig;

pub use connected::SeekFixed;

/// The internal status `UNRESOLVED` (1).
const UNRESOLVED: i32 = 1;
/// The internal status `NOT_CONSISTENT_DIMENSIONS` (6).
pub const NOT_CONSISTENT_DIMENSIONS: i32 = 6;
/// The internal status `NOT_CONSISTENT_OTHER` (7).
pub const NOT_CONSISTENT_OTHER: i32 = 7;
/// The internal status `NOT_CONSISTENT_UNKNOWN` (8).
pub const NOT_CONSISTENT_UNKNOWN: i32 = 8;
/// The internal status `NOT_CONSISTENT_PENDING` (9).
pub const NOT_CONSISTENT_PENDING: i32 = 9;
/// The argument 16 of `set_not_consistent`: find the not-consistent status from the supports.
const FIND_STATUS: i32 = 16;
/// The geometry type 15, which `stack_computed_supports` does not stop at.
const TYPE_15: i32 = 15;

/// The g nodes that a `DCM2_flag` marks (the bit of the flag in the dword +32 of each node). The flag of
/// `set_uncomputed_statuses` is a `DCM2_auto_reset_flag`, thus the marks go at the end of the function.
pub type FlaggedNodes = BTreeSet<Id<GNode>>;

/// The two stacks of `stack_computed_supports`, from the top: the computed supports and the bonds of the walk.
pub type ComputedSupports = (Vec<Id<GNode>>, Vec<Id<Bond>>);

/// `CSWTCH_236` (0xba4a50) and `CSWTCH_2262` (0xb9ad68), the same bytes: the states 2, 5, 6, 12, and 13, or 7 thru
/// 9. In these states, `set_not_consistent(16)` gives 8.
fn jiggled_or_drag_state(state: i32) -> bool {
    matches!(state, 2 | 5 | 6 | 7..=9 | 12 | 13)
}

impl<F: Application> System<F> {
    /// `DCM2_s_node::set_worse_status(s)` (slot 30, 0x9d65f0) of a g node: if the internal status of the state is
    /// more than `s` (signed), slot 29 (`DCM2_g_node::set_status`, 0x930f20) writes `s`, and the result is `true`.
    /// `DCM2_g_node::set_status` does not write the statuses 4, 5, 14, and 15. O(1).
    pub fn set_worse_g_status(&mut self, g: Id<GNode>, s: i32) -> bool {
        let k = status_slot(self.globals.apply_state.0);
        if self.g_nodes[g].s_status[k] <= s {
            return false;
        }
        if !matches!(s, 4 | 5 | 14 | 15) {
            self.g_nodes[g].s_status[k] = s;
        }
        true
    }

    /// `DCM2_s_node::set_worse_status(s)` (slot 30, 0x9d65f0) of a d node, with `DCM2_d_node::set_status` (slot 29,
    /// 0x4132e0), which writes each status. O(1).
    pub fn set_worse_d_status(&mut self, d: Id<DNode>, s: i32) -> bool {
        let k = status_slot(self.globals.apply_state.0);
        let node = &mut self.d_nodes[d];
        if node.s_status[k] <= s {
            return false;
        }
        node.s_status[k] = s;
        true
    }

    /// `DCM2_s_node::set_worse_status(s)` (slot 30, 0x9d65f0) of an r node, with `DCM2_r_node::set_status` (slot 29,
    /// 0x942a30), which writes each status. O(1).
    pub fn set_worse_r_status(&mut self, r: Id<RNode>, s: i32) -> bool {
        let k = status_slot(self.globals.apply_state.0);
        let node = &mut self.r_nodes[r];
        if node.s_status[k] <= s {
            return false;
        }
        node.s_status[k] = s;
        true
    }

    /// `DCM2_g_node_util::successfully_computed(g)` (0x603bf0): the internal status is 10, 12, or 13, or the node is
    /// fixed (+140 = 0). O(1).
    #[must_use]
    pub fn successfully_computed(&self, g: Id<GNode>) -> bool {
        matches!(self.s_status(g), 10 | 12 | 13) || self.g_nodes[g].fixed.0 == 0
    }

    /// `DCM2_g_node::stack_computed_supports(supports, null, bonds)` (slot 217, 0x5f01a0) with the recursion of slot
    /// 218 (0x5f02e0). The result is `None` for the result `false` of the original, else the two stacks from the top
    /// (the last push first). O(n + b) in the nodes and the bonds of the connected group.
    ///
    /// The walk marks each node that it visits with a local flag. A node that is not the start, has no geometry
    /// type 15, and is successfully computed goes on the support stack, and the walk does not go through it. Else the
    /// walk goes through the first n bonds of the bond list (+168), with n the active count (+16): each bond to an
    /// unmarked partner that is not the caller goes on the bond stack, and the walk visits the partner.
    ///
    /// After each partner, the original tests `DCM2_d_node::an_internal_equal_distance` (0x40b6f0): a DISTANCE with an
    /// equal distance handler at d node +288. For such a d node, the equal size of its hes node (slot 76, then +8 and
    /// +24) gets slot 270 (`equal_dist`, 0x47f780, the size itself). An equal size that is not successfully computed
    /// gives the result `false`, else it goes on the support stack. Measured with `gdb` in the CAD seed 39401: the
    /// supports of the point app#23 are the circle app#22, an equal size, and the point app#15.
    ///
    /// Slot 217 of a resolved set is `DCM2_resolved_set::stack_computed_supports` (0x5f08f0). The set gets the local
    /// flag. Then, for each support h of the array +528 (the count +536), from the index 0: let p be the g node of
    /// the pair (+64) of h, that is the end of the support that is not a member. If p has no flag, h goes on the bond
    /// stack, and slot 218 of p (the base 0x5f02e0) runs with the set as the caller and a5 = 0. A result `false`
    /// stops the function with the result `false`. The caller argument of slot 217 is null in its only call (slot
    /// 70, `set_not_consistent(16)`), thus the original compares p with null.
    ///
    /// Slot 217 of a ladder resolved set, of a symmetric pair, of a chain, and of a star is the base function
    /// (measured in the relocations of their vtables).
    ///
    /// Measured with `gdb` in the generated COMSOL seed 1705: the first call of slot 217 of a resolved set gives
    /// `true`. From the top, the supports have the application pointers 0xdc00030 and 0xdc00150, and the bonds are on
    /// the nodes 0xdc00070 and 0xdc000c0, as in the port.
    #[must_use]
    pub fn stack_computed_supports(&self, g: Id<GNode>) -> Option<ComputedSupports> {
        let mut flagged = FlaggedNodes::new();
        let (mut supports, mut bonds) = (Vec::new(), Vec::new());
        let complete = if let Some(set) = self.g_nodes[g].set.as_ref() {
            flagged.insert(g);
            set.supports.iter().all(|&h| {
                let pair = self.bonds[h]
                    .pair
                    .expect("a support of a resolved set has the other bond of its d node (+64)");
                let p = self.bonds[pair].g_node;
                if flagged.contains(&p) {
                    return true;
                }
                bonds.push(h);
                self.stack_computed_supports_from(p, Some(g), &mut flagged, false, &mut supports, &mut bonds)
            })
        } else {
            self.stack_computed_supports_from(g, None, &mut flagged, true, &mut supports, &mut bonds)
        };
        if !complete {
            return None;
        }
        supports.reverse();
        bonds.reverse();
        Some((supports, bonds))
    }

    /// The recursion of `stack_computed_supports` (slot 218, 0x5f02e0), with `first` the argument a5. The stacks
    /// are in the push order.
    fn stack_computed_supports_from(
        &self,
        g: Id<GNode>,
        caller: Option<Id<GNode>>,
        flagged: &mut FlaggedNodes,
        first: bool,
        supports: &mut Vec<Id<GNode>>,
        bonds: &mut Vec<Id<Bond>>,
    ) -> bool {
        flagged.insert(g);
        let node = &self.g_nodes[g];
        if self.geometries[node.geometry].kind.0 != TYPE_15 && !first && self.successfully_computed(g) {
            supports.push(g);
            return true;
        }
        let count = usize::try_from(node.bond_counts.0[0]).unwrap_or(0);
        for h in nodes_of(&self.bonds, &self.bond_lists, node.bonds)
            .into_iter()
            .take(count)
        {
            let pair = self.bonds[h]
                .pair
                .expect("a bond of a d node has the other bond of the d node (+64)");
            let partner = self.bonds[pair].g_node;
            if Some(partner) == caller || flagged.contains(&partner) {
                continue;
            }
            bonds.push(h);
            if !self.stack_computed_supports_from(partner, Some(g), flagged, false, supports, bonds) {
                return false;
            }
            let d = self.bonds[h].d_node;
            if self.an_internal_equal_distance(d) {
                // Slot 76 (`hes_node`) of the d node, then +8 and +24: the equal size. Its slot 270 (`equal_dist`,
                // 0x47f780) gives the equal size itself.
                let size = self
                    .equal_size_of_d(d)
                    .expect("an internal equal distance has the equal size of its handler");
                if !self.successfully_computed(size) {
                    return false;
                }
                supports.push(size);
            }
        }
        true
    }

    /// The status of `set_not_consistent(16)` (0x9303a0 thru 0x93067f): 6, 7, or 8. O(n + b) in the connected
    /// group, plus the rigid set test.
    ///
    /// 1. Slot 124 (`numerical_g_node`) is the base function for a plain node, thus the code does not call it.
    /// 2. The states of [`jiggled_or_drag_state`] give 8. A node with no bit 2 in +488 gives 8. Only `compute_node`
    ///    writes that bit, in the jiggled states.
    /// 3. `stack_computed_supports` gives `false` or no support: 8. A support with no bit 2 in +488: 8.
    /// 4. `DCM2_rig::rigid_set(supports)` (0x92f6c0) gives `false`: 7.
    /// 5. For each bond of the bond stack: slot 82 of its d node (the call at 0x93066a). A plain `DCM2_d_node` gives 0.
    ///    A `DCM2_renormalise_d_node` of a split gives 1 (`renormalised`, 0x3fe3a0), and the result is then 8. Else
    ///    the result is 6.
    fn not_consistent_kind(&mut self, g: Id<GNode>) -> i32 {
        if jiggled_or_drag_state(self.globals.apply_state.0) || self.g_nodes[g].flags & 4 == 0 {
            return NOT_CONSISTENT_UNKNOWN;
        }
        let Some((supports, bonds)) = self.stack_computed_supports(g) else {
            return NOT_CONSISTENT_UNKNOWN;
        };
        if supports.is_empty() || supports.iter().any(|&n| self.g_nodes[n].flags & 4 == 0) {
            return NOT_CONSISTENT_UNKNOWN;
        }
        if !self.rigid_set(&supports) {
            return NOT_CONSISTENT_OTHER;
        }
        let renormalised = |h: &Id<Bond>| self.split_nodes.renormalised.contains_key(&self.bonds[*h].d_node);
        if bonds.iter().any(renormalised) {
            return NOT_CONSISTENT_UNKNOWN;
        }
        NOT_CONSISTENT_DIMENSIONS
    }

    /// `DCM2_g_node::set_not_consistent(s)` (slot 70, 0x9303a0). The result is the status v that the function
    /// writes. O(n + b) for `s` = 16, else O(r) in the radius bonds.
    ///
    /// 1. For `s` = 16, v comes from the supports (`not_consistent_kind`: 6, 7, or 8). Else v = `s`. Slot 124
    ///    (`numerical_g_node`) comes first: for a numeric node it is not null, and v is 8.
    /// 2. Slot 30 (`set_worse_status(v)`) on the node.
    /// 3. Slot 30 on the r node of each of the first n radius bonds (+176), with n the active count (+16).
    /// 4. Slot 70 on the set of each split child (`child`, 0x9b2ea0, and `my_set`). The split data (+112) of a node of
    ///    the slice is null, thus the node has no child.
    ///
    /// Slot 70 of a resolved set with `s` that is not 16 is [`Self::set_set_not_consistent`] (0x930f50). Slot 70 of
    /// a variable g node is `DCM2_variable_g_node::set_not_consistent` (0x9306a0, `variable_g_set_not_consistent`).
    pub fn set_not_consistent(&mut self, g: Id<GNode>, s: i32) -> i32 {
        if self.is_variable_g(g) {
            return self.variable_g_set_not_consistent(g, s);
        }
        if self.g_nodes[g].set.is_some() && s != FIND_STATUS {
            return self.set_set_not_consistent(g, s);
        }
        let v = if s == FIND_STATUS {
            // Slot 124 (`numerical_g_node`) of a numeric node (0x3611b0) gives the node, thus the status is 8.
            if self.g_nodes[g].subdiagram.is_some() {
                NOT_CONSISTENT_UNKNOWN
            } else {
                self.not_consistent_kind(g)
            }
        } else {
            s
        };
        self.set_worse_g_status(g, v);
        if let Some(list) = self.g_nodes[g].radius_bonds {
            let count = usize::try_from(self.g_nodes[g].radius_bond_counts.0[0]).unwrap_or(0);
            let radius_bonds = nodes_of(&self.radius_bonds, &self.radius_bond_lists, list);
            for h in radius_bonds.into_iter().take(count) {
                let r = self.radius_bonds[h].r_node;
                self.set_worse_r_status(r, v);
            }
        }
        v
    }

    /// `DCM2_g_node::set_uncomputed_statuses(final)` (slot 71, 0x931150), with `final` the partition byte +2786 in
    /// the normal pass, or `true` in `set_failing_statuses_post_evaluate`. O(n + b) in the connected group.
    ///
    /// The local `DCM2_auto_reset_flag` F marks the nodes of `not_changed`. With `final`:
    ///
    /// 1. v = `set_not_consistent(16)`. Slot 29 (`DCM2_g_node::set_status`) writes v, except 4, 5, 14, and 15.
    /// 2. Slot 72 (`not_changed(false, null, false, F)`).
    /// 3. If the internal status is not 1 (`UNRESOLVED`): slot 74 (`not_consistent(v)`).
    /// 4. Slot 73 (`reset_not_changed_transforms(F)`).
    ///
    /// Without `final`: `set_not_consistent(8)`, slot 72 with F, and slot 29 with the status 9
    /// (`NOT_CONSISTENT_PENDING`).
    pub fn set_uncomputed_statuses(&mut self, g: Id<GNode>, last: bool) {
        // `DCM2_pgm_loop_hub_g_node::set_uncomputed_statuses` (slot 71, 0x83cb50): slot 29 with the status 6 and
        // `set_status_on_computed_nodes(6)` (0x8387c0) first.
        if let Some(data) = self.g_nodes[g].pgm_hub.as_deref() {
            assert!(
                data.computing.is_empty(),
                "set_status_on_computed_nodes (0x8387c0) of a hub with computing g nodes comes with task C.1ma"
            );
            self.set_g_status(g, 6);
        }
        let mut flagged = FlaggedNodes::new();
        if last {
            let v = self.set_not_consistent(g, FIND_STATUS);
            if !matches!(v, 4 | 5 | 14 | 15) {
                self.set_g_status(g, v);
            }
            self.not_changed(g, false, None, false, Some(&mut flagged));
            if self.s_status(g) != UNRESOLVED {
                self.not_consistent(g, v);
            }
            self.reset_not_changed_transforms(g, &flagged);
        } else {
            self.set_not_consistent(g, NOT_CONSISTENT_UNKNOWN);
            self.not_changed(g, false, None, false, Some(&mut flagged));
            self.set_g_status(g, NOT_CONSISTENT_PENDING);
        }
    }
}

#[cfg(test)]
mod tests;
