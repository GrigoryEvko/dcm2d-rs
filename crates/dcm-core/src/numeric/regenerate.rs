//! The regeneration of the regenerated parametrics (the types 4 to 6, a spline for example) of a subdiagram:
//! `DCM2_subdiagram::safe_regenerate` (0xab8a90) and its call in `modify_geometries` (0x761600).
//!
//! A spline with active dependees (its control points, through DEPENDENCE d nodes) has no freedoms of its own in the
//! subdiagram (`n_freedoms`, 0xab7560). Thus a step of the numeric solve moves the control points, and the
//! regeneration writes the new control points into the curve of the spline.

use dcm_frustum::app::Application;

use super::subdiagram::Subdiagram;
use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::GNode;

/// The d node types of `safe_regenerate` (0xab8a90) whose dependee can need a regeneration first: 15 (OFFSET), 24
/// (DEPENDENCE), and 66.
const DEPENDENCE_TYPES: [i32; 3] = [15, 24, 66];

impl<F: Application> System<F> {
    /// The regeneration step of `DCM2_subdiagram::modify_geometries(v, step_data)` (0x761600, after the loop of
    /// `canonical_modify`). O(n) in the members, plus the regenerations.
    ///
    /// 1. The linear accuracy Lg (g2 globals +88) becomes `min(Lg, ε·S_o)` (`cmpgtsd` and `blendvpd`, thus a NaN
    ///    keeps Lg), with ε the relative resolution (manager globals +104) and S_o the size of the box with the
    ///    origin (+248).
    /// 2. A new `DCM2_auto_reset_flag`. Each member with active dependees (`DCM2_g_node::active_dependees`, 0x795e50),
    ///    in the order of the records, gets [`Self::safe_regenerate`]`(g, false, flag, null)`.
    /// 3. The destructor of the flag clears it from the nodes, and Lg gets its old value.
    ///
    /// # Panics
    ///
    /// Before `estimate_size`, and for the panics of [`Self::safe_regenerate`].
    pub fn regenerate_members_with_dependees(&mut self, s: &Subdiagram) {
        let members: Vec<Id<GNode>> =
            s.g.iter()
                .map(|r| r.node)
                .filter(|&g| self.active_dependees(g))
                .collect();
        if members.is_empty() {
            return;
        }
        let size_origin = s
            .size
            .as_ref()
            .expect("modify_geometries (0x761600) runs after estimate_size")
            .size_origin;
        let old = self.globals.linear_accuracy;
        let bound = self.globals.resolutions.relative * size_origin;
        self.globals.linear_accuracy = if old > bound { bound } else { old };
        let mut flagged = Vec::new();
        for g in members {
            let _ = self.safe_regenerate(s, g, false, &mut flagged);
        }
        self.globals.linear_accuracy = old;
    }

    /// `DCM2_subdiagram::safe_regenerate(g, a2, flag, stack)` (0xab8a90) with a null stack: the regeneration of `g`
    /// after the regeneration of its regenerated dependees. The result is `false` if a regeneration failed. O(b) in
    /// the bonds, plus the regenerations.
    ///
    /// 1. A node with the flag gives `true` at once. Else it gets the flag.
    /// 2. `DCM2_g_node_util::stack_children` (0x607c40) of the original (slot 62) of `g`: the original, with no split
    ///    children in the port.
    /// 3. For each active bond of a stacked node n with a d node of the types 15, 24, or 66 whose dependent is n: the
    ///    dependee e (slot 308, `offset_and_copy_base`, which is e itself with no offset and no copy) with active
    ///    dependees that is a member (or whose set is a member) gets `safe_regenerate(e, a2, flag)` first.
    /// 4. `DCM2_g_node::regenerate_during_compute(a2, false)` (0x8fd980) of `g`.
    ///
    /// # Panics
    ///
    /// For an original with split children (`stack_children`, task N.3), and for the panics of
    /// `regenerate_during_compute`.
    pub fn safe_regenerate(&mut self, s: &Subdiagram, g: Id<GNode>, a2: bool, flagged: &mut Vec<Id<GNode>>) -> bool {
        if flagged.contains(&g) {
            return true;
        }
        flagged.push(g);
        let original = self.split_original(g);
        assert!(
            self.split_nodes.children.get(&original).is_none_or(Vec::is_empty),
            "the split children of safe_regenerate (stack_children, 0x607c40) come with task N.3"
        );
        let mut ok = true;
        for h in self.active_bonds(original) {
            let d = self.bonds[h].d_node;
            if !DEPENDENCE_TYPES.contains(&self.d_nodes[d].kind.0) {
                continue;
            }
            let [dependent, dependee] = self.d_ends(d);
            if dependent != original || !self.active_dependees(dependee) {
                continue;
            }
            let set = self.my_set(dependee);
            if !s.g.iter().any(|r| r.node == dependee || Some(r.node) == set) {
                continue;
            }
            if !self.safe_regenerate(s, dependee, a2, flagged) {
                ok = false;
            }
        }
        if !self.regenerate_during_compute(g, a2, false) {
            ok = false;
        }
        ok
    }
}
