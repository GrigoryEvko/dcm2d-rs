//! The effective depth of a node in the localised modes 4 and 5 (task K.5): `DCM2_g_node::effective_depth`
//! (0x431b50), with `DCM2_g_node::stack_resolving_components` (slot 190, 0x90c520) and
//! `DCM2_g_node::stack_equivalent_fully_defined` (slot 347, 0x5f8580).
//!
//! `add_to_level_1` (0x63f910) and `add_to_level_undesirable` (0x63ff80) write the effective depth into the heap
//! object (+88) in these modes. The level-1 comparison reads it first (refer to [`crate::resolve::level1`]).

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::System;
use super::nodes::GNode;
use super::type_classes::GComp;
use crate::model::arena::Id;

/// The set bond type 5 of `DCM2_resolving_component` (its +12): the constructors with no type write it. No d node
/// is a set bond of this type.
const SET_BOND_TYPE: i32 = 5;
/// The type bits 0xF047F that `stack_equivalent_fully_defined` needs to walk the bonds of a node.
const WALKED_TYPE_BITS: u32 = 0xF_047F;
/// Bit 24 of the g node flag word +488 (bit 0 of the byte +491): `stack_resolving_components` stacks the dangling
/// nodes first.
const G_DANGLING: u32 = 0x0100_0000;

/// Panic for a branch of the effective depth that the port does not have.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) of effective_depth comes with task {task}")
}

impl<F: Application> System<F> {
    /// `DCM2_g_node::effective_depth(&key)` (0x431b50): the depth of a node for the level-1 heap in the localised
    /// modes, and its key. O(n + b) in the nodes and the bonds of the equivalence walk.
    ///
    /// The resolvable type (+288) selects the case:
    ///
    /// - 0: the depth (+272), and the key does not change.
    /// - 16 thru 20, and 4 for a non-rigid set (slot 111, `a_non_rigid_set`; the port has no non-rigid set): the
    ///   depth 1 and the key 0.0.
    /// - Each other type: the components of slot 190 ([`Self::resolving_components`]), and for each one the nodes of
    ///   slot 347 ([`Self::stack_equivalent_fully_defined`]). The result is the minimum depth of these nodes that is
    ///   0 or more (−1 if none is), and the key becomes the minimum (`fmin`) of their keys that are 0.0 or more, if
    ///   one is. With more than one component in a localised mode and the resolvable type 6, a system node (slot 55,
    ///   `system(false)`) with the depth 0 does not count.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::resolving_components`] and [`Self::stack_equivalent_fully_defined`].
    pub fn effective_depth(&self, g: Id<GNode>, key: &mut f64) -> i32 {
        let node = &self.g_nodes[g];
        let kind = node.resolvable_type;
        match kind {
            0 => return node.depth,
            16..=20 => {
                *key = 0.0;
                return 1;
            }
            _ => {}
        }
        let components = self.resolving_components(g);
        let mut flagged = HashSet::new();
        let mut nodes = Vec::new();
        for &(x, comp) in &components {
            // Each component has its own flagged nodes, thus a node can come from two components.
            flagged.clear();
            let mut own = Vec::new();
            self.stack_equivalent_fully_defined(x, comp, &mut flagged, &mut own);
            nodes.extend(own);
        }
        let localised = matches!(self.partitions[self.partition_of(g)].mode, 4 | 5);
        let filter = components.len() > 1 && localised && kind == 6;
        let mut depth = -100;
        let mut best = -1.0_f64;
        for x in nodes {
            let n = &self.g_nodes[x];
            if filter && self.system_node(x) && n.depth == 0 {
                continue;
            }
            if n.depth >= 0 {
                depth = if depth == -100 { n.depth } else { depth.min(n.depth) };
            }
            let k = n.heap_key;
            if k >= 0.0 {
                best = if best >= 0.0 { k.min(best) } else { k };
            }
        }
        if best >= 0.0 {
            *key = best;
        }
        if depth == -100 { -1 } else { depth }
    }

    /// `DCM2_g_node::stack_resolving_components(stack)` (slot 190, 0x90c520): the components of the resolve of the
    /// node, each a `DCM2_resolving_component` {node, component, set bond type 5}. O(1) for the cases of the port.
    ///
    /// - The resolvable types 1 and 22: the node with its component (`g_comp`) without the bit 0.
    /// - The type 2: the node with the component 2.
    /// - The types 3, 4, 7, 12 thru 21, 23, 24, 28, 29, and 31: the node with its component.
    /// - Each other type that the switch does not name: no component.
    ///
    /// A node with bit 24 of +488 (the dangling flag) first gives the nodes of its dangling trees
    /// (`dangling_components` of the module `dangling`).
    ///
    /// # Panics
    ///
    /// For the types 6 (the possibly resolvable sets), 8 and 9 (the symmetric pairs), 10 and 11 (the ladder sets), 25,
    /// 26, 27, and 30 (task K.5).
    #[must_use]
    pub fn resolving_components(&self, g: Id<GNode>) -> Vec<(Id<GNode>, GComp)> {
        let mut components = if self.g_nodes[g].flags & G_DANGLING != 0 {
            self.dangling_components(g)
        } else {
            Vec::new()
        };
        components.extend(self.resolving_components_of_type(g));
        components
    }

    /// The switch on the resolvable type of [`Self::resolving_components`]. O(1) for the cases of the port.
    fn resolving_components_of_type(&self, g: Id<GNode>) -> Vec<(Id<GNode>, GComp)> {
        let node = &self.g_nodes[g];
        let comp = GComp::of_kind(self.geometry(g).kind);
        match node.resolvable_type {
            1 | 22 => vec![(g, GComp(comp.0 & !1))],
            2 => vec![(g, GComp(2))],
            3 | 4 | 7 | 12..=21 | 23 | 24 | 28 | 29 | 31 => vec![(g, comp)],
            // The case 5 (decompiled lines 370 thru 416): the node, then its connected equally local node
            // (`connected_equally_local_node(true)`, 0x47a060), each with its component.
            5 => {
                let mut components = vec![(g, comp)];
                if let Some(q) = self.connected_equally_local_node(g) {
                    components.push((q, GComp::of_kind(self.geometry(q).kind)));
                }
                components
            }
            // The case 6 (decompiled lines 453 thru 623) gives the members of the possibly resolvable set, each with the
            // centre component (the set bond types 0 and 2) or the component of the type (1 and 3). A port of it moved 1
            // api model to a difference and none to "agree" (task C.1ll), thus it stays a stop.
            kind @ (6 | 8..=11 | 25..=27 | 30) => not_ported(
                &format!("the resolvable type {kind} of stack_resolving_components"),
                0x90_c520,
                "K.5",
            ),
            _ => Vec::new(),
        }
    }

    /// `DCM2_g_node::stack_equivalent_fully_defined(comp, 5, flagged)` (slot 347, 0x5f8580) of a plain g node. O(n +
    /// b) in the nodes and the bonds of the walk.
    ///
    /// A node with the flag does nothing. Else the node gets the flag (it goes into `out`). A node whose type bits
    /// have a bit of 0xF047F walks its active bonds from the head: a d node that includes the equivalence of `comp`
    /// (`includes_equivalence(comp, false)`) or that is a set bond of the type 5 (`resolvable_set_bond(5, false)`)
    /// continues the walk at the other end, unless the resolvable type (+288) of the set of the other end (slots 10
    /// and 7 of its list), or else of the other end, is 4 or 23. Else a rigid star d node (slot 325) that is not a
    /// midstar d node (47 and 48) gives `rigid_star_equivalent_fully_defined`.
    ///
    /// # Panics
    ///
    /// For the panics of `includes_equivalence` and of the type classes.
    pub fn stack_equivalent_fully_defined(
        &self,
        g: Id<GNode>,
        comp: GComp,
        flagged: &mut HashSet<Id<GNode>>,
        out: &mut Vec<Id<GNode>>,
    ) {
        if !flagged.insert(g) {
            return;
        }
        out.push(g);
        if self.geometry(g).type_bit & WALKED_TYPE_BITS == 0 {
            return;
        }
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            let other = self.other_node(h);
            if self.includes_equivalence(d, comp, false) || self.resolvable_set_bond(d, SET_BOND_TYPE, false) {
                let owner = self.my_set(other).unwrap_or(other);
                if !matches!(self.g_nodes[owner].resolvable_type, 4 | 23) {
                    self.stack_equivalent_fully_defined(other, comp, flagged, out);
                }
            } else if !matches!(self.d_nodes[d].kind.0, 47 | 48)
                && let Some(star) = self.star_of_d(d).filter(|&s| self.g_nodes[s].rigid_star.is_some())
            {
                self.rigid_star_equivalent_fully_defined(g, star, comp, flagged, out);
            }
        }
    }

    /// The rigid star branch of `stack_equivalent_fully_defined` (0x5f8580, decompiled lines 47 thru 78) for the
    /// node `g` and the rigid star `star` of its bond (slot 280). O(n + b), as the walk.
    ///
    /// 1. With c the rigid star component (`DCM2_rigid_star_node::g_comp`, [`Self::rigid_star_g_comp`]): `comp`
    ///    without the bits 0x11E (0xFFFFFEE1) must not be 0 and must be a sub component of c, or `comp` without the
    ///    bits 0x11F (0xFFFFFEE0) must not be 0 and must be a sub component of c.
    /// 2. The partner P of `g` in the star (`DCM2_star_node::partner`) must not be null.
    /// 3. The type class of the third end of the star (slot 334 with the full component of its type,
    ///    `DCM2_g_node::g_comp`) must have the state 3 (fixed).
    /// 4. Then the walk continues at P (slot 347), unless the resolvable type (+288) of the graph node of P is 4 or
    ///    23.
    fn rigid_star_equivalent_fully_defined(
        &self,
        g: Id<GNode>,
        star: Id<GNode>,
        comp: GComp,
        flagged: &mut HashSet<Id<GNode>>,
        out: &mut Vec<Id<GNode>>,
    ) {
        let sub = |mask: u32| {
            let m = comp.0 & mask;
            m != 0 && m & self.rigid_star_g_comp(star).0 == m
        };
        if !sub(0xFFFF_FEE1) && !sub(0xFFFF_FEE0) {
            return;
        }
        let Some(partner) = self.star_partner_of(star, g) else {
            return;
        };
        let third = self.star_third_node(star);
        let tt = self.active_tt(self.partition_of(third));
        let fixed = self
            .type_classes
            .type_class(third, GComp::of_kind(self.geometry(third).kind), tt)
            .is_some_and(|c| self.type_classes.classes[c].state == super::type_classes::FcState::Fixed);
        if fixed && !matches!(self.g_nodes[self.graph_node(partner)].resolvable_type, 4 | 23) {
            self.stack_equivalent_fully_defined(partner, comp, flagged, out);
        }
    }
}
