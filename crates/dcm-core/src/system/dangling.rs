//! The dangling resolve of the localised modes 4 and 5: `DCM2_g_node::resolvable_dangling` (0x9052a0) with
//! `collect_dangling` (0x905140) and `resolvable_from_other_end` (0x8fed80), and the steps that read the dangling flag
//! (bit 24 of the flag word +488): `stack_dangling` (0x905e30), `dangling_resolve` (0x9061d0), and
//! `remove_dangling` (0x9056c0).
//!
//! A node is dangling if each bond with a general equivalence (`DCM2_d_node::general_equivalence`) goes to a tree of
//! free nodes that the same kind of bonds connect, and the node can resolve from its other bonds. Then the node
//! resolves first, and the nodes of the trees follow it (`dangling_resolve`).
//!
//! Measured with `gdb` in the api seed 2627 (`DCM_evaluate_partitions` with `DCM_LOCALISED_SOLVE`): the point app#5,
//! with a COINCIDENT to a line, a DISTANCE to a point, and the PATTERNED to the point app#14, goes to
//! `resolvable_dangling` from the label WITHIN of `resolvable` (0x90a110). `collect_dangling` reads the star node of
//! the PATTERNED and the point app#14, slot 165 with the other two bonds gives the code 4, and `resolve_level` gives
//! the level 1.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::{Bond, DNode, GNode};
use super::type_classes::GComp;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::list::NodeList;

/// Bit 24 of the g node flag word +488 (bit 0 of the byte +491): the node resolves as a dangling node.
pub(super) const DANGLING: u32 = 0x0100_0000;
/// The internal status 2 that `collect_dangling` rejects.
const STATUS_2: i32 = 2;
/// The internal status `RESOLVED`.
const RESOLVED: i32 = 11;
/// The bit 0 of the flag word +296 of a d node: the bond is between two identical classes.
const D_IDENTITY: u32 = 1;
/// The constraint type 12 (`EQUAL_RADIUS`).
const EQUAL_RADIUS: i32 = 12;
/// The geometry type 15 (`STAR_NODE`): `stack_resolving_components` does not stack it.
const STAR_NODE: i32 = 15;
/// The bit of the circle component of `DCM2_h_node::applies_to`.
const CIRCLE_COMPONENT: u32 = 2;

/// The flagged nodes of a walk (`DCM2_flagged_g_nodes`): a stack of nodes and their flags. A node with the flag
/// does not go onto the stack again. O(1) for each operation.
#[derive(Default)]
struct Flagged {
    /// The nodes in the sequence of the pushes (the top is the last item)
    stack: Vec<Id<GNode>>,
    /// The nodes with the flag
    flags: HashSet<Id<GNode>>,
}

impl Flagged {
    /// `DCM2_flagged_nodes_base::push(node)` (0x500660): `false` if the node has the flag, else the node goes onto
    /// the stack and gets the flag.
    fn push(&mut self, g: Id<GNode>) -> bool {
        if !self.flags.insert(g) {
            return false;
        }
        self.stack.push(g);
        true
    }

    /// `DCM2_flagged_nodes_base::pop` (0x5009b0): the top node, which loses its flag.
    fn pop(&mut self) -> Option<Id<GNode>> {
        let g = self.stack.pop()?;
        self.flags.remove(&g);
        Some(g)
    }

    /// `DCM2_flagged_nodes_base::clear` (0x500a50): each node loses its flag.
    fn clear(&mut self) {
        self.stack.clear();
        self.flags.clear();
    }
}

impl<F: Application> System<F> {
    /// The bond at the other end of the d node of `h` (`h` +64). O(1).
    pub(super) fn pair_of(&self, h: Id<Bond>) -> Id<Bond> {
        self.bonds[h].pair.expect("a bond of a d node has a pair")
    }

    /// The g node of the bond at the other end of `h` (`h` +64 → +8 → +24): the node of the list of the partner,
    /// not its graph node. O(1).
    fn partner_node(&self, h: Id<Bond>) -> Id<GNode> {
        self.bonds[self.pair_of(h)].g_node
    }

    /// `resolvable_from_other_end(h)` (0x8fed80): `true` if the node at the other end of `h` does not stop a dangling
    /// tree at `h`. O(1).
    ///
    /// With O the node at the other end and d the d node of `h`:
    ///
    /// 1. O with no active radius bond (the list +176 is null or its count +16 is not more than 0): `true` if O is
    ///    not of the type 12. Else the test of step 3.
    /// 2. O with active radius bonds: for O of the type 2, `false` if `h` does not go to the centre of a circle
    ///    (`DCM2_h_node::to_circle_centre`), `true` if d is not an `EQUAL_RADIUS`, else the opposite of slot 114 of O
    ///    ([`Self::radius_only`]). For the other types, the test of step 3.
    /// 3. `false` if `applies_to` of the partner bond has the circle component (2), else `true` if d does not have
    ///    the bit 0 of +296.
    fn resolvable_from_other_end(&self, h: Id<Bond>) -> bool {
        let other = self.partner_node(h);
        let kind = self.geometry(other).kind.0;
        let d = self.bonds[h].d_node;
        let radius_bonds =
            self.g_nodes[other].radius_bonds.is_some() && self.g_nodes[other].radius_bond_counts.0[0] > 0;
        let identity_test =
            |s: &Self| s.applies_to(s.pair_of(h)).0 & CIRCLE_COMPONENT == 0 && s.d_nodes[d].flags & D_IDENTITY == 0;
        if !radius_bonds {
            return kind != 12 || identity_test(self);
        }
        if kind != 2 {
            return identity_test(self);
        }
        if !self.to_circle_centre(h) {
            return false;
        }
        self.d_nodes[d].kind.0 != EQUAL_RADIUS || !self.radius_only(other)
    }

    /// `DCM2_g_node::collect_dangling(flagged, d)` (0x905140): `true` if `g` and the nodes behind it are a dangling
    /// tree that `d` reaches. The nodes go onto `flagged`. O(n + b) in the nodes and the bonds of the tree.
    ///
    /// The node must get the flag (a node with the flag gives `false`), be free (+140 more than 1), not be a member
    /// of a set (`my_set(false)`), have no offset list (+192), no active cf node, and not the status 2. Then each
    /// active bond from the head: the bond of `d` needs `resolvable_from_other_end` of its partner bond. Each other
    /// bond needs `resolvable_from_other_end` of itself. Then, unless `g` is a star node (slot 130) and the d node is
    /// the third star d node (+544) of the star of the d node (slot 279), the d node must have a general equivalence,
    /// and the node at the other end must be a dangling tree from this d node.
    ///
    /// # Panics
    ///
    /// For a star node with a bond whose d node is not a star d node: the original calls the base `star_node`
    /// (slot 279), which gives null.
    fn collect_dangling(&self, g: Id<GNode>, flagged: &mut Flagged, d: Id<DNode>) -> bool {
        if !flagged.push(g) {
            return false;
        }
        let node = &self.g_nodes[g];
        if (node.fixed.0 as u32) <= 1 || self.my_set(g).is_some() || !node.offsets.is_empty() {
            return false;
        }
        if self.n_active_cf(g) > 0 || self.g_status(g) == STATUS_2 {
            return false;
        }
        for h in self.active_bonds(g) {
            let e = self.bonds[h].d_node;
            if e == d {
                if !self.resolvable_from_other_end(self.pair_of(h)) {
                    return false;
                }
                continue;
            }
            if !self.resolvable_from_other_end(h) {
                return false;
            }
            let centre_of_star = self.g_nodes[g].star.is_some() && {
                let star = self
                    .star_of_d(e)
                    .expect("the bond of a star node in collect_dangling (0x905140) has a star d node (slot 279)");
                self.star_d_nodes(star)[2] == e
            };
            if centre_of_star {
                continue;
            }
            if !self.general_equivalence(e) || !self.collect_dangling(self.partner_node(h), flagged, e) {
                return false;
            }
        }
        true
    }

    /// `DCM2_g_node::resolvable_dangling(alt, stack)` (0x9052a0) from the label WITHIN of `resolvable` (0x90a110).
    /// The result is the code and, in a localised mode (4 or 5), the new stack of the caller (the bottom is the first
    /// item): the original empties the stack first, and a node that is dangling gets the bonds of its own resolve.
    /// O(n + b) in the nodes and the bonds of the trees, plus slot 165.
    ///
    /// 1. Outside a localised mode: 0, and the stack does not change.
    /// 2. Each active bond from the head: a d node with a general equivalence (`general_equivalence`) must lead to a
    ///    dangling tree (`g` gets the flag, then [`Self::collect_dangling`] of the node at the other end). A tree
    ///    that is not dangling gives 0. Each other bond goes onto a local stack.
    /// 3. A local stack that is empty or that holds all the active bonds gives 0. Else slot 165 with the local stack
    ///    (`resolvable(null, null, false, stack)`) gives the code. A code that is not 0 sets the dangling flag of
    ///    `g`, and the local stack from its top goes onto the stack of the caller.
    pub(super) fn resolvable_dangling(&mut self, g: Id<GNode>, p: Id<Partition>) -> (i32, Option<Vec<Id<Bond>>>) {
        if !matches!(self.partitions[p].mode, 4 | 5) {
            return (0, None);
        }
        let bonds = self.active_bonds(g);
        let mut flagged = Flagged::default();
        let mut local = Vec::new();
        for &h in &bonds {
            let d = self.bonds[h].d_node;
            if self.general_equivalence(d) {
                flagged.push(g);
                if !self.collect_dangling(self.partner_node(h), &mut flagged, d) {
                    return (0, Some(Vec::new()));
                }
                flagged.clear();
            } else {
                local.push(h);
            }
        }
        if local.is_empty() || local.len() == bonds.len() {
            return (0, Some(Vec::new()));
        }
        // `load_bonds` reads the local stack from its top: the util gets the bonds in the opposite sequence.
        let code = self.resolvable_of_loaded_bonds(g, local.iter().rev().copied().collect());
        if code == 0 {
            return (0, Some(Vec::new()));
        }
        self.g_nodes[g].flags |= DANGLING;
        (code, Some(local.into_iter().rev().collect()))
    }

    /// `DCM2_g_node::stack_dangling(stack)` (0x905e30): the nodes of the dangling trees of `g`, from the bottom of the
    /// stack to its top. O(n + b) in the nodes and the bonds of the trees.
    ///
    /// For each active bond from the head whose d node has a general equivalence, `g` gets the flag and
    /// [`Self::collect_dangling`] walks from the node at the other end. After a walk that is `true`, the flagged nodes
    /// from the top (without `g`) go onto a local stack. A walk that is `false` keeps its flags, and the next walk
    /// reads them. At the end, the local stack from its top goes onto the result.
    #[must_use]
    pub(super) fn stack_dangling(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let mut flagged = Flagged::default();
        let mut local = Vec::new();
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if !self.general_equivalence(d) {
                continue;
            }
            flagged.push(g);
            if self.collect_dangling(self.partner_node(h), &mut flagged, d) {
                while let Some(x) = flagged.pop() {
                    if x != g {
                        local.push(x);
                    }
                }
            }
        }
        local.into_iter().rev().collect()
    }

    /// The dangling components of `stack_resolving_components` (slot 190, 0x90c520, decompiled lines 249 thru 300)
    /// for a node with the dangling flag: the nodes of [`Self::stack_dangling`] from the top, without the star nodes
    /// (the type 15), each with its component (`DCM2_resolving_component(node)`, 0x9112e0, which reads `g_comp`). O(n
    /// + b), as [`Self::stack_dangling`].
    #[must_use]
    pub(super) fn dangling_components(&self, g: Id<GNode>) -> Vec<(Id<GNode>, GComp)> {
        self.stack_dangling(g)
            .into_iter()
            .rev()
            .filter(|&x| self.geometry(x).kind.0 != STAR_NODE)
            .map(|x| (x, GComp::of_kind(self.geometry(x).kind)))
            .collect()
    }

    /// `DCM2_g_node::dangling_resolve(R, U, D)` (0x9061d0), from `resolve` (0x90f230) for a node with the dangling
    /// flag. The result is `true` if the nodes resolve. O(n) resolves.
    ///
    /// The nodes of [`Self::stack_dangling`] from the top, without `g` and without the nodes with the status 11
    /// (`RESOLVED`), each get slot 174 (`resolve`). A resolve that gives `false` stops the walk with `false`. After
    /// the last node, `g` loses the dangling flag and gets slot 174 if its status is not 11. The result is then
    /// `true`, also if that resolve gives `false`.
    pub(super) fn dangling_resolve(&mut self, p: Id<Partition>, g: Id<GNode>, unknown: Id<NodeList<GNode>>) -> bool {
        let stack = self.stack_dangling(g);
        for &x in stack.iter().rev() {
            if x == g || self.g_status(x) == RESOLVED {
                continue;
            }
            if !self.resolve_node(p, x, unknown) {
                return false;
            }
        }
        self.g_nodes[g].flags &= !DANGLING;
        if self.g_status(g) != RESOLVED {
            self.resolve_node(p, g, unknown);
        }
        true
    }

    /// `DCM2_g_node::remove_dangling(stack)` (0x9056c0), at the end of `get_active_bonds` (0x905980) for a node with
    /// the dangling flag: the bonds whose d node has a general equivalence leave the stack. The other bonds keep
    /// their sequence. O(b).
    pub(super) fn remove_dangling(&self, stack: &mut Vec<Id<Bond>>) {
        stack.retain(|&h| !self.general_equivalence(self.bonds[h].d_node));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;

    /// From reading `DCM2_flagged_nodes_base` (0x500660, 0x5009b0, 0x500a50): a node with the flag does not go onto
    /// the stack again, `pop` gives the top and removes its flag, and `clear` removes all the flags.
    #[test]
    fn the_flagged_nodes_keep_each_node_one_time() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let ids: Vec<Id<GNode>> = (1..=3)
            .map(|a| {
                s.app.shapes.insert(a, Shape::Point([0.0, 0.0]));
                s.add_g(AppPtr::from_addr(a)).expect("a point")
            })
            .collect();
        let mut f = Flagged::default();
        assert!(f.push(ids[0]) && f.push(ids[1]));
        assert!(!f.push(ids[0]), "a node with the flag");
        assert_eq!(f.pop(), Some(ids[1]));
        assert!(f.push(ids[1]), "pop removes the flag");
        f.clear();
        assert!(f.push(ids[0]) && f.push(ids[2]));
        assert_eq!((f.pop(), f.pop(), f.pop()), (Some(ids[2]), Some(ids[0]), None));
    }

    /// A node outside the localised modes is not dangling, and the stack of the caller does not change.
    #[test]
    fn a_node_outside_a_localised_mode_is_not_dangling() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        let g = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let p = s.partition_of(g);
        assert_eq!(s.resolvable_dangling(g, p), (0, None));
        assert!(s.stack_dangling(g).is_empty());
    }
}
