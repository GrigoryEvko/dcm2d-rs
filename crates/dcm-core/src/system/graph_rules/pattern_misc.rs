//! The linear pattern branch of `DCM2_prune_pattern_misc(unknown_list, false)` (0x7f51d0, decompiled lines 1250 thru
//! 1820), from `DCM2_prune_implied_by_pin` (0x847600, the module `pin_prune`). Task B.4.
//!
//! The function walks the unknown list from the head. For each linear pattern node (the type 16) it makes a pattern
//! tree (`DCM2_pattern_tree(pattern, true, true, false, null)`), and then does these steps:
//!
//! 1. `prune_pattern_misc_case_3` (0x7e4740), the loop of the concentric circles (lines 1271 thru 1545),
//!    `prune_pattern_misc_case_8` (0x7ca3b0), `prune_pattern_misc_case_9` (0x7ccfa0) with its gate, the loop of the
//!    stars of the type 42 (lines 1641 thru 1673), and `prune_pattern_misc_case_13` (0x7c42f0). These steps have no
//!    port. In the measured models (refer to [`System::prune_pattern_misc_linear`]), they read no part child.
//! 2. The reference R of the pattern (slot 369, `pattern_reference`) with two or more active COINCIDENT bonds
//!    (`store_all_active(6)`) gets `DCM2_g_node_util::angle_to_effectively_fixed(R, &u, &t)` (0x60d8a0). A part child
//!    on the walk of that function gives the read of its direction. A result that is not 1 goes to the next node.
//! 3. The result 1: the aligned points of the tree (lines 1703 thru 1820, refer to
//!    [`System::pattern_misc_aligned_points`]).
//!
//! The port makes the tree only for the step 3, because the steps 1 and 2 do not read it. The constructor of the tree
//! has no effect on the system.
//!
//! The circular pattern branch (the type 17, lines 279 thru 1249) and the call with `true` have no port. They do not
//! call `angle_to_effectively_fixed`.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::{Partition, System};

impl<F: Application> System<F> {
    /// The linear pattern branch of `DCM2_prune_pattern_misc(unknown_list, false)` (0x7f51d0) for the partition `p`.
    /// Refer to the module doc. O(n·(b + w)) for n nodes, b bonds, and w the cost of the walk of
    /// `angle_to_effectively_fixed`, plus the cost of [`Self::pattern_misc_aligned_points`].
    ///
    /// Measured with `gdb` in 41 generated CAD models (the size 30, the profile `cad`) whose first difference was the
    /// direction read of a part child from `angle_to_effectively_fixed` (0x7f58af): this call of the function gives
    /// the results 0, 1, and 2, and no call of `DCM2_prune_repeated_constraint` comes from this function.
    ///
    /// # Panics
    ///
    /// As [`Self::pattern_misc_aligned_points`].
    pub(super) fn prune_pattern_misc_linear(&self, p: Id<Partition>) {
        for pattern in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if self.geometry(pattern).kind != GeometryKind::LINEAR_PATTERN {
                continue;
            }
            let reference = self.pattern_reference(pattern);
            let mut coincidents = Vec::new();
            self.store_active_bonds_of_kind(reference, ConstraintKind::COINCIDENT, None, &mut coincidents);
            // A signed compare of the low dword of the count with 1 (0x7f5893).
            if coincidents.len() <= 1 {
                continue;
            }
            if let Some((1, u, _)) = self.angle_to_effectively_fixed(reference) {
                self.pattern_misc_aligned_points(pattern, u, &coincidents);
            }
        }
    }

    /// The step 3 of the module doc (0x7f58c8 thru 0x7f5b60): the aligned points of the tree of `pattern` after the
    /// result 1 of `angle_to_effectively_fixed` with the direction `u`. O(m²·c) for m tree nodes and c COINCIDENT
    /// bonds of the reference (`coincidents`), plus the tree.
    ///
    /// For each point A of the tree from the head with a fixed set SA (`DCM2_g_node::fixed_set`, 0x5e6aa0), and for each
    /// point B of the tree from A, with an identity class (+144) that is not positive or not the class of A, and with a
    /// fixed set SB: w is `D3U_normalise(a − b)` of the values (slot 50, `value(true)`) of SA and SB. If `|w × u|` is
    /// not more than the angular resolution (`comisd` with `ja` at 0x7f5a03), the bonds of `coincidents` from the
    /// bottom of the stack (0x7f5a1a thru 0x7f5b1b) look for two d nodes:
    ///
    /// - A passive bond, a bond to a geometry that is not a point, and a bond to a point P that is not in the tree
    ///   (`contains`) go to the next bond.
    /// - With no first d node, a multiplier from A to P (`mult(A, P)`) makes the d node of the bond the first d node.
    ///   If there is no multiplier and a second d node is set, the next bond.
    /// - Else `mult(B, P)` makes the d node the second d node, and no multiplier clears the second d node.
    ///
    /// The two d nodes give the act.
    ///
    /// # Panics
    ///
    /// At the act (0x7f5b20): the prune of the second d node (slot 464 with the status 14) and
    /// `DCM2_prune_repeated_constraint(second, first, null, false, false)` (0x8e70d0) come with task B.4. As
    /// [`Self::pattern_tree`].
    fn pattern_misc_aligned_points(&self, pattern: Id<GNode>, u: Vec2, coincidents: &[Id<Bond>]) {
        let tree = self.pattern_tree(pattern);
        let view = self.bond_globals().view;
        let value = |g: Id<GNode>| self.bond_geometry(g).value(&view);
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let angular = self.globals.resolutions.angular;
        let pair = |class_a: i32, class_b: i32| -> Option<(Id<DNode>, Id<DNode>)> {
            let (mut first, mut second) = (None, None);
            for &h in coincidents {
                let other = self.other_node(h);
                if self.bonds[h].passive || self.geometry(other).kind != GeometryKind::POINT {
                    continue;
                }
                let p = class(other);
                if !tree.contains(p) {
                    continue;
                }
                let d = self.bonds[h].d_node;
                if first.is_none() && tree.mult(class_a, p).is_some() {
                    first = Some(d);
                } else if first.is_some() || second.is_none() {
                    second = tree.mult(class_b, p).map(|_| d);
                }
                if first.is_some() && second.is_some() {
                    return first.zip(second);
                }
            }
            None
        };
        for (i, a) in tree.nodes.iter().enumerate() {
            if self.geometry(a.g).kind != GeometryKind::POINT {
                continue;
            }
            let Some(set_a) = self.fixed_set_node(a.g, None) else {
                continue;
            };
            for b in &tree.nodes[i..] {
                if self.geometry(b.g).kind != GeometryKind::POINT || (class(b.g) > 0 && class(b.g) == class(a.g)) {
                    continue;
                }
                let Some(set_b) = self.fixed_set_node(b.g, None) else {
                    continue;
                };
                let w = (value(set_a) - value(set_b)).normalised();
                if coincidents.is_empty() || !jbe(w.cross(u).abs(), angular) {
                    continue;
                }
                assert!(
                    pair(class(a.g), class(b.g)).is_none(),
                    "the prune of a COINCIDENT of the reference of a linear pattern with the aligned points of its tree \
                     in DCM2_prune_pattern_misc (0x7f5b20) comes with task B.4"
                );
            }
        }
    }
}
