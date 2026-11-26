//! `DCM2_subdiagram::prune_equivalences()` (0xab2720): the duplicate v records of the equivalences, which
//! `process_for_compute` (0xac8e20) calls after `remove_equivalences` (0xac21a0).

use dcm_frustum::app::Application;

use super::subdiagram::Subdiagram;
use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::{DNode, VNode};

/// The type bits of a set (0x4000380).
const SET_TYPE_BITS: u32 = 0x0400_0380;

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::prune_equivalences()` (0xab2720). O(m²) in the v records.
    ///
    /// 1. Each v record that is not a duplicate (+48) and is a d node of the type 2, 4, or 5, or with the bit 0 of
    ///    +296, is a candidate if its two ends have records with components, are not two sets, and the owners of
    ///    the component 0 (`ng_comp(0)`) of the two records are different. The first end must be a point, a
    ///    circle, or a fixed-radius circle (only without the bit 0), or a line. The second end must be one of these
    ///    four types. The original pushes each candidate onto the head of a stack.
    /// 2. A later candidate of the same type whose two ends have owners of the component 0 in the owner pair of an
    ///    earlier candidate gets `set_duplicate(1, 0)` (0x74e2b0).
    ///
    /// The result is the list of the candidates in the order of the stack (the last candidate first).
    ///
    /// # Panics
    ///
    /// For a duplicate: the byte +48 of a v record is not in the slice.
    pub fn prune_equivalences(&self, s: &Subdiagram) -> Vec<Id<DNode>> {
        let owner0 = |g| {
            let r =
                s.g.iter()
                    .chain(&s.fixed)
                    .find(|r| r.node == g)
                    .filter(|r| !r.columns.is_empty())?;
            Some((r.owners[0], self.geometry(g).type_bit & SET_TYPE_BITS != 0))
        };
        let mut stack: Vec<(Id<DNode>, i32, i32)> = Vec::new();
        for v in &s.v {
            let VNode::D(d) = v.node else {
                continue;
            };
            let node = &self.d_nodes[d];
            let bit = node.flags & 1 != 0;
            if !(matches!(node.kind.0, 2 | 4 | 5) || bit) {
                continue;
            }
            let [g1, g2] = self.d_ends(d);
            let (t1, t2) = (self.geometry(g1).kind.0, self.geometry(g2).kind.0);
            let point_or_circle = |t: i32| t == 12 || t & !2 == 0;
            if !((!bit && point_or_circle(t1)) || t1 == 1) || !(point_or_circle(t2) || t2 == 1) {
                continue;
            }
            let (Some((o1, set1)), Some((o2, set2))) = (owner0(g1), owner0(g2)) else {
                continue;
            };
            if (set1 && set2) || o1 == o2 {
                continue;
            }
            stack.insert(0, (d, o1, o2));
        }
        for (i, &(d, o1, o2)) in stack.iter().enumerate() {
            for &(e, p1, p2) in &stack[i + 1..] {
                let duplicate =
                    self.d_nodes[e].kind == self.d_nodes[d].kind && (p1 == o1 || p1 == o2) && (p2 == o1 || p2 == o2);
                assert!(
                    !duplicate,
                    "set_duplicate of prune_equivalences (0xab2720) is not in the slice"
                );
            }
        }
        stack.into_iter().map(|(d, ..)| d).collect()
    }
}
