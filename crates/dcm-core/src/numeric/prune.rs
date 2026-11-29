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
    ///    the component 0 (`ng_comp(0)`) of the two records are different. The set test reads the nodes of the two
    ///    records of `use_numericg` (0xab0670). The first end must be a point, a circle, or a fixed-radius circle
    ///    (only without the bit 0), or a line. The second end must be one of these four types. The original pushes
    ///    each candidate onto the head of a stack.
    /// 2. For each candidate `a` of the stack with no duplicate mark (slot 824 gives the v record of the d node):
    ///    each later candidate of the same type with no duplicate mark whose two ends have owners of the component
    ///    0 in the owner pair of `a` gets `set_duplicate(1, 0)` (0x74e490). The owners of this step are the owners
    ///    of the component 0 of the records of `use_numericg`.
    ///
    /// The result is the list of the candidates in the order of the stack (the last candidate first).
    ///
    /// # Panics
    ///
    /// For an end of a candidate with no record in the subdiagram (refer to [`System::use_numericg`]).
    pub fn prune_equivalences(&self, s: &mut Subdiagram) -> Vec<Id<DNode>> {
        let own = |s: &Subdiagram, g| {
            s.g.iter()
                .chain(&s.fixed)
                .find(|r| r.node == g)
                .filter(|r| !r.columns.is_empty())
                .map(|r| r.owners[0])
        };
        let parent_owner = |s: &Subdiagram, g| s.record(self.use_numericg(s, g)).owners[0];
        let in_set = |s: &Subdiagram, g| {
            let node = s.record(self.use_numericg(s, g)).node;
            self.geometry(node).type_bit & SET_TYPE_BITS != 0
        };
        let mut stack: Vec<Id<DNode>> = Vec::new();
        for v in &s.v {
            if v.duplicate {
                continue;
            }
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
            let (Some(o1), Some(o2)) = (own(s, g1), own(s, g2)) else {
                continue;
            };
            if (in_set(s, g1) && in_set(s, g2)) || o1 == o2 {
                continue;
            }
            stack.insert(0, d);
        }
        let record = |s: &Subdiagram, d: Id<DNode>| s.v.iter().position(|r| r.node == VNode::D(d));
        for i in 0..stack.len() {
            let d = stack[i];
            if record(s, d).is_some_and(|a| s.v[a].duplicate) {
                continue;
            }
            let [o1, o2] = self.d_ends(d).map(|g| parent_owner(s, g));
            for &e in &stack[i + 1..] {
                if self.d_nodes[e].kind != self.d_nodes[d].kind {
                    continue;
                }
                let Some(b) = record(s, e).filter(|&b| !s.v[b].duplicate) else {
                    continue;
                };
                let [h1, h2] = self.d_ends(e);
                let p1 = parent_owner(s, h1);
                if (p1 == o1 || p1 == o2) && {
                    let p2 = parent_owner(s, h2);
                    p2 == o1 || p2 == o2
                } {
                    s.v[b].set_duplicate(true, 0);
                }
            }
        }
        stack
    }
}
