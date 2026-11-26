//! `DCM2_subdiagram` (0xE58 bytes, constructor 0xabd7d0) and the collection of its members
//! (`DCM2_subdiagram::collect_members`, slot 96, 0xabdff0).
//!
//! `collect_members` walks the graph from the seed with `DCM2_g_node_util::all_connected` (0x60cc00) and the visitor
//! `DCM2_subdiagram_data` (vtable 0xd8bc00). The visitor pushes each node onto one of four stacks. Each stack grows
//! down, and `collect_members` copies it from its top. Thus each array of the subdiagram is in the reverse order of the
//! visits.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};

/// The status of a node that is not in the solve (`DCM2_s_node::status`).
const STATUS_NONE: i32 = 0;

/// The status 11 of a node (`DCM2_s_node::status`): `g_hit` and `d_hit` (0x26c900) skip it.
const STATUS_11: i32 = 11;

/// The bit 2 of the flag word (+296) of a d node: `d_hit` (0x26c900) skips the d node.
const D_FLAG_NO_SUBDIAGRAM: u32 = 2;

/// `DCM2_numeric_g` (144 bytes): a g record of a subdiagram. The arrays at +56 (the members) and at +88 (the fixed
/// neighbours) hold these records.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct NumericG {
    /// The g node (+128)
    pub node: Id<GNode>,
}

/// `DCM2_numeric_v` (88 bytes): a v record of a subdiagram, in the array at +72. `DCM2_numeric_v::set_v_node` writes
/// the v node. In the slice each v node is a d node.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct NumericV {
    /// The v node (+0)
    pub node: Id<DNode>,
}

/// `DCM2_subdiagram` (0xE58 bytes). The fields are in the order of their offsets.
#[derive(Clone, PartialEq, Debug)]
pub struct Subdiagram {
    /// The seed g node (+40)
    pub seed: Id<GNode>,
    /// The g records of the members (the count at +48, the array at +56)
    pub g: Vec<NumericG>,
    /// The v records (the count at +64, the array at +72)
    pub v: Vec<NumericV>,
    /// The g records of the unmovable neighbours (the count at +80, the array at +88)
    pub fixed: Vec<NumericG>,
    /// The renormalised d nodes (the count at +96, the array at +104 of 8-byte pointers)
    pub renormalised: Vec<Id<DNode>>,
    /// The flag of the constructor (+176): `seek_numerical` gives its argument `single`
    pub single: bool,
}

impl Subdiagram {
    /// `DCM2_subdiagram::DCM2_subdiagram(system, seed, flag)` (0xabd7d0): a subdiagram with no members. The constructor
    /// writes the seed at +40 and `flag` at +176.
    #[must_use]
    pub const fn new(seed: Id<GNode>, single: bool) -> Self {
        Self {
            seed,
            g: Vec::new(),
            v: Vec::new(),
            fixed: Vec::new(),
            renormalised: Vec::new(),
            single,
        }
    }
}

/// The state of the walk of `collect_members`: the flag of `DCM2_subdiagram_data` (+8) on the g nodes, the flag of
/// the flagged nodes at +1096 on the v nodes, and the four stacks in the order of the pushes.
#[derive(Default)]
struct MemberWalk {
    /// The g nodes with the flag of the walk
    visited: HashSet<Id<GNode>>,
    /// The members (the stack at +40 of the visitor)
    members: Vec<Id<GNode>>,
    /// The v nodes (the flagged nodes at +1096)
    v: Vec<Id<DNode>>,
    /// The flag of the flagged nodes at +1096
    v_flagged: HashSet<Id<DNode>>,
    /// The unmovable neighbours (the stack at +2192)
    fixed: Vec<Id<GNode>>,
}

impl MemberWalk {
    /// `DCM2_flagged_nodes_base::push(node)` (0x500660) on the flagged nodes at +1096: push the node only if it has
    /// no flag, then set the flag. O(1).
    fn push_v(&mut self, d: Id<DNode>) {
        if self.v_flagged.insert(d) {
            self.v.push(d);
        }
    }
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::collect_members(null)` (slot 96, 0xabdff0): walk the graph from the seed, and fill the g
    /// records, the v records, the records of the unmovable neighbours, and the renormalised d nodes. Each array is in
    /// the reverse order of the pushes. O(n) in the nodes and bonds that the walk gets to.
    ///
    /// The visitor is `DCM2_subdiagram_data(flag != 1, global data)` (0x26ef40). The walk does not use
    /// `large_all_connected` (0x60cde0), which starts when the stack budget at +2672 of the system becomes negative.
    /// The slice has graphs that are too small for that.
    ///
    /// # Panics
    ///
    /// At a node or a bond that is not in the slice: a radius bond, or a bond of a node to itself.
    pub fn collect_members(&self, s: &mut Subdiagram) {
        let mut walk = MemberWalk::default();
        self.member_next(&mut walk, s.seed, None);
        s.g = walk.members.iter().rev().map(|&node| NumericG { node }).collect();
        s.v = walk.v.iter().rev().map(|&node| NumericV { node }).collect();
        s.fixed = walk.fixed.iter().rev().map(|&node| NumericG { node }).collect();
        // The flagged nodes at +3248 get the d nodes for which slot 656 is true. The slice has no such d node.
        s.renormalised = Vec::new();
    }

    /// `DCM2_depth_first_recursive_search::next(g, ap)` (0x26b490) with `DCM2_g_node_data::all_connected` (0x5df9b0):
    /// visit a g node that the walk gets to through the bond `arriving`. O(n) for the walk below the node.
    ///
    /// A node with the flag of the walk stops at once (`exit_function`). Else the node gets the flag, and `g_hit`
    /// decides if the walk continues through its bonds. If not, `extraordinary_propagation` (0x26c550) applies only to
    /// an alias parametric node, which the slice does not have.
    fn member_next(&self, walk: &mut MemberWalk, g: Id<GNode>, arriving: Option<Id<Bond>>) {
        if !walk.visited.insert(g) {
            return;
        }
        if !self.member_g_hit(walk, g) {
            return;
        }
        assert!(
            self.g_nodes[g].radius_bonds.is_none(),
            "the radius bonds of a subdiagram member (all_con_hr, 0x5df600) are not in the slice"
        );
        self.member_bonds(walk, g, arriving);
    }

    /// `DCM2_subdiagram_data::g_hit(g)` (0x26dd50). The result is `true` if the walk continues through the bonds of
    /// the node.
    ///
    /// - A node with the status 0 or 11: `true`, and no push.
    /// - An unmovable node (slot 94): push it onto the stack of the fixed neighbours. The result is the byte +237 of
    ///   the object at +64 of the node. The order of the v records of the original (`tests/subdiagram_steps.rs` of
    ///   `dcm-oracle`) shows that the walk continues through a fixed line and a fixed point. Thus the slice gives
    ///   `true`.
    /// - Another node (no variable g node and no set in the slice): push it onto the stack of the members.
    fn member_g_hit(&self, walk: &mut MemberWalk, g: Id<GNode>) -> bool {
        let status = self.s_status(g);
        if status == STATUS_11 || status == STATUS_NONE {
            return true;
        }
        if self.unmovable(g) {
            walk.fixed.push(g);
            return true;
        }
        walk.members.push(g);
        true
    }

    /// `DCM2_g_node_data::all_con_hn(search, arriving)` (0x5df770): for each bond of the node from the head, except
    /// the arriving bond, ask `d_hit`. If it is true, visit the node of the other bond. O(b) for the b bonds, plus the
    /// walk below each neighbour.
    ///
    /// The slice skips these tests: the node is not in a scalable set, the v node +128 is null, the d node is not an
    /// internal equal dimension, and its slot 262 (+2096) is false.
    fn member_bonds(&self, walk: &mut MemberWalk, g: Id<GNode>, arriving: Option<Id<Bond>>) {
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if Some(h) == arriving || !self.member_d_hit(walk, h) {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let other = self.bonds[pair].g_node;
            assert!(
                other != g,
                "a bond of a node to itself (all_con_hn, 0x5df770) is not in the slice"
            );
            self.member_next(walk, other, Some(pair));
        }
    }

    /// `DCM2_subdiagram_data::d_hit(h)` (0x26c900). The result is `true` if the walk continues to the other node of
    /// the bond. O(1).
    ///
    /// The result is `false` for a passive bond or a passive pair, if the node of the bond has the status 0 or 11, if
    /// the d node has the bit 2 at +296, or if the node of the bond has the status 1 and the other node the status 11.
    /// Else the d node goes onto the flagged nodes at +1096 if the other node is unmovable, or has no flag of the
    /// walk, or if `h` is the first bond of the d node (+120). The result is then `true`.
    fn member_d_hit(&self, walk: &mut MemberWalk, h: Id<Bond>) -> bool {
        let bond = &self.bonds[h];
        let pair = bond.pair.expect("a bond of a d node has a pair");
        if bond.passive || self.bonds[pair].passive {
            return false;
        }
        let status = self.s_status(bond.g_node);
        if status == STATUS_11 || status == STATUS_NONE {
            return false;
        }
        let d = bond.d_node;
        if self.d_nodes[d].flags & D_FLAG_NO_SUBDIAGRAM != 0 {
            return false;
        }
        let other = self.bonds[pair].g_node;
        if status == 1 && self.s_status(other) == STATUS_11 {
            return false;
        }
        if self.unmovable(other) || !walk.visited.contains(&other) || h == self.d_nodes[d].bonds[0] {
            // Slot 82 (+656) is false for each d node of the slice, and the v node +128 is null. Thus the d node
            // goes to the flagged nodes at +1096.
            walk.push_v(d);
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// The model of `n3_angle_lines_numerical_free` after `prepare_for_resolve`: the fixed line 1, the line 2, the
    /// point 3, and the fixed point 4.
    fn free_angle_lines() -> (System<TestApp>, [Id<GNode>; 4], Vec<Id<DNode>>) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (2, Shape::Line([1.0, 1.0], [0.8, 0.6])),
            (3, Shape::Point([1.0, 1.0])),
            (4, Shape::Point([0.0, 0.0])),
        ]);
        let dims = [
            (10, DType::Angle, 0.5, 1, 2),
            (11, DType::Coincident, 0.0, 3, 2),
            (12, DType::Distance, 2.0, 3, 1),
            (14, DType::Distance, 3.0, 4, 3),
        ];
        app.dimensions.extend(dims.iter().map(|&(a, t, v, _, _)| (a, (t, v))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=4)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let d = dims
            .iter()
            .map(|&(a, _, _, g1, g2)| {
                s.add_d(AppPtr::from_addr(a), g[g1 - 1], g[g2 - 1])
                    .expect("a dimension")
            })
            .collect();
        s.fix(g[0]);
        s.fix(g[3]);
        let main = s.main;
        assert!(s.evaluate_prepare(main, 1, &[]));
        (s, [g[0], g[1], g[2], g[3]], d)
    }

    #[test]
    fn the_members_of_the_free_angle_lines() {
        let (s, [l1, l2, p3, p4], d) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        let g: Vec<Id<GNode>> = sub.g.iter().map(|r| r.node).collect();
        let fixed: Vec<Id<GNode>> = sub.fixed.iter().map(|r| r.node).collect();
        let v: Vec<Id<DNode>> = sub.v.iter().map(|r| r.node).collect();
        // The free nodes are the members, and the fixed nodes are the neighbours. Each of the four d nodes occurs one
        // time.
        assert_eq!(g.len(), 2);
        assert!(g.contains(&l2) && g.contains(&p3));
        assert_eq!(fixed.len(), 2);
        assert!(fixed.contains(&l1) && fixed.contains(&p4));
        assert_eq!(v.len(), 4);
        assert!(d.iter().all(|x| v.contains(x)));
        // The seed is the first visit, thus it is the last member.
        assert_eq!(g[1], l2);
        assert!(sub.renormalised.is_empty());
    }

    #[test]
    fn the_walk_continues_through_a_fixed_seed() {
        let (s, [l1, l2, p3, p4], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l1, false);
        s.collect_members(&mut sub);
        // The seed is the first fixed visit, thus it is the last fixed record.
        assert_eq!(sub.fixed.len(), 2);
        assert_eq!(sub.fixed[1].node, l1);
        assert_eq!(sub.fixed[0].node, p4);
        let g: Vec<Id<GNode>> = sub.g.iter().map(|r| r.node).collect();
        assert!(g.len() == 2 && g.contains(&l2) && g.contains(&p3));
        assert_eq!(sub.v.len(), 4);
    }
}
