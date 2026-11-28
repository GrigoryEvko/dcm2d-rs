//! The prune mode of the symmetry ladder in `DCM2_prune_implied_by_symmetry("d_fixed_ne", unknown_list,
//! dimension_list, system_dimension_list, ...)` (0xa810c0, decompiled line 1863 of `prune_overconstrained`, task B.4,
//! part o): the loop on the first list and `prune_simple_constraints` (0xa55ee0).
//!
//! The function returns at once if the SYMMETRIC count (global data +52) is 0. It moves `system_dimension_list` into a
//! local list, which then has the opposite sequence, and moves it back at its end. The port reads the system list
//! from its tail. The rules of the function before the loop (`prune_spline_symmetries`, `DCM2_prune_spline_sym_sym`,
//! `prune_symmetry_concentric_to_conic`) and after `prune_simple_constraints` (the rules of the type 41 d nodes, the
//! pattern rules, `prune_symmetries`, `DCM2_prune_centre_part_symmetries`, `prune_extra_sym_case_1`, and
//! `prune_misc_case_14`) are in the modules `symmetry_prune_rules`, `symmetry_self_rules`, and `symmetry_sym_sym`,
//! with their measured paths and a named panic where a body can act. The caller does not read the result.
//!
//! # The path of `x2_comsol_mirror` (measured with `gdb`)
//!
//! In the calls 13 and 14 (n = 7031 and 8002), the loop on the first list runs one ladder (a COINCIDENT with the bit
//! 1 of +296, the result 0). `prune_simple_constraints` writes the depths from the dimensions, and its heap gives 16
//! d nodes with an active first bond (17 inserts: the COINCIDENT of the imply is passive when the heap gives it). The
//! first ladder of the heap (the COINCIDENT of the classes 14 and 17, the key 1) prunes the COINCIDENT of the imply
//! (the classes 5 and 17). Thus the result is 1, and the second walk runs the 16 ladders again with the byte +2176, in
//! the opposite sequence. Each of these ladders gives 0. The heap of the port gives the d nodes of the call 13 in the
//! measured sequence, with the measured keys. The port does not get to the call 14.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::model::arena::{Arena, Id};
use crate::model::heap::{Heap, HeapItem};
use crate::model::list::{NodeList, nodes_of};
use crate::numeric::cache::a_dimension;
use crate::system::nodes::{DNode, GNode};
use crate::system::{Partition, System};

/// The bit 0 of the d node flag word (+296): an identity
const D_IDENTITY: u32 = 1;
/// The bit 1 of +296, which the comparison of the heap reads first
const D_FLAG_2: u32 = 2;
/// The bit 0x20 of +296 (a fixed parameter), which the comparison of the heap reads second
const D_FIXED_PARAMETER: u32 = 0x20;
/// The constraint types 4 thru 63 that `set_depth_from_dimensions` (0x5f4070) does not walk through: the bits of the
/// mask 0xC000370004011230 (4, 5, 9, 12, 16, 26, 40 thru 42, 44, 45, 62, and 63).
const NO_DEPTH_TYPES: u64 = 0xC000_3700_0401_1230;
/// The type bits of the first end that make a d node of the types 73 and 75 thru 77 a simple constraint (0xa4ff50)
const TEQD_TYPE_BITS: u32 = 0xF_047F;
/// The bit 0x20 of the g node flags (the byte +488): `prune_simple_constraints` starts a depth walk at such a node
const G_FLAG_20: u32 = 0x20;

/// One `DCM2_d_heap_object` of the heap of `prune_simple_constraints`: the d node (+16) and its key (+24).
#[derive(Debug)]
struct SimpleItem {
    /// The d node
    d: Id<DNode>,
    /// The key: the depth of the first end, or the depth of the second end if it is less and not 0
    key: i32,
    /// The index in the heap
    index: i32,
}

impl HeapItem for SimpleItem {
    fn heap_index(&self) -> i32 {
        self.index
    }

    fn set_heap_index(&mut self, index: i32) {
        self.index = index;
    }
}

impl<F: Application> System<F> {
    /// `DCM2_prune_implied_by_symmetry` (0xa810c0) for the partition `p` with the list "d_fixed_ne", up to the end of
    /// `prune_simple_constraints`. O(d·L + d log d) for d d nodes and L the cost of a ladder.
    ///
    /// The loop on `fixed_ne` (decompiled lines 104 to 143) runs `DCM2_prune_symmetry_ladder(d, null, false)` on each
    /// d node with an active first bond: the types 6 (with no bit 0 of +296), 7, and 13 if
    /// [`Self::ladder_help_points_test`] is true, and the other types except 2 and 12 if [`Self::simple_constraint`] is
    /// true. Then [`Self::prune_simple_constraints`].
    ///
    /// # Panics
    ///
    /// As the ladders and [`Self::prune_simple_constraints`].
    pub(in crate::system) fn prune_implied_by_symmetry(&mut self, p: Id<Partition>, fixed_ne: Id<NodeList<DNode>>) {
        if self.partitions[p].global_data.symmetric == 0 {
            return;
        }
        let q = &self.partitions[p];
        let (unknown, dimensions) = (q.unknown, q.dimensions);
        let mut local = nodes_of(&self.d_nodes, &self.d_lists, q.system_dimensions);
        local.reverse();
        // The guards give 0, thus v51 is the result of the loop only.
        self.guard_spline_symmetries(p, &local);
        self.guard_symmetry_concentric_to_conic(p, &local);
        let mut changed = false;
        for d in nodes_of(&self.d_nodes, &self.d_lists, fixed_ne) {
            if self.bonds[self.d_nodes[d].bonds[0]].passive {
                continue;
            }
            let ladder = match self.d_nodes[d].kind.0 {
                2 | 12 => false,
                6 if self.d_nodes[d].flags & D_IDENTITY != 0 => false,
                6 | 7 | 13 => self.ladder_help_points_test(d),
                _ => self.simple_constraint(d),
            };
            if ladder {
                changed |= self.prune_symmetry_ladder(d, false);
            }
        }
        let simple = self.prune_simple_constraints(unknown, dimensions, &local);
        let _ = self.symmetry_rules_after_simple(p, &local, changed, simple);
    }

    /// The static `prune_simple_constraints(unknown, dimensions, local, ...)` (0xa55ee0). The result is `true` if a
    /// ladder pruned a rung. O(d·L + d log d + n·b) for the depths.
    ///
    /// 1. For each d node of `dimensions`, then of `local`, with an active first bond: if its type is a dimension
    ///    (`DCM2_v_node::a_dimension`) or its help point class (+280) is 1, the g node of the first bond gets
    ///    [`Self::set_depth_from_dimensions`] with the depth 1. If no d node does, and a list is not empty, the same
    ///    occurs for each node of `unknown` that is dragged or has the bit 0x20 of +488. In the calls 7 and 8 of
    ///    `x2_comsol_mirror` (n = 2160 and 2920), `gdb` sees no depth start: no node is dragged.
    /// 2. Each d node of the two lists with an active first bond that is a simple constraint goes into a `DCM2_heap`
    ///    on `sym_con_sort_fn` ([`Self::sym_con_greater`]). Its key is the depth of the first end, or the depth of the
    ///    second end if it is less and not 0.
    /// 3. `reset_int(unknown)` writes 0 into the depths of the unknown nodes. The depths of the other nodes stay.
    /// 4. The heap gives the d nodes. A d node with an active first bond that passes
    ///    [`Self::ladder_help_points_test`] gets `DCM2_prune_symmetry_ladder(d, null, false)`. Each d node goes onto a
    ///    stack.
    /// 5. If a ladder pruned a rung, each d node of the stack from its top gets the same tests and
    ///    `DCM2_prune_symmetry_ladder(d, null, true)`.
    ///
    /// # Panics
    ///
    /// For a depth start at a dragged node (0xa56005, not measured), and as the ladders.
    fn prune_simple_constraints(
        &mut self,
        unknown: Id<NodeList<GNode>>,
        dimensions: Id<NodeList<DNode>>,
        local: &[Id<DNode>],
    ) -> bool {
        let first = nodes_of(&self.d_nodes, &self.d_lists, dimensions);
        let lists = [first.as_slice(), local];
        let active = |s: &Self, d: Id<DNode>| !s.bonds[s.d_nodes[d].bonds[0]].passive;
        let mut found = false;
        for &d in lists.iter().copied().flatten() {
            if active(self, d) && (a_dimension(self.d_nodes[d].kind) || self.d_nodes[d].help_point_class == 1) {
                found = true;
                let g = self.bonds[self.d_nodes[d].bonds[0]].g_node;
                self.set_depth_from_dimensions(g, 1, None);
            }
        }
        if !found && lists.iter().any(|list| !list.is_empty()) {
            for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
                assert!(
                    !self.being_dragged_directly(g, false) && self.g_nodes[g].flags & G_FLAG_20 == 0,
                    "the depths from a dragged node in prune_simple_constraints (0xa56005) come with task B.4"
                );
            }
        }
        let mut items = Arena::new();
        let mut heap = Heap::new();
        for &d in lists.iter().copied().flatten() {
            if !active(self, d) || !self.simple_constraint(d) {
                continue;
            }
            let h = self.d_nodes[d].bonds[0];
            let (k1, k2) = (
                self.g_nodes[self.bonds[h].g_node].number,
                self.g_nodes[self.other_node(h)].number,
            );
            let key = if k2 == 0 || k1 <= k2 { k1 } else { k2 };
            let id = items.insert(SimpleItem { d, key, index: -1 });
            heap.insert(&mut items, id, |a, b| self.sym_con_greater(a, b));
        }
        self.reset_int(unknown);
        let mut stack = Vec::new();
        let mut result = false;
        while let Some(id) = heap.remove_root(&mut items, |a, b| self.sym_con_greater(a, b)) {
            let d = items[id].d;
            if self.ladder_help_points_test(d) && active(self, d) {
                result |= self.prune_symmetry_ladder(d, false);
            }
            stack.push(d);
        }
        if result {
            for &d in stack.iter().rev() {
                if self.ladder_help_points_test(d) && active(self, d) {
                    self.prune_symmetry_ladder(d, true);
                }
            }
        }
        result
    }

    /// The help point test of the two loops (0xa810c0 at `LABEL_49`, 0xa55ee0 at the line 224): the help point
    /// combination (`DCM2_d_node::help_point_combination`) is 4, or 1 or less, or 2 or 3 with the help point class
    /// (+280) 0. The original compares the combination as an unsigned value. `prune_tan_on_self_symmetric_circle`
    /// (0xa80070, decompiled lines 103 thru 108) has the same test. O(1).
    pub(super) fn ladder_help_points_test(&self, d: Id<DNode>) -> bool {
        match u32::try_from(self.help_point_combination(d)) {
            Ok(0 | 1 | 4) => true,
            Ok(2 | 3) => self.d_nodes[d].help_point_class == 0,
            _ => false,
        }
    }

    /// The static `simple_constraint(d)` (0xa4ff50): a CONCENTRIC (7), a COINCIDENT (6) with no bit 0 of +296, and a
    /// DISTANCE (0) with a class number between two points. O(1).
    ///
    /// # Panics
    ///
    /// For the types 73 and 75 thru 77: their ladder (`propagate_teqd`) comes with task B.4.
    pub(in crate::system) fn simple_constraint(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        match node.kind.0 {
            7 => true,
            6 => node.flags & D_IDENTITY == 0,
            0 => {
                let h = node.bonds[0];
                let point = |g: Id<GNode>| self.geometry(g).kind.0 == 0;
                self.class_number(d) != 0 && point(self.bonds[h].g_node) && point(self.other_node(h))
            }
            73 | 75..=77 => panic!(
                "simple_constraint (0xa4ff50) of the type {} (type bits {:#x} of 0x{TEQD_TYPE_BITS:x}) comes with task \
                 B.4",
                node.kind,
                self.geometry(self.bonds[node.bonds[0]].g_node).type_bit
            ),
            _ => false,
        }
    }

    /// `sym_con_sort_fn(a, b)` (0xa4e5c0), the comparison of the heap (`a_greater_than_b`): `true` if `b` must stay
    /// nearer to the root. O(k) in the copies of the rank facts.
    ///
    /// 1. If the bit 1 of +296 of the two d nodes is different, the result is the bit of `a`. Then the same for the
    ///    bit 0x20, with the result the bit of `b`.
    /// 2. If the help point classes (+280) are different and only one of them is 1 or 2: `true` if that is the class
    ///    of `b`.
    /// 3. If the keys are different: `true` if the key of `a` is 0. Else `false` if the key of `b` is 0, and else
    ///    `true` if the key of `a` is more. The original rounds each key with `floor(key + 0.5)`, which gives back
    ///    the integer.
    /// 4. If one d node is in `system_dimension_list` (slot 129, [`Self::d_system`]) and the other is not, `true`
    ///    for `a` in that list. Else slot 141 (`relative_rank`) of the first ends gives 1, or of the second ends if
    ///    the first ends have one identity class more than 0.
    fn sym_con_greater(&self, a: &SimpleItem, b: &SimpleItem) -> bool {
        let (da, db) = (&self.d_nodes[a.d], &self.d_nodes[b.d]);
        if (da.flags & D_FLAG_2 != 0) != (db.flags & D_FLAG_2 != 0) {
            return da.flags & D_FLAG_2 != 0;
        }
        if (da.flags & D_FIXED_PARAMETER != 0) != (db.flags & D_FIXED_PARAMETER != 0) {
            return db.flags & D_FIXED_PARAMETER != 0;
        }
        let help = |c: i32| matches!(c, 1 | 2);
        let (ca, cb) = (da.help_point_class, db.help_point_class);
        if ca != cb && help(ca) != help(cb) {
            return help(cb);
        }
        if a.key != b.key {
            return a.key == 0 || (b.key != 0 && a.key > b.key);
        }
        let (sa, sb) = (self.d_system(a.d), self.d_system(b.d));
        if sa != sb {
            return sa;
        }
        let (ha, hb) = (da.bonds[0], db.bonds[0]);
        let (mut ga, mut gb) = (self.bonds[ha].g_node, self.bonds[hb].g_node);
        let class = self.g_nodes[ga].identity_class;
        if class > 0 && class == self.g_nodes[gb].identity_class {
            (ga, gb) = (self.other_node(ha), self.other_node(hb));
        }
        self.g_relative_rank(ga, gb) == 1
    }

    /// `DCM2_g_node::set_depth_from_dimensions(depth, null)` (0x5f4070) of `g`: the depth from the dimensions in the
    /// integer of the node (+48, [`GNode::number`]). O(n·b) in the nodes that the walk reaches.
    ///
    /// 1. A node with a depth that is not 0 and not more than `depth` does not change.
    /// 2. The new depth is 1 for a dragged node (`being_dragged_directly(false)`). With `depth` more than 1, it is
    ///    also 1 for a node with an active r node (+176), or with an active bond of a dimension type. A node with no
    ///    active bond gets `depth` and the walk stops.
    /// 3. Each active bond (from the head) goes to the other node with the same depth for the types 0 and 1 and for
    ///    an identity COINCIDENT, and with the depth plus 1 for the other types. The types of [`NO_DEPTH_TYPES`] do
    ///    not go on.
    ///
    /// With a flag (`DCM2_g_node::set_depth_from_dimensions(depth, flag)`, the pin prune of the module `pin_prune`),
    /// an identity COINCIDENT from a node with the flag also adds 1, and the recursion keeps the flag. The symmetry
    /// prune gives `None` (a null flag).
    pub(super) fn set_depth_from_dimensions(&mut self, g: Id<GNode>, depth: i32, flag: Option<&HashSet<Id<GNode>>>) {
        let current = self.g_nodes[g].number;
        if current != 0 && depth >= current {
            return;
        }
        let bonds = self.active_bonds(g);
        let mut own = depth;
        if self.being_dragged_directly(g, false) {
            own = 1;
        } else if depth > 1 {
            let node = &self.g_nodes[g];
            if node.radius_bonds.is_some() && node.radius_bond_counts.0[0] > 0 {
                own = 1;
            } else if bonds.is_empty() {
                self.g_nodes[g].number = depth;
                return;
            } else if bonds
                .iter()
                .any(|&h| a_dimension(self.d_nodes[self.bonds[h].d_node].kind))
            {
                own = 1;
            }
        }
        self.g_nodes[g].number = own;
        let flagged = flag.is_some_and(|f| f.contains(&g));
        for h in bonds {
            let d = &self.d_nodes[self.bonds[h].d_node];
            let next = match u32::try_from(d.kind.0) {
                Ok(0 | 1) => own,
                Ok(k @ 4..=63) if (NO_DEPTH_TYPES >> k) & 1 != 0 => continue,
                Ok(6) if d.flags & D_IDENTITY != 0 => own + i32::from(flagged),
                _ => own + 1,
            };
            let other = self.other_node(h);
            self.set_depth_from_dimensions(other, next, flag);
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::kinds::ConstraintKind;
    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    /// The point 1 with a DISTANCE 10 to the point 2, the point 2 with a COINCIDENT 11 to the line 3, and the line 3
    /// with a PARALLEL 12 to the line 4. The depth walk starts at the point 1.
    #[test]
    fn the_depth_walk_counts_the_bonds_from_a_dimension() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let shapes = [
            Shape::Point([0.0, 0.0]),
            Shape::Point([1.0, 0.0]),
            Shape::Line([1.0, 0.0], [0.0, 1.0]),
            Shape::Line([2.0, 0.0], [0.0, 1.0]),
        ];
        for (a, shape) in (1..).zip(shapes) {
            s.app.shapes.insert(a, shape);
        }
        s.app.dimensions.insert(10, (DType::Distance, 1.0));
        s.app.dimensions.insert(11, (DType::Coincident, 0.0));
        s.app.dimensions.insert(12, (DType::Parallel, 0.0));
        let g: Vec<_> = (1..=4).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        for (a, x, y) in [(10, g[0], g[1]), (11, g[1], g[2]), (12, g[2], g[3])] {
            let d = s.add_d(AppPtr::from_addr(a), x, y).expect("a d node");
            s.activate(d);
        }
        s.set_depth_from_dimensions(g[0], 1, None);
        let depths: Vec<_> = g.iter().map(|&x| s.g_nodes[x].number).collect();
        // The DISTANCE keeps the depth, the COINCIDENT adds 1, and the PARALLEL (type 4) does not go on.
        assert_eq!(depths, [1, 1, 2, 0]);
        // A second walk with a larger depth changes nothing.
        s.set_depth_from_dimensions(g[2], 5, None);
        assert_eq!(s.g_nodes[g[2]].number, 2);
    }

    /// The heap order: a smaller key first, and the key 0 (no depth) last.
    #[test]
    fn the_comparison_puts_the_key_0_last() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.dimensions.insert(10, (DType::Coincident, 0.0));
        let (a, b) = (
            s.add_g(AppPtr::from_addr(1)).unwrap(),
            s.add_g(AppPtr::from_addr(2)).unwrap(),
        );
        let d = s.add_d(AppPtr::from_addr(10), a, b).expect("a COINCIDENT");
        assert_eq!(s.d_nodes[d].kind, ConstraintKind::COINCIDENT);
        assert!(s.simple_constraint(d));
        let item = |key| super::SimpleItem { d, key, index: -1 };
        assert!(s.sym_con_greater(&item(0), &item(1)));
        assert!(!s.sym_con_greater(&item(1), &item(0)));
        assert!(s.sym_con_greater(&item(2), &item(1)));
        assert!(!s.sym_con_greater(&item(1), &item(2)));
    }
}
