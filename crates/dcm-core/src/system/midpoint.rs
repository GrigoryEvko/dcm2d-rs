//! MIDPOINT (14): the d node `DCM2_midpoint_d_node` of two geometries and a third point (task B.4).
//!
//! The d node has the usual two bonds on g1 and g2. The third point g3 is at +320 (slot 175, `midpoint`), with a
//! `DCM2_hx_node`, not a bond. The base `set_root_number` (0x4013c0) of a MIDPOINT d node loads its first bond with
//! the loader of this module, and the root function is `DCM2_r_p_midpoint` (0x721d20).

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{Bond, DNode, GNode};
use crate::construct::bond::BondData;
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;

/// The bit 1 of the d node flag word +296: the d node is between two fixed geometries.
const D_BETWEEN_FIXED: u32 = 2;

/// The arguments of `DCM2_g_node::stack_d_nodes_on_path` (0x5f3650) that do not change in the recursion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct PathWalk {
    /// The node at the end of the path (the first argument `a1`)
    pub(crate) target: Id<GNode>,
    /// The bit of the property bits (+284) of a d node of the path (the `bond_type` `a2`)
    pub(crate) bond_type: u32,
    /// With `a6`, a fixed node does not walk to a fixed node
    pub(crate) a6: bool,
    /// With `a7`, a d node with bit 1 of +296 (between two fixed nodes) can be on the path
    pub(crate) a7: bool,
}

impl<F: Application> System<F> {
    /// `DCM2_midpoint_d_node::load_into_bond(b, h, g, with_value)` (slot 326, 0x682fc0). O(1).
    ///
    /// The bond is the empty bond of the solver constructor. The loader does these steps:
    ///
    /// 1. `load_geom(G, false)` with the geometry of the g node of `h`, and `load_geom_f(F)` with the geometry of the
    ///    g node of the other bond.
    /// 2. The third end (+48) becomes the geometry of g3 (slot 175, `midpoint`, gives +320).
    /// 3. The dimension data (+16) becomes slot 40 of the d node, with no other step. Thus the sign and the alignment
    ///    of the bond keep their empty values.
    /// 4. The type (+92) becomes 14.
    ///
    /// The loader does not read `with_value`, and its result is `true`.
    ///
    /// # Panics
    ///
    /// If the d node of `h` has no third point.
    pub(crate) fn load_midpoint_into_bond(&self, h: Id<Bond>) -> (BondData<'_>, bool) {
        let g = self.bonds[h].g_node;
        let f = self.partner(h);
        let d = self.bonds[h].d_node;
        let third = self.d_nodes[d].extra[0].expect("a MIDPOINT d node has its third point at +320");
        let mut b = BondData::new(None, None, None, false, 0.0, None, self.bond_globals());
        b.load_geom(self.bond_geometry(g), false);
        b.load_geom_f(self.bond_geometry(f));
        b.third = Some(self.bond_geometry(third));
        b.dimension = Some(self.d_nodes[d].data);
        b.kind = ConstraintKind::MIDPOINT;
        (b, true)
    }

    /// The part of `DCM2_midpoint_d_node::erase` (slot 21, 0x6e48c0) before the base `DCM2_d_node::erase`. O(n) in the
    /// application d nodes of g3.
    ///
    /// 1. `DCM2_g_node::remove_application_d_node(g3, this)` with g3 of slot 175 (`midpoint`, +320): the d node leaves
    ///    the list of application d nodes of g3.
    /// 2. If +328 is not null, +344 of that object becomes null. Only `replace_star` (0x6e6610) of the rule
    ///    `DCM2_replace_midpoints_with_symmetry` (0x6ef160) writes +328 ([`System::midpoint_symmetries`]).
    ///
    /// # Panics
    ///
    /// If the d node is not a MIDPOINT d node with its third point.
    pub(crate) fn erase_midpoint_links(&mut self, d: Id<DNode>) {
        assert_eq!(
            self.d_nodes[d].kind,
            ConstraintKind::MIDPOINT,
            "the d node is a MIDPOINT d node"
        );
        let g3 = self.d_nodes[d].extra[0].expect("a MIDPOINT d node has its third point at +320");
        self.g_nodes[g3].app_d_nodes.retain(|&x| x != d);
        if let Some(m) = self.midpoint_symmetries.remove(&d) {
            self.symmetric_midpoints.remove(&m.symmetric);
        }
    }

    /// `DCM2_d_node::correct_pruned_status()` (0x4155b0): the internal status of a pruned d node (the statuses 14 and
    /// 15) from the statuses of its two ends. `process_statuses` calls it for each d node of the dimension list. A
    /// passive MIDPOINT d node has the status 15. O(1).
    ///
    /// The manager globals byte +29 is 0 in the slice. [`Self::equivalence_chain`] (0x415230) comes first. If it finds
    /// a chain, the result is the smallest internal status (`DCM2_s_node::status`) of the d nodes of the stack that
    /// are not between fixed geometries (bit 1 of +296 clear), and 16 if there is no such d node. Measured with `gdb`
    /// in `x2_comsol_circles` (the abort 5202): the redundant CONCENTRIC 31 has the chain of the CONCENTRIC d nodes 117
    /// and 1 and the IDENTICAL 133 of `DCM2_imply_identical_concentric_points`, each with the status 11. The 233 calls
    /// of `equivalence_chain` in `x2_comsol_mirror` give `false`.
    ///
    /// With no chain, and with the status s1 of g1 (the first bond) and s2 of g2 (the second bond):
    ///
    /// 1. v = 16 if g1 is fixed (+140 is 0) with the status 1, else v = s1.
    /// 2. If g2 is fixed with the status 1: the result is 16 if v is 16, else v.
    /// 3. Else: s2 if v is 16, v if s2 is 16, else the larger of v and s2.
    /// 4. In the steps 2 and 3 (not for the result 16 of step 2), the statuses 12 and 13 become 11.
    ///
    /// Then slot 30 (`set_worse_status`, 0x9d65f0) with the result, and slot 33 (`copy_status_to_computing_slots`,
    /// 0x9d6590).
    pub(crate) fn correct_pruned_status(&mut self, d: Id<DNode>) {
        let k = super::edit::status_slot(self.globals.apply_state.0);
        if !matches!(self.d_nodes[d].s_status[k], 14 | 15) {
            return;
        }
        let status = match self.equivalence_chain(d) {
            Some(chain) => chain
                .into_iter()
                .filter(|&x| self.d_nodes[x].flags & D_BETWEEN_FIXED == 0)
                .map(|x| self.d_nodes[x].s_status[k])
                .fold(16, |least, s| if s < least { s } else { least }),
            None => self.pruned_status_of_ends(d),
        };
        self.set_worse_d_status(d, status);
        let node = &mut self.d_nodes[d];
        node.s_status = [node.s_status[k]; 3];
    }

    /// The status of the two ends of a pruned d node with no equivalence chain: the steps 1 to 4 of
    /// [`Self::correct_pruned_status`] (0x4155b0, decompiled lines 52 to 96). O(1).
    fn pruned_status_of_ends(&self, d: Id<DNode>) -> i32 {
        let node = &self.d_nodes[d];
        let [h1, h2] = node.bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let fixed_one = |s: &Self, g: Id<GNode>| s.g_nodes[g].fixed.0 == 0 && s.g_status(g) == 1;
        let v = if fixed_one(self, g1) { 16 } else { self.g_status(g1) };
        let status = if fixed_one(self, g2) {
            v
        } else {
            let s2 = self.g_status(g2);
            match (v, s2) {
                (16, _) => s2,
                (_, 16) => v,
                _ if s2 < v => v,
                _ => s2,
            }
        };
        if matches!(status, 12 | 13) { 11 } else { status }
    }

    /// `DCM2_d_node::compute_pruned_output_status(&s)` (0x415330): the public status of a pruned d node from its
    /// equivalence chain or from its two ends, or `None` (the result 0). O(n + b) for the walk of the chain.
    ///
    /// The d node must have two passive bonds (+52 = 1 on the first bond +120 and on its pair +64), and one of the two
    /// g nodes must not be fixed (+140 is not 0). Then:
    ///
    /// - With an [`Self::equivalence_chain`]: s starts as `D_UNKNOWN` (0), and each d node x of the stack from its
    ///   bottom that is not between fixed geometries (bit 1 of +296 clear) gives `s = DCM2_worse_d_node_status(x.+216,
    ///   s)`.
    /// - Else: s is the larger public status (+496, `cmovl`, a signed compare) of the g node of the pair and of the g
    ///   node of the first bond. The switch (`cmp esi, 0Bh` with `ja`, an unsigned compare) gives `None` for 0, 1, and
    ///   2, keeps 3, 4, and 6 thru 9, gives `D_SOLVED` (11) for 10 and 11, and gives `D_UNKNOWN` for 5 and each other
    ///   value.
    pub(crate) fn compute_pruned_output_status(&self, d: Id<DNode>) -> Option<i32> {
        let h1 = self.d_nodes[d].bonds[0];
        let h2 = self.bonds[h1].pair.expect("a bond of a d node has a pair");
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let free = |g: Id<GNode>| self.g_nodes[g].fixed.0 != 0;
        if !self.bonds[h1].passive || !self.bonds[h2].passive || !(free(g1) || free(g2)) {
            return None;
        }
        if let Some(chain) = self.equivalence_chain(d) {
            let status = chain
                .into_iter()
                .filter(|&x| self.d_nodes[x].flags & D_BETWEEN_FIXED == 0)
                .fold(0, |s, x| {
                    super::statuses::worse_d_node_status(self.d_nodes[x].status, s)
                });
            return Some(status);
        }
        let (s1, s2) = (self.g_nodes[g1].status, self.g_nodes[g2].status);
        let status = if s2 < s1 { s1 } else { s2 };
        match status {
            0..=2 => None,
            3 | 4 | 6..=9 => Some(status),
            10 | 11 => Some(11),
            _ => Some(0),
        }
    }

    /// `DCM2_d_node::correct_pruned_output_status()` (0x4154f0): the public status of a pruned d node, at the end of
    /// `process_statuses` for each d node of the dimension list. The result `true` asks `tidy_up` for one more pass of
    /// `process_statuses`. O(n + b), plus the walk of `not_changed`.
    ///
    /// The manager globals byte +29 is 0 in the slice. [`Self::compute_pruned_output_status`] `None` gives `false`.
    /// Else slot 43 (`set_output_status(s, 0)`, [`Self::set_d_output_status`]) writes s. If the public status was good
    /// before (`DCM2_v_node::good_solved_external_status`, 0xb86160: 1, 2, or 11) and is not good after, and slot 107
    /// (`satisfied(0, 0, false)`, [`Self::d_node_satisfied`]) gives `false`: slot 72 (`not_changed(true, g2, true,
    /// null)`, [`Self::not_changed`]) of the g node g1 of the first bond, with g2 the g node of its pair, and the result
    /// `true`. Else the result is `false`.
    ///
    /// Measured with `gdb` in the CAD model of the seed 18525: the pruned COINCIDENT of the points app#4 and app#5
    /// (the status 14 of `zero_triangle`) has two passive bonds and no chain. In the failed `re_evaluate` of the step
    /// 456, its internal status 11 gives no output, and the public status 9 (`D_NOT_SOLVED`) of the two points gives
    /// the callback `d_status(11, 9)`.
    pub(crate) fn correct_pruned_output_status(&mut self, d: Id<DNode>) -> bool {
        let Some(status) = self.compute_pruned_output_status(d) else {
            return false;
        };
        let good = |s: &Self| matches!(s.d_nodes[d].status, 1 | 2 | 11);
        let before = good(self);
        self.set_d_output_status(d, status);
        if !before || good(self) || self.d_node_satisfied(d) {
            return false;
        }
        let h1 = self.d_nodes[d].bonds[0];
        let h2 = self.bonds[h1].pair.expect("a bond of a d node has a pair");
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        self.not_changed(g1, true, Some(g2), true, None);
        true
    }

    /// The static `equivalence_chain(d, stack)` (0x415230, a clone): the d nodes of a path of equivalent bonds from the
    /// node of the first bond of `d` to the node of the second bond, or `None`. The vector holds the stack from its
    /// bottom. O(n + b) for the nodes and the bonds of the walk.
    ///
    /// The type of `d` (+236) gives the bond type, which is a bit of the property bits (+284): 1 for the type 2, 3 for
    /// the types 4 and 5, and 2 for the type 6 with bit 0 of +296 (an identity). The other types give `None` with no
    /// walk. The walk is [`Self::stack_d_nodes_on_path`] with `a6` true and `a7` false, and a new
    /// `DCM2_flagged_nodes` object.
    pub(crate) fn equivalence_chain(&self, d: Id<DNode>) -> Option<Vec<Id<DNode>>> {
        let node = &self.d_nodes[d];
        let bond_type = match node.kind.0 {
            2 => 1,
            4 | 5 => 3,
            6 if node.flags & 1 != 0 => 2,
            _ => return None,
        };
        let [g1, g2] = node.bonds.map(|h| self.bonds[h].g_node);
        let walk = PathWalk {
            target: g2,
            bond_type,
            a6: true,
            a7: false,
        };
        let (mut stack, mut flagged) = (Vec::new(), HashSet::new());
        self.stack_d_nodes_on_path(g1, walk, &mut stack, &mut flagged, None)
            .then_some(stack)
    }

    /// `DCM2_g_node::stack_d_nodes_on_path(target, bond_type, stack, flagged, from, a6, a7)` (0x5f3650) on `g`: a
    /// depth-first walk from `g` to the target of `walk`. The result is `true` if the walk finds the target, and then
    /// `stack` holds the d nodes of the path. O(n + b) for the nodes and the bonds of the walk, with a recursion depth
    /// of at most n.
    ///
    /// 1. A node that has the flag gives `false`. Else the node gets the flag.
    /// 2. The walk reads the full bond list (+168) from its head, also the passive bonds, and skips the bond `from`
    ///    (the pair of the bond of the last step).
    /// 3. It skips a bond if the bond and its pair are both passive (+52 is 1), if the property bits (+284) of the d
    ///    node do not have the bit of the bond type, and without `a7` if the d node has bit 1 of +296.
    /// 4. With `a6` and a fixed `g` (+140 is 0), it skips a bond to a fixed node.
    /// 5. Else the d node goes onto the stack. The other node is the target, or its walk gives `true`: the result is
    ///    `true`. Else the d node leaves the stack.
    ///
    /// The flags stay on the nodes after the walk, as the flagged nodes object of the caller keeps them.
    pub(crate) fn stack_d_nodes_on_path(
        &self,
        g: Id<GNode>,
        walk: PathWalk,
        stack: &mut Vec<Id<DNode>>,
        flagged: &mut HashSet<Id<GNode>>,
        from: Option<Id<Bond>>,
    ) -> bool {
        if !flagged.insert(g) {
            return false;
        }
        let fixed = |s: &Self, x: Id<GNode>| s.g_nodes[x].fixed.0 == 0;
        let from_fixed = walk.a6 && fixed(self, g);
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if Some(h) == from {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node with two ends has a pair");
            if self.bonds[h].passive && self.bonds[pair].passive {
                continue;
            }
            let d = self.bonds[h].d_node;
            let node = &self.d_nodes[d];
            if (node.properties >> walk.bond_type) & 1 == 0 || (!walk.a7 && node.flags & 2 != 0) {
                continue;
            }
            let other = self.bonds[pair].g_node;
            if from_fixed && fixed(self, other) {
                continue;
            }
            stack.push(d);
            if other == walk.target || self.stack_d_nodes_on_path(other, walk, stack, flagged, Some(pair)) {
                return true;
            }
            stack.pop();
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::kinds::ConstraintKind;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// A system with a MIDPOINT d node of the geometries 1 and 2 and the point 3.
    fn system(first: Shape, second: Shape) -> (System<TestApp>, crate::model::arena::Id<crate::system::nodes::DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, first);
        s.app.shapes.insert(2, second);
        s.app.shapes.insert(3, Shape::Point([1.0, 2.0]));
        s.app.dimensions.insert(10, (DType::Midpoint, 0.0));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]).expect("a midpoint");
        (s, d)
    }

    #[test]
    fn the_loader_gives_the_third_point_and_the_type_14() {
        let (s, d) = system(Shape::Point([0.0, 0.0]), Shape::Point([4.0, 1.0]));
        let (b, ok) = s.load_into_bond(s.d_nodes[d].bonds[0], true);
        assert!(ok);
        assert_eq!(b.kind, ConstraintKind::MIDPOINT);
        assert!(b.third.is_some() && b.moving.is_some() && b.fixed.is_some());
        assert_eq!(b.dimension, Some(s.d_nodes[d].data));
    }

    #[test]
    fn the_pruned_midpoint_gets_the_status_of_its_free_end() {
        let (mut s, d) = system(Shape::Point([0.0, 0.0]), Shape::Point([4.0, 1.0]));
        let [h1, h2] = s.d_nodes[d].bonds;
        let (g1, g2) = (s.bonds[h1].g_node, s.bonds[h2].g_node);
        s.g_nodes[g1].fixed = crate::system::nodes::FixedState::FIXED;
        s.g_nodes[g1].s_status = [1; 3];
        s.g_nodes[g2].s_status = [12; 3];
        s.d_nodes[d].s_status = [15; 3];
        s.correct_pruned_status(d);
        assert_eq!(
            s.d_nodes[d].s_status, [11; 3],
            "the fixed end gives 16, and 12 becomes 11"
        );
        s.d_nodes[d].s_status = [11; 3];
        s.g_nodes[g2].s_status = [3; 3];
        s.correct_pruned_status(d);
        assert_eq!(
            s.d_nodes[d].s_status, [11; 3],
            "a status that is not 14 or 15 does not change"
        );
    }

    /// The lines 1, 2, and 3, and the PARALLEL d nodes 11 (1 and 2), 12 (2 and 3), and 13 (1 and 3).
    fn three_parallel_lines() -> (System<TestApp>, [Id<GNode>; 3], [Id<DNode>; 3]) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (a, y) in [(1, 0.0), (2, 1.0), (3, 2.0)] {
            s.app.shapes.insert(a, Shape::Line([0.0, y], [1.0, 0.0]));
        }
        for a in 11..=13 {
            s.app.dimensions.insert(a, (DType::Parallel, 0.0));
        }
        let g = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a line"));
        let d = [(11, 0, 1), (12, 1, 2), (13, 0, 2)]
            .map(|(a, i, j)| s.add_d(AppPtr::from_addr(a), g[i], g[j]).expect("a PARALLEL"));
        (s, g, d)
    }

    #[test]
    fn the_equivalence_chain_of_a_pruned_parallel_goes_through_the_third_line() {
        let (mut s, _, [d12, d23, d13]) = three_parallel_lines();
        assert!(s.d_nodes[d13].properties & 8 != 0, "a PARALLEL has the bond type 3");
        // An active PARALLEL is its own path.
        assert_eq!(s.equivalence_chain(d13), Some(vec![d13]));
        // With the two bonds of the PARALLEL passive (a pruned d node), the path goes through the line 2.
        for h in s.d_nodes[d13].bonds {
            s.bonds[h].passive = true;
        }
        assert_eq!(s.equivalence_chain(d13), Some(vec![d12, d23]));
        // A d node between two fixed nodes (+296 bit 1) is not on the path.
        s.d_nodes[d23].flags |= 2;
        assert_eq!(s.equivalence_chain(d13), None);
    }

    #[test]
    fn a_fixed_node_does_not_walk_to_a_fixed_node_and_a_distance_has_no_chain() {
        let (mut s, [g1, g2, _], [_, _, d13]) = three_parallel_lines();
        for h in s.d_nodes[d13].bonds {
            s.bonds[h].passive = true;
        }
        for g in [g1, g2] {
            s.g_nodes[g].fixed = crate::system::nodes::FixedState::FIXED;
        }
        assert_eq!(s.equivalence_chain(d13), None);
        // The type 0 gives no walk.
        s.d_nodes[d13].kind = ConstraintKind::DISTANCE;
        assert_eq!(s.equivalence_chain(d13), None);
    }

    #[test]
    fn a_pruned_parallel_with_a_chain_gets_the_least_status_of_the_chain() {
        let (mut s, _, [d12, d23, d13]) = three_parallel_lines();
        for h in s.d_nodes[d13].bonds {
            s.bonds[h].passive = true;
        }
        // The measured chain of `x2_comsol_circles` has three d nodes with the status 11. Here the chain is d12 and d23
        // with 11 and 13: the result is 11, and the conversion of 12 and 13 to 11 of the ends does not apply.
        s.d_nodes[d12].s_status = [11; 3];
        s.d_nodes[d23].s_status = [13; 3];
        s.d_nodes[d13].s_status = [14; 3];
        s.correct_pruned_status(d13);
        assert_eq!(s.d_nodes[d13].s_status, [11; 3]);
        // With 12 as the least status of the chain, the result stays 12.
        s.d_nodes[d12].s_status = [12; 3];
        s.d_nodes[d13].s_status = [14; 3];
        s.correct_pruned_status(d13);
        assert_eq!(s.d_nodes[d13].s_status, [12; 3]);
    }

    #[test]
    fn the_erase_of_a_midpoint_removes_it_from_the_third_point() {
        let (mut s, d) = system(Shape::Point([0.0, 0.0]), Shape::Point([4.0, 1.0]));
        let g3 = s.d_nodes[d].extra[0].expect("the third point");
        assert!(s.g_nodes[g3].app_d_nodes.contains(&d));
        s.erase_midpoint_links(d);
        assert!(!s.g_nodes[g3].app_d_nodes.contains(&d));
    }

    #[test]
    fn the_root_number_of_two_lines_with_the_point_on_one_side_of_them_is_one() {
        let (mut s, d) = system(Shape::Line([0.0, 0.0], [1.0, 0.0]), Shape::Line([0.0, 0.0], [0.6, 0.8]));
        s.set_root_number(d);
        assert_eq!(
            s.d_nodes[d].data.roots,
            [1, 1],
            "the point (1, 2) is on one side of the two lines"
        );
    }
}
