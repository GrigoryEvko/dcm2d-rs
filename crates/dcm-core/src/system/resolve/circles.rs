//! The circle paths of the node resolve (task G.7): the concentric point of `move_supports` (notes section 115.8).

use dcm_frustum::app::Application;

use super::{AMBIGUOUS_ROOT, RESOLVED, is_circle};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::system::edit::status_slot;
use crate::system::nodes::GNode;
use crate::system::{Partition, System};

/// The constraint type `TANGENT` (7) of the first bond of the circle in `move_supports`.
const TANGENT: i32 = 7;
/// The constraint type `CONCENTRIC` (2).
const CONCENTRIC: i32 = 2;
/// The bit of +296 of a d node for a bond between two identical classes (`set_identity`).
const D_IDENTITY: u32 = 1;
/// The internal status 1 of a point that `unresolved_concentric_point` gives.
const STATUS_1: i32 = 1;
/// The constraint type `COINCIDENT` (6).
const COINCIDENT: i32 = 6;
/// The key of option 10050 (`FALLOW_ZERO_RADIUS`).
const ALLOW_ZERO_RADIUS: i32 = 10_050;

impl<F: Application> System<F> {
    /// `DCM2_idimension_system::update_ambiguous_roots()` (0x63c930), also inline in path B of
    /// `re_evaluate_compute` (0x64fb4f thru 0x64fb80). O(n) in the nodes of `resolved_list`.
    ///
    /// If the global data +12 (the count of the circles) or +208 is not 0, [`Self::update_ambiguous_roots`] runs on
    /// each node of `resolved_list`, from the head. The global data +208 has no known writer:
    /// `DCM2_global_data::zero` (0x5a6160) clears it, and `count_geometry` (0x5a6230) does not count into it. Thus
    /// the port reads only the circle count.
    pub fn update_ambiguous_roots_of_partition(&mut self, p: Id<Partition>) {
        if self.partitions[p].global_data.circles == 0 {
            return;
        }
        let resolved = self.partitions[p].resolved;
        for g in nodes_of(&self.g_nodes, &self.g_lists, resolved) {
            self.update_ambiguous_roots(g);
        }
    }

    /// `DCM2_g_node::update_ambiguous_roots()` (0x5f62b0). O(n) in the bonds of the node, with the root function.
    ///
    /// 1. If the roots (+128) exist and their byte +48 is 0, `calculate_roots` with the allowed roots 0. The byte
    ///    +48 is 0 only after the path of the combinations of inequalities, which the slice does not have. Thus the
    ///    port does not keep the byte.
    /// 2. Else a circle (the types 2 and 12) with 3 active bonds (+168, its +16), `n_active_cf` 0, and a current
    ///    root more than 0 with the bit 0x200: `calculate_roots` with the allowed roots 2.
    ///
    /// `n_active_cf` (0x60e660) reads the count +16 of the list at +344, which is null for each node of the slice.
    /// The apply-transforms state does not change: the call gives `false` for the flag of `DCM2_apply_transforms`.
    /// The result of the original is not used by its two callers.
    pub fn update_ambiguous_roots(&mut self, g: Id<GNode>) {
        let node = &self.g_nodes[g];
        let root = node.root_number;
        if is_circle(self.geometry(g).kind) && node.bond_counts.0[0] == 3 && root > 0 && root & AMBIGUOUS_ROOT != 0 {
            self.calculate_roots(g, 2);
        }
    }

    /// The circle rule of `determine_resolve_level` for the code 2 (0x908a00, the decompiled lines 47 thru 63 and
    /// 188 thru 222, notes section 104.1). O(n) in the bonds.
    ///
    /// 1. With option 10050 off: 0 if `implied_zero_radius` (0x9171f0) is true. That function gives false for a
    ///    circle with no concentric point.
    /// 2. With an active count of 0 or less: 1.
    /// 3. With the manager globals byte +19 clear: the first active bond with the type `COINCIDENT`, or 1 if none.
    /// 4. 3 if `resolvable` (slot 165) of the node at the other end of that bond gives a code that is not 0, else 1.
    ///
    /// # Panics
    ///
    /// For a concentric point (`concentric_point`, then `all_coincident_to`) and for the byte +19 set (the
    /// `to_circle_centre` loop): open items of task G.7.
    pub(super) fn circle_resolve_level(&mut self, g: Id<GNode>) -> i32 {
        if !self.globals.options.flag(ALLOW_ZERO_RADIUS) {
            let concentric_point = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
                .into_iter()
                .any(|h| {
                    self.d_nodes[self.bonds[h].d_node].kind.0 == CONCENTRIC
                        && self.geometry(self.other_node(h)).kind == GeometryKind::POINT
                });
            assert!(
                !concentric_point,
                "implied_zero_radius (0x9171f0) of a circle with a concentric point comes with task G.7"
            );
        }
        let bonds = self.active_bonds(g);
        if bonds.is_empty() {
            return 1;
        }
        assert!(
            !self.globals.use_best_code,
            "the to_circle_centre loop of the circle rule (0x908a00) comes with task G.7"
        );
        let Some(&h) = bonds
            .iter()
            .find(|&&h| self.d_nodes[self.bonds[h].d_node].kind.0 == COINCIDENT)
        else {
            return 1;
        };
        let partner = self.other_node(h);
        if self.resolvable_code(partner) != 0 { 3 } else { 1 }
    }

    /// `DCM2_g_node::resolve_internal()` (slot 173, 0x8fed20): `DCM2_r_node::resolve` (slot 157, 0x942ae0) of the r
    /// node of each of the first (active count, read again after each node) radius bonds of +176, from the head.
    /// That function writes the status 11 into the slot of the apply-transforms state (`DCM2_s_node::set_status`).
    /// The r node of the slice has no variable (+128), thus no `DCM2_ap_node::passify`. O(n) in the radius bonds.
    pub(crate) fn resolve_internal(&mut self, g: Id<GNode>) {
        let Some(list) = self.g_nodes[g].radius_bonds else {
            return;
        };
        let k = status_slot(self.globals.apply_state.0);
        let mut h = self.radius_bond_lists[list].head();
        let mut i = 0;
        while i < self.g_nodes[g].radius_bond_counts.0[0] {
            let Some(cur) = h else { break };
            let r = self.radius_bonds[cur].r_node;
            self.r_nodes[r].s_status[k] = RESOLVED;
            h = self.radius_bonds[cur].links.next();
            i += 1;
        }
    }

    /// The entry tests of the centre test of `resolve_level` for a circle (0x91618b thru 0x91649d, notes section
    /// 114.3). O(1).
    ///
    /// The code tests the bond of e1, then the bond of e2, as hc: `would_be_to_circle_centre(hc, g)`, and a
    /// `dim_end` of the other bond with an object at +24 (a help point). If no order passes, the code goes on at
    /// 0x914e33 with the effective types. The result is `true` if one order passes.
    pub(super) fn centre_test_reached(&self, g: Id<GNode>, e1: super::End, e2: super::End) -> bool {
        let bond_of = |e: super::End| {
            let [h1, h2] = self.d_nodes[e.d].bonds;
            if self.bonds[h1].g_node == g { h1 } else { h2 }
        };
        let help_point = |e: super::End| {
            let h = bond_of(e);
            let i = usize::from(self.d_nodes[e.d].bonds[0] != h);
            self.d_nodes[e.d].data.help_points[i]
        };
        (self.would_be_to_circle_centre(bond_of(e1), g) && help_point(e2))
            || (self.would_be_to_circle_centre(bond_of(e2), g) && help_point(e1))
    }

    /// The body of the loop over the bonds B of `resolve_level` for one d node b with no variable (0x9167f7 thru
    /// 0x916875 and 0x916d68 thru 0x916d90, notes section 114.3). O(b) in the bonds of the two ends of b.
    ///
    /// `an_internal_equal_dimension` is false in the slice. With the manager globals byte +19 ("use best code")
    /// clear, only a point with two `COINCIDENT` bonds and a `TANGENT` b goes on (0x916d68 thru 0x916dfa). Let b1
    /// and b2 be the g nodes of the two bonds of b, and p1 and p2 the partners of the two bonds of the point. If no
    /// call `constrained_directly_to(x, DISTANCE, y, false)` with x in (b1, b2) and y in (p1, p2) finds a d node, in
    /// this order, the result is `true`. The caller then does `set_s_index(4)` and gives the level 1 (`LABEL_533`).
    /// The other cases give `false`.
    ///
    /// Measured in `c8_fillet`: the end point 4 on the line 1 and on the circle 3, with the TANGENT of the line 1
    /// and the circle 3, gives `true`.
    ///
    /// # Panics
    ///
    /// With the byte +19 set and the g2 globals byte +8 (correct s indices) clear, a `TANGENT` b goes to
    /// `level_0_tangent_supports` (0x913c00): an open item of task G.7.
    pub(super) fn tangent_tests(
        &self,
        g: Id<GNode>,
        b: Id<crate::system::nodes::DNode>,
        e1: super::End,
        e2: super::End,
    ) -> bool {
        if self.d_nodes[b].kind.0 != TANGENT {
            return false;
        }
        if !self.globals.use_best_code {
            let coincident = |e: super::End| self.d_nodes[e.d].kind.0 == COINCIDENT;
            if self.geometry(g).kind != GeometryKind::POINT || !coincident(e1) || !coincident(e2) {
                return false;
            }
            let [h1, h2] = self.d_nodes[b].bonds;
            let (b1, b2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            let distance = ConstraintKind::DISTANCE;
            return [(b1, e1.other), (b1, e2.other), (b2, e1.other), (b2, e2.other)]
                .into_iter()
                .all(|(x, y)| self.constrained_directly_to(x, distance, y, false).is_none());
        }
        if !self.globals.correct_s_indices_required {
            panic!("level_0_tangent_supports of the tangent tests of resolve_level (0x916860) comes with task G.7");
        }
        false
    }

    /// `DCM2_g_node::constrained_directly_to(kind, other, active)` (0x5e75f0) on `g`: the d node of the first bond
    /// of the bond list of `g` (+168, from the head) with the partner `other` and the type `kind` (d +236). With
    /// `active`, the walk skips each passive bond (h +52 = 1). O(b) in the bonds of `g`.
    ///
    /// A bond with no pair has no partner, thus it does not agree. The original reads the partner of each bond
    /// (h +64), and each bond of the bond list of a g node has one.
    pub(crate) fn constrained_directly_to(
        &self,
        g: Id<GNode>,
        kind: ConstraintKind,
        other: Id<GNode>,
        active: bool,
    ) -> Option<Id<crate::system::nodes::DNode>> {
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .filter(|&h| !active || !self.bonds[h].passive)
            .filter(|&h| self.bonds[h].pair.is_some_and(|pair| self.bonds[pair].g_node == other))
            .map(|h| self.bonds[h].d_node)
            .find(|&d| self.d_nodes[d].kind == kind)
    }

    /// The circle branch of `DCM2_g_node_data::move_supports` (0x90e85e thru 0x90e8d0, notes section 115.8). The
    /// caller moved the partner `c` to U. O(n) in the nodes that `unresolved_concentric_point` walks.
    ///
    /// If `c` is a circle (the types 2 and 12) with two active bonds, and the first bond is `TANGENT` and the second
    /// bond is `CONCENTRIC`, then `unresolved_concentric_point` finds a point. That point also goes to U, if it is
    /// resolvable now.
    pub(super) fn move_concentric_point(&mut self, p: Id<Partition>, c: Id<GNode>, unknown: Id<NodeList<GNode>>) {
        if !is_circle(self.geometry(c).kind) || self.g_nodes[c].bond_counts.0[0] != 2 {
            return;
        }
        let bonds = self.active_bonds(c);
        let kind = |i: usize| self.d_nodes[self.bonds[bonds[i]].d_node].kind.0;
        if kind(0) != TANGENT || kind(1) != CONCENTRIC {
            return;
        }
        // `DCM2_auto_reset_flag` (0x90e8a0): the flag clears on each node at the end of the call.
        let mut flagged = Vec::new();
        if let Some(q) = self.unresolved_concentric_point(c, &mut flagged) {
            self.move_now_resolvable_to_unknown_list(p, q, unknown);
        }
    }

    /// `unresolved_concentric_point(g, F)` (0x90e530). The result is a point that is not resolved, in a chain of
    /// `CONCENTRIC` bonds (or bonds with the bit 1 of d +296) from `g`. O(n) in the nodes of the chain.
    ///
    /// A point (the type 0) with the internal status 1 is the result. Else the node gets the flag F, and each active
    /// bond of the node to an active pair bond of a point or a circle without F gives a recursive call. The first
    /// result that is not resolved is the result. The slice has no sets, thus `my_set` gives null.
    fn unresolved_concentric_point(&self, g: Id<GNode>, flagged: &mut Vec<Id<GNode>>) -> Option<Id<GNode>> {
        if self.geometry(g).kind == GeometryKind::POINT && self.g_status(g) == STATUS_1 {
            return Some(g);
        }
        flagged.push(g);
        let list = self.g_nodes[g].bonds;
        let mut h = self.bond_lists[list].head();
        let mut i = 0;
        let mut n = self.g_nodes[g].bond_counts.0[0];
        while i < n {
            let Some(cur) = h else { break };
            h = self.bonds[cur].links.next();
            i += 1;
            let Some(pair) = self.bonds[cur].pair else { continue };
            if self.bonds[pair].passive {
                continue;
            }
            let other = self.bonds[pair].g_node;
            let kind = self.geometry(other).kind;
            if flagged.contains(&other) || !(is_circle(kind) || kind == GeometryKind::POINT) {
                continue;
            }
            let d = &self.d_nodes[self.bonds[cur].d_node];
            if d.kind.0 != CONCENTRIC && d.flags & D_IDENTITY == 0 {
                continue;
            }
            let found = self.unresolved_concentric_point(other, flagged);
            if let Some(q) = found
                && self.g_status(q) != RESOLVED
            {
                return Some(q);
            }
            n = self.g_nodes[g].bond_counts.0[0];
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::kinds::ConstraintKind;
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};

    /// A circle with `n` DISTANCE bonds to `n` points. Each bond is active, and each d node has one row.
    fn circle_with_bonds(n: usize) -> (System<TestApp>, Id<GNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        let c = s.add_g(AppPtr::from_addr(1)).expect("add_g gives a node");
        for i in 0..n {
            let x = 3.0 + f64::from(u8::try_from(i).expect("a small count"));
            s.app.shapes.insert(10 + i, Shape::Point([x, 0.0]));
            let q = s.add_g(AppPtr::from_addr(10 + i)).expect("add_g gives a node");
            s.app.dimensions.insert(100 + i, (DType::Distance, 1.0));
            let d = s.add_d(AppPtr::from_addr(100 + i), c, q).expect("add_d gives a node");
            s.d_nodes[d].rows = 1;
        }
        let count = i32::try_from(n).expect("a small count");
        s.g_nodes[c].bond_counts.0[0] = count;
        (s, c)
    }

    #[test]
    fn calculate_roots_with_no_support_writes_the_root_0() {
        let (mut s, c) = circle_with_bonds(0);
        s.g_nodes[c].root_number = 0x201;
        assert!(s.calculate_roots(c, 2));
        assert_eq!(s.g_nodes[c].root_number, 0);
        s.g_nodes[c].root_number = 0x201;
        assert!(s.calculate_roots(c, 0));
        assert_eq!(s.g_nodes[c].root_number, 0);
    }

    #[test]
    fn a_negative_root_does_not_go_to_the_node() {
        // The code 31 with 3 supports gives the root −1 (0x907f40).
        let (mut s, c) = circle_with_bonds(3);
        s.g_nodes[c].resolvable_type = 31;
        s.g_nodes[c].root_number = 5;
        assert!(!s.calculate_roots(c, 0));
        assert_eq!(s.g_nodes[c].root_number, 5);
        // The allowed roots 2: −1 has the bit 0x200, thus the result is true and the root stays.
        assert!(s.calculate_roots(c, 2));
        assert_eq!(s.g_nodes[c].root_number, 5);
    }

    #[test]
    fn update_ambiguous_roots_skips_a_root_without_the_bit_0x200() {
        let (mut s, c) = circle_with_bonds(3);
        s.g_nodes[c].root_number = 0x1FF;
        s.update_ambiguous_roots(c);
        assert_eq!(s.g_nodes[c].root_number, 0x1FF);
    }

    #[test]
    fn update_ambiguous_roots_skips_a_circle_with_two_bonds() {
        let (mut s, c) = circle_with_bonds(2);
        s.g_nodes[c].root_number = 0x201;
        s.update_ambiguous_roots(c);
        assert_eq!(s.g_nodes[c].root_number, 0x201);
    }

    #[test]
    fn update_ambiguous_roots_calculates_the_roots_of_three_bonds() {
        // The code 31 makes the root −1, thus no root function runs. −1 has the bit 0x200, thus the root stays.
        let (mut s, c) = circle_with_bonds(3);
        s.g_nodes[c].resolvable_type = 31;
        s.g_nodes[c].root_number = 0x201;
        s.update_ambiguous_roots(c);
        assert_eq!(s.g_nodes[c].root_number, 0x201);
    }

    #[test]
    #[should_panic(expected = "the root of a node with 3 support bonds")]
    fn update_ambiguous_roots_needs_the_root_of_three_bonds() {
        let (mut s, c) = circle_with_bonds(3);
        s.g_nodes[c].root_number = 0x201;
        s.update_ambiguous_roots(c);
    }

    #[test]
    fn the_tangent_test_of_a_fillet_end_point_needs_no_distance_between_the_ends() {
        // The end point 4 of `c8_fillet`: COINCIDENT with the line 1 and with the circle 3, and the TANGENT of the
        // line and the circle.
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(3, Shape::Circle([3.4, 0.6], 0.45));
        s.app.shapes.insert(4, Shape::Point([3.5, 0.05]));
        let [l, c, p] = [1, 3, 4].map(|a| s.add_g(AppPtr::from_addr(a)).expect("add_g gives a node"));
        s.app.dimensions.insert(10, (DType::Tangent, 0.0));
        s.app.dimensions.insert(12, (DType::Coincident, 0.0));
        s.app.dimensions.insert(13, (DType::Coincident, 0.0));
        let t = s.add_d(AppPtr::from_addr(10), l, c).expect("add_d gives a node");
        let d1 = s.add_d(AppPtr::from_addr(12), p, l).expect("add_d gives a node");
        let d2 = s.add_d(AppPtr::from_addr(13), p, c).expect("add_d gives a node");
        let e1 = super::super::End { d: d1, other: l };
        let e2 = super::super::End { d: d2, other: c };
        assert!(s.tangent_tests(p, t, e1, e2));
        assert!(!s.tangent_tests(p, d1, e1, e2), "the d node b is not a TANGENT");
        assert!(!s.tangent_tests(c, t, e1, e2), "the node is not a point");
        assert_eq!(
            s.constrained_directly_to(p, ConstraintKind::COINCIDENT, c, false),
            Some(d2)
        );
        assert_eq!(s.constrained_directly_to(l, ConstraintKind::DISTANCE, c, false), None);
        s.app.dimensions.insert(14, (DType::Distance, 1.0));
        let d = s.add_d(AppPtr::from_addr(14), c, l).expect("add_d gives a node");
        assert_eq!(
            s.constrained_directly_to(l, ConstraintKind::DISTANCE, c, false),
            Some(d)
        );
        assert!(!s.tangent_tests(p, t, e1, e2));
        let h = s.d_nodes[d].bonds[1];
        s.passify_bond(h);
        assert_eq!(s.constrained_directly_to(l, ConstraintKind::DISTANCE, c, true), None);
    }

    #[test]
    fn the_partition_update_needs_a_circle_count() {
        let (mut s, c) = circle_with_bonds(3);
        s.g_nodes[c].root_number = 0x201;
        let p = s.main;
        let list = s.partitions[p].resolved;
        crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, c, Some(list), None);
        s.partitions[p].global_data.circles = 0;
        s.update_ambiguous_roots_of_partition(p);
        assert_eq!(s.g_nodes[c].root_number, 0x201);
    }
}
