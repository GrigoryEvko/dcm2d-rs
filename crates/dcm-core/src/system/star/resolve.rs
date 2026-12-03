//! The resolve of the star g node of a MIDPOINT (task B.4, part d).
//!
//! The star g node has no freedoms. The resolve stage never resolves it with `DCM2_g_node::resolve`: the resolve of
//! the centre g3 calls `free_subgraph` and `move_dependent` of its star d node, and these functions put the star into
//! the resolved list. A node with a bond to the star uses the two real nodes behind the star as its supports
//! (`divide_support` and `support_resolvable`).

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::list::NodeList;
use crate::system::nodes::GNode;
use crate::system::{Partition, System};

/// The type of the third star d node of a midpoint star (`MIDSTAR_CEN`).
const MIDSTAR_CEN: i32 = 48;

impl<F: Application> System<F> {
    /// The data of a star g node.
    ///
    /// # Panics
    ///
    /// If `star` is not a star g node.
    pub(crate) fn star_data_of(&self, star: Id<GNode>) -> &super::StarData {
        self.g_nodes[star]
            .star
            .as_deref()
            .expect("a star g node has its star data (+528 thru +559)")
    }

    /// The g node of the first bond of the star d node `i` of a star (+528, +536, or +544, then +120, +8, and
    /// +24). O(1).
    pub(crate) fn star_end(&self, star: Id<GNode>, i: usize) -> Id<GNode> {
        let d = self.star_data_of(star).d_nodes[i].expect("a star g node has three star d nodes");
        self.bonds[self.d_nodes[d].bonds[0]].g_node
    }

    /// `DCM2_star_node::gact_node()` (0x9cd050): the end of the first star d node (+528). O(1).
    #[must_use]
    pub fn gact_node(&self, star: Id<GNode>) -> Id<GNode> {
        self.star_end(star, 0)
    }

    /// `DCM2_star_node::goth_node()` (0x9cd070): the end of the second star d node (+536). O(1).
    #[must_use]
    pub fn goth_node(&self, star: Id<GNode>) -> Id<GNode> {
        self.star_end(star, 1)
    }

    /// The end of the third star d node (+544): `DCM2_star_d_node::star_third_node()` (slot 281, 0x9cae90) gives it
    /// for each star d node of the star. For a midpoint it is the centre g3. O(1).
    #[must_use]
    pub fn star_third_node(&self, star: Id<GNode>) -> Id<GNode> {
        self.star_end(star, 2)
    }

    /// `DCM2_star_node::partner_to_identical(g)` (0x9cd000): the end of the star whose partner end is an identical of
    /// `g`. O(1).
    ///
    /// With e1 and e2 the ends of the first and the second star d node (+528 and +536): e2 if the identity class (+144)
    /// of e1 is more than 0 and is the class of `g`. Else e1 if the class of e2 is more than 0 and is the class of `g`.
    /// Else `None`.
    #[must_use]
    pub fn partner_to_identical(&self, star: Id<GNode>, g: Id<GNode>) -> Option<Id<GNode>> {
        let (e1, e2) = (self.gact_node(star), self.goth_node(star));
        let class = self.g_nodes[g].identity_class;
        let c1 = self.g_nodes[e1].identity_class;
        if c1 > 0 && c1 == class {
            return Some(e2);
        }
        let c2 = self.g_nodes[e2].identity_class;
        (c2 > 0 && c2 == class).then_some(e1)
    }

    /// `DCM2_star_node::partner(g)` (0x9ccee0): the other end of the two ends of the star. O(1).
    ///
    /// `g` = gact gives goth, and `g` = goth gives gact. Else, with O1 and O2 `DCM2_h_node::original_geometry_node`
    /// (0x61dd30) of the first bonds of the two end d nodes (the reference +256 or +264 of the d node, which the port
    /// gets from the initial g node of the bond): `g` = O1 gives O2, and `g` = O2 gives O1. Else `None`.
    ///
    /// # Panics
    ///
    /// For a renormalised d node on a split child (the initial g node, task B.5).
    #[must_use]
    pub fn star_partner_of(&self, star: Id<GNode>, g: Id<GNode>) -> Option<Id<GNode>> {
        let (gact, goth) = (self.gact_node(star), self.goth_node(star));
        if g == gact {
            return Some(goth);
        }
        if g == goth {
            return Some(gact);
        }
        let [d1, d2, _] = self.g_nodes[star]
            .star
            .as_ref()
            .expect("a star g node has its data")
            .d_nodes
            .map(|x| x.expect("a star g node has its star d nodes"));
        let (h1, h2) = (self.d_nodes[d1].bonds[0], self.d_nodes[d2].bonds[0]);
        let o1 = self.initial_g_node(h1);
        if g == o1 {
            return Some(self.initial_g_node(h2));
        }
        let o2 = self.initial_g_node(h2);
        (g == o2).then_some(o1)
    }

    /// `DCM2_star_node::resolvable(alt, stack, want, stack2)` (slot 165, 0x9ccd10). O(1).
    ///
    /// A star with no active bond gives 4: the alt becomes the star, and +288 (the resolvable type) becomes 4. Else the
    /// result is 0 and +288 does not change. `DCM2_star_node::mark_resolved` (slot 178, 0x9ccdb0) calls this slot and
    /// gives 4 for a result that is not 0. Thus its result is the same.
    pub fn star_resolvable(&mut self, star: Id<GNode>) -> i32 {
        if self.g_nodes[star].bond_counts.0[0] != 0 {
            return 0;
        }
        self.g_nodes[star].resolvable_type = 4;
        4
    }

    /// `divide_support(this, a, &s, &t)` (0x913b10): the supports behind a partner `a` of `this`. O(1).
    ///
    /// A partner with no star (slot 130 is null) gives `(a, None)`. For a star with a third star d node of the type
    /// `MIDSTAR_CEN`, `s` is the star partner of `this` and `t` is the centre. If `this` is not an end of the star,
    /// `s` is gact and `t` is goth. Then each of the two nodes becomes its set (`my_set(false)`), if it has one.
    #[must_use]
    pub fn divide_support(&self, this: Id<GNode>, a: Id<GNode>) -> (Id<GNode>, Option<Id<GNode>>) {
        if self.g_nodes[a].star.is_none() || self.star_kind_of_third(a) != MIDSTAR_CEN {
            return (a, None);
        }
        let (s, t) = match self.star_partner_of(a, this) {
            Some(s) => (s, self.star_third_node(a)),
            None => (self.gact_node(a), self.goth_node(a)),
        };
        (self.my_set(s).unwrap_or(s), Some(self.my_set(t).unwrap_or(t)))
    }

    /// The type of the third star d node of a star (+544, its +236).
    fn star_kind_of_third(&self, star: Id<GNode>) -> i32 {
        let d = self.star_data_of(star).d_nodes[2].expect("a star g node has three star d nodes");
        self.d_nodes[d].kind.0
    }

    /// `DCM2_g_node::support_resolvable(this, a)` (0x914070): R(a) ≠ 0 for a partner with no star. O(n) in the bonds
    /// of the supports.
    ///
    /// For a star with a third star d node of the type `MIDSTAR_CEN`, the supports are the star partner of `this`
    /// and the centre, or gact and goth if `this` is not an end. The result is R(first) ≠ 0, or else R(second) ≠ 0.
    /// R is slot 165, `resolvable(null, null, true, null)`. Each support becomes its set first, if it has one.
    pub fn star_support_resolvable(&mut self, this: Id<GNode>, a: Id<GNode>) -> bool {
        let (first, second) = self.divide_support(this, a);
        if self.resolvable_code(first) != 0 {
            return true;
        }
        second.is_some_and(|t| self.resolvable_code(t) != 0)
    }

    /// `DCM2_star_node::free_subgraph()` (0x9cd090), which `DCM2_star_d_node::free_subgraph` (slot 61, 0x9cad50) of
    /// each star d node calls. O(n) in the bonds of the star.
    ///
    /// The key node is the graph node of the partner of the bond before the head (h +24 of the head), that is the
    /// tail of the circular bond list of the star. `DCM2_g_node::graph_node` (0x5e5330) gives the set of the list of
    /// the node (slots 10 and 7 of the list), else the node. The port has no such list (refer to `my_set`), thus the
    /// graph node is the node.
    /// For each active bond of the star, from the head: slot 29 `set_status(11, 0)` of its d node. If the partner of
    /// the bond is not the key node, the partner bond becomes passive. The loop reads the active count again after
    /// each bond.
    ///
    /// Measured in the original (`b4_midpoint_points`): the resolve of the centre passifies the bond of d3 on the
    /// star first, thus that bond is the tail and the key node is the centre. Then the two end bonds become passive.
    pub fn star_free_subgraph(&mut self, star: Id<GNode>) {
        let list = self.g_nodes[star].bonds;
        let Some(head) = self.bond_lists[list].head() else {
            return;
        };
        let tail = self.bonds[head].links.prev().unwrap_or(head);
        let key = self.other_node(tail);
        let mut h = Some(head);
        let mut i = 0;
        while i < self.g_nodes[star].bond_counts.0[0] {
            let Some(cur) = h else { break };
            let d = self.bonds[cur].d_node;
            self.set_d_status(d, super::super::resolve::RESOLVED);
            if self.other_node(cur) != key {
                let pair = self.bonds[cur].pair.expect("a bond of a star d node has a pair");
                self.passify_bond(pair);
            }
            h = self.bonds[cur].links.next();
            i += 1;
        }
    }

    /// `DCM2_star_node::move_dependent(U)` (0x9cd170), which `DCM2_star_d_node::move_dependent` (slot 63, 0x9cada0)
    /// of each star d node calls. O(n) in the bonds of the star, with a `resolvable` call for each.
    ///
    /// 1. `DCM2_g_node::resolve_common(R)` (0x902ef0) of the star, with the resolved list R (+72) of the system (slot
    ///    28): the star goes to the head of R, gets the next sequence number, and the status 11.
    /// 2. For each active bond of the star, from the head: slot 177 `move_now_resolvable_to_unknown_list(U)` of the
    ///    graph node of the partner. The loop reads the active count again after each bond.
    pub fn star_move_dependent(&mut self, p: Id<Partition>, star: Id<GNode>, unknown: Id<NodeList<GNode>>) {
        self.chain_resolve_common(p, star);
        let list = self.g_nodes[star].bonds;
        let mut h = self.bond_lists[list].head();
        let mut i = 0;
        while i < self.g_nodes[star].bond_counts.0[0] {
            let Some(cur) = h else { break };
            let partner = self.graph_node(self.other_node(cur));
            self.move_now_resolvable_to_unknown_list(p, partner, unknown);
            h = self.bonds[cur].links.next();
            i += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::tests::midpoint;

    #[test]
    fn the_star_partners_and_the_divided_supports() {
        let (mut s, g, d) = midpoint();
        s.prepare_midpoint_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the midpoint has its star");
        assert_eq!(
            (s.gact_node(star), s.goth_node(star), s.star_third_node(star)),
            (g[0], g[1], g[2])
        );
        assert_eq!(s.star_partner_of(star, g[0]), Some(g[1]));
        assert_eq!(s.star_partner_of(star, g[1]), Some(g[0]));
        assert_eq!(s.star_partner_of(star, g[2]), None);
        assert_eq!(s.divide_support(g[1], star), (g[0], Some(g[2])));
        assert_eq!(s.divide_support(g[2], star), (g[0], Some(g[1])));
        assert_eq!(s.divide_support(g[1], g[0]), (g[0], None));
    }

    #[test]
    fn the_support_test_of_a_star_reads_the_two_real_supports() {
        let (mut s, g, d) = midpoint();
        s.prepare_midpoint_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the midpoint has its star");
        assert!(s.star_support_resolvable(g[2], star), "g1 and g2 give the code 4");
        for &x in &g[..2] {
            s.g_nodes[x].s_status = [2; 3];
        }
        assert!(!s.star_support_resolvable(g[2], star), "the status 2 gives the code 0");
        assert!(
            !s.star_support_resolvable(g[2], g[0]),
            "a plain partner gives its own code"
        );
    }

    #[test]
    fn move_dependent_resolves_the_star() {
        let (mut s, _, d) = midpoint();
        let p = s.partition_of_d(d);
        s.prepare_midpoint_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the midpoint has its star");
        let unknown = s.partitions[p].unknown;
        s.star_move_dependent(p, star, unknown);
        assert_eq!(s.g_nodes[star].links.list(), Some(s.partitions[p].resolved));
        assert_eq!(s.g_status(star), 11);
    }

    #[test]
    fn the_type_48_test_gives_1_for_unmovable_supports() {
        let (mut s, g, d) = midpoint();
        s.prepare_midpoint_for_resolve(d, true);
        for &x in &g {
            s.g_nodes[x].fixed = crate::system::nodes::FixedState::FIXED;
        }
        assert_eq!(s.level_type_48([Some(g[0]), Some(g[0]), None, Some(g[2])]), 1);
    }

    #[test]
    fn the_type_48_test_gives_2_for_a_movable_support_with_one_unmovable_partner_or_less() {
        let (mut s, g, d) = midpoint();
        s.prepare_midpoint_for_resolve(d, true);
        assert!(!s.unmovable(g[0]) && !s.unmovable(g[1]));
        assert_eq!(s.level_type_48([Some(g[0]), Some(g[1]), None, None]), 2);
        s.g_nodes[g[1]].fixed = crate::system::nodes::FixedState::FIXED;
        assert_eq!(
            s.level_type_48([Some(g[0]), Some(g[1]), None, None]),
            2,
            "one unmovable support is not more than 1"
        );
    }

    #[test]
    fn the_level_1_heap_counts_the_midstar_bonds() {
        let (mut s, g, d) = midpoint();
        let p = s.partition_of_d(d);
        s.prepare_midpoint_for_resolve(d, true);
        s.partitions[p].global_data.midstar_centres = 0;
        assert_eq!(
            s.level_1_midstar_counts(p, g[2]),
            (0, 0),
            "no count without a midstar centre"
        );
        s.partitions[p].global_data.midstar_centres = 1;
        assert_eq!(s.level_1_midstar_counts(p, g[2]), (1, 0));
        assert_eq!(s.level_1_midstar_counts(p, g[0]), (0, 1));
    }

    #[test]
    fn a_star_with_active_bonds_is_not_resolvable() {
        let (mut s, _, d) = midpoint();
        s.prepare_midpoint_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the midpoint has its star");
        let before = s.g_nodes[star].resolvable_type;
        assert_eq!(s.star_resolvable(star), 0);
        assert_eq!(s.g_nodes[star].resolvable_type, before, "the result 0 writes no type");
        s.g_nodes[star].bond_counts.0[0] = 0;
        assert_eq!(s.star_resolvable(star), 4);
        assert_eq!(s.g_nodes[star].resolvable_type, 4);
    }

    #[test]
    fn free_subgraph_passifies_the_two_end_bonds_after_the_resolve_of_the_centre() {
        let (mut s, g, d) = midpoint();
        s.prepare_midpoint_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the midpoint has its star");
        let ds = s.g_nodes[star].star.as_ref().expect("the star has its data").d_nodes;
        let ds = ds.map(|x| x.expect("three star d nodes"));
        // The resolve of the centre passifies the bond of d3 on the star first.
        let pair3 = s.bonds[s.d_nodes[ds[2]].bonds[0]].pair.expect("a pair");
        s.passify_bond(pair3);
        s.star_free_subgraph(star);
        let end_passive = ds.map(|x| s.bonds[s.d_nodes[x].bonds[0]].passive);
        assert_eq!(
            end_passive,
            [true, true, false],
            "the tail bond of the star is the bond of d3: g3 is the key node, and the two end bonds become passive"
        );
        assert!(ds[..2].iter().all(|&x| s.d_status(x) == 11));
        assert_eq!(
            s.other_node(s.bond_lists[s.g_nodes[star].bonds].head().expect("a head")),
            g[1]
        );
    }
}
