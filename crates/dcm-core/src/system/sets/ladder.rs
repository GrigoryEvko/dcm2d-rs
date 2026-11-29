//! The ladder resolved set: `DCM2_g_node::ladder_resolved_set_resolvable` (0x91fc90) and the end of a chain of
//! symmetric pairs (`DCM2_end_of_chain::find_end_and_update_n_external_bonds`, 0x918240), task B.4.
//!
//! A ladder bond (`ladder_bond`, 0x917390) is a bond of a symmetry star d node (the type 40). A ladder is a chain of
//! nodes that ladder bonds connect through their star partners. The walks of this module follow the "along" bonds of
//! a bond type: a d node whose property bits (+284) have the bit of the bond type. The bond type 1 follows the
//! CONCENTRIC bonds of points and circles, and the bond type 0 follows the DISTANCE bonds of two lines.
//!
//! Each `DCM2_flag` of the original is a local set of the port: the flags reset when the walk stops.
//!
//! The stacks of the original (`d3_stl::stack`) give the item 0 at the top. The port keeps each stack as a vector in
//! the order of the pushes, thus the original reads the vector from its end.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};

/// The limit of the external bonds of an end of chain (+3208 of `DCM2_end_of_chain`): `star_set_resolvable`
/// (0x921840) writes 2.
const END_OF_CHAIN_LIMIT: i32 = 2;
/// The d node types t of an external bond that stop the count of the supports of `ladder_resolved_set_resolvable`:
/// bit t − 15 (0x92029e). The types are 15, 24, 41, 42, 47, 48, 55, 66, 71, 73, 75, 76, and 77.
const LADDER_SUPPORT_STOP_TYPES: u64 = 0x7508_0103_0C00_0201;

/// The state of a `DCM2_patterned` search (0x7c0470) with no node stack and no star stack.
struct PatternedSearch {
    /// The pattern node (+0)
    pattern: Id<GNode>,
    /// The identity class (+144) of the target node (+8)
    target: i32,
    /// The nodes with the flag of the search (+16)
    flagged: HashSet<Id<GNode>>,
    /// The found multiplier (+1116)
    multiplier: i32,
}

/// Panic for a path of the original that no scenario reaches.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

impl<F: Application> System<F> {
    /// `ladder_bond(d)` (0x917390). O(1).
    ///
    /// - The type 40 (`SYMMETRY`) gives `true`.
    /// - The type 42 (a star d node of a pattern star) gives `false` if the g node of its first bond is a pattern node
    ///   (the types 16 and 17: `sub 16`, `cmp 1`, and `jbe` at 0x9173c8). Else the result is `true` if the pattern node
    ///   of `d` is not a circular pattern (17). The pattern node is slot 290 (`DCM2_pattern_d_node::pattern_node`,
    ///   0x7bd890): the end of the third star d node (+544) of the star of `d` (slot 279), then its slot 135.
    /// - The type 64 gives `a_localised_solving_mode` of the system of `d`.
    /// - The other types give `false`.
    ///
    /// Measured with `gdb` in `x2_comsol_pattern`: the 1772 calls of the type 42 each have a point or a line at the
    /// first end and a linear pattern node, thus each call gives `true`.
    ///
    /// # Panics
    ///
    /// For the type 42 with a pattern node at the first end or with a circular pattern node, and for the type 64: no
    /// scenario reaches these paths (task B.4).
    #[must_use]
    pub fn ladder_bond(&self, d: Id<DNode>) -> bool {
        match self.d_nodes[d].kind.0 {
            40 => true,
            42 => {
                let first = self.bonds[self.d_nodes[d].bonds[0]].g_node;
                if matches!(self.geometry(first).kind.0, 16 | 17) {
                    not_ported("ladder_bond of the type 42 on a pattern node", 0x91_73ce, "B.4");
                }
                if self.geometry(self.pattern_of_pattern_d(d)).kind == GeometryKind::CIRCULAR_PATTERN {
                    not_ported("ladder_bond of the type 42 with a circular pattern", 0x91_73e4, "B.4");
                }
                true
            }
            64 => not_ported("ladder_bond of the type 64", 0x91_7390, "B.4"),
            _ => false,
        }
    }

    /// `DCM2_pattern_d_node::pattern_node()` (slot 290, 0x7bd890) of a star d node of a pattern star: the end of the
    /// third star d node (+544) of the star (slot 279). Slot 135 of that end gives the end itself, because it is a
    /// pattern node (the type 16 or 17). O(1).
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a pattern star, or if the end is not a pattern node: the original reads a null
    /// pointer there.
    pub(super) fn pattern_of_pattern_d(&self, d: Id<DNode>) -> Id<GNode> {
        let star = self
            .pattern_star_of_d(d)
            .expect("slot 290 (0x7bd890) of a d node of the type 42 needs a pattern star");
        let pattern = self.star_third_node(star);
        assert!(
            matches!(self.geometry(pattern).kind.0, 16 | 17),
            "slot 135 of the third end of a pattern star (0x7bd8cb) gives null for a node that is not a pattern node"
        );
        pattern
    }

    /// The PARALLEL test of `get_ladder_resolved_set_bonds` (0x91e9c0, decompiled lines 243 thru 293): `true` if a
    /// ladder bond of `local` implies the PARALLEL d node `d`, thus `d` is not an external bond. O(l) in the ladder
    /// bonds of `local`.
    ///
    /// G1 and G2 are the ends of `d`, and c is the identity class (+144). For each ladder bond h of `local`, from the
    /// top:
    ///
    /// 1. The d node of h must be a pattern d node (slot 220, `pattern_d_node`, 0x7bee80), and the pattern node of its
    ///    star (`DCM2_h_node::pattern_star`, then the end of the third star d node) must be a linear pattern (16).
    ///    Else the test continues with the next bond. A symmetry star d node (40) gives null in slot 220 (0x2876e0).
    /// 2. E is the g node of h, and P is its star partner (`DCM2_h_node::star_partner`). c(G1) ≤ 0 skips h.
    /// 3. If c(G1) = c(E): c(G2) ≤ 0 skips h, c(G2) = c(P) gives `true`, and c(E) ≠ c(P) skips h.
    /// 4. Else c(G1) ≠ c(P) skips h, and c(G2) ≤ 0 skips h.
    /// 5. Then c(G2) = c(E) gives `true`.
    ///
    /// Measured with `gdb` in `x2_comsol_pattern`: the original gets to the test 414 times, and each of the two
    /// returns `true` occurs 144 times (0x91f1d5 for step 3 and 0x91f203 for step 5), for the first time in the calls
    /// 87 thru 90 of `ladder_resolved_set_resolvable`. In these calls the external bonds of the port agree with the
    /// original.
    ///
    /// # Panics
    ///
    /// For a bond of the type 64 in `local`: the original skips the test of step 1 for it, and [`Self::ladder_bond`]
    /// of the type 64 comes with task B.4.
    fn parallel_implied_by_ladder(&self, d: Id<DNode>, local: &[Id<Bond>]) -> bool {
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let [g1, g2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        local.iter().rev().any(|&h| {
            let ladder = self.bonds[h].d_node;
            if self.d_nodes[ladder].kind.0 == 64 {
                not_ported(
                    "the PARALLEL test of get_ladder_resolved_set_bonds with a bond of the type 64",
                    0x91_ee84,
                    "B.4",
                );
            }
            let linear = self.pattern_star_of_d(ladder).is_some()
                && self.geometry(self.pattern_of_pattern_d(ladder)).kind == GeometryKind::LINEAR_PATTERN;
            if !linear {
                return false;
            }
            let e = self.bonds[h].g_node;
            let p = self
                .star_partner_of(self.ladder_star(h), e)
                .expect("a ladder bond has a star partner (0x91eed3)");
            let (c1, ce, cp) = (class(g1), class(e), class(p));
            if c1 <= 0 {
                return false;
            }
            let c2 = class(g2);
            if c1 == ce {
                if c2 <= 0 {
                    return false;
                }
                if c2 == cp {
                    return true;
                }
                if ce != cp {
                    return false;
                }
            } else if c1 != cp || c2 <= 0 {
                return false;
            }
            c2 == ce
        })
    }

    /// `true` if the d node is an along bond of the bond type: bit `along` of the property bits (+284). O(1).
    fn along_bond(&self, d: Id<DNode>, along: u32) -> bool {
        (self.d_nodes[d].properties >> along) & 1 != 0
    }

    /// `DCM2_g_node::store_active_along(along, stack)` (0x5eb570, `store_active_along1` 0x5e1420) and, with
    /// `ladder_only`, `store_active_along(along, ladder_bond, stack)` (0x5eb860, `store_active_along3` 0x5e1990). The
    /// result is the stack in the order of the pushes. O(n + b) in the nodes of the walk and their active bonds.
    ///
    /// The walk flags `g`. Each active bond of `g` to a node that is not flagged, whose d node is not an along bond
    /// (and, with `ladder_only`, is a ladder bond), goes on the stack. Then the walk continues on the other node of
    /// each along bond, in the order of the active bonds.
    #[must_use]
    pub fn store_active_along(&self, g: Id<GNode>, along: u32, ladder_only: bool) -> Vec<Id<Bond>> {
        let mut flagged = HashSet::new();
        let mut stack = Vec::new();
        self.store_active_along_walk(g, along, ladder_only, &mut flagged, &mut stack);
        stack
    }

    /// One node of [`Self::store_active_along`].
    fn store_active_along_walk(
        &self,
        g: Id<GNode>,
        along: u32,
        ladder_only: bool,
        flagged: &mut HashSet<Id<GNode>>,
        stack: &mut Vec<Id<Bond>>,
    ) {
        if !flagged.insert(g) {
            return;
        }
        let bonds = self.active_bonds(g);
        for &h in &bonds {
            let d = self.bonds[h].d_node;
            if flagged.contains(&self.other_node(h)) || (ladder_only && !self.ladder_bond(d)) {
                continue;
            }
            if !self.along_bond(d, along) {
                stack.push(h);
            }
        }
        for &h in &bonds {
            if self.along_bond(self.bonds[h].d_node, along) {
                self.store_active_along_walk(self.other_node(h), along, ladder_only, flagged, stack);
            }
        }
    }

    /// `DCM2_g_node::fixed_set(along, false)` (0x5fffe0): the node itself if it is fixed (+140 is 0), else the first
    /// fixed node through the active along bonds (`fixed_in_set`, 0x5ff2b0). O(n + b) in the nodes of the walk.
    ///
    /// The original also has a form with `true` that follows the identity bonds (bit 0 of d +296). No caller of the
    /// port uses it.
    #[must_use]
    pub fn fixed_set_along(&self, g: Id<GNode>, along: u32) -> Option<Id<GNode>> {
        if self.g_nodes[g].fixed == crate::system::nodes::FixedState::FIXED {
            return Some(g);
        }
        let mut flagged = HashSet::from([g]);
        self.active_bonds(g).into_iter().find_map(|h| {
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            self.along_bond(self.bonds[h].d_node, along)
                .then(|| self.fixed_in_set(self.bonds[pair].g_node, along, &mut flagged, pair))
                .flatten()
        })
    }

    /// `fixed_in_set(g, along, flag, false, from)` (0x5ff2b0): `g` if it is fixed, else the first fixed node through
    /// the active along bonds of `g` other than `from`. A flagged node gives `None`. O(n + b) in the nodes of the walk.
    fn fixed_in_set(
        &self,
        g: Id<GNode>,
        along: u32,
        flagged: &mut HashSet<Id<GNode>>,
        from: Id<Bond>,
    ) -> Option<Id<GNode>> {
        if flagged.contains(&g) {
            return None;
        }
        if self.g_nodes[g].fixed == crate::system::nodes::FixedState::FIXED {
            return Some(g);
        }
        flagged.insert(g);
        for h in self.active_bonds(g) {
            if h == from || !self.along_bond(self.bonds[h].d_node, along) {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            if let Some(fixed) = self.fixed_in_set(self.bonds[pair].g_node, along, flagged, pair) {
                return Some(fixed);
            }
        }
        None
    }

    /// The star of a ladder bond: d node slot 279 (`star_node`). O(1).
    fn ladder_star(&self, h: Id<Bond>) -> Id<GNode> {
        self.star_of_d(self.bonds[h].d_node)
            .expect("a ladder bond has its star (slot 279)")
    }

    /// The star of a ladder bond and the star partner of the bond (`DCM2_h_node::star_partner`). O(1).
    fn ladder_star_and_partner(&self, h: Id<Bond>) -> (Id<GNode>, Id<GNode>) {
        let star = self.ladder_star(h);
        let partner = self
            .star_partner_of(star, self.bonds[h].g_node)
            .expect("a ladder bond has a star partner");
        (star, partner)
    }

    /// `DCM2_g_node::get_ladder_resolved_set_nodes(stack, flag, max, along)` (0x91e360) with a new flag. The result is
    /// the nodes of the ladder in the order of the pushes, or `None`. O(n · (n + b)) in the nodes of the ladder.
    ///
    /// A walk from `g` with a stack of nodes. For each node from the stack:
    ///
    /// 1. A node with the flag, with a fixed set ([`Self::fixed_set_along`]), or with a set (`my_set`) gives `None`.
    /// 2. The node goes on the result and gets the flag.
    /// 3. The ladder bonds of [`Self::store_active_along`], from the top: a bond whose star has no star flag gives its
    ///    star the star flag. The count of such bonds must stay less than `max`, else the result is `None`. The star
    ///    partner of each such bond goes on the stack of the walk, in the opposite sequence.
    #[must_use]
    pub fn get_ladder_resolved_set_nodes(&self, g: Id<GNode>, max: i32, along: u32) -> Option<Vec<Id<GNode>>> {
        let mut flagged = HashSet::new();
        let mut stars = HashSet::new();
        let mut nodes = Vec::new();
        let mut work = vec![g];
        while let Some(n) = work.pop() {
            if flagged.contains(&n) || self.fixed_set_along(n, along).is_some() || self.my_set(n).is_some() {
                return None;
            }
            nodes.push(n);
            flagged.insert(n);
            let mut partners = Vec::new();
            let mut count = 0;
            for &h in self.store_active_along(n, along, true).iter().rev() {
                let (star, partner) = self.ladder_star_and_partner(h);
                if !stars.insert(star) {
                    continue;
                }
                count += 1;
                if count >= max {
                    return None;
                }
                partners.push(partner);
            }
            while let Some(partner) = partners.pop() {
                work.push(partner);
            }
        }
        Some(nodes)
    }

    /// `set_flag_on_res_set(g, flag, kind, skip)` (0x91db30): flag `g` and the nodes that the set bonds of the kind
    /// connect to it. The result is `false` for a node that already has the flag, an unmovable node (slot 94), or a
    /// node in a set. O(n + b) in the nodes of the set.
    ///
    /// For each active bond of `g` whose d node is not `skip` and is a set bond of the kind
    /// (`resolvable_set_bond(kind, false)`), the function continues on the other node with the d node as `skip`. A
    /// result `false` there stops the function with `false`.
    pub fn set_flag_on_res_set(
        &self,
        g: Id<GNode>,
        flagged: &mut HashSet<Id<GNode>>,
        kind: i32,
        skip: Option<Id<DNode>>,
    ) -> bool {
        // `n_active_cf` is 0 in the port.
        if flagged.contains(&g) || self.unmovable(g) || self.my_set(g).is_some() {
            return false;
        }
        flagged.insert(g);
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(d) == skip || !self.resolvable_set_bond(d, kind, false) {
                continue;
            }
            if !self.set_flag_on_res_set(self.other_node(h), flagged, kind, Some(d)) {
                return false;
            }
        }
        true
    }

    /// `DCM2_g_node::get_ladder_resolved_set_bonds(externals, ladders, along, kind)` (0x91e9c0). The result is the
    /// two stacks in the order of the pushes: the external bonds and the ladder bonds. O(n · (n + b)) in the nodes of
    /// the ladder.
    ///
    /// A walk from `g` with a stack of nodes. For each node from the stack, the bonds B of
    /// [`Self::store_active_along`] with no query, from the top:
    ///
    /// 1. A ladder bond goes on a local stack. If its star has no star flag, it also goes on the ladder bonds.
    /// 2. A bond of a type other than 12 (`EQUAL_RADIUS`) that is not internal to a set of the kind
    ///    (`internal_to_resolvable_set`) and is not a ladder bond goes on the external bonds. A PARALLEL (4) bond that
    ///    a ladder bond of the local stack implies (`parallel_implied_by_ladder`, decompiled lines 243 thru 293) does
    ///    not.
    /// 3. A ladder bond whose star has no star flag gives its star the star flag. Its star partner goes on the stack of
    ///    the walk, in the opposite sequence.
    #[must_use]
    pub fn get_ladder_resolved_set_bonds(&self, g: Id<GNode>, along: u32, kind: i32) -> (Vec<Id<Bond>>, Vec<Id<Bond>>) {
        let mut stars = HashSet::new();
        let (mut externals, mut ladders) = (Vec::new(), Vec::new());
        let mut work = vec![g];
        while let Some(n) = work.pop() {
            let bonds = self.store_active_along(n, along, false);
            let mut local = Vec::new();
            for &h in bonds.iter().rev() {
                if self.ladder_bond(self.bonds[h].d_node) {
                    local.push(h);
                    if !stars.contains(&self.ladder_star(h)) {
                        ladders.push(h);
                    }
                }
            }
            for &h in bonds.iter().rev() {
                let d = self.bonds[h].d_node;
                let t = self.d_nodes[d].kind.0;
                if t == 12 {
                    continue;
                }
                if t == 4 && self.parallel_implied_by_ladder(d, &local) {
                    continue;
                }
                if self.internal_to_resolvable_set(d, kind) == 0 && !self.ladder_bond(d) {
                    externals.push(h);
                }
            }
            let mut partners = Vec::new();
            for &h in bonds.iter().rev() {
                if !self.ladder_bond(self.bonds[h].d_node) {
                    continue;
                }
                let (star, partner) = self.ladder_star_and_partner(h);
                if stars.insert(star) {
                    partners.push(partner);
                }
            }
            while let Some(partner) = partners.pop() {
                work.push(partner);
            }
        }
        (externals, ladders)
    }

    /// `DCM2_g_node::ladder_resolved_set_resolvable(kind, along)` (0x91fc90). The result is a resolvable code, or 0.
    /// O(n · (n + b)) in the nodes of the ladder.
    ///
    /// 1. `g` must have exactly one ladder bond ([`Self::store_active_along`] with `ladder_bond`).
    /// 2. [`Self::get_ladder_resolved_set_nodes`] with the maximum 2 must give one node or more.
    /// 3. [`Self::set_flag_on_res_set`] with one new flag must give `true` for each node, from the top.
    /// 4. [`Self::get_ladder_resolved_set_bonds`] must give one ladder bond or more and exactly two external bonds.
    /// 5. `DCM2_resolving_util(g)` (0x9226d0) writes only the counts of `g`, and its stack stays empty. Different from
    ///    [`Self::resolving_util`], it does not stack the active bonds. Then `load_bonds` (0x922cf0) pushes the external
    ///    bonds onto the util stack, from the top of their stack. The steps 6 and 7 do not read the counts.
    /// 6. `coupled_constraints` of the util stack (0x9237e0, `util_coupled_constraints`) and `coupled_angles`
    ///    (0x923c00, `pair_coupled_angles`) with the d node of the top ladder bond must be `false`.
    /// 7. The star partner of the top ladder bond and the node of the top external bond must be equivalent for the
    ///    kind (`DCM2_g_node::equivalent_by_bond_type`, 0x48ce60, `equivalent_by_set_kind`). Else the result is 0.
    /// 8. The node of the bottom ladder bond and the node of the bottom external bond must be equivalent for the kind,
    ///    and the two external bonds must have different d nodes.
    /// 9. No ladder bond, from the top, can have a pattern that rejects the set (`ladder_pattern_rejects`, decompiled
    ///    lines 184 to 293).
    /// 10. The result is the code of the count of the supports (`ladder_support_code`, decompiled lines 294 to 371).
    ///
    /// Measured with `gdb` in `x2_comsol_pattern`: the 451 calls each give 0. 13 calls, each on a line with the kind
    /// 3 and the bond type 0, get two external bonds and one ladder bond. In each of the 13, `coupled_constraints` and
    /// `coupled_angles` give `false`, and `equivalent_by_bond_type` gives `false` (0x91fffa), thus the result is 0.
    ///
    /// # Panics
    ///
    /// For the panics of `ladder_pattern_rejects`, and for two or more bonds of the util stack with an internal
    /// equal dimension or with a variable (`coupled_constraints`).
    #[must_use]
    pub fn ladder_resolved_set_resolvable(&self, g: Id<GNode>, kind: i32, along: u32) -> i32 {
        if self.store_active_along(g, along, true).len() != 1 {
            return 0;
        }
        let Some(nodes) = self.get_ladder_resolved_set_nodes(g, 2, along) else {
            return 0;
        };
        let mut flagged = HashSet::new();
        if nodes.is_empty()
            || !nodes
                .iter()
                .rev()
                .all(|&n| self.set_flag_on_res_set(n, &mut flagged, kind, None))
        {
            return 0;
        }
        let (externals, ladders) = self.get_ladder_resolved_set_bonds(g, along, kind);
        let (Some(&top_ladder), Some(&top_external), 2) = (ladders.last(), externals.last(), externals.len()) else {
            return 0;
        };
        let util: Vec<Id<Bond>> = externals.iter().rev().copied().collect();
        if self.util_coupled_constraints(&util) || self.pair_coupled_angles(&util, self.bonds[top_ladder].d_node) {
            return 0;
        }
        let partner = self
            .star_partner_of(self.ladder_star(top_ladder), self.bonds[top_ladder].g_node)
            .expect("a ladder bond has a star partner (0x91ffd8)");
        if !self.equivalent_by_set_kind(partner, self.bonds[top_external].g_node, kind) {
            return 0;
        }
        // Decompiled lines 171 to 182: the node of the bottom ladder bond and the node of the bottom external bond
        // must also be equivalent, and the two external bonds must have different d nodes.
        let (bottom_ladder, bottom_external) = (ladders[0], externals[0]);
        let equivalent = self.equivalent_by_set_kind(
            self.bonds[bottom_ladder].g_node,
            self.bonds[bottom_external].g_node,
            kind,
        );
        if !equivalent || self.bonds[top_external].d_node == self.bonds[bottom_external].d_node {
            return 0;
        }
        if ladders
            .iter()
            .rev()
            .any(|&h| self.ladder_pattern_rejects(h, &externals))
        {
            return 0;
        }
        self.ladder_support_code(g, &externals, &flagged)
    }

    /// The loop of the ladder bonds in `ladder_resolved_set_resolvable` (decompiled lines 184 to 293) for the ladder
    /// bond `h`: `true` if the pattern of `h` makes the set not resolvable. O(n + b) for the walk of
    /// [`Self::angle_on_path`].
    ///
    /// The bond must be of a star d node of a pattern star (`DCM2_h_node::pattern_star`, the type 42) with a linear
    /// pattern node P (16). The two external bonds X (the top) and Y must start at two points. Let L and M be the
    /// partners of X and Y.
    ///
    /// - If L and M are lines: the result is `true` if L and M are parallel (the class +148), if a path with an
    ///   ANGLE goes from the reference of P to L ([`Self::angle_on_path`]), or if their fixed infos give parallel
    ///   directions ([`Self::ladder_fixed_parallel`]). Else `false`.
    /// - Else, if X and Y are DISTANCE bonds: the result is `true` if the two points are patterned by P, L and M are
    ///   patterned by P, and the two multipliers are equal (`DCM2_g_node::patterned`, 0x7c0470).
    fn ladder_pattern_rejects(&self, h: Id<Bond>, externals: &[Id<Bond>]) -> bool {
        let d = self.bonds[h].d_node;
        if self.d_nodes[d].kind.0 != 42 {
            return false;
        }
        let Some(star) = self.pattern_star_of_d(d) else {
            return false;
        };
        let pattern = self.star_third_node(star);
        if self.geometry(pattern).kind != GeometryKind::LINEAR_PATTERN {
            return false;
        }
        let reference = self.pattern_reference(pattern);
        let [y, x] = [externals[0], externals[1]];
        let (gx, gy) = (self.bonds[x].g_node, self.bonds[y].g_node);
        if self.geometry(gx).kind != GeometryKind::POINT || self.geometry(gy).kind != GeometryKind::POINT {
            return false;
        }
        let (lx, ly) = (self.other_node(x), self.other_node(y));
        if self.geometry(lx).kind == GeometryKind::LINE && self.geometry(ly).kind == GeometryKind::LINE {
            // v44: the angle path gives its byte if it is 1, else the parallel test gives it. The fixed infos are
            // reads only, thus their test can come after v44.
            return self.angle_on_path(reference, lx) || self.g_parallel(lx, ly) || self.ladder_fixed_parallel(lx, ly);
        }
        let distances =
            self.d_nodes[self.bonds[x].d_node].kind.0 == 0 && self.d_nodes[self.bonds[y].d_node].kind.0 == 0;
        if !distances {
            return false;
        }
        let Some(m1) = self.ladder_patterned(gx, gy, pattern) else {
            return false;
        };
        self.ladder_patterned(lx, ly, pattern) == Some(m1)
    }

    /// The fixed infos of the two lines `lx` and `ly` in `ladder_resolved_set_resolvable` (decompiled lines 228 thru
    /// 264 of 0x91fc90, `DCM2_idimension_system::fixed_info` at 0x9205db): `true` if the two infos exist, have the
    /// byte +17, and do not have the byte +18, and A > |u × w| (`comisd` with `ja`). u and w are the directions (slot
    /// 172 with `(true, true)`) of the private geometries of the infos of `lx` and `ly`, and A is the angular
    /// resolution of `lx` (+64, +96). O(1).
    fn ladder_fixed_parallel(&self, lx: Id<GNode>, ly: Id<GNode>) -> bool {
        let (Some(x), Some(y)) = (self.fixed_info(lx), self.fixed_info(ly)) else {
            return false;
        };
        if !x.angle || !y.angle || x.inconsistent || y.inconsistent {
            return false;
        }
        let view = self.bond_globals().view;
        let u = x.geometry().direction(&view);
        let w = y.geometry().direction(&view);
        self.globals.resolutions.angular > u.cross(w).abs()
    }

    /// `DCM2_g_node::patterned(b, pattern, &m, null, null, false)` (0x7c0470) of `a`: the multiplier m if `pattern`
    /// takes `a` to `b`, else `None`. O(1) for two identical nodes.
    ///
    /// Two nodes with the same identity class (+144, more than 0) give the multiplier 0. Else the search
    /// `DCM2_patterned::find_int` ([`Self::find_patterned`]) starts at `a` with the multiplier 0, and its flags reset
    /// at the end.
    fn ladder_patterned(&self, a: Id<GNode>, b: Id<GNode>, pattern: Id<GNode>) -> Option<i32> {
        let class = self.g_nodes[a].identity_class;
        if class > 0 && class == self.g_nodes[b].identity_class {
            return Some(0);
        }
        let mut search = PatternedSearch {
            pattern,
            target: self.g_nodes[b].identity_class,
            flagged: HashSet::new(),
            multiplier: 0,
        };
        self.find_patterned(&mut search, a, 0, None)
            .then_some(search.multiplier)
    }

    /// `DCM2_patterned::find_int(g, m, from)` (0x7bf140) with no node stack, no star stack, and the byte +1112 false:
    /// `true` if a walk from `g` gets to a node of the identity class of the target. O(n + b) for the nodes of the walk
    /// and their active bonds.
    ///
    /// The walk flags `g`. Then each active bond of `g` (from the head) whose d node is not `from`:
    ///
    /// - A bond with no identity bit (bit 0 of +296): a star d node of the type 42 of the pattern (slot 290) with a
    ///   star partner Q that has no flag. The multiplier of Q is `m` plus slot 293 of the d node (`pattern_multiplier`
    ///   of `g` and Q). The result is `true` if Q has the identity class of the target, or if the walk from Q gives
    ///   `true` (the original evaluates the two). With the class, the multiplier of Q is the found multiplier.
    /// - An identity bond to a node with no flag: the class of the target gives `true` with the multiplier `m`. Else
    ///   the walk continues from the node with `m`.
    ///
    /// The recursion budget of the system (+2672, 76 for each level) is not ported: the walk of a model of the port
    /// stays far below its 5263 levels. Slot 113 of `g` with a PARALLEL bond skips only the two tests of the types 42
    /// and 16, which a PARALLEL does not pass.
    fn find_patterned(&self, search: &mut PatternedSearch, g: Id<GNode>, m: i32, from: Option<Id<DNode>>) -> bool {
        search.flagged.insert(g);
        let wanted = search.target;
        let target = |s: &Self, x: Id<GNode>| {
            let class = s.g_nodes[x].identity_class;
            class > 0 && class == wanted
        };
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(d) == from {
                continue;
            }
            if self.d_nodes[d].flags & 1 == 0 {
                if self.d_nodes[d].kind.0 != 42 || self.pattern_of_pattern_d(d) != search.pattern {
                    continue;
                }
                let star = self.ladder_star(h);
                let Some(q) = self.star_partner_of(star, g) else {
                    continue;
                };
                if search.flagged.contains(&q) {
                    continue;
                }
                let origin = self
                    .pattern_star_origin(d)
                    .expect("a star d node of a pattern star has its PATTERNED d node");
                let mq = m + self.signed_pattern_multiplier(origin, g, q);
                let matched = target(self, q);
                let deeper = self.find_patterned(search, q, mq, Some(d));
                if matched || deeper {
                    if matched {
                        search.multiplier = mq;
                    }
                    return true;
                }
                continue;
            }
            let other = self.other_node(h);
            if search.flagged.contains(&other) {
                continue;
            }
            if target(self, other) {
                search.multiplier = m;
                return true;
            }
            if self.find_patterned(search, other, m, Some(d)) {
                return true;
            }
        }
        false
    }

    /// The found byte of `DCM2_angle_on_path(from, to, flags)` (0x918fe0): `true` if a walk from `from` gets to `to`
    /// through an ANGLE (the type 1). O(n + b) for the nodes of the walk and their active bonds.
    ///
    /// The walk flags each node that it visits, and it does not go to a flagged node. From a node, each active bond
    /// (from the head) to a node with no flag continues the walk (`find_path`) if its d node is an ANGLE.
    /// If that walk gets to `to`, the byte becomes 1 and the walk stops. Else a d node with the identity bit (bit 0 of
    /// +296), a PARALLEL, or a PERPENDICULAR continues the walk, and a walk that gets to `to` stops the walk with no
    /// change of the byte. The start node `from = to` gives 0.
    #[must_use]
    pub fn angle_on_path(&self, from: Id<GNode>, to: Id<GNode>) -> bool {
        let mut flagged = HashSet::from([from]);
        let mut found = false;
        if from != to {
            self.find_angle_path_bonds(from, to, &mut flagged, &mut found);
        }
        found
    }

    /// `DCM2_angle_on_path::find_path(g)` (0x919290): flag `g`, then `true` if `g` is the target or if a bond of
    /// `g` continues the walk to the target. O(n + b).
    fn find_angle_path(&self, g: Id<GNode>, to: Id<GNode>, flagged: &mut HashSet<Id<GNode>>, found: &mut bool) -> bool {
        flagged.insert(g);
        g == to || self.find_angle_path_bonds(g, to, flagged, found)
    }

    /// The loop of the active bonds of `g` in the constructor and in `find_path` of `DCM2_angle_on_path`. O(n + b).
    fn find_angle_path_bonds(
        &self,
        g: Id<GNode>,
        to: Id<GNode>,
        flagged: &mut HashSet<Id<GNode>>,
        found: &mut bool,
    ) -> bool {
        for h in self.active_bonds(g) {
            let other = self.other_node(h);
            if flagged.contains(&other) {
                continue;
            }
            let node = &self.d_nodes[self.bonds[h].d_node];
            let (kind, identity) = (node.kind.0, node.flags & 1 != 0);
            if kind == 1 && self.find_angle_path(other, to, flagged, found) {
                *found = true;
                return true;
            }
            if (identity || matches!(kind, 4 | 5)) && self.find_angle_path(other, to, flagged, found) {
                return true;
            }
        }
        false
    }

    /// The count of the supports at the end of `ladder_resolved_set_resolvable` (decompiled lines 294 to 371): the
    /// code 10 or 0. O(e) for the e external bonds.
    ///
    /// Each external bond from the top gives 0 if its d node is a CONCENTRIC or a type of
    /// [`LADDER_SUPPORT_STOP_TYPES`], if its partner has the flag of the sets (`flagged`), if its d node is a
    /// `DCM2_directed_d_node` (bit 0 of v node +228), or if its d node has help points and its partner is an alias
    /// parametric. Else its rows (`n_constraints`) add to the angle rows (slot 204 gives `true`) or to the other rows.
    ///
    /// A line gives 0 for more than one angle row, and the code 10 for two rows in sum. A point or a circle (the types
    /// 0, 2, and 12) gives 10 for two other rows. With no angle row, `solving_for_foa` gives 0: it is false in the
    /// port.
    fn ladder_support_code(&self, g: Id<GNode>, externals: &[Id<Bond>], flagged: &HashSet<Id<GNode>>) -> i32 {
        let (mut angle_rows, mut rows) = (0, 0);
        for &h in externals.iter().rev() {
            let d = self.bonds[h].d_node;
            let t = self.d_nodes[d].kind.0;
            let stop_type = u32::try_from(t - 15).is_ok_and(|b| b <= 62 && LADDER_SUPPORT_STOP_TYPES >> b & 1 != 0);
            if t == 2 || stop_type {
                return 0;
            }
            let partner = self.other_node(h);
            let directed = matches!(
                self.d_nodes[d].directed_class,
                Some(crate::system::directed::DirectedClass::Directed { .. })
            );
            if flagged.contains(&partner)
                || directed
                || (self.n_help_points(d) > 0 && self.an_alias_parametric(partner))
            {
                return 0;
            }
            if self.d_angle(d) {
                angle_rows += self.d_rows(d);
            } else {
                rows += self.d_rows(d);
            }
        }
        match self.geometry(g).kind.0 {
            1 if angle_rows > 1 => 0,
            1 if angle_rows + rows == 2 => 10,
            0 | 2 | 12 if rows == 2 => 10,
            _ => 0,
        }
    }

    /// `DCM2_resolving_util::coupled_constraints()` (0x9237e0) of the util stack `bonds` (the top is the last item).
    /// O(b) in the bonds.
    ///
    /// The walk goes from the top. A bond with an internal equal dimension (d +288,
    /// [`Self::an_internal_equal_dimension`]) counts its equal size. Else a bond with a variable (d +128) pushes the e
    /// nodes of the cf list of its variable, and the second such bond tests for a shared e node. At the end, the
    /// result is `true` only if two or more bonds have an internal equal dimension of one equal size, and their number
    /// is the number of the hes nodes of `DCM2_equal_size_util`. Thus with less than two bonds of each kind, the
    /// result is `false`.
    ///
    /// # Panics
    ///
    /// For two or more bonds with an internal equal dimension (the equal size util), and for two or more bonds with a
    /// variable (the shared e node, task K.6).
    fn util_coupled_constraints(&self, bonds: &[Id<Bond>]) -> bool {
        let (mut equal, mut variables) = (0, 0);
        for &h in bonds.iter().rev() {
            let d = self.bonds[h].d_node;
            if self.an_internal_equal_dimension(d) {
                equal += 1;
            } else if self.dimension_has_variable(d) {
                variables += 1;
            }
        }
        if equal > 1 {
            not_ported(
                "coupled_constraints of two internal equal dimensions in ladder_resolved_set_resolvable",
                0x92_37e0,
                "B.4",
            );
        }
        if variables > 1 {
            not_ported(
                "coupled_constraints of two variable bonds in ladder_resolved_set_resolvable",
                0x92_37e0,
                "K.6",
            );
        }
        false
    }

    /// `DCM2_g_node::equivalent_by_bond_type(other, kind)` (0x48ce60) with a `DCM2_resolvable_set_bond_type`: the two
    /// nodes have the same class of the kind. O(1).
    ///
    /// - The kind 0: the concentric class (+152, `partition_concentrics`), which must not be 0.
    /// - The kind 3: the distance class (+160, `partition_distances`), which must not be 0.
    ///
    /// Measured with `gdb` (the kind at 0x91fff5 and the result at 0x91fffa): the kind 3 gives 0 in the 13 calls of
    /// `x2_comsol_pattern`. The kind 0 gives 0 in the 51 calls of the seven CAD models that agree after this port
    /// (`cad_4563_30`, `cad_7865_30`, `cad_8367_30`, `cad_9929_30`, `cad_17844_30`, `cad_18432_30`, and
    /// `cad_18817_30`), and 1 in the calls of `cad_18048_30` and `cad_17990_30`, which stop after it.
    ///
    /// # Panics
    ///
    /// For the other kinds, which [`Self::ladder_types`] does not give: the kinds 1 and 2 (the identity class and the
    /// concentric class), the kind 4 (`shares_offset_tree`, 0x76a180), and the result `false` of the others come with
    /// task B.4.
    pub(super) fn equivalent_by_set_kind(&self, a: Id<GNode>, b: Id<GNode>, kind: i32) -> bool {
        let (x, y) = (&self.g_nodes[a], &self.g_nodes[b]);
        match kind {
            0 => x.classes[1] != 0 && x.classes[1] == y.classes[1],
            3 => x.classes[3] != 0 && x.classes[3] == y.classes[3],
            other => not_ported(
                &format!("equivalent_by_bond_type of the kind {other} in ladder_resolved_set_resolvable"),
                0x48_ce60,
                "B.4",
            ),
        }
    }

    /// `DCM2_end_of_chain::find_end_and_update_n_external_bonds(g, count, end, bonds)` (0x918240) with the limit 2
    /// (+3208). The result is the found flag, the end, and the bonds (`DCM2_hn_vector`). O(n + b) in the nodes of the
    /// walk.
    ///
    /// 1. The bonds of [`Self::store_active_along`] of `g` with no query, from the top: a bond of a type other than 12
    ///    and other than PARALLEL (4) with the kind 3, that is not internal to a set of the kind and is not a ladder
    ///    bond, adds 1 to `count`. A count of more than the limit gives `(true, None)` at once, with no bonds.
    /// 2. The bonds are the ladder bonds of [`Self::store_active_along`] of `g`, from the top (0x91830f).
    /// 3. For a line with ladder bonds (0x918450 thru 0x91855e): the count of the different axes. For each bond from
    ///    the top, a type 40 bond whose axis (slot 287, `symmetry_axis`) has no flag puts the axis onto a stack, and
    ///    `set_flag_on_identicals` gives the flag to the axis and its identical nodes. At the end, each axis of the
    ///    stack gets `reset_flag_on_identicals`. The count is the size of the stack. For a node that is not a line,
    ///    and for a line with no ladder bond, the count is the count of the ladder bonds.
    /// 4. The result is `true` if the count is 1 or if there is one ladder bond. Then the end is `g`. Else the result
    ///    is `false` with no end.
    ///
    /// With one ladder bond the result is `true` for each count of axes, and the flags of step 3 are reset before the
    /// return. Thus the port does not count the axes for one bond. Measured with `gdb`: in `x2_comsol_pattern`, 3 of
    /// the 64 calls have a line with one ladder bond, each of the type 42 (no axis); in `cad_19905_30`, 119 of the 303
    /// calls have a line with one ladder bond, each of the type 40 with one axis on the stack. Each of these calls
    /// gives `true` with `g` as the end.
    ///
    /// # Panics
    ///
    /// For a line with more than one ladder bond: the count of the different axes (0x918450) comes with task B.4.
    pub fn find_end_and_update_n_external_bonds(
        &self,
        g: Id<GNode>,
        along: u32,
        kind: i32,
        count: &mut i32,
    ) -> (bool, Option<Id<GNode>>, Vec<Id<Bond>>) {
        for &h in self.store_active_along(g, along, false).iter().rev() {
            let d = self.bonds[h].d_node;
            let t = self.d_nodes[d].kind.0;
            if t == 12 || (t == 4 && kind == 3) {
                continue;
            }
            if self.internal_to_resolvable_set(d, kind) == 0 && !self.ladder_bond(d) {
                *count += 1;
                if *count > END_OF_CHAIN_LIMIT {
                    return (true, None, Vec::new());
                }
            }
        }
        let mut bonds = self.store_active_along(g, along, true);
        bonds.reverse();
        if self.geometry(g).kind == GeometryKind::LINE && bonds.len() > 1 {
            not_ported(
                "the count of the different axes of a line with more than one ladder bond in \
                 find_end_and_update_n_external_bonds",
                0x91_8450,
                "B.4",
            );
        }
        let found = bonds.len() == 1;
        (found, found.then_some(g), bonds)
    }

    /// `DCM2_g_node::rigid_star_rearrangement_resolvable(alt)` (0x91a500). O(1).
    ///
    /// The result is 0 if the manager globals byte +19 ("use best code") is 0.
    ///
    /// # Panics
    ///
    /// With the byte +19: `internal_freedoms`, `find_rigid_star_rearrangement_configuration`, and the s index come with
    /// task B.4.
    #[must_use]
    pub fn rigid_star_rearrangement_resolvable(&self, g: Id<GNode>) -> i32 {
        let _ = g;
        if !self.globals.use_best_code {
            return 0;
        }
        not_ported("rigid_star_rearrangement_resolvable", 0x91_a500, "B.4")
    }

    /// `DCM2_g_node::partial_star_resolvable(alt)` (0x919740), the second call of `locally_resolvable` (0x9095e0). O(1).
    ///
    /// The result is 0 if the manager globals byte +19 ("use best code") is 0, or if `g` is not a line.
    ///
    /// # Panics
    ///
    /// For a line with the byte +19: `find_partial_star_configuration` and the code 7 come with task B.4.
    #[must_use]
    pub fn partial_star_resolvable(&self, g: Id<GNode>) -> i32 {
        if !self.globals.use_best_code || self.geometry(g).kind != GeometryKind::LINE {
            return 0;
        }
        not_ported("partial_star_resolvable", 0x91_9740, "B.4")
    }

    /// The bond type and the set kind of the ladder test of a node (0x921840): a line follows the bond type 0 with
    /// the set kind 3, and the other types follow the bond type 1 with the set kind 0. O(1).
    #[must_use]
    pub fn ladder_types(&self, g: Id<GNode>) -> (u32, i32) {
        if self.geometry(g).kind == GeometryKind::LINE {
            (0, 3)
        } else {
            (1, 0)
        }
    }
}

#[cfg(test)]
mod tests;
