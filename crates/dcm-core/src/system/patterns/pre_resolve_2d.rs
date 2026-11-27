//! The pre-resolve of the 2D patterns (task B.4, part r): `DCM2_pre_resolve_2d_patterns` (0x86a6e0).
//!
//! The function solves the stars of the 2D patterns before the plan. Its passes test many models that the port does
//! not have. The port does the steps of the measured path, and each test of a different path stops with a panic that
//! names the original address.
//!
//! # The measured path (`gdb` in `p4_pattern_2d`)
//!
//! The star d nodes are d1 on the point 3 (g1), d2 on the point 4 (g2), and d3 on the 2D pattern node. The system
//! dimension list has the newest first: d3, d2, d1, then the two internal links.
//!
//! 1. `prune_equivalent` on `unknown_list`. Then `move_patt2ds_to_tail_of_active` of the point 3 (gact). Its only
//!    active bond is the bond of d1, thus no bond moves.
//! 2. The passes (`patt2d_preproc_spider` two times with `prune_identity`, `spider_symmetries`,
//!    `reshuffle_lp_cois`, `prune_line_patt2d_points`, `prune_dist_to_patt2d_value`, and `patt2d_preres_LP_lines`) find
//!    nothing.
//! 3. The point 4 (goth) is pre-resolvable and has only the active bond of d2. The passify of the bond 1 of d1, the bond
//!    2 of d2, and the bond 1 of d3 follows. Then `DCM2_do_pre_resolve(d)` of d2, d1, and d3 moves each to the head of
//!    `pre_res_sys_dim_list` (+128), and `DCM2_do_pre_resolve(g)` of the point 4 and of the star moves each to the head
//!    of `resolved_list` (+72) with the sequence numbers 1 and 2.
//! 4. `patt2d_preres_exts` moves the PATTERNED_2D d node to `pre_res_dim_list` (+120). Its status stays 15.
//! 5. `DCM2_do_pre_res_patt2d_g` moves the 2D pattern node to +72 (sequence 3) and writes the status 11 into the two
//!    r nodes of the steps.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::{move_to_head, move_to_list, nodes_of};
use crate::system::edit::status_slot;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::{Partition, System};

/// The status `RESOLVED` (11) that the pre-resolve writes.
const PRE_RESOLVED: i32 = 11;
/// The status `REDUNDANT` (15)
const REDUNDANT: i32 = 15;
/// The status 14, which the passes write into a pruned star d node
const PRUNED: i32 = 14;
/// The status `NOT_ACTIVE` (4)
const NOT_ACTIVE: i32 = 4;
/// The status 2 of `DCM2_do_pre_res_patt2d_g` for a step of a type with more than one r node
const UNDER_DEFINED: i32 = 2;
/// The type bits of the g nodes that are not geometries (a set, a star, a pattern of the original)
const NOT_GEOMETRY: u32 = 0x0A70_3800;
/// The type bits of the point, the line, the circle, the ellipse, and the fixed-radius circle
const PLAIN_GEOMETRY: u32 = 0x40F;
/// The type bits of the point, the line, the circle, and the fixed-radius circle (`spider_symmetries`)
const SYMMETRY_GEOMETRY: u32 = 0x407;
/// Bit 0 of the d node flags (+296): an identity, whose bond queries go through to its partner
const D_IDENTITY: u32 = 1;
/// The bit 0x8000 of the g node flags (+488, the sign bit of the byte +489): the node is pre-resolved
const PRE_RESOLVED_FLAG: u32 = 0x8000;
/// The constraint type 40, which `spider_symmetries` reads
const TYPE_40: ConstraintKind = ConstraintKind(40);

/// The stacks of the loop of `unknown_list` in `DCM2_pre_resolve_2d_patterns` (0x86a6e0, decompiled lines 1164
/// thru 1767), each in the sequence of the calls that read it.
#[derive(Default, Debug)]
struct PreResolveStacks {
    /// The bonds to passify (+360 of the frame, `v360`)
    bonds: Vec<Id<Bond>>,
    /// The d nodes for `DCM2_do_pre_resolve(d)` (`v363`)
    d_nodes: Vec<Id<DNode>>,
    /// The g nodes for `DCM2_do_pre_resolve(g, false)` (`v366`)
    g_nodes: Vec<Id<GNode>>,
    /// The 2D pattern nodes, the oldest first (`src`)
    patterns: Vec<Id<GNode>>,
}

impl<F: Application> System<F> {
    /// The body of `DCM2_pre_resolve_2d_patterns(sys)` (0x86a6e0, decompiled lines 409 thru 1989) after the entry
    /// test. O(n·b) in the nodes and their bonds.
    ///
    /// Refer to the module notes for the measured path. The steps of the original, in their order:
    ///
    /// 1. `prune_equivalent(unknown_list, false)`. Then, for each star d node of a 2D pattern star in the system
    ///    dimension list (+144), the gact node of the star (the g node of the first bond of +528) gets a flag and
    ///    [`Self::move_patt2ds_to_tail_of_active`], one time for each gact node.
    /// 2. The spline part (lines 451 thru 574) runs only with a spline (global data +28). Then, for each star of
    ///    `unknown_list` with a 2D star d node at +528 that is not passive, a gact node of the types 2, 3, or 12 gets
    ///    `concentric_point` (lines 579 thru 622).
    /// 3. `patt2d_preproc_spider(sys_dims, false)`, the test of the other star d nodes on each goth node (lines 631
    ///    thru 700), `eq_dis2`, `prune_mid1`, `spider(sys_dims, true)`, `spider_symmetries`, the DISTANCE test of
    ///    each goth node (lines 757 thru 901), `reshuffle_lp_cois`, `prune_line_patt2d_points`,
    ///    `prune_dist_to_patt2d_value`, the loop of the dimension list (lines 924 thru 1132), and
    ///    `patt2d_preres_LP_lines`.
    /// 4. The loop of `unknown_list` (lines 1164 thru 1767): [`Self::pre_resolve_2d_hangoffs`].
    /// 5. The passify of the bonds, `DCM2_do_pre_resolve(d)`, and `DCM2_do_pre_resolve(g, false)` of the three stacks.
    /// 6. `DCM2_do_pre_resolve(d)` of each d node of the dimension list with two pre-resolved ends,
    ///    `patt2d_preres_exts` on the dimension list and on the system dimension list, and
    ///    [`Self::do_pre_res_patt2d_g`] of each 2D pattern node (the newest first).
    /// 7. The loop of `pre_res_dim_list` (+120, lines 1913 thru 1976), then `reset_equivalence_classes` on
    ///    `unknown_list` and on `resolved_list`.
    ///
    /// # Panics
    ///
    /// At each test that leaves the measured path: task B.4.
    pub(crate) fn pre_resolve_2d_patterns_body(&mut self, p: Id<Partition>) {
        let _ = self.prune_equivalent(p, false);
        let system_dimensions = self.partitions[p].system_dimensions;
        let mut flagged: Vec<Id<GNode>> = Vec::new();
        for d in nodes_of(&self.d_nodes, &self.d_lists, system_dimensions) {
            let Some(star) = self.pattern_2d_star_of_d(d) else {
                continue;
            };
            let gact = self.star_gact(star);
            if !flagged.contains(&gact) {
                flagged.push(gact);
                self.move_patt2ds_to_tail_of_active(gact);
            }
        }
        self.pre_resolve_2d_concentric_test(p);
        self.patt2d_preproc_spider(p);
        self.pre_resolve_2d_other_star_test(p);
        self.patt2d_preproc_eq_dis2(p);
        assert!(
            self.partitions[p].global_data.midstar_centres == 0,
            "patt2d_preproc_prune_mid1 (0x8651e0) with a MIDSTAR_CEN star d node comes with task B.4"
        );
        self.patt2d_preproc_spider(p);
        self.patt2d_preproc_spider_symmetries(p);
        self.pre_resolve_2d_distance_test(p);
        self.patt2d_coincident_test(p, "patt2d_preproc_reshuffle_lp_cois (0x868f40)");
        self.patt2d_coincident_test(p, "patt2d_preproc_prune_line_patt2d_points (0x8687c0)");
        self.patt2d_preproc_prune_dist_to_patt2d_value(p);
        let dimensions = self.partitions[p].dimensions;
        for d in nodes_of(&self.d_nodes, &self.d_lists, dimensions) {
            assert!(
                self.d_both_passive(d),
                "the loop of the active dimensions in DCM2_pre_resolve_2d_patterns (0x86a6e0, decompiled lines 933 \
                 thru 1121) comes with task B.4"
            );
        }
        let stacks = self.pre_resolve_2d_hangoffs(p);
        for h in stacks.bonds {
            self.passify_bond(h);
        }
        for d in stacks.d_nodes {
            self.do_pre_resolve_d(d);
        }
        for g in stacks.g_nodes {
            self.do_pre_resolve_g(g);
        }
        self.pre_resolve_dimensions_between_pre_resolved(p);
        self.patt2d_preres_exts(dimensions);
        self.patt2d_preres_exts(system_dimensions);
        for g in stacks.patterns.into_iter().rev() {
            self.do_pre_res_patt2d_g(g);
        }
        let pre_res = self.partitions[p].pre_res_dimensions;
        for d in nodes_of(&self.d_nodes, &self.d_lists, pre_res) {
            let node = &self.d_nodes[d];
            let ends = node.bonds.map(|h| self.bonds[h].g_node);
            let lines = ends.iter().all(|&g| {
                self.g_nodes[g].flags & PRE_RESOLVED_FLAG != 0
                    && self.geometry(g).kind == crate::model::kinds::GeometryKind::LINE
            });
            assert!(
                self.d_both_passive(d) || !matches!(node.kind.0, 0 | 6) || !lines,
                "the PARALLEL of two pre-resolved lines in DCM2_pre_resolve_2d_patterns (0x86a6e0, decompiled line \
                 1949) comes with task B.4"
            );
        }
        let partition = &self.partitions[p];
        for list in [partition.unknown, partition.resolved] {
            for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
                self.g_nodes[g].classes = [0; 4];
            }
        }
    }

    /// The gact node of a star: the g node of the first bond of its first star d node (+528,
    /// `DCM2_star_node::gact_node`, 0x9cd050). O(1).
    fn star_gact(&self, star: Id<GNode>) -> Id<GNode> {
        let [d1, _, _] = self.star_d_nodes(star);
        self.bonds[self.d_nodes[d1].bonds[0]].g_node
    }

    /// The goth node of a star: the g node of the first bond of its second star d node (+536,
    /// `DCM2_star_node::goth_node`, 0x9cd070). O(1).
    fn star_goth(&self, star: Id<GNode>) -> Id<GNode> {
        let [_, d2, _] = self.star_d_nodes(star);
        self.bonds[self.d_nodes[d2].bonds[0]].g_node
    }

    /// `DCM2_d_node::passive()` (slot 106, 0x281430): `true` if the two bonds are passive. O(1).
    fn d_both_passive(&self, d: Id<DNode>) -> bool {
        self.d_nodes[d].bonds.iter().all(|&h| self.bonds[h].passive)
    }

    /// `DCM2_g_node_util::move_patt2ds_to_tail_of_active(g)` (0x6090b0). O(b) in the active bonds of `g`.
    ///
    /// Each of the first (active count, +16) bonds of +168 whose d node is not a star d node of a 2D pattern star
    /// (slot 215) goes on a stack. Then each bond of the stack, the last one first, goes to the head of the list
    /// (`DCM2_node::move_to_head`). Thus the other active bonds keep their sequence before the bonds of the 2D stars.
    pub fn move_patt2ds_to_tail_of_active(&mut self, g: Id<GNode>) {
        let stack: Vec<Id<Bond>> = self
            .active_bonds(g)
            .into_iter()
            .filter(|&h| self.pattern_2d_star_of_d(self.bonds[h].d_node).is_none())
            .collect();
        for &h in stack.iter().rev() {
            move_to_head(&mut self.bonds, &mut self.bond_lists, h);
        }
    }

    /// The tests of lines 451 thru 622 of 0x86a6e0. O(n) in `unknown_list`.
    ///
    /// The spline part runs only for a count of splines (global data +28) that is not 0. The function stops for a
    /// spline and for a parametric curve (the types 5 and 4). Then, for each star of `unknown_list` whose d node +528 is a
    /// star d node of a 2D pattern star that is not passive, a gact node of the types 2, 3, or 12 calls
    /// `concentric_point`, which can make one more star d node.
    ///
    /// # Panics
    ///
    /// For a spline or a parametric curve in `unknown_list`, and for a gact node of the types 2, 3, or 12: task B.4.
    fn pre_resolve_2d_concentric_test(&self, p: Id<Partition>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            assert!(
                !matches!(self.geometry(g).kind.0, 4 | 5),
                "the spline part of DCM2_pre_resolve_2d_patterns (0x86a6e0, decompiled lines 460 thru 574) comes with \
                 task B.4"
            );
            let Some(kind) = self.g_nodes[g].star.as_ref().map(|data| data.kind) else {
                continue;
            };
            if kind != crate::system::star::StarKind::Pattern2d {
                continue;
            }
            let [d1, _, _] = self.star_d_nodes(g);
            if self.d_both_passive(d1) {
                continue;
            }
            let gact = self.star_gact(g);
            assert!(
                !matches!(self.geometry(gact).kind.0, 2 | 3 | 12),
                "concentric_point of a 2D pattern star (0x86a6e0, decompiled line 600) comes with task B.4"
            );
        }
    }

    /// The first star d node of each 2D pattern star in the system dimension list whose status is not 14, with the
    /// flag of its star (the loop head of the passes 0x8672e0, 0x867930, and the lines 757 thru 901 of 0x86a6e0).
    /// O(d).
    fn first_live_2d_star_d_nodes(&self, p: Id<Partition>) -> Vec<(Id<DNode>, Id<GNode>)> {
        let mut flagged: Vec<Id<GNode>> = Vec::new();
        let mut result = Vec::new();
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].system_dimensions) {
            let Some(star) = self.pattern_2d_star_of_d(d) else {
                continue;
            };
            if self.d_status(d) == PRUNED || flagged.contains(&star) {
                continue;
            }
            flagged.push(star);
            result.push((d, star));
        }
        result
    }

    /// `DCM2_g_node::store_all_bonds_h_node_query(g, query, stack, null)` (0x5ea6c0): the count of the bonds of the
    /// full list +168 of `g` for which `query` is true. The bond of an identity (bit 0 of +296) counts only if the
    /// two bonds of its d node are passive. A partner with the same identity class (+144) as `g`, if the class is
    /// more than 0, does not count. O(b).
    fn count_bonds_h_node_query(&self, g: Id<GNode>, query: impl Fn(Id<Bond>) -> bool) -> usize {
        let class = self.g_nodes[g].identity_class;
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .filter(|&h| {
                let d = self.bonds[h].d_node;
                self.d_nodes[d].flags & D_IDENTITY == 0 || self.d_both_passive(d)
            })
            .filter(|&h| query(h))
            .filter(|&h| class <= 0 || self.g_nodes[self.partner(h)].identity_class != class)
            .count()
    }

    /// `DCM2_hn_is_patt2d::is_true(h)` (0x7ae910): an active bond of a star d node of a 2D pattern star. O(1).
    fn hn_is_patt2d(&self, h: Id<Bond>) -> bool {
        !self.bonds[h].passive && self.pattern_2d_star_of_d(self.bonds[h].d_node).is_some()
    }

    /// The active bonds of `g` (the first active count of +168) whose d node has the type `kind`: the count of
    /// `DCM2_g_node::store_all_active(kind, stack, skip)` (0x5ea880) without the bond of `skip`. O(b).
    ///
    /// # Panics
    ///
    /// For an active bond of an identity (bit 0 of +296), whose query goes on to its partner: task B.4.
    fn active_bonds_of_kind(&self, g: Id<GNode>, kind: ConstraintKind, skip: Option<Id<DNode>>) -> Vec<Id<Bond>> {
        let class = self.g_nodes[g].identity_class;
        let mut result = Vec::new();
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(d) == skip {
                continue;
            }
            let pair_active = self.bonds[h].pair.is_some_and(|pair| !self.bonds[pair].passive);
            assert!(
                self.d_nodes[d].flags & D_IDENTITY == 0 || !pair_active,
                "store_all_active (0x5ea880) through an identity in the pre-resolve of the 2D patterns comes with \
                 task B.4"
            );
            if self.d_nodes[d].kind == kind && (class <= 0 || self.g_nodes[self.partner(h)].identity_class != class) {
                result.push(h);
            }
        }
        result
    }

    /// `patt2d_preproc_spider(sys_dims, a2)` (0x8672e0). O(d·b).
    ///
    /// For the first star d node of each 2D pattern star (status not 14), a goth node with a type bit of 0x40F and one
    /// bond of `DCM2_hn_is_patt2d` gets the count of `DCM2_hn_is_CCPPT_act` (0x86d470): the active bonds of the types
    /// 2, 4, 5, 6, and 7. A count that is not 0 starts the spider (decompiled line 127). At the end, the function
    /// calls `prune_identity` of the partition.
    ///
    /// # Panics
    ///
    /// For the spider of a goth node with such a bond: task B.4.
    fn patt2d_preproc_spider(&mut self, p: Id<Partition>) {
        if self.d_lists[self.partitions[p].system_dimensions].is_empty() {
            return;
        }
        for (_, star) in self.first_live_2d_star_d_nodes(p) {
            let goth = self.star_goth(star);
            if self.geometry(goth).type_bit & PLAIN_GEOMETRY == 0 {
                continue;
            }
            if self.count_bonds_h_node_query(goth, |h| self.hn_is_patt2d(h)) != 1 {
                continue;
            }
            let ccppt = self.count_bonds_h_node_query(goth, |h| {
                !self.bonds[h].passive && matches!(self.d_nodes[self.bonds[h].d_node].kind.0, 2 | 4..=7)
            });
            assert!(
                ccppt == 0,
                "the spider of patt2d_preproc_spider (0x8672e0, decompiled line 127) comes with task B.4"
            );
        }
        let _ = self.prune_identity(p);
    }

    /// The test of the other star d nodes on a goth node (0x86a6e0, decompiled lines 631 thru 700). O(d·b).
    ///
    /// For each star d node d2 (+536 of its star) of the system dimension list with a status that is not 14, the
    /// other active PATT2D_INT bonds of its goth node can make a star d node equivalent (`equivalent_to`, then the
    /// status 14).
    ///
    /// # Panics
    ///
    /// For an other star d node of a 2D pattern star on the goth node: task B.4.
    fn pre_resolve_2d_other_star_test(&self, p: Id<Partition>) {
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].system_dimensions) {
            let Some(star) = self.pattern_2d_star_of_d(d) else {
                continue;
            };
            if self.d_status(d) == PRUNED || self.star_d_nodes(star)[1] != d {
                continue;
            }
            let goth = self.star_goth(star);
            let others = self
                .active_bonds_of_kind(goth, ConstraintKind::PATT2D_INT, None)
                .into_iter()
                .map(|h| self.bonds[h].d_node)
                .filter(|&x| x != d && self.pattern_2d_star_of_d(x).is_some())
                .count();
            assert!(
                others == 0,
                "the equivalent star d nodes of a goth node (0x86a6e0, decompiled line 671) come with task B.4"
            );
        }
    }

    /// `patt2d_preproc_eq_dis2(sys_dims)` (0x8657a0): it returns if the list is empty or the global data has no
    /// EQUAL_DISTANCE (+60). The port keeps no counter for the type 13. O(d).
    ///
    /// # Panics
    ///
    /// For an EQUAL_DISTANCE d node in the dimension list or the system dimension list: task B.4.
    fn patt2d_preproc_eq_dis2(&self, p: Id<Partition>) {
        let partition = &self.partitions[p];
        for list in [partition.dimensions, partition.system_dimensions] {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                assert!(
                    self.d_nodes[d].kind != ConstraintKind::EQUAL_DISTANCE,
                    "patt2d_preproc_eq_dis2 (0x8657a0) with an EQUAL_DISTANCE comes with task B.4"
                );
            }
        }
    }

    /// `patt2d_preproc_spider_symmetries(sys_dims)` (0x867930). O(d·b).
    ///
    /// For the first star d node of each 2D pattern star (status not 14), a goth node with a type bit of 0x407 and one
    /// bond of `DCM2_hn_is_patt2d` gets `store_all_bonds(40)` (0x5ecc80). A bond of the type 40 starts the work of the pass
    /// (decompiled line 86).
    ///
    /// # Panics
    ///
    /// For a bond of the type 40 on such a goth node: task B.4.
    fn patt2d_preproc_spider_symmetries(&self, p: Id<Partition>) {
        for (_, star) in self.first_live_2d_star_d_nodes(p) {
            let goth = self.star_goth(star);
            if self.geometry(goth).type_bit & SYMMETRY_GEOMETRY == 0 {
                continue;
            }
            if self.count_bonds_h_node_query(goth, |h| self.hn_is_patt2d(h)) != 1 {
                continue;
            }
            let any = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[goth].bonds)
                .into_iter()
                .any(|h| self.d_nodes[self.bonds[h].d_node].kind == TYPE_40);
            assert!(
                !any,
                "the symmetries of patt2d_preproc_spider_symmetries (0x867930, decompiled line 86) come with task B.4"
            );
        }
    }

    /// The DISTANCE test of each goth node (0x86a6e0, decompiled lines 757 thru 901). O(d·b).
    ///
    /// For the first star d node of each 2D pattern star (status not 14), a goth node with one bond of
    /// `DCM2_hn_is_patt2d` gets `store_all_active(DISTANCE)`. A DISTANCE with a class number can prune it (status
    /// 14).
    ///
    /// # Panics
    ///
    /// For an active DISTANCE on such a goth node: task B.4.
    fn pre_resolve_2d_distance_test(&self, p: Id<Partition>) {
        for (_, star) in self.first_live_2d_star_d_nodes(p) {
            let goth = self.star_goth(star);
            if self.count_bonds_h_node_query(goth, |h| self.hn_is_patt2d(h)) != 1 {
                continue;
            }
            assert!(
                self.active_bonds_of_kind(goth, ConstraintKind(0), None).is_empty(),
                "the DISTANCE of a goth node in DCM2_pre_resolve_2d_patterns (0x86a6e0, decompiled line 818) comes \
                 with task B.4"
            );
        }
    }

    /// The common test of `patt2d_preproc_reshuffle_lp_cois` (0x868f40) and `patt2d_preproc_prune_line_patt2d_points`
    /// (0x8687c0). O(d·b).
    ///
    /// For the first star d node of each 2D pattern star (slot 144 of the star gets the flag), a goth node that is a
    /// point gets `store_all_active(COINCIDENT)`. A COINCIDENT to a line starts the work of the pass. The second pass
    /// also reads the multipliers of the PATTERNED_2D d node (slot 26 of its data), which has no side effect.
    ///
    /// # Panics
    ///
    /// For an active COINCIDENT on such a goth node, and for a goth node that is not a point (the port did not read
    /// that branch): task B.4.
    fn patt2d_coincident_test(&self, p: Id<Partition>, name: &str) {
        let mut flagged: Vec<Id<GNode>> = Vec::new();
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].system_dimensions) {
            let Some(star) = self.pattern_2d_star_of_d(d) else {
                continue;
            };
            if flagged.contains(&star) {
                continue;
            }
            flagged.push(star);
            let goth = self.star_goth(star);
            assert!(
                self.geometry(goth).kind == crate::model::kinds::GeometryKind::POINT,
                "a goth node that is not a point in {name} comes with task B.4"
            );
            assert!(
                self.active_bonds_of_kind(goth, ConstraintKind::COINCIDENT, None)
                    .is_empty(),
                "the COINCIDENT of a goth node in {name} comes with task B.4"
            );
        }
    }

    /// `DCM2_patt2d_g_node::values_dimensioned(null, null)` (0x7a9cc0): `true` if one of the first (active
    /// count) radius bonds of `g` has an r node of the type 28 or 29. O(r).
    #[must_use]
    pub fn pattern_2d_values_dimensioned(&self, g: Id<GNode>) -> bool {
        let Some(list) = self.g_nodes[g].radius_bonds else {
            return false;
        };
        let count = usize::try_from(self.g_nodes[g].radius_bond_counts.0[0]).unwrap_or(0);
        nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
            .into_iter()
            .take(count)
            .any(|h| matches!(self.r_nodes[self.radius_bonds[h].r_node].kind.0, 28 | 29))
    }

    /// `patt2d_preproc_prune_dist_to_patt2d_value(unknown_list, sys_radii)` (0x866e10): a 2D pattern node of
    /// `unknown_list` with no value of a step (`values_dimensioned`) gets `num_dists`. O(n·r).
    ///
    /// # Panics
    ///
    /// For a 2D pattern node with no step: task B.4.
    fn patt2d_preproc_prune_dist_to_patt2d_value(&self, p: Id<Partition>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if self.g_nodes[g].pattern_2d.is_none() {
                continue;
            }
            assert!(
                self.pattern_2d_values_dimensioned(g),
                "num_dists of patt2d_preproc_prune_dist_to_patt2d_value (0x866e10) comes with task B.4"
            );
        }
    }

    /// `pre_resolvable_type(g)` (0x864e20): a geometry (type bit not in 0xA703800) that is not fixed or frozen (+140
    /// more than 1), not dragged directly, with no active radius bond, with no set, with a resolving bias that is not
    /// 2, and with a type bit of 0x40F. O(1).
    fn pre_resolvable_type(&self, g: Id<GNode>) -> bool {
        let type_bit = self.geometry(g).type_bit;
        let node = &self.g_nodes[g];
        // The unsigned test +140 <= 1 of the original.
        if type_bit & NOT_GEOMETRY != 0 || (node.fixed.0 as u32) <= 1 || self.being_dragged_directly(g, false) {
            return false;
        }
        if node.radius_bonds.is_some() && node.radius_bond_counts.0[0] > 0 {
            return false;
        }
        if self.my_set(g).is_some() || self.resolving_bias_kind(g) == 2 {
            return false;
        }
        type_bit & PLAIN_GEOMETRY != 0
    }

    /// The loop of `unknown_list` in 0x86a6e0 (decompiled lines 1164 thru 1767). The result is the stacks of the
    /// bonds to passify, of the d nodes and of the g nodes to pre-resolve (each in the sequence of the calls), and the
    /// 2D pattern nodes (the oldest first). O(n·b).
    ///
    /// Each node loses the bit 0x8000 of +488. A 2D pattern node goes on its stack. A pre-resolvable node
    /// ([`Self::pre_resolvable_type`]) with one active bond of a 2D star d node (d) is the goth node of its star if
    /// it is not the gact node. Its other active bonds go on a stack of hangoffs. With no hangoff,
    /// `can_pre_resolve_hangoffs` gives `true`, and the stacks get, in the sequence of the calls: the bond 1 of +528,
    /// the bond 2 of d, the bond 1 of +544, then d, +528, +544, then the node and its star.
    ///
    /// `resolve_singular_subsystems` (0x637b50) is `true`: the manager globals byte +251 is 0, the model box is null,
    /// and the mode is not 4 or 5. Thus the test of the parallel references does not run.
    ///
    /// A node with a second active bond of a 2D star d node goes to the next node (decompiled line 1224).
    ///
    /// # Panics
    ///
    /// For a localised mode (4 or 5) and for a goth node with a hangoff: task B.4.
    fn pre_resolve_2d_hangoffs(&mut self, p: Id<Partition>) -> PreResolveStacks {
        let mut stacks = PreResolveStacks::default();
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            self.g_nodes[g].flags &= !PRE_RESOLVED_FLAG;
            if self.g_nodes[g].pattern_2d.is_some() {
                stacks.patterns.push(g);
                continue;
            }
            if !self.pre_resolvable_type(g) {
                continue;
            }
            let (stars, hangoffs): (Vec<Id<Bond>>, Vec<Id<Bond>>) = self
                .active_bonds(g)
                .into_iter()
                .partition(|&h| self.pattern_2d_star_of_d(self.bonds[h].d_node).is_some());
            let Some(&h) = stars.first() else {
                continue;
            };
            assert!(
                !matches!(self.partitions[p].mode, 4 | 5),
                "resolve_singular_subsystems (0x637b50) in a localised mode comes with task B.4"
            );
            if stars.len() > 1 {
                continue;
            }
            let d = self.bonds[h].d_node;
            let star = self.pattern_2d_star_of_d(d).expect("a 2D star d node");
            if g == self.star_gact(star) {
                continue;
            }
            assert!(
                hangoffs.is_empty(),
                "can_pre_resolve_hangoffs (0x8680c0) with a hangoff comes with task B.4"
            );
            let [first, _, third] = self.star_d_nodes(star);
            let pair = self.bonds[self.d_nodes[d].bonds[0]]
                .pair
                .expect("a star d node has two bonds");
            stacks
                .bonds
                .extend([self.d_nodes[first].bonds[0], pair, self.d_nodes[third].bonds[0]]);
            stacks.d_nodes.extend([d, first, third]);
            stacks.g_nodes.extend([g, star]);
        }
        stacks
    }

    /// `DCM2_do_pre_resolve(d)` (0x861690). O(1).
    ///
    /// A status that is not 14, 15, or 4 becomes 11 (slot 29). Then a d node of the system dimension list (+144) goes
    /// to the head of `pre_res_sys_dim_list` (+128), and a d node of the dimension list (+104) to the head of
    /// `pre_res_dim_list` (+120). Each other d node stays.
    pub fn do_pre_resolve_d(&mut self, d: Id<DNode>) {
        let status = self.d_status(d);
        if !matches!(status, PRUNED | REDUNDANT | NOT_ACTIVE) {
            self.set_d_status(d, PRE_RESOLVED);
        }
        let p = self.partition_of_d(d);
        let list = self.d_nodes[d].links.list_field();
        let partition = &self.partitions[p];
        let target = if list == Some(partition.system_dimensions) {
            partition.pre_res_system_dimensions
        } else if list == Some(partition.dimensions) {
            partition.pre_res_dimensions
        } else {
            return;
        };
        move_to_list(&mut self.d_nodes, &mut self.d_lists, d, Some(target), None);
    }

    /// `DCM2_do_pre_resolve(g, false)` (0x8615e0). O(1).
    ///
    /// Slot 29 writes the status 11. The node goes to the head of `resolved_list` (+72). Its sequence number (+320)
    /// becomes the plan counter (+2524) of the partition, and the counter increases by 1. The bit 0x8000 of +488 is
    /// set. `debug_plot` has no effect.
    pub fn do_pre_resolve_g(&mut self, g: Id<GNode>) {
        let p = self.partition_of(g);
        self.set_node_status(g, PRE_RESOLVED);
        let resolved = self.partitions[p].resolved;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(resolved), None);
        let counter = self.partitions[p].plan_counter;
        self.partitions[p].plan_counter = counter + 1;
        let node = &mut self.g_nodes[g];
        node.flags |= PRE_RESOLVED_FLAG;
        node.sequence = counter;
    }

    /// The loop of lines 1797 thru 1865 of 0x86a6e0: each d node of the dimension list (+104) whose two ends have the
    /// bit 0x8000 of +488 goes on a stack. Then `DCM2_do_pre_resolve(d)` of each, the last one first. O(d).
    fn pre_resolve_dimensions_between_pre_resolved(&mut self, p: Id<Partition>) {
        let dimensions = self.partitions[p].dimensions;
        let stack: Vec<Id<DNode>> = nodes_of(&self.d_nodes, &self.d_lists, dimensions)
            .into_iter()
            .filter(|&d| {
                self.d_nodes[d]
                    .bonds
                    .iter()
                    .all(|&h| self.g_nodes[self.bonds[h].g_node].flags & PRE_RESOLVED_FLAG != 0)
            })
            .collect();
        for d in stack.into_iter().rev() {
            self.do_pre_resolve_d(d);
        }
    }

    /// `patt2d_preres_exts(list)` (0x864eb0): each PATTERNED_2D d node of `list` (slot 214) goes on a stack, then
    /// `DCM2_do_pre_resolve(d)` of each, the last one first. O(d).
    fn patt2d_preres_exts(&mut self, list: Id<crate::model::list::NodeList<DNode>>) {
        let stack: Vec<Id<DNode>> = nodes_of(&self.d_nodes, &self.d_lists, list)
            .into_iter()
            .filter(|&d| self.patterned_2d_d(d).is_some())
            .collect();
        for d in stack.into_iter().rev() {
            self.do_pre_resolve_d(d);
        }
    }

    /// `DCM2_do_pre_res_patt2d_g(g)` (0x866140). O(r) in the radius bonds of `g`.
    ///
    /// 1. `DCM2_do_pre_resolve(g, false)`. With no radius list (+176) the function returns.
    /// 2. `patt2d_preproc_prune_rigid_patt2d_vals(g)` (0x865cd0): it does nothing if no active r node has the
    ///    rigidity bit (+232 bit 0).
    /// 3. The active radius bonds: an r node of the type 28 goes on the stack A, each other on the stack B.
    /// 4. A stack of one node or less: each node, the last one first, gets the status 11. Else its type gets the
    ///    status 2 in the full radius list. With the stack A not more than 1 and the stack B not more than 1, the
    ///    function returns.
    ///
    /// # Panics
    ///
    /// For a rigid step (`prune_rigid_patt2d_vals`): task B.4.
    pub fn do_pre_res_patt2d_g(&mut self, g: Id<GNode>) {
        self.do_pre_resolve_g(g);
        let Some(list) = self.g_nodes[g].radius_bonds else {
            return;
        };
        let count = usize::try_from(self.g_nodes[g].radius_bond_counts.0[0]).unwrap_or(0);
        let active: Vec<_> = nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
            .into_iter()
            .take(count)
            .map(|h| self.radius_bonds[h].r_node)
            .collect();
        assert!(
            active.iter().all(|&r| !self.r_nodes[r].rigid),
            "patt2d_preproc_prune_rigid_patt2d_vals (0x865cd0) with a rigid step comes with task B.4"
        );
        let (first, second): (Vec<_>, Vec<_>) = active
            .into_iter()
            .partition(|&r| self.r_nodes[r].kind == ConstraintKind::PATTERN_2D_VALUE_1);
        let k = status_slot(self.globals.apply_state.0);
        let mut many = [true, true];
        for (i, stack) in [first, second].into_iter().enumerate() {
            if stack.len() <= 1 {
                for &r in stack.iter().rev() {
                    self.r_nodes[r].s_status[k] = PRE_RESOLVED;
                }
                many[i] = false;
            }
        }
        if many == [false, false] {
            return;
        }
        for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list) {
            let r = self.radius_bonds[h].r_node;
            let kind = self.r_nodes[r].kind;
            if (kind == ConstraintKind::PATTERN_2D_VALUE_1 && many[0])
                || (kind == ConstraintKind::PATTERN_2D_VALUE_2 && many[1])
            {
                self.r_nodes[r].s_status[k] = UNDER_DEFINED;
            }
        }
    }

    /// `DCM2_idimension_system::replace_2d_patterns()` (0x7aaf70). O(n·b).
    ///
    /// 1. Each 2D pattern node of `resolved_list` (+72) from the head goes on a stack. The function takes them from
    ///    the stack, the last one first.
    /// 2. Each bond of the full list +168 of the node: a d node with the status 11 or two passive bonds goes to the
    ///    next bond. The partner of a d node of a different type than 6 gets slot 144 (`patt2d_star`). A null result
    ///    puts the other bond of the d node on the stack of the passify, and the d node gets the status 11.
    /// 3. With no star of step 2, the r nodes of the active radius bonds passify their ap nodes (+128). The r nodes of
    ///    the port have no ap node.
    /// 4. At the end, the stack of the passify, the last bond first (decompiled line 2401).
    ///
    /// Measured with `gdb` in `p4_pattern_2d`: the two internal links (63) get the status 11, the newest first, and
    /// their bonds on the references become passive, the oldest first.
    ///
    /// # Panics
    ///
    /// For a d node of the type 6 on a 2D pattern node (decompiled line 482), and for a partner that is a 2D pattern
    /// star (the replace of lines 594 thru 2380): task B.4.
    pub fn replace_2d_patterns(&mut self, p: Id<Partition>) {
        let resolved = self.partitions[p].resolved;
        let patterns: Vec<Id<GNode>> = nodes_of(&self.g_nodes, &self.g_lists, resolved)
            .into_iter()
            .filter(|&g| self.geometry(g).kind == crate::model::kinds::GeometryKind::PATTERN_2D)
            .collect();
        let mut passify = Vec::new();
        for g in patterns.into_iter().rev() {
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                let d = self.bonds[h].d_node;
                if self.d_status(d) == PRE_RESOLVED || self.d_both_passive(d) {
                    continue;
                }
                assert!(
                    self.d_nodes[d].kind != ConstraintKind::COINCIDENT,
                    "a COINCIDENT on a 2D pattern node in replace_2d_patterns (0x7aaf70, decompiled line 482) comes \
                     with task B.4"
                );
                let pair = self.bonds[h].pair.expect("a d node has two bonds");
                let partner = self.bonds[pair].g_node;
                let star = self.g_nodes[partner].star.as_ref().map(|data| data.kind);
                assert!(
                    star != Some(crate::system::star::StarKind::Pattern2d),
                    "the replace of a 2D pattern with its star in replace_2d_patterns (0x7aaf70, decompiled lines 594 \
                     thru 2380) comes with task B.4"
                );
                passify.push(pair);
                self.set_d_status(d, PRE_RESOLVED);
            }
        }
        for h in passify.into_iter().rev() {
            self.passify_bond(h);
        }
    }

    /// The moves of `prepare_for_resolve` (0x64eaf0, decompiled lines 161 and 162) and of `clean_up_nodes`
    /// (0x640850, lines 51 and 52): each d node of `pre_res_dim_list` (+120) goes to the head of the dimension list
    /// (+104), and each d node of `pre_res_sys_dim_list` (+128) to the head of the system dimension list (+144),
    /// the head first (`DCM2_node_list::move_to_list`, 0x730b20). Thus the sequence turns. O(d).
    pub fn move_pre_res_lists_back(&mut self, p: Id<Partition>) {
        let partition = &self.partitions[p];
        let moves = [
            (partition.pre_res_dimensions, partition.dimensions),
            (partition.pre_res_system_dimensions, partition.system_dimensions),
        ];
        for (from, to) in moves {
            while let Some(d) = self.d_lists[from].head() {
                move_to_list(&mut self.d_nodes, &mut self.d_lists, d, Some(to), None);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::model::kinds::ConstraintKind;
    use crate::model::list::nodes_of;
    use crate::system::edit::status_slot;
    use crate::system::patterns::pattern_2d::tests::patterned;

    #[test]
    fn the_other_active_bonds_go_before_the_bonds_of_the_2d_stars() {
        let (mut s, g, d) = patterned();
        s.activate(d);
        let star = s.patterned_2d_d(d).and_then(|data| data.star).expect("the star");
        let d1 = s.star_d_nodes(star)[0];
        let (own, star_bond) = (s.d_nodes[d].bonds[0], s.d_nodes[d1].bonds[0]);
        s.activate_bond(own);
        crate::model::list::move_to_head(&mut s.bonds, &mut s.bond_lists, star_bond);
        assert_eq!(s.active_bonds(g[2]), [star_bond, own]);
        s.move_patt2ds_to_tail_of_active(g[2]);
        assert_eq!(s.active_bonds(g[2]), [own, star_bond]);
    }

    /// The state of `p4_pattern_2d` after `DCM2_pre_resolve_2d_patterns`, measured with `gdb` at 0x64ebd3.
    #[test]
    fn the_pre_resolve_solves_the_star_of_the_moving_point_and_the_two_steps() {
        let (mut s, g, d) = patterned();
        for &x in &g[..3] {
            s.fix(x);
        }
        let main = s.main;
        s.initialise_nodes(main, false);
        let star = s.patterned_2d_d(d).and_then(|data| data.star).expect("the star");
        let [d1, d2, d3] = s.star_d_nodes(star);
        let system = s.partitions[main].system_dimensions;
        let before: Vec<_> = nodes_of(&s.d_nodes, &s.d_lists, system).into_iter().take(3).collect();
        assert_eq!(before, [d3, d2, d1], "the newest first");
        s.pre_resolve(main);
        let k = status_slot(s.globals.apply_state.0);
        let partition = &s.partitions[main];
        let pre_res_system = nodes_of(&s.d_nodes, &s.d_lists, partition.pre_res_system_dimensions);
        assert_eq!(pre_res_system, [d3, d1, d2]);
        assert_eq!(nodes_of(&s.d_nodes, &s.d_lists, partition.pre_res_dimensions), [d]);
        let resolved = nodes_of(&s.g_nodes, &s.g_lists, partition.resolved);
        assert_eq!(resolved, [g[4], star, g[3]]);
        let sequence: Vec<_> = resolved.iter().map(|&x| s.g_nodes[x].sequence).collect();
        assert_eq!(sequence, [3, 2, 1]);
        assert!(
            resolved
                .iter()
                .all(|&x| s.g_nodes[x].s_status[k] == 11 && s.g_nodes[x].flags & 0x8000 != 0)
        );
        let passive = [d1, d2, d3].map(|x| s.d_nodes[x].bonds.map(|h| s.bonds[h].passive));
        assert_eq!(passive, [[true, false], [false, true], [true, false]]);
        assert!([d1, d2, d3].iter().all(|&x| s.d_nodes[x].s_status[k] == 11));
        assert_eq!(s.d_nodes[d].s_status[k], 15, "REDUNDANT stays");
        let steps: Vec<_> = s.g_nodes[g[4]].app_r_nodes.clone();
        assert!(steps.iter().all(|&r| s.r_nodes[r].s_status[k] == 11));
        let links: Vec<_> = nodes_of(&s.d_nodes, &s.d_lists, system);
        assert!(
            links
                .iter()
                .all(|&x| s.d_nodes[x].kind == ConstraintKind::PATT2D_EQ_LINK)
        );
        // `replace_2d_patterns` (0x7aaf70): the links get the status 11, and their bonds on the references pass.
        let _ = s.app.take_log();
        s.replace_2d_patterns(main);
        assert!(links.iter().all(|&x| s.d_nodes[x].s_status[k] == 11));
        let passive: Vec<_> = links
            .iter()
            .map(|&x| s.d_nodes[x].bonds.map(|h| s.bonds[h].passive))
            .collect();
        assert_eq!(passive, [[false, true], [false, true]]);
        let ends: Vec<_> = links.iter().map(|&x| s.bonds[s.d_nodes[x].bonds[1]].g_node).collect();
        assert_eq!(ends, [g[1], g[0]], "the second bonds are on the references");
        assert!(s.app.take_log().is_empty());
        s.move_pre_res_lists_back(main);
        let back = nodes_of(&s.d_nodes, &s.d_lists, system);
        assert_eq!(back[..3], [d2, d1, d3], "the moves turn the sequence");
    }
}
