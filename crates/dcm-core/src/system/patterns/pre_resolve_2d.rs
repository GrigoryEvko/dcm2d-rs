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
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_head, move_to_list, nodes_of};
use crate::model::status::NodeStatus;
use crate::system::edit::status_slot;
use crate::system::nodes::{Bond, DNode, FixedState, GNode};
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
/// The bit 2 of the d node flags (+296): a d node between fixed geometries
const D_BETWEEN_FIXED: u32 = 2;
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

/// The local stacks of one goth node in the loop of `unknown_list` of 0x86a6e0 (`v374`, `v377`, and `v380`), each in
/// its push sequence. `can_pre_resolve_hangoffs` (0x8680c0) fills them first (its arguments `a4`, `a5`, and `a6`).
#[derive(Default, Debug)]
struct PreResolveBlock {
    /// The bonds to passify (`v380`)
    bonds: Vec<Id<Bond>>,
    /// The d nodes for `DCM2_do_pre_resolve(d)` (`v377`)
    d_nodes: Vec<Id<DNode>>,
    /// The g nodes for `DCM2_do_pre_resolve(g, false)` (`v374`)
    g_nodes: Vec<Id<GNode>>,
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
    /// 3. `patt2d_preproc_spider(sys_dims, false)`, the parametric part (lines 702 thru 746, only with a parametric
    ///    curve, global data +20), the test of the other star d nodes on each goth node (lines 631 thru 700), `eq_dis2`,
    ///    `prune_mid1`, `spider(sys_dims, true)`, `spider_symmetries`, the DISTANCE test of each goth node (lines 757
    ///    thru 901), `reshuffle_lp_cois`, `prune_line_patt2d_points`, `prune_dist_to_patt2d_value`, the loop of the
    ///    dimension list (lines 924 thru 1132, [`Self::pre_resolve_2d_prune_implied`]), and `patt2d_preres_LP_lines`
    ///    (0x869790). `patt2d_preres_LP_lines` reads only the stack of `prune_line_patt2d_points`, which is empty on
    ///    the path of the port (its work stops with a panic), thus it has no effect. Measured with `gdb` in the six
    ///    calls with a body in `x2_comsol_pattern`: the stack is empty.
    /// 4. The loop of `unknown_list` (lines 1164 thru 1767): [`Self::pre_resolve_2d_hangoffs`].
    /// 5. The passify of the bonds, `DCM2_do_pre_resolve(d)`, and `DCM2_do_pre_resolve(g, false)` of the three stacks.
    /// 6. `DCM2_do_pre_resolve(d)` of each d node of the dimension list with two pre-resolved ends,
    ///    `patt2d_preres_exts` on the dimension list and on the system dimension list,
    ///    [`Self::do_pre_res_patt2d_g`] of each 2D pattern node (the newest first), and the unprune of the stack of
    ///    the prune of step 3 (lines 1883 thru 1911, [`Self::unprune_implied_d_nodes`]).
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
        self.patt2d_preproc_spider(p, false);
        if self.partitions[p].global_data.parametrics != 0 {
            self.pre_resolve_2d_parametric_test(system_dimensions);
        }
        self.pre_resolve_2d_other_star_test(p);
        self.patt2d_preproc_eq_dis2(p);
        assert!(
            self.partitions[p].global_data.midstar_centres == 0,
            "patt2d_preproc_prune_mid1 (0x8651e0) with a MIDSTAR_CEN star d node comes with task B.4"
        );
        self.patt2d_preproc_spider(p, true);
        self.patt2d_preproc_spider_symmetries(p);
        self.pre_resolve_2d_distance_test(p);
        self.patt2d_coincident_test(p, "patt2d_preproc_reshuffle_lp_cois (0x868f40)");
        self.patt2d_coincident_test(p, "patt2d_preproc_prune_line_patt2d_points (0x8687c0)");
        self.patt2d_preproc_prune_dist_to_patt2d_value(p);
        let dimensions = self.partitions[p].dimensions;
        let (flagged, implied) = self.pre_resolve_2d_prune_implied(p);
        let stacks = self.pre_resolve_2d_hangoffs(p, &flagged);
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
        self.unprune_implied_d_nodes(&implied);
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
    /// 1. The spline part (lines 460 thru 574) runs only for a count of splines (global data +28) that is not 0. For
    ///    each star of `unknown_list` (slot 130, `star_node`) whose d node +528 is a star d node of a 2D pattern star
    ///    (slot 215), slot 58 (`spline_g_node_data`) of the node data of its gact node and of its goth node gives the
    ///    data of a spline. Only a gact node and a goth node that are two splines do more work.
    /// 2. Then, for each such star whose first star d node is not passive, a gact node of the types 2, 3, or 12 calls
    ///    `concentric_point`, which can make one more star d node.
    ///
    /// # Panics
    ///
    /// For a 2D pattern star between two splines (`same_attributes` and the spline dependees, task B.4), and for a gact
    /// node of the types 2, 3, or 12 (task B.4).
    fn pre_resolve_2d_concentric_test(&self, p: Id<Partition>) {
        let spline = |g: Id<GNode>| self.geometry(g).spline.is_some();
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            let Some(kind) = self.g_nodes[g].star.as_ref().map(|data| data.kind) else {
                continue;
            };
            if kind != crate::system::star::StarKind::Pattern2d {
                continue;
            }
            assert!(
                !(spline(self.star_gact(g)) && spline(self.star_goth(g))),
                "the spline part of DCM2_pre_resolve_2d_patterns (0x86a6e0, decompiled lines 460 thru 574) comes with \
                 task B.4"
            );
        }
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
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

    /// The parametric part of 0x86a6e0 (lines 702 thru 746), for a count of parametrics (global data) that is not 0.
    /// O(d) in `system_dimensions`.
    ///
    /// Each d node of the list that is not passive (slot 106) and is a star d node of a 2D pattern star (slot 215)
    /// reads the gact node and the goth node of its star. Only a gact node and a goth node that are two regenerated
    /// parametrics (`a_regenerated_parametric(false)`) do more work: `valid_parametric_patt2d` and the prune of the
    /// star d node with the status 14.
    ///
    /// # Panics
    ///
    /// For a 2D pattern star between two regenerated parametrics: task B.4.
    fn pre_resolve_2d_parametric_test(&self, system_dimensions: Id<NodeList<DNode>>) {
        for d in nodes_of(&self.d_nodes, &self.d_lists, system_dimensions) {
            if self.d_both_passive(d) {
                continue;
            }
            let Some(star) = self.pattern_2d_star_of_d(d) else {
                continue;
            };
            assert!(
                !(self.a_regenerated_parametric(self.star_gact(star), false)
                    && self.a_regenerated_parametric(self.star_goth(star), false)),
                "the parametric part of DCM2_pre_resolve_2d_patterns (0x86a6e0, decompiled lines 702 thru 746) comes \
                 with task B.4"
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
        self.bonds_h_node_query(g, query).len()
    }

    /// The stack of `DCM2_g_node::store_all_bonds_h_node_query(g, query, stack, null)` (0x5ea6c0) in its push
    /// sequence: the bonds of [`Self::count_bonds_h_node_query`], in the sequence of the list +168. The original reads
    /// the stack from the top, thus the last bond first. O(b).
    fn bonds_h_node_query(&self, g: Id<GNode>, query: impl Fn(Id<Bond>) -> bool) -> Vec<Id<Bond>> {
        let class = self.g_nodes[g].identity_class;
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .filter(|&h| {
                let d = self.bonds[h].d_node;
                self.d_nodes[d].flags & D_IDENTITY == 0 || self.d_both_passive(d)
            })
            .filter(|&h| query(h))
            .filter(|&h| class <= 0 || self.g_nodes[self.partner(h)].identity_class != class)
            .collect()
    }

    /// `DCM2_hn_is_patt2d::is_true(h)` (0x7ae910): an active bond of a star d node of a 2D pattern star. O(1).
    fn hn_is_patt2d(&self, h: Id<Bond>) -> bool {
        !self.bonds[h].passive && self.pattern_2d_star_of_d(self.bonds[h].d_node).is_some()
    }

    /// `DCM2_hn_is_CCPPT_act::is_true(h)` (0x86d470): an active bond of a d node of the types 2, 4, 5, 6, or 7
    /// (CONCENTRIC, PARALLEL, PERPENDICULAR, COINCIDENT, TANGENT). O(1).
    fn hn_is_ccppt_act(&self, h: Id<Bond>) -> bool {
        !self.bonds[h].passive && matches!(self.d_nodes[self.bonds[h].d_node].kind.0, 2 | 4..=7)
    }

    /// `DCM2_patt2d_star_d_node::equivalent_to(other)` (0x7aa2b0) of the star d nodes `s` and `other` of two 2D
    /// pattern stars: `true` if their PATTERNED_2D d nodes (+560 of the star of each second end, slot 144) have the
    /// same 2D pattern node (+312) and the same multipliers (slot 26 of their data, each for its own ends). O(1).
    fn patt2d_star_equivalent_to(&self, s: Id<DNode>, other: Id<DNode>) -> bool {
        let origin = |d: Id<DNode>| {
            let star = self
                .pattern_2d_star_of_d(d)
                .unwrap_or_else(|| panic!("equivalent_to (0x7aa2b0) of the d node {d:?}, not a 2D star d node"));
            self.g_nodes[star].star.as_ref().expect("the star has its data").origin
        };
        let [e1, e2] = [origin(s), origin(other)];
        let pattern = |e: Id<DNode>| {
            self.patterned_2d_d(e)
                .expect("the origin of a 2D star is PATTERNED_2D")
                .pattern
        };
        if pattern(e1) != pattern(e2) {
            return false;
        }
        let multipliers = |e: Id<DNode>| {
            let [a, b] = self.patterned_ends(e);
            self.signed_pattern_2d_multipliers(e, a, b)
        };
        multipliers(e1) == multipliers(e2)
    }

    /// The stack of `DCM2_g_node::store_all_active(kind, stack, skip)` (0x5ea880) in its push sequence: the active
    /// bonds of `g` (the first active count of +168) whose d node has the type `kind`, without the bond of `skip`. An
    /// identity bond (bit 0 of +296) with an active pair continues on its partner
    /// ([`Self::store_active_bonds_of_kind`]). O(n + b) in the identicals.
    fn active_bonds_of_kind(&self, g: Id<GNode>, kind: ConstraintKind, skip: Option<Id<DNode>>) -> Vec<Id<Bond>> {
        let mut result = Vec::new();
        self.store_active_bonds_of_kind(g, kind, skip, &mut result);
        result
    }

    /// `patt2d_preproc_spider(sys_dims, prune)` (0x8672e0): the CCPPT constraints of the copies of a 2D pattern
    /// between their originals. O(d·b²).
    ///
    /// 1. For the first star d node S1 of each 2D pattern star in the system dimension list (status not 14), a goth
    ///    node with a type bit of 0x40F and one bond of `DCM2_hn_is_patt2d` gives its bonds of
    ///    [`Self::hn_is_ccppt_act`], from the top of the stack ([`Self::spider_bond`] for each one).
    /// 2. At the end, `prune_identity` of the partition.
    ///
    /// The original reads the status of each d node of the list when it gets to it. The port reads the star d nodes
    /// first ([`Self::first_live_2d_star_d_nodes`]). The two agree, because the loop prunes only CCPPT d nodes, and
    /// a new d node goes to the head of the list, which the loop has passed.
    ///
    /// Measured with `gdb` at the step 801 of `x2_comsol_pattern`: the first call (`prune` false) makes two
    /// COINCIDENT d nodes, and the second call prunes 12 d nodes with the status 14.
    fn patt2d_preproc_spider(&mut self, p: Id<Partition>, prune: bool) {
        let system_dimensions = self.partitions[p].system_dimensions;
        if self.d_lists[system_dimensions].is_empty() {
            return;
        }
        for (s1, star) in self.first_live_2d_star_d_nodes(p) {
            let goth = self.star_goth(star);
            if self.geometry(goth).type_bit & PLAIN_GEOMETRY == 0 {
                continue;
            }
            if self.count_bonds_h_node_query(goth, |h| self.hn_is_patt2d(h)) != 1 {
                continue;
            }
            let ccppt = self.bonds_h_node_query(goth, |h| self.hn_is_ccppt_act(h));
            for &h in ccppt.iter().rev() {
                self.spider_bond(p, h, s1, star, prune);
            }
        }
        let _ = self.prune_identity(p);
    }

    /// The loop body of [`Self::patt2d_preproc_spider`] (0x867548 thru 0x867915) for the CCPPT bond `h` of the goth
    /// node of `star`, whose first star d node is `s1`, in the partition `p`. O(b²) in the bonds of the partner and of
    /// the gact nodes, plus the update of the type classes.
    ///
    /// 1. The partner P of `h` must have a type bit of 0x40F, and the d node C of `h` must not be between fixed
    ///    geometries (bit 2 of +296) and not passive (slot 106).
    /// 2. The active PATT2D_INT bonds of P (`store_all_active`, from the top of the stack): the d node S2 of a bond
    ///    must be a star d node of a 2D pattern star, the identity class (+144) of its goth node must be the class of
    ///    P and more than 0, and S2 must be `equivalent_to` S1 ([`Self::patt2d_star_equivalent_to`]).
    /// 3. Then the gact node A2 of the star of S2 looks for a bond to the gact node A1 of `star` with the type of C.
    ///    It reads its active bonds from the head, and stops at the first bond of a 2D star d node.
    /// 4. With `prune`, such a bond prunes C (slot 58, `DCM2_d_node::prune(14)` with +288 null). Without `prune` and
    ///    with no such bond, `make_constraint(A2, A1, type of C, system dimension list, null, true, null, true,
    ///    NOT_SPECIFIED, 3, false)` (0x5f0ff0) makes the d node, and its two bonds go to the heads of their lists.
    ///
    /// Measured with `gdb` at the step 801 of `x2_comsol_pattern`: in each of the two calls of `make_constraint`,
    /// `DCM2_d_node::initialise` (0x414740) calls slot 210 (`update_type_classes(true, true)`) at 0x414859. The port
    /// calls [`Self::update_type_classes_of_new_d`] after `make_constraint` and before the moves of the bonds.
    fn spider_bond(&mut self, p: Id<Partition>, h: Id<Bond>, s1: Id<DNode>, star: Id<GNode>, prune: bool) {
        let list = self.partitions[p].system_dimensions;
        let partner = self.partner(h);
        if self.geometry(partner).type_bit & PLAIN_GEOMETRY == 0 {
            return;
        }
        let c = self.bonds[h].d_node;
        if self.d_nodes[c].flags & D_BETWEEN_FIXED != 0 || self.d_both_passive(c) {
            return;
        }
        let kind = self.d_nodes[c].kind;
        let class = self.g_nodes[partner].identity_class;
        let stars = self.active_bonds_of_kind(partner, ConstraintKind::PATT2D_INT, None);
        for &h2 in stars.iter().rev() {
            let s2 = self.bonds[h2].d_node;
            let Some(star2) = self.pattern_2d_star_of_d(s2) else {
                continue;
            };
            let class2 = self.g_nodes[self.star_goth(star2)].identity_class;
            if class2 <= 0 || class2 != class || !self.patt2d_star_equivalent_to(s2, s1) {
                continue;
            }
            let a1 = self.star_gact(star);
            let a2 = self.star_gact(star2);
            let existing = self
                .active_bonds(a2)
                .into_iter()
                .take_while(|&b| self.pattern_2d_star_of_d(self.bonds[b].d_node).is_none())
                .any(|b| self.partner(b) == a1 && self.d_nodes[self.bonds[b].d_node].kind == kind);
            if existing {
                if prune {
                    self.prune_without_t_nodes(c, NodeStatus::Pruned);
                }
            } else if !prune {
                let d = self.make_constraint(a2, a1, kind, list);
                self.update_type_classes_of_new_d(p, d);
                for b in self.d_nodes[d].bonds {
                    move_to_head(&mut self.bonds, &mut self.bond_lists, b);
                }
            }
        }
    }

    /// The test of the other star d nodes on a goth node (0x86a6e0, decompiled lines 631 thru 700). O(d·b).
    ///
    /// For each star d node S (+536 of its star) of the system dimension list with a status that is not 14, at the
    /// time of the visit:
    ///
    /// 1. The active PATT2D_INT bonds of its goth node G (`store_all_active`), from the top of the stack, give their
    ///    star d nodes S2 (slot 215) other than S.
    /// 2. The identity class (+144) of the goth node of S2 must be the class of G and more than 0, and S2 must be
    ///    `equivalent_to` S ([`Self::patt2d_star_equivalent_to`]).
    /// 3. Then, if the gact node of S2 has the identity class of the gact node A of S (more than 0), slot 58 of S2
    ///    with the status 14 prunes the full star of S2 ([`Self::prune_2d_star_d_node`]). Else two fixed gact nodes
    ///    (+140 is 0) need `DCM2_geometries_coincident` (0x5c4ab0) with the resolutions +88 and +96 of A.
    ///
    /// The original reads the count of the parametric curves (+20 of the global data, the object +56 of the first end
    /// of the head of the list) at decompiled line 629. With a count that is not 0, the parametric part (lines 702
    /// thru 746) comes first, and the body stops with a panic before this function. Measured with `gdb` at the six
    /// calls with a body in `x2_comsol_pattern`: the count is 0.
    ///
    /// Measured with `gdb` at the step 801 of `x2_comsol_pattern`: two star d nodes are equivalent, their gact nodes
    /// have the same class, and slot 58 is `DCM2_star_d_node::prune` with slot 367 `DCM2_rigid_star_node::prune_whole`.
    ///
    /// # Panics
    ///
    /// For two fixed gact nodes of different classes (the coincident test at 0x86c428): task B.4.
    fn pre_resolve_2d_other_star_test(&mut self, p: Id<Partition>) {
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].system_dimensions) {
            let Some(star) = self.pattern_2d_star_of_d(d) else {
                continue;
            };
            if self.d_status(d) == PRUNED || self.star_d_nodes(star)[1] != d {
                continue;
            }
            let goth = self.star_goth(star);
            let gact = self.star_gact(star);
            let class = self.g_nodes[goth].identity_class;
            let stack = self.active_bonds_of_kind(goth, ConstraintKind::PATT2D_INT, None);
            for &h in stack.iter().rev() {
                let s2 = self.bonds[h].d_node;
                let star2 = self
                    .pattern_2d_star_of_d(s2)
                    .expect("a PATT2D_INT d node is a star d node of a 2D pattern star");
                if s2 == d {
                    continue;
                }
                let class2 = self.g_nodes[self.star_goth(star2)].identity_class;
                if class2 <= 0 || class2 != class || !self.patt2d_star_equivalent_to(s2, d) {
                    continue;
                }
                let gact2 = self.star_gact(star2);
                let gact_class = self.g_nodes[gact2].identity_class;
                if gact_class > 0 && gact_class == self.g_nodes[gact].identity_class {
                    self.prune_2d_star_d_node(s2, NodeStatus::Pruned);
                    continue;
                }
                assert!(
                    self.g_nodes[gact].fixed != FixedState::FIXED || self.g_nodes[gact2].fixed != FixedState::FIXED,
                    "DCM2_geometries_coincident of two fixed gact nodes in DCM2_pre_resolve_2d_patterns (0x86c428) \
                     comes with task B.4"
                );
            }
        }
    }

    /// `DCM2_star_d_node::prune(status)` (slot 58, 0x9caf90) of the star d node `s` of a 2D pattern star: slot 367 of
    /// the star ([`Self::prune_rigid_star_whole`]). The result of slot 58 is always `true`. O(1).
    fn prune_2d_star_d_node(&mut self, s: Id<DNode>, status: NodeStatus) {
        let star = self
            .pattern_2d_star_of_d(s)
            .unwrap_or_else(|| panic!("DCM2_star_d_node::prune (0x9caf90) of {s:?}, not a 2D star d node"));
        self.prune_rigid_star_whole(star, status);
    }

    /// `DCM2_rigid_star_node::prune_whole(status)` (0x931c50): slot 367 of a pattern star (the vtable 0xdffba0, read
    /// in the binary) and of a 2D pattern star. The result is `true` if the three star d nodes are
    /// pruned. O(1).
    ///
    /// Refer to [`Self::prune_star_whole`].
    ///
    /// # Panics
    ///
    /// If `star` is not a rigid star, and for the panics of [`Self::prune_star_whole`].
    pub(crate) fn prune_rigid_star_whole(&mut self, star: Id<GNode>, status: NodeStatus) -> bool {
        assert!(
            self.g_nodes[star].rigid_star.is_some(),
            "prune_whole (0x931c50) of a rigid star"
        );
        self.prune_star_whole(star, status)
    }

    /// `patt2d_preproc_eq_dis2(sys_dims)` (0x8657a0): the internal distances of an equal distance between the fixed
    /// masters of the copies of a 2D pattern. O(d·b·h) in the d nodes, the bonds, and the hes nodes.
    ///
    /// It returns if the system dimension list is empty or the global data has no EQUAL_DISTANCE (+60). Each d node S
    /// of the list from the head, read when the walk gets to it, that is a star d node of a 2D pattern star (slot
    /// 215), with a status that is not 14, and that is the second star d node of its star (+536): the goth node G of
    /// the star must be a point, and the gact node A must be fixed (+140 is 0). Then the stack of the active DISTANCE
    /// bonds of G (`store_all_active(DISTANCE)`), from its top: a bond whose d node D is not passive (slot 106) and has
    /// a class number (`class_number`), and whose partner has a fixed master M (`get_fixed_master(partner, S)`,
    /// [`Self::patt2d_fixed_master`]), gives the walk of all the hes nodes of the equal size of D (slot 77,
    /// `get_next_hes_all`). Each other d node D2 of the walk that is not passive, with fixed masters M1 and M2 of its two
    /// ends, gets slot 58 (`prune(14)`) if `| |M1 − M2| − |A − M| | ≤ L` (a NaN does not prune), with L the linear
    /// resolution (manager globals +88). The values are slot 50 (`point_value(true)`) in the present view.
    ///
    /// # Panics
    ///
    /// For a fixed master that is not a point, and for the panics of `prune_d_node`.
    fn patt2d_preproc_eq_dis2(&mut self, p: Id<Partition>) {
        let system_dimensions = self.partitions[p].system_dimensions;
        if self.d_lists[system_dimensions].is_empty() || self.partitions[p].global_data.equal_distances == 0 {
            return;
        }
        let linear = self.globals.resolutions.linear;
        for s in nodes_of(&self.d_nodes, &self.d_lists, system_dimensions) {
            let Some(star) = self.pattern_2d_star_of_d(s) else {
                continue;
            };
            if self.d_status(s) == PRUNED || self.star_d_nodes(star)[1] != s {
                continue;
            }
            let goth = self.star_goth(star);
            let gact = self.star_gact(star);
            if self.geometry(goth).kind != GeometryKind::POINT || self.g_nodes[gact].fixed != FixedState::FIXED {
                continue;
            }
            let a = self.patt2d_point_value(gact);
            let stack = self.active_bonds_of_kind(goth, ConstraintKind::DISTANCE, None);
            for &h in stack.iter().rev() {
                let d = self.bonds[h].d_node;
                if self.d_both_passive(d) || self.class_number(d) == 0 {
                    continue;
                }
                let Some(m) = self.patt2d_fixed_master(self.other_node(h), Some(s)) else {
                    continue;
                };
                let m = self.patt2d_point_value(m);
                let size = self
                    .equal_size_of_d(d)
                    .expect("a d node with a class number has an equal size (slot 77)");
                let hes = self.equal_size(size).hes.clone();
                for d2 in hes {
                    if d2 == d || self.d_both_passive(d2) {
                        continue;
                    }
                    let [h1, h2] = self.d_nodes[d2].bonds;
                    let Some(m1) = self.patt2d_fixed_master(self.bonds[h1].g_node, Some(s)) else {
                        continue;
                    };
                    let Some(m2) = self.patt2d_fixed_master(self.bonds[h2].g_node, Some(s)) else {
                        continue;
                    };
                    let l1 = (self.patt2d_point_value(m1) - self.patt2d_point_value(m2)).length();
                    let l2 = (a - m).length();
                    if (l1 - l2).abs() <= linear {
                        self.prune_d_node(d2, NodeStatus::Pruned);
                    }
                }
            }
        }
    }

    /// `get_fixed_master(g, S, null)` (0x865080): the gact node of the first 2D pattern star, from the top of the stack
    /// of the active PATT2D_INT bonds of `g` (`store_all_active`), whose goth node has the identity class of `g` (more
    /// than 0), whose star d node is equivalent to `s` (`equivalent_to`, if `s` is given), and whose gact node is fixed
    /// (+140 is 0). `None` if no star agrees. O(b) in the bonds of `g`.
    fn patt2d_fixed_master(&self, g: Id<GNode>, s: Option<Id<DNode>>) -> Option<Id<GNode>> {
        let class = self.g_nodes[g].identity_class;
        let stack = self.active_bonds_of_kind(g, ConstraintKind::PATT2D_INT, None);
        stack.iter().rev().find_map(|&h| {
            let s2 = self.bonds[h].d_node;
            let star = self
                .pattern_2d_star_of_d(s2)
                .expect("a PATT2D_INT d node is a star d node of a 2D pattern star");
            let goth_class = self.g_nodes[self.star_goth(star)].identity_class;
            if goth_class <= 0 || goth_class != class || s.is_some_and(|s| !self.patt2d_star_equivalent_to(s2, s)) {
                return None;
            }
            let master = self.star_gact(star);
            (self.g_nodes[master].fixed == FixedState::FIXED).then_some(master)
        })
    }

    /// Slot 50 (`point_value(true)`) of the point `g` in the present view. O(1).
    ///
    /// # Panics
    ///
    /// For a geometry that is not a point.
    fn patt2d_point_value(&self, g: Id<GNode>) -> d3u::geom::Vec2 {
        assert!(
            self.geometry(g).kind == GeometryKind::POINT,
            "point_value (slot 50) of a fixed master that is not a point in patt2d_preproc_eq_dis2 (0x8657a0) comes \
             with task B.4"
        );
        let view = self.bond_globals().view;
        self.bond_geometry(g).value(&view)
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
    /// point (the type +24 is 0) gets `store_all_active(COINCIDENT)`. A COINCIDENT to a line starts the work of the
    /// pass. The second pass also reads the multipliers of the PATTERNED_2D d node (slot 26 of its data), which has no
    /// side effect. A goth node of a different type goes to the next star (0x868f40 decompiled line 124, 0x8687c0 line
    /// 122). Measured with `gdb` at the step 801 of `x2_comsol_pattern`: the two passes make no constraint and prune
    /// nothing.
    ///
    /// # Panics
    ///
    /// For an active COINCIDENT on a goth node that is a point: task B.4.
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
            if self.geometry(goth).kind != crate::model::kinds::GeometryKind::POINT {
                continue;
            }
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

    /// The loop of the active dimensions in 0x86a6e0 (decompiled lines 924 thru 1132): the prune of each PARALLEL
    /// or CONCENTRIC that a COINCIDENT of two lines or a DISTANCE implies. The result is the d nodes that get the flag
    /// of the loop (`v384`, in the sequence of the list), which only `can_pre_resolve_hangoffs` (0x8680c0) reads.
    /// O(d·b).
    ///
    /// For each d node D of the dimension list (+104) that is not passive (slot 106), with the g node G1 of its first
    /// bond (+120) and the g node G2 of the pair bond (+64):
    ///
    /// 1. A COINCIDENT of two lines (the type +24 of the two geometries is 1): each of the active bonds of G1 (the
    ///    first active count of +168, from the head) to G2 whose d node is a PARALLEL goes on the stack of the prune.
    /// 2. A DISTANCE: `store_all_active(PARALLEL)` and then `store_all_active(CONCENTRIC)` of G1 fill one stack. From
    ///    the top of that stack, each bond to G2 goes on the stack of the prune.
    /// 3. If D put a bond on the stack of the prune, D gets the flag.
    ///
    /// At the end, the d node of each bond of the stack of the prune, from the top, gets slot 58 with the status 14
    /// ([`Self::prune_implied_d_node`]).
    ///
    /// Measured with `gdb` in `x2_comsol_pattern`: in each of the six calls with a body, the COINCIDENT of two lines
    /// puts one bond of their PARALLEL on the stack, and the stacks of the two active DISTANCE d nodes are empty.
    ///
    /// The second result is the stack of the prune in the push sequence. [`Self::unprune_implied_d_nodes`] reads it
    /// at the end of the 2D pre-resolve.
    fn pre_resolve_2d_prune_implied(&mut self, p: Id<Partition>) -> (Vec<Id<DNode>>, Vec<Id<Bond>>) {
        let mut stack: Vec<Id<Bond>> = Vec::new();
        let mut flagged = Vec::new();
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions) {
            if self.d_both_passive(d) {
                continue;
            }
            let h1 = self.d_nodes[d].bonds[0];
            let g1 = self.bonds[h1].g_node;
            let g2 = self.partner(h1);
            let kind = self.d_nodes[d].kind;
            let before = stack.len();
            if kind == ConstraintKind::COINCIDENT
                && [g1, g2].iter().all(|&g| self.geometry(g).kind == GeometryKind::LINE)
            {
                stack.extend(self.active_bonds(g1).into_iter().filter(|&h| {
                    self.partner(h) == g2 && self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::PARALLEL
                }));
            } else if kind == ConstraintKind::DISTANCE {
                let mut implied = self.active_bonds_of_kind(g1, ConstraintKind::PARALLEL, None);
                self.store_active_bonds_of_kind(g1, ConstraintKind::CONCENTRIC, None, &mut implied);
                stack.extend(implied.into_iter().rev().filter(|&h| self.partner(h) == g2));
            }
            if stack.len() > before {
                flagged.push(d);
            }
        }
        for &h in stack.iter().rev() {
            let d = self.bonds[h].d_node;
            self.prune_implied_d_node(d);
        }
        (flagged, stack)
    }

    /// The loop of the stack of the prune of [`Self::pre_resolve_2d_prune_implied`] after `DCM2_do_pre_res_patt2d_g`
    /// (decompiled lines 1883 thru 1911, from 0x86b6f2). O(s) for s bonds of the stack.
    ///
    /// Each bond h of the stack, from the top, gets slot 203 (`DCM2_d_node::unprune`, 0x413ab0) on its d node: with no
    /// helper (+288), `make_active` activates h (+120) and its pair (+64), and slot 29 writes the status 1
    /// (`UNRESOLVED`). If the two ends of h are pre-resolved (the sign bit of the byte +489), the original then calls
    /// `DCM2_do_pre_resolve(d)` and passifies the bond at the end with the larger sequence number (+320).
    ///
    /// Measured with `gdb` in `x2_comsol_pattern`: each of the six calls with a body (the aborts 2289, 3232, 4864,
    /// 6928, 9487, and 11577) unprunes the PARALLEL c35 (the creation number) of the lines c23 and c1, and no end is
    /// pre-resolved.
    ///
    /// # Panics
    ///
    /// For a d node with a helper (+288, `DCM2_equal_parameter_handler::unprune`), and for two pre-resolved ends: the
    /// two paths are not measured (task B.4).
    fn unprune_implied_d_nodes(&mut self, stack: &[Id<Bond>]) {
        for &h in stack.iter().rev() {
            let d = self.bonds[h].d_node;
            assert!(
                self.d_nodes[d].equal.is_none(),
                "DCM2_d_node::unprune (0x413ab0) of a d node with a helper (+288) comes with task B.4"
            );
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            self.activate_bond(h);
            self.activate_bond(pair);
            self.set_d_status(d, NodeStatus::Unresolved as i32);
            let ends = [self.bonds[h].g_node, self.bonds[pair].g_node];
            assert!(
                !ends.iter().all(|&g| self.g_nodes[g].flags & PRE_RESOLVED_FLAG != 0),
                "DCM2_do_pre_resolve of an unpruned d node with two pre-resolved ends in DCM2_pre_resolve_2d_patterns \
                 (0x86b75a) comes with task B.4"
            );
        }
    }

    /// Slot 58 of a PARALLEL or a CONCENTRIC d node with the status 14: `DCM2_d_node::prune(14)` (0x4145f0). O(1).
    ///
    /// With no helper object (+288), the function is `prune_without_t_nodes(14)` (0x4144f0), and then
    /// `in_parallel_with_dependence` and the t nodes of the two bonds (+80). The port has no t node, thus only
    /// [`Self::prune_without_t_nodes`] runs.
    ///
    /// # Panics
    ///
    /// For a helper object (+288, slot 13 of the helper): task B.4.
    fn prune_implied_d_node(&mut self, d: Id<DNode>) {
        assert!(
            self.d_nodes[d].equal.is_none(),
            "DCM2_d_node::prune (0x4145f0) of a d node with a helper object (+288) in DCM2_pre_resolve_2d_patterns \
             (0x86a6e0, decompiled line 1129) comes with task B.4"
        );
        let _ = self.prune_without_t_nodes(d, NodeStatus::Pruned);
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
    /// it is not the gact node. Its other active bonds go on a stack of hangoffs, in the sequence of the list. Then
    /// the node gets the flag `v392`, and [`Self::can_pre_resolve_hangoffs`] walks the hangoffs. With the result
    /// `true`, the local stacks of the node (a block) get after the walk: the bond 1 of +528, the bond 2 of d, the bond
    /// 1 of +544, then d, +528, +544, then the node and its star. The star also gets the flag `v388`, which the
    /// function does not read.
    ///
    /// The original moves each block from the top of its local stacks to the top of the stacks of the function, and
    /// reads these from the top at the end. Thus the blocks come in the opposite sequence of the nodes (the last node
    /// first), and each block keeps its push sequence. Measured with `gdb` at the step 801 of `x2_comsol_pattern`:
    /// 12 blocks (two with a hangoff), and the 26 calls of `DCM2_do_pre_resolve(g)` start with the last goth node of
    /// the list. The three stacks of the port (38 bonds, 38 d nodes, and 26 g nodes) agree with the calls of the
    /// original, compared by the types of the nodes.
    ///
    /// `resolve_singular_subsystems` (0x637b50) is `true`: the manager globals byte +251 is 0, the model box is null,
    /// and the mode is not 4 or 5. Thus the test of the parallel references does not run.
    ///
    /// A node with a second active bond of a 2D star d node goes to the next node (decompiled line 1224).
    ///
    /// `flagged` is the result of [`Self::pre_resolve_2d_prune_implied`] (the flag `v384`, the argument 3 of
    /// `can_pre_resolve_hangoffs`).
    ///
    /// # Panics
    ///
    /// For a localised mode (4 or 5), and for the localising tests of [`Self::can_pre_resolve_hangoffs`]: task B.4.
    fn pre_resolve_2d_hangoffs(&mut self, p: Id<Partition>, flagged: &[Id<DNode>]) -> PreResolveStacks {
        let mut stacks = PreResolveStacks::default();
        let mut blocks: Vec<PreResolveBlock> = Vec::new();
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
                self.resolve_singular_subsystems(p),
                "the path of DCM2_pre_resolve_2d_patterns without resolve_singular_subsystems (0x637b50) comes with \
                 task B.4"
            );
            if stars.len() > 1 {
                continue;
            }
            let d = self.bonds[h].d_node;
            let star = self.pattern_2d_star_of_d(d).expect("a 2D star d node");
            if g == self.star_gact(star) {
                continue;
            }
            let mut block = PreResolveBlock::default();
            let mut visited = vec![g];
            if !self.can_pre_resolve_hangoffs(hangoffs, &mut visited, flagged, &mut block) {
                continue;
            }
            let [first, _, third] = self.star_d_nodes(star);
            let pair = self.bonds[self.d_nodes[d].bonds[0]]
                .pair
                .expect("a star d node has two bonds");
            block
                .bonds
                .extend([self.d_nodes[first].bonds[0], pair, self.d_nodes[third].bonds[0]]);
            block.d_nodes.extend([d, first, third]);
            block.g_nodes.extend([g, star]);
            blocks.push(block);
        }
        for block in blocks.into_iter().rev() {
            stacks.bonds.extend(block.bonds);
            stacks.d_nodes.extend(block.d_nodes);
            stacks.g_nodes.extend(block.g_nodes);
        }
        stacks
    }

    /// `can_pre_resolve_hangoffs(stack, visited, flagged, gs, ds, hs)` (0x8680c0): `true` if the walk from the
    /// bonds of `stack` (in their push sequence, thus the last bond first) can pre-resolve each hangoff. O(b) in the
    /// bonds of the walk, plus O(v) for each test of `visited`.
    ///
    /// The function takes each bond H from the top of the stack, with the g node O at the other end and its d node D.
    /// The result is `false` if one of these conditions occurs:
    ///
    /// 1. O is not pre-resolvable ([`Self::pre_resolvable_type`]).
    /// 2. D has the flag of the loop of the dimension list (`flagged`) and O is a point.
    /// 3. D has a helper object (+288, `an_internal_equal_dimension`, 0x40b6e0).
    /// 4. The type of D is not 0, 1, 2, 4, 5, 6, or 7 (an unsigned compare).
    /// 5. O has the flag `visited` (`a2`, the walk came to O before).
    /// 6. The walk from the other active bonds of O (the first active count of +168 without the pair of H, in the
    ///    sequence of the list) gives `false`. O gets the flag `visited` before this walk.
    ///
    /// Else D, O, and H go on the stacks of `block` (`a5`, `a4`, and `a6`). After a `false` result, `block` can
    /// hold a part of the walk: the caller discards it.
    ///
    /// Measured with `gdb` at the step 801 of `x2_comsol_pattern` (mode 1): two goth nodes each have one hangoff, an
    /// identity COINCIDENT (bit 0 of +296) to a point with no other active bond. The two walks give `true`.
    ///
    /// # Panics
    ///
    /// In a localising mode (`solving_mode_localising`, 0x635ca0: the modes 0, 4, and 5), for a d node that is not an
    /// identity: the tests of decompiled lines 96 thru 117 come with task B.4.
    fn can_pre_resolve_hangoffs(
        &self,
        mut stack: Vec<Id<Bond>>,
        visited: &mut Vec<Id<GNode>>,
        flagged: &[Id<DNode>],
        block: &mut PreResolveBlock,
    ) -> bool {
        while let Some(h) = stack.pop() {
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let other = self.bonds[pair].g_node;
            if !self.pre_resolvable_type(other) {
                return false;
            }
            let d = self.bonds[h].d_node;
            if flagged.contains(&d) && self.geometry(other).kind == GeometryKind::POINT {
                return false;
            }
            if self.an_internal_equal_dimension(d) {
                return false;
            }
            if !u32::try_from(self.d_nodes[d].kind.0).is_ok_and(|kind| matches!(kind, 0..=2 | 4..=7)) {
                return false;
            }
            assert!(
                !self.solving_mode_localising(self.partition_of_d(d)) || self.d_nodes[d].flags & D_IDENTITY != 0,
                "the localising tests of can_pre_resolve_hangoffs (0x8680c0, decompiled lines 96 thru 117) come with \
                 task B.4"
            );
            if visited.contains(&other) {
                return false;
            }
            let next: Vec<Id<Bond>> = self.active_bonds(other).into_iter().filter(|&b| b != pair).collect();
            visited.push(other);
            if !self.can_pre_resolve_hangoffs(next, visited, flagged, block) {
                return false;
            }
            block.d_nodes.push(d);
            block.g_nodes.push(other);
            block.bonds.push(h);
        }
        true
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
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::PRUNED;
    use crate::model::arena::Id;
    use crate::model::kinds::ConstraintKind;
    use crate::model::list::nodes_of;
    use crate::system::System;
    use crate::system::edit::status_slot;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::patterns::pattern_2d::tests::patterned;
    use crate::system::test_app::{Shape, TestApp};

    /// Add the geometries `a` and `a + 1` with the shapes `shapes`, and the active PATTERNED_2D d node `a + 100` of the
    /// 2D pattern `node` from the first to the second, with the multipliers `multipliers`. Return the two g nodes and
    /// the star of the d node.
    fn add_copy(
        s: &mut System<TestApp>,
        node: Id<GNode>,
        a: usize,
        shapes: [Shape; 2],
        multipliers: (i32, i32),
    ) -> ([Id<GNode>; 2], Id<GNode>) {
        let [g1, g2] = [0, 1].map(|i| {
            s.app.shapes.insert(a + i, shapes[i]);
            s.add_g(AppPtr::from_addr(a + i)).expect("a geometry")
        });
        s.app.dimensions.insert(a + 100, (DType::Patterned2d, 0.0));
        s.app.multipliers_2d.insert(a + 100, multipliers);
        let d = s
            .add_d3(AppPtr::from_addr(a + 100), g1, g2, node)
            .expect("a PATTERNED_2D d node");
        s.activate(d);
        let star = s.patterned_2d_d(d).and_then(|data| data.star).expect("the star");
        ([g1, g2], star)
    }

    /// The fixture of [`copies`].
    struct Copies {
        /// The system
        s: System<TestApp>,
        /// The g nodes of `patterned`
        g: Vec<Id<GNode>>,
        /// The stars of the three copies
        stars: [Id<GNode>; 3],
        /// The line 30 and its copy, the line 31
        lines: [Id<GNode>; 2],
        /// The COINCIDENT of the point 4 and the line 31
        coincident: Id<DNode>,
    }

    /// The system of `patterned` (the copy of the point 3 to the point 4 with the multipliers (1, 2)) with the copy of
    /// the line 30 to the line 31 with (1, 2), the copy of the point 40 to the point 41 with (2, 1), and the active
    /// COINCIDENT 50 of the point 4 and the line 31.
    fn copies() -> Copies {
        let (mut s, g, d) = patterned();
        s.activate(d);
        let first = s.patterned_2d_d(d).and_then(|data| data.star).expect("the star");
        let lines = [Shape::Line([0.0, 3.0], [1.0, 0.0]), Shape::Line([2.0, 5.0], [1.0, 0.0])];
        let (line, line_star) = add_copy(&mut s, g[4], 30, lines, (1, 2));
        let points = [Shape::Point([5.0, 0.0]), Shape::Point([6.0, 0.0])];
        let (_, other_star) = add_copy(&mut s, g[4], 40, points, (2, 1));
        s.app.dimensions.insert(50, (DType::Coincident, 0.0));
        let coincident = s.add_d(AppPtr::from_addr(50), g[3], line[1]).expect("a COINCIDENT");
        s.activate(coincident);
        Copies {
            s,
            g,
            stars: [first, line_star, other_star],
            lines: line,
            coincident,
        }
    }

    #[test]
    fn two_2d_star_d_nodes_are_equivalent_with_the_same_pattern_and_the_same_multipliers() {
        let Copies {
            s,
            stars: [first, line_star, other_star],
            ..
        } = copies();
        let [_, a, _] = s.star_d_nodes(first);
        let [_, b, _] = s.star_d_nodes(line_star);
        let [_, c, _] = s.star_d_nodes(other_star);
        assert!(s.patt2d_star_equivalent_to(b, a), "(1, 2) and (1, 2)");
        assert!(!s.patt2d_star_equivalent_to(c, a), "(2, 1) and (1, 2)");
    }

    #[test]
    fn the_prune_of_a_2d_star_d_node_prunes_the_three_star_d_nodes() {
        let Copies {
            mut s,
            stars: [first, line_star, _],
            ..
        } = copies();
        let [_, d2, _] = s.star_d_nodes(line_star);
        s.prune_2d_star_d_node(d2, crate::model::status::NodeStatus::Pruned);
        assert!(s.star_d_nodes(line_star).iter().all(|&d| s.d_status(d) == PRUNED));
        assert_eq!(s.g_nodes[line_star].rigid_star.map(|data| data.component), Some(0));
        assert!(
            s.star_d_nodes(first).iter().all(|&d| s.d_status(d) != PRUNED),
            "the other star does not change"
        );
        assert_eq!(s.g_nodes[first].rigid_star.map(|data| data.component), Some(3));
    }

    #[test]
    fn a_ccppt_bond_is_an_active_bond_of_the_types_2_and_4_thru_7() {
        let Copies {
            s,
            g,
            stars: [first, ..],
            coincident,
            ..
        } = copies();
        let [h, _] = s.d_nodes[coincident].bonds;
        assert!(s.hn_is_ccppt_act(h), "the COINCIDENT");
        let [_, d2, _] = s.star_d_nodes(first);
        assert!(!s.hn_is_ccppt_act(s.d_nodes[d2].bonds[0]), "a PATT2D_INT");
        assert_eq!(s.bonds_h_node_query(g[3], |h| s.hn_is_ccppt_act(h)), [h]);
    }

    #[test]
    fn the_coincident_passes_skip_a_goth_node_that_is_not_a_point() {
        let (mut s, g, d) = patterned();
        s.activate(d);
        let lines = [Shape::Line([0.0, 3.0], [1.0, 0.0]), Shape::Line([2.0, 5.0], [1.0, 0.0])];
        let ([_, copy], _) = add_copy(&mut s, g[4], 30, lines, (1, 2));
        s.app.dimensions.insert(50, (DType::Coincident, 0.0));
        s.app.shapes.insert(80, Shape::Point([2.0, 5.0]));
        let on_line = s.add_g(AppPtr::from_addr(80)).expect("a point");
        let coincident = s.add_d(AppPtr::from_addr(50), on_line, copy).expect("a COINCIDENT");
        s.activate(coincident);
        let main = s.main;
        // The goth node of the second star is the line 31 with an active COINCIDENT, which the passes do not read.
        s.patt2d_coincident_test(main, "patt2d_preproc_reshuffle_lp_cois (0x868f40)");
    }

    #[test]
    #[should_panic(expected = "the COINCIDENT of a goth node in patt2d_preproc_reshuffle_lp_cois")]
    fn the_coincident_passes_stop_at_a_coincident_of_a_goth_point() {
        let Copies { s, .. } = copies();
        let main = s.main;
        s.patt2d_coincident_test(main, "patt2d_preproc_reshuffle_lp_cois (0x868f40)");
    }

    #[test]
    fn an_equivalent_star_on_an_identical_copy_with_an_identical_original_is_pruned() {
        let (mut s, g, d) = patterned();
        s.activate(d);
        let first = s.patterned_2d_d(d).and_then(|data| data.star).expect("the star");
        let points = [Shape::Point([5.0, 0.0]), Shape::Point([7.25, 1.75])];
        let ([original, copy], second) = add_copy(&mut s, g[4], 60, points, (1, 2));
        s.app.dimensions.insert(70, (DType::Coincident, 0.0));
        let identity = s.add_d(AppPtr::from_addr(70), g[3], copy).expect("a COINCIDENT");
        s.activate(identity);
        s.d_nodes[identity].flags |= super::D_IDENTITY;
        for (x, class) in [(g[3], 5), (copy, 5), (g[2], 6), (original, 6)] {
            s.g_nodes[x].identity_class = class;
        }
        let main = s.main;
        s.pre_resolve_2d_other_star_test(main);
        assert!(
            s.star_d_nodes(first).iter().all(|&x| s.d_status(x) == PRUNED),
            "the newer star visits the older star through the identity of the two copies"
        );
        assert!(s.star_d_nodes(second).iter().all(|&x| s.d_status(x) != PRUNED));
    }

    #[test]
    fn the_spider_copies_a_constraint_of_two_copies_to_their_originals_and_then_prunes_it() {
        let Copies {
            mut s,
            g,
            stars: [first, line_star, _],
            lines: [line, copy],
            coincident,
        } = copies();
        s.g_nodes[copy].identity_class = 5;
        let [h, _] = s.d_nodes[coincident].bonds;
        let [s1, _, _] = s.star_d_nodes(first);
        let main = s.main;
        let list = s.partitions[main].system_dimensions;
        let to_point = |s: &System<TestApp>| {
            s.active_bonds(line)
                .into_iter()
                .filter(|&b| s.partner(b) == g[2])
                .map(|b| s.d_nodes[s.bonds[b].d_node].kind)
                .collect::<Vec<_>>()
        };
        assert!(to_point(&s).is_empty());
        s.spider_bond(main, h, s1, first, false);
        assert_eq!(
            to_point(&s),
            [ConstraintKind::COINCIDENT],
            "the line 30 and the point 3"
        );
        let made = s.bonds[s.active_bonds(line)[0]].d_node;
        assert_eq!(
            nodes_of(&s.d_nodes, &s.d_lists, list).first(),
            Some(&made),
            "at the head of the list"
        );
        assert_ne!(s.d_status(coincident), PRUNED);
        assert_eq!(s.star_gact(line_star), line);
        s.spider_bond(main, h, s1, first, true);
        assert_eq!(s.d_status(coincident), PRUNED, "the originals have the constraint");
        assert!(s.d_both_passive(coincident));
    }

    /// A system with the shapes `shapes` (the addresses 1 and up), and the active d nodes `dimensions` (the addresses
    /// 11 and up, each with its type and the indexes of its two shapes). Return the system and the d nodes.
    fn with_dimensions(shapes: &[Shape], dimensions: &[(DType, usize, usize)]) -> (System<TestApp>, Vec<Id<DNode>>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let g: Vec<_> = shapes
            .iter()
            .enumerate()
            .map(|(i, &shape)| {
                s.app.shapes.insert(i + 1, shape);
                s.add_g(AppPtr::from_addr(i + 1)).expect("a geometry")
            })
            .collect();
        let d = dimensions
            .iter()
            .enumerate()
            .map(|(i, &(kind, a, b))| {
                s.app.dimensions.insert(i + 11, (kind, 1.0));
                let d = s.add_d(AppPtr::from_addr(i + 11), g[a], g[b]).expect("a dimension");
                s.activate(d);
                d
            })
            .collect();
        (s, d)
    }

    #[test]
    fn a_coincident_of_two_lines_prunes_their_parallel() {
        let lines = [Shape::Line([0.0, 0.0], [1.0, 0.0]), Shape::Line([0.0, 0.0], [1.0, 0.0])];
        let dimensions = [
            (DType::Parallel, 1, 0),
            (DType::Coincident, 0, 1),
            (DType::Distance, 0, 1),
        ];
        let (mut s, d) = with_dimensions(&lines, &dimensions);
        let main = s.main;
        let order = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[main].dimensions);
        assert_eq!(order, [d[2], d[1], d[0]], "the newest first");
        let (flagged, stack) = s.pre_resolve_2d_prune_implied(main);
        assert_eq!(
            flagged,
            [d[2], d[1]],
            "the DISTANCE and the COINCIDENT both find the PARALLEL, because the prunes come after the loop"
        );
        assert_eq!(s.d_status(d[0]), PRUNED);
        assert!(s.d_both_passive(d[0]));
        assert!(
            [d[1], d[2]]
                .iter()
                .all(|&x| s.d_status(x) != PRUNED && !s.d_both_passive(x))
        );
        // The end of the 2D pre-resolve unprunes the PARALLEL: two active bonds and the status 1.
        assert_eq!(stack.len(), 2);
        s.unprune_implied_d_nodes(&stack);
        assert_eq!(s.d_status(d[0]), crate::model::status::NodeStatus::Unresolved as i32);
        assert!(s.d_nodes[d[0]].bonds.iter().all(|&h| !s.bonds[h].passive));
    }

    #[test]
    fn a_distance_prunes_a_concentric_to_its_second_end_only() {
        let shapes = [
            Shape::Point([0.0, 0.0]),
            Shape::Circle([0.0, 0.0], 1.0),
            Shape::Point([3.0, 0.0]),
        ];
        let dimensions = [
            (DType::Concentric, 1, 0),
            (DType::Distance, 1, 0),
            (DType::Concentric, 2, 1),
            (DType::Distance, 0, 2),
        ];
        let (mut s, d) = with_dimensions(&shapes, &dimensions);
        let main = s.main;
        let (flagged, _) = s.pre_resolve_2d_prune_implied(main);
        assert_eq!(
            flagged,
            [d[1]],
            "the CONCENTRIC of the point 1 goes to the circle, not to the point 3"
        );
        assert_eq!(s.d_status(d[0]), PRUNED);
        assert!(!s.d_both_passive(d[2]), "the CONCENTRIC of the point 3 stays");
    }

    /// The fixture of [`with_hangoff`].
    struct Hangoff {
        /// The system
        s: System<TestApp>,
        /// The g nodes of `patterned`
        g: Vec<Id<GNode>>,
        /// The point 80
        point: Id<GNode>,
        /// The identity COINCIDENT 81 of the point 4 and the point 80
        coincident: Id<DNode>,
        /// The PATTERNED_2D d node of `patterned`
        d: Id<DNode>,
    }

    /// The system of `patterned` with the three references fixed, the point 80, and the identity COINCIDENT 81 of the
    /// point 4 and the point 80, after `initialise_nodes`.
    fn with_hangoff() -> Hangoff {
        let (mut s, g, d) = patterned();
        for &x in &g[..3] {
            s.fix(x);
        }
        s.app.shapes.insert(80, Shape::Point([2.25, 1.75]));
        let point = s.add_g(AppPtr::from_addr(80)).expect("a point");
        s.app.dimensions.insert(81, (DType::Coincident, 0.0));
        let coincident = s.add_d(AppPtr::from_addr(81), g[3], point).expect("a COINCIDENT");
        s.d_nodes[coincident].flags |= super::D_IDENTITY;
        let main = s.main;
        s.initialise_nodes(main, false);
        Hangoff {
            s,
            g,
            point,
            coincident,
            d,
        }
    }

    #[test]
    fn the_pre_resolve_also_solves_a_hangoff_of_the_moving_point() {
        let Hangoff {
            mut s,
            g,
            point,
            coincident,
            d,
        } = with_hangoff();
        let main = s.main;
        s.pre_resolve(main);
        let star = s.patterned_2d_d(d).and_then(|data| data.star).expect("the star");
        let partition = &s.partitions[main];
        let resolved = nodes_of(&s.g_nodes, &s.g_lists, partition.resolved);
        assert_eq!(resolved, [g[4], star, g[3], point], "the hangoff point is first");
        let sequence: Vec<_> = resolved.iter().map(|&x| s.g_nodes[x].sequence).collect();
        assert_eq!(sequence, [4, 3, 2, 1]);
        let pre_res = nodes_of(&s.d_nodes, &s.d_lists, partition.pre_res_dimensions);
        assert!(pre_res.contains(&coincident));
        let k = status_slot(s.globals.apply_state.0);
        assert_eq!(s.d_nodes[coincident].s_status[k], 11);
        let passive = s.d_nodes[coincident].bonds.map(|h| s.bonds[h].passive);
        assert_eq!(passive, [true, false], "only the bond on the point 4 passes");
    }

    #[test]
    fn the_block_of_the_last_goth_node_of_the_list_comes_first() {
        let (mut s, g, d) = patterned();
        for &x in &g[..3] {
            s.fix(x);
        }
        s.app.shapes.insert(40, Shape::Point([5.0, 0.0]));
        s.app.shapes.insert(41, Shape::Point([7.25, 1.75]));
        let [original, copy] = [40, 41].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
        s.fix(original);
        s.app.dimensions.insert(140, (DType::Patterned2d, 0.0));
        s.app.multipliers_2d.insert(140, (1, 2));
        let second = s
            .add_d3(AppPtr::from_addr(140), original, copy, g[4])
            .expect("a PATTERNED_2D d node");
        let main = s.main;
        s.initialise_nodes(main, false);
        let unknown = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[main].unknown);
        let position = |x: Id<GNode>| unknown.iter().position(|&y| y == x).expect("in the unknown list");
        let (early, late) = if position(g[3]) < position(copy) {
            (g[3], copy)
        } else {
            (copy, g[3])
        };
        s.pre_resolve(main);
        let stars = [d, second].map(|x| s.patterned_2d_d(x).and_then(|data| data.star).expect("the star"));
        assert!(
            stars
                .iter()
                .chain([&g[3], &copy])
                .all(|&x| s.g_nodes[x].flags & 0x8000 != 0)
        );
        assert!(
            s.g_nodes[late].sequence < s.g_nodes[early].sequence,
            "DCM2_do_pre_resolve(g) of the last goth node of the list comes first"
        );
    }

    #[test]
    fn a_hangoff_walk_gives_false_for_a_cycle_and_for_a_flagged_d_node_to_a_point() {
        let Hangoff {
            mut s,
            g,
            point,
            coincident,
            ..
        } = with_hangoff();
        let h = s.d_nodes[coincident].bonds[0];
        assert_eq!(s.bonds[h].g_node, g[3]);
        let mut block = super::PreResolveBlock::default();
        assert!(s.can_pre_resolve_hangoffs(vec![h], &mut vec![g[3]], &[], &mut block));
        assert_eq!(
            (block.bonds, block.d_nodes, block.g_nodes),
            (vec![h], vec![coincident], vec![point])
        );
        let mut block = super::PreResolveBlock::default();
        assert!(
            !s.can_pre_resolve_hangoffs(vec![h], &mut vec![g[3]], &[coincident], &mut block),
            "the flag of the loop of the dimension list and a point"
        );
        s.app.dimensions.insert(82, (DType::Distance, 1.0));
        let back = s.add_d(AppPtr::from_addr(82), point, g[3]).expect("a DISTANCE");
        s.activate(back);
        let mut block = super::PreResolveBlock::default();
        assert!(
            !s.can_pre_resolve_hangoffs(vec![h], &mut vec![g[3]], &[], &mut block),
            "the DISTANCE goes back to the point 4"
        );
    }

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
