//! `DCM2_prune_identical(DCM2_ds_g_node_list *, bool)` (0xa405e0), with `gn_prune_identical` (0xa3f4e0) and
//! `DCM2_id_pruner::do_prune` (0xa3e740): the prune of a d node that an identity makes redundant.
//!
//! Two d nodes of the same type join a partner node to two geometries of one identity class (+144). Then one of the
//! two d nodes is redundant. The rule starts at each node of `unknown_list` (the root) and reads the active bonds of
//! the root and its identicals. For each bond to a partner, it reads the active bonds of the partner and its
//! identicals. A bond of the same type to a node of the identity class of the root gives a pair, and `do_prune`
//! prunes one d node of the pair with the status 15 (`REDUNDANT`) and the bit 0x40000 of +296.
//!
//! `prune_overconstrained` (0x644410) calls the rule at the decompiled line 616 in each pass of the rules (`a2`
//! false) and at the line 1577 after the loop (`a2` true). With `a2`, the walks also go through the COINCIDENT d
//! nodes of an offset (bit 2 of +296, `store_all_active_inc_offsets`).
//!
//! Measured with `gdb` in `x2_comsol_pattern`:
//!
//! - Step 801 calls the rule three times: at the aborts 2297 and 2355 (line 616) and 2501 (line 1577). Only the
//!   first call prunes. Its root is the fixed point 22 (the creation number of the geometry), with the identicals 2
//!   and 7 (the identity class 3).
//! - The first pair: the outer bond is the bond at the point 2 of the COINCIDENT c1 of the line 1 (the class 8) and
//!   the point 2. The inner bond is the bond at the line 1 of the COINCIDENT c132 of the point 7 and the line 1, which
//!   `patt2d_preproc_spider` makes. `do_prune` prunes c132.
//! - The second pair: the outer COINCIDENT c6 of the line 6 (the class 10) and the point 7, and the inner COINCIDENT
//!   c133 of the point 2 and the line 6. `do_prune` prunes c133.
//! - In the two calls, the ranks are 0 and 0, the two `make_equal_parameter` tests give 0,
//!   `collect_constraint_loops(2)` gives `false`, no graph observer is registered, and the result is 2.
//! - The later solves of the scenario give the same two prunes again (the aborts 3240, 4872, 6936, 9495, and 11585):
//!   12 calls of `do_prune` in all.
//! - In the full scenario: 948 calls of `gn_prune_identical` (233 with `a2`), 709 with two counted bonds or none,
//!   1223 outer bonds of the types 6, 7, or a rigid DISTANCE, no outer bond of the types 40 or 64, 516 inner bonds of
//!   the same type, 12 pairs (each a COINCIDENT), 131 calls of `shares_offset_tree`, no test of the parameter values,
//!   and 12 calls of `requires_move` (each gives 0).

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::status::NodeStatus;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::{Partition, System};

/// The type bits (+28) of the geometries that the rule does not read (0xA703800).
const SKIPPED_TYPES: u32 = 0x0A70_3800;
/// The type bits of a set geometry (0x4000380): a node with a member list (slot 26).
const SET_TYPE_BITS: u32 = 0x0400_0380;
/// The bit 0 of d +296: an identity bond.
const D_IDENTITY: u32 = 1;
/// The bit 1 of d +296: a d node between fixed geometries (the rank 7).
const D_BETWEEN_FIXED: u32 = 2;
/// The bit 2 of d +296: with the type 6, the COINCIDENT of an offset (`store_all_active_inc_offsets` goes through it).
const D_OFFSET: u32 = 4;
/// The bit 5 of d +296: a fixed parameter (the rank 4).
const D_FIXED_PARAMETER: u32 = 0x20;
/// The bit 6 of d +296: the equal parameter bonds (the rank 2).
const D_EQUAL_PARAMETER: u32 = 0x40;
/// The bit 7 of d +296: the rank 3 (not decoded).
const D_RANK_THREE: u32 = 0x80;
/// The bit 18 of d +296: `do_prune` pruned the d node.
const D_ID_PRUNED: u32 = 0x4_0000;

/// The flags of one `DCM2_auto_reset_flag` of `DCM2_prune_identical` (0xa405e0). The flag is on the g nodes of each
/// root and its identicals (`set_flag_on_identicals`), and on each d node of an outer bond. The destructor resets
/// it at the end of the rule.
#[derive(Debug, Default)]
struct IdentityFlags {
    /// The g nodes with the flag
    g: HashSet<Id<GNode>>,
    /// The d nodes with the flag
    d: HashSet<Id<DNode>>,
}

/// The type of the d node of an outer bond of `gn_prune_identical` (0xa3f4e0, decompiled lines 145 to 156): a
/// COINCIDENT, a TANGENT, a rigid DISTANCE, a SYMMETRY (40), or an EQUAL_RELATIVE_TRANSFORM_END (64). O(1).
fn counted_kind(kind: ConstraintKind, rigid: bool) -> bool {
    matches!(kind.0, 6 | 7 | 40 | 64) || (kind == ConstraintKind::DISTANCE && rigid)
}

impl<F: Application> System<F> {
    /// `DCM2_prune_identical(unknown_list, a2)` (0xa405e0) of the partition `p`, with `offsets` for `a2`. O(n · b²)
    /// for n nodes and b bonds in the identicals of a root and of a partner.
    ///
    /// 1. Each node of `unknown_list` with no type bit of 0xA703800, from the head, that has no flag:
    ///    [`Self::gn_prune_identical`], then the flag on the node and its active identicals (`set_flag_on_identicals`).
    ///    After a set, the same two steps on each of its members.
    /// 2. Each node of the type 4 (`PARAMETRIC`) of the list: the active bonds (the count +16 of the bond list +168,
    ///    from the head) whose d node is a DEPENDENCE or a SIMPLE_DEPENDENCE with the node as its dependent. The
    ///    dependee of the first such d node gets a flag. A second d node to a dependee with the flag goes on a stack.
    ///    Then each d node of the stack, from the top, gets slot 58 (`prune(14)`), and the dependees lose the flag.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::gn_prune_identical`].
    pub(crate) fn prune_identical(&mut self, p: Id<Partition>, offsets: bool) {
        let list = self.partitions[p].unknown;
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, list);
        let mut flags = IdentityFlags::default();
        for &g in &nodes {
            if self.geometry(g).type_bit & SKIPPED_TYPES != 0 || flags.g.contains(&g) {
                continue;
            }
            self.gn_prune_identical(p, g, offsets, &mut flags);
            self.flag_active_identicals(g, &mut flags.g);
            // A set (the type bits 0x4000380): the same two steps on each member, from the head of the member list,
            // with no test of the flag.
            if self.geometry(g).type_bit & SET_TYPE_BITS != 0 {
                for m in self.set_members(g) {
                    self.gn_prune_identical(p, m, offsets, &mut flags);
                    self.flag_active_identicals(m, &mut flags.g);
                }
            }
        }
        for &g in &nodes {
            if self.geometry(g).kind != GeometryKind::PARAMETRIC {
                continue;
            }
            let mut dependees: Vec<Id<GNode>> = Vec::new();
            let mut pruned = Vec::new();
            for h in self.active_bonds(g) {
                let d = self.bonds[h].d_node;
                let node = &self.d_nodes[d];
                let dependence = matches!(
                    node.kind,
                    ConstraintKind::DEPENDENCE | ConstraintKind::SIMPLE_DEPENDENCE
                );
                if !dependence || self.bonds[node.bonds[0]].g_node != g {
                    continue;
                }
                // `DCM2_d_node::dependee` (0x7952b0): the g node of the other bond of the first bond.
                let pair = self.bonds[node.bonds[0]].pair.expect("a bond of a d node has a pair");
                let dependee = self.bonds[pair].g_node;
                if dependees.contains(&dependee) {
                    pruned.push(d);
                } else {
                    dependees.push(dependee);
                }
            }
            for &d in pruned.iter().rev() {
                self.prune_without_t_nodes(d, NodeStatus::Pruned);
            }
        }
    }

    /// `gn_prune_identical(a1, flag, a3)` (0xa3f4e0) of the root `a1`, with `offsets` for `a3`. O(b²) for b bonds in
    /// the identicals of the root and of a partner.
    ///
    /// 1. A root with the flag, or with a type bit of 0xA703800, does nothing.
    /// 2. The stack of the active bonds of the root and its identicals ([`Self::identity_rule_bonds`]). With less than
    ///    two bonds of the counted types ([`counted_kind`]), the function does nothing.
    /// 3. Each outer bond h, from the top of the stack, that is active at that time and has a d node D of the type 6,
    ///    7, or a rigid DISTANCE: P is the node at the other end. For a SYMMETRY (40) D, P is the star partner
    ///    (`DCM2_h_node::star_partner`, 0x61dd70) of the end of h, and D also needs a third node of the star (slot
    ///    279, then +544) that does not have the identity class of the root. If P has no flag, D gets the flag.
    /// 4. Each inner bond k of the stack of P, from the top, that is not the pair of h, is active, and has a d node E
    ///    of the type of D with no flag: Q is the node at the other end of k. Q must have the identity class (+144,
    ///    more than 0) of the root. With `offsets`, `shares_offset_tree(Q, a1)` (0x76a180) is also a way to go on,
    ///    but it gives `false`: slot 12 (`offset_node`) of the plain node data gives null. For a SYMMETRY, an inner
    ///    E with no star or with the star of D does not go on (measured in `x2_comsol_mirror`: 22 outer SYMMETRY bonds,
    ///    14 with a partner with the flag, and 8 inner bonds, each with the star of D).
    /// 5. The parameter nodes of the two bonds must agree ([`Self::assert_parameters_not_fixed`]), and the type of D
    ///    must permit the prune ([`Self::identity_coincident_test`]).
    /// 6. `DCM2_id_pruner(h, k')` (0xa2e560) and `do_prune` ([`Self::do_prune_identical`]). k' is the pair of k. If
    ///    the owners of h and k have one identity class, k' is k in the original (not measured: a named panic).
    ///
    /// Each test of a branch that the measured paths do not take stops with a named panic. With temporary counters in
    /// the port, the oracle test of all scenarios reached only these branches: the pair (outer point, inner line) with
    /// `requires_move` of a free line and a free point in `x2_comsol_pattern`, and in `x2_comsol_mirror` the SYMMETRY
    /// bonds with a partner with the flag (4 times) and the inner bonds of the same star (3 times).
    ///
    /// # Panics
    ///
    /// With t nodes (`remove_t_values`), for an outer EQUAL_RELATIVE_TRANSFORM_END (64), for an inner SYMMETRY of a
    /// different star (slot 287), for a TANGENT or a rigid DISTANCE pair, for a root of the types 4 to 6
    /// (`n_external_bonds`), and for the panics of the called functions. These paths are not measured (task B.5).
    fn gn_prune_identical(&mut self, p: Id<Partition>, a1: Id<GNode>, offsets: bool, flags: &mut IdentityFlags) {
        if flags.g.contains(&a1) || self.geometry(a1).type_bit & SKIPPED_TYPES != 0 {
            return;
        }
        assert!(
            !self.use_t_nodes(p),
            "remove_t_values in gn_prune_identical (0xa3f4e0) with t nodes comes with task B.5"
        );
        let outer = self.identity_rule_bonds(a1, offsets);
        let counted = outer
            .iter()
            .rev()
            .filter(|&&h| {
                let node = &self.d_nodes[self.bonds[h].d_node];
                counted_kind(node.kind, node.rigid)
            })
            .take(2)
            .count();
        if counted < 2 {
            return;
        }
        let class = self.g_nodes[a1].identity_class;
        for &h in outer.iter().rev() {
            if self.bonds[h].passive {
                continue;
            }
            let d = self.bonds[h].d_node;
            let (kind, rigid) = (self.d_nodes[d].kind, self.d_nodes[d].rigid);
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let (partner, star) = if kind == ConstraintKind::SYMMETRY {
                let star = self.star_of_d(d).expect("a SYMMETRY d node has a star (slot 279)");
                let partner = self
                    .star_partner_of(star, self.bonds[h].g_node)
                    .expect("the end of a SYMMETRY bond has a star partner (DCM2_h_node::star_partner, 0x61dd70)");
                if flags.g.contains(&partner) {
                    continue;
                }
                let third = self.star_third_node(star);
                assert!(
                    class <= 0 || class != self.g_nodes[third].identity_class,
                    "a SYMMETRY star with a third node of the class of the root in gn_prune_identical (0xa3f4e0) comes \
                     with task B.5"
                );
                (partner, Some(star))
            } else if matches!(kind.0, 6 | 7) || (kind == ConstraintKind::DISTANCE && rigid) {
                let partner = self.bonds[pair].g_node;
                if flags.g.contains(&partner) {
                    continue;
                }
                (partner, None)
            } else {
                assert!(
                    kind != ConstraintKind::EQUAL_RELATIVE_TRANSFORM_END,
                    "an outer EQUAL_RELATIVE_TRANSFORM_END bond in gn_prune_identical (0xa3f4e0) comes with task B.5"
                );
                continue;
            };
            flags.d.insert(d);
            for &k in self.identity_rule_bonds(partner, offsets).iter().rev() {
                if k == pair || self.bonds[k].passive {
                    continue;
                }
                let e = self.bonds[k].d_node;
                if self.d_nodes[e].kind != kind || flags.d.contains(&e) {
                    continue;
                }
                if let Some(star) = star {
                    assert!(
                        self.star_of_d(e) == Some(star),
                        "an inner SYMMETRY of a different star in gn_prune_identical (0xa3f4e0) comes with task B.5"
                    );
                    continue;
                }
                let q = self.other_node(k);
                if class <= 0 || class != self.g_nodes[q].identity_class {
                    continue;
                }
                self.assert_parameters_not_fixed(h, k);
                let prune = match kind {
                    ConstraintKind::COINCIDENT => self.identity_coincident_test(h, k),
                    ConstraintKind::TANGENT => {
                        panic!("the TANGENT pair of gn_prune_identical (0xa3f4e0) comes with task B.5")
                    }
                    _ => panic!("the rigid DISTANCE pair of gn_prune_identical (0xa3f4e0) comes with task B.5"),
                };
                if !prune {
                    continue;
                }
                assert!(
                    !matches!(self.geometry(a1).kind.0, 4..=6),
                    "n_external_bonds (0xa20900) of a root of the type {} in gn_prune_identical (0xa3f4e0) comes with \
                     task B.5",
                    self.geometry(a1).kind.0
                );
                // Decompiled lines 774 thru 782: the bonds change places if the point of the outer COINCIDENT must
                // move (1) and the point of the inner COINCIDENT is on its fixed line (2).
                let swap = kind == ConstraintKind::COINCIDENT
                    && self.requires_move(d) == 1
                    && self.d_nodes[e].kind == ConstraintKind::COINCIDENT
                    && self.requires_move(e) == 2;
                let (first, last) = if swap { (k, h) } else { (h, k) };
                let (g_first, g_last) = (self.bonds[first].g_node, self.bonds[last].g_node);
                let last_class = self.g_nodes[g_last].identity_class;
                assert!(
                    last_class <= 0 || last_class != self.g_nodes[g_first].identity_class,
                    "DCM2_id_pruner (0xa2e560) of two bonds of one identity class in gn_prune_identical (0xa3f4e0) \
                     comes with task B.5"
                );
                let second = self.bonds[last].pair.expect("a bond of a d node has a pair");
                self.do_prune_identical(p, first, second);
            }
        }
    }

    /// The stack of the active bonds of `g` and its identicals: `DCM2_g_node::store_all_active` (0x5e85d0), or with
    /// `offsets` `store_all_active_inc_offsets` (0x5e88b0). The result is in the push order: the top of the stack is
    /// the last bond. O(n + b) in the identicals.
    fn identity_rule_bonds(&self, g: Id<GNode>, offsets: bool) -> Vec<Id<Bond>> {
        let mut out = Vec::new();
        if offsets {
            self.store_active_bonds_inc_offsets(g, None, &mut out);
        } else {
            self.store_active_bonds(g, None, &mut out);
        }
        out
    }

    /// `DCM2_g_node::store_all_active_inc_offsets(stack, d)` (0x5e88b0): push the active bonds of `g` in the order of
    /// the list. The function continues on the other node of each identity bond (bit 0 of d +296) and of each
    /// COINCIDENT with the bit 2 of +296, without the d node of that bond. A bond to a node of the same identity class
    /// (+144, more than 0) is not pushed. O(n + b) in the identicals.
    ///
    /// # Panics
    ///
    /// For a COINCIDENT with the bit 2 and no identity bit: no scenario has one (task B.5).
    fn store_active_bonds_inc_offsets(&self, g: Id<GNode>, exclude: Option<Id<DNode>>, out: &mut Vec<Id<Bond>>) {
        let class = self.g_nodes[g].identity_class;
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(d) == exclude {
                continue;
            }
            let node = &self.d_nodes[d];
            let other = self.other_node(h);
            let offset =
                node.flags & D_IDENTITY == 0 && node.kind == ConstraintKind::COINCIDENT && node.flags & D_OFFSET != 0;
            assert!(
                !offset,
                "the COINCIDENT of an offset in store_all_active_inc_offsets (0x5e88b0) comes with task B.5"
            );
            if node.flags & D_IDENTITY != 0 {
                self.store_active_bonds_inc_offsets(other, Some(d), out);
            } else if class <= 0 || self.g_nodes[other].identity_class != class {
                out.push(h);
            }
        }
    }

    /// The tests of the parameter nodes of `gn_prune_identical` (0xa3f4e0, decompiled lines 307 to 348) for the outer
    /// bond `h` and the inner bond `k`. O(p) for p p nodes of the two owners.
    ///
    /// `DCM2_g_node::parameter_node` (0x854f50) of the owner of `h` gives the p nodes of `h` and of the pair of `k`,
    /// and `DCM2_p_node_util::fixed_set(p, false, false)` (0x856a90) their fixed sets. Then the same for the owner of
    /// `k`, with `k` and the pair of `h`. If the two fixed sets of a step are not null, slot 85 of the geometry
    /// compares their parameter values, and a difference stops the pair. With a null fixed set, the step does not
    /// stop the pair.
    ///
    /// # Panics
    ///
    /// For two fixed sets in one step: the test of slot 85 is not measured (task B.5).
    fn assert_parameters_not_fixed(&self, h: Id<Bond>, k: Id<Bond>) {
        let pair = |b: Id<Bond>| self.bonds[b].pair.expect("a bond of a d node has a pair");
        let fixed = |g: Id<GNode>, b: Id<Bond>| self.parameter_node_of_bond(g, b).and_then(|n| self.fixed_set(n));
        for (g, a, b) in [(self.bonds[h].g_node, h, pair(k)), (self.bonds[k].g_node, k, pair(h))] {
            assert!(
                fixed(g, a).is_none() || fixed(g, b).is_none(),
                "the parameter values of two fixed p nodes (slot 85) in gn_prune_identical (0xa3f4e0) come with task \
                 B.5"
            );
        }
    }

    /// The COINCIDENT path of `gn_prune_identical` (0xa3f4e0, from 0xa3ffb3) with no t node for the outer bond `h` and
    /// the inner bond `k`: `true` for the prune (`LABEL_117`). O(1).
    ///
    /// The switch of the path (`LABEL_182`) reads the geometry type of the owner of `h` (outer) and of the owner of
    /// `k` (inner). Measured: the pair of an outer point (0) and an inner line (1), which goes to `LABEL_188` and then
    /// to the prune. The cases:
    ///
    /// - An outer point: an inner 1, 2, or 12 gives `true` (`LABEL_188`). An inner 3 thru 6 or 18 thru 21 gives
    ///   `DCM2_st_same_coincident(h, pair of k)`. Each other inner type gives `false` (`LABEL_159`).
    /// - An outer 1, 2, or 12: `true`.
    /// - An outer 3 thru 6 or 18 thru 21: `DCM2_st_same_coincident(pair of h, k)` (`LABEL_148`).
    /// - Each other outer type: `false`.
    ///
    /// # Panics
    ///
    /// For a d node with a fixed parameter (bit 5 of +296) or a parallel dependence (the paths of
    /// `lock_help_points`, 0x856500), and for `DCM2_st_same_coincident` (0xa8bb90): task B.5. That function needs the
    /// help points of `DCM2_collect_bond_data`, `DCM2_gm_near_point`, `DCM2_gm_turning_point`,
    /// `DCM2_parametric_turning_bounds`, and the geometry slots 680 and 576, and no generated model reaches it.
    fn identity_coincident_test(&self, h: Id<Bond>, k: Id<Bond>) -> bool {
        let (d, e) = (self.bonds[h].d_node, self.bonds[k].d_node);
        assert!(
            (self.d_nodes[d].flags | self.d_nodes[e].flags) & D_FIXED_PARAMETER == 0,
            "a COINCIDENT with a fixed parameter in gn_prune_identical (0xa3f4e0) comes with task B.5"
        );
        assert!(
            !self.in_parallel_with_dependence(d) && !self.in_parallel_with_dependence(e),
            "lock_help_points (0x856500) of a COINCIDENT with a parallel dependence in gn_prune_identical (0xa3f4e0) \
             comes with task B.5"
        );
        let outer = self.geometry(self.bonds[h].g_node).kind.0;
        let inner = self.geometry(self.bonds[k].g_node).kind.0;
        // The switch at LABEL_182 (decompiled lines 606 thru 627) and LABEL_156.
        let same_coincident = match outer {
            0 => match inner {
                1 | 2 | 12 => return true,
                3..=6 | 18..=21 => true,
                _ => return false,
            },
            1 | 2 | 12 => return true,
            3..=6 | 18..=21 => true,
            _ => return false,
        };
        assert!(
            !same_coincident,
            "DCM2_st_same_coincident (0xa8bb90) of the COINCIDENT pair of the types {outer} and {inner} in \
             gn_prune_identical (0xa3f4e0) comes with task B.5"
        );
        false
    }

    /// `DCM2_d_node::in_parallel_with_dependence(false)` (0x408ab0) of `d`: `true` if a different d node of the type
    /// 15 or 24 joins the two ends of `d`. O(b) for b active bonds of one end.
    ///
    /// The ends are the g node E1 of the bond +120 and the g node E2 at its other end. If no end has the geometry type
    /// 4, 5, or 6, the result is `false`. Else the walk takes the active bonds (the count +16) of E1 from the head if
    /// the count of E2 is not less than the count of E1 (a signed compare), and the other end E2. Else it takes the
    /// active bonds of E2 and the other end E1. A bond whose d node is not `d`, has the type 15 or 24, and goes to the
    /// other end gives `true`.
    pub(crate) fn in_parallel_with_dependence(&self, d: Id<DNode>) -> bool {
        let h = self.d_nodes[d].bonds[0];
        let (first, second) = (self.bonds[h].g_node, self.other_node(h));
        if ![first, second]
            .iter()
            .any(|&g| matches!(self.geometry(g).kind.0, 4..=6))
        {
            return false;
        }
        let count = |g: Id<GNode>| self.g_nodes[g].bond_counts.0[0];
        let (walk, other) = if count(second) >= count(first) {
            (first, second)
        } else {
            (second, first)
        };
        self.active_bonds(walk).into_iter().any(|b| {
            let e = self.bonds[b].d_node;
            e != d && matches!(self.d_nodes[e].kind.0, 15 | 24) && self.other_node(b) == other
        })
    }

    /// `requires_move(d)` (0xa269b0, the part of the COINCIDENT) of `d`. O(1).
    ///
    /// 1. The ends of the first bond (+120) and of its pair (+64). If the first end is not a point, the two ends
    ///    change places, but two ends that are not points give 0.
    /// 2. The result is 0 if the other end is not a line, if the point is fixed (+140 is 0), or if the line is not
    ///    fixed (+140 is not 0).
    /// 3. With p the position of the point (slot 50, `value(true)`) and L the linear resolution (manager globals
    ///    +88): 2 if L > |`DCM2_gm_distance_to_point(p, line)`|, else 1 (`ucomisd` with `cmova`: a NaN gives 1).
    ///
    /// Measured in `x2_comsol_pattern`: 2 calls with a free line first and a free point, thus the swap and 0.
    fn requires_move(&self, d: Id<DNode>) -> i32 {
        let h = self.d_nodes[d].bonds[0];
        let (mut point, mut other) = (self.bonds[h].g_node, self.other_node(h));
        if self.geometry(point).kind != GeometryKind::POINT {
            if self.geometry(other).kind != GeometryKind::POINT {
                return 0;
            }
            std::mem::swap(&mut point, &mut other);
        }
        let line_fixed = self.g_nodes[other].fixed.0 == 0;
        if self.geometry(other).kind != GeometryKind::LINE || self.g_nodes[point].fixed.0 == 0 || !line_fixed {
            return 0;
        }
        let view = self.bond_globals().view;
        let p = self.bond_geometry(point).value(&view);
        let distance = crate::measure::geometries::gm_distance_to_point(p, &self.bond_geometry(other), &view);
        if self.globals.resolutions.linear > distance.abs() {
            2
        } else {
            1
        }
    }

    /// `DCM2_id_pruner::ranking(d)` (0xa2e5e0) of the partition `p` for the measured rank 0. O(1).
    ///
    /// The function gives 7 for a d node between fixed geometries (bit 1 of +296), 5 or 6 for a parallel dependence,
    /// 9 with `use_t_nodes` and a defined t node, 4 for a fixed parameter (bit 5), 3 for bit 7, 2 for the equal
    /// parameter bonds (bit 6), 1 for an ellipse end with help points, and else 8 for a half space (`half_space_set`,
    /// 0x40e730) or 0. The ranks 0 and 7 have a port: the four `do_prune` calls of step 801 of `x2_comsol_pattern`
    /// read the ranks 0 and 0. The bit 1 gives 7 before each other test.
    ///
    /// # Panics
    ///
    /// For each condition of a rank that is not 0 or 7, for t nodes, for an ellipse end (`n_help_points`), and for an
    /// EQUAL_DISTANCE (slots 319 and 320): task B.5.
    fn identity_rank(&self, p: Id<Partition>, d: Id<DNode>) -> i32 {
        let node = &self.d_nodes[d];
        if node.flags & D_BETWEEN_FIXED != 0 {
            return 7;
        }
        let h = node.bonds[0];
        let ellipse = [self.bonds[h].g_node, self.other_node(h)]
            .iter()
            .any(|&g| self.geometry(g).kind == GeometryKind::ELLIPSE);
        let flags = node.flags & (D_BETWEEN_FIXED | D_FIXED_PARAMETER | D_EQUAL_PARAMETER | D_RANK_THREE);
        let zero = flags == 0
            && !self.in_parallel_with_dependence(d)
            && !self.use_t_nodes(p)
            && !ellipse
            && node.data.half_spaces == [0, 0]
            && node.kind != ConstraintKind::EQUAL_DISTANCE;
        assert!(
            zero,
            "a rank that is not 0 in DCM2_id_pruner::ranking (0xa2e5e0) comes with task B.5: the flags {flags:#x} of \
             +296"
        );
        0
    }

    /// `make_equal_parameter(h1, h2, true)` (0xa3e540): `false` for two bonds of different g nodes. Else the test
    /// of `an_alias_parametric`. O(1).
    ///
    /// # Panics
    ///
    /// For an alias parametric: the original makes an EQUAL_PARAMETER d node with `make_parameter_node` (task B.5).
    fn make_equal_parameter_test(&self, h1: Id<Bond>, h2: Id<Bond>) -> bool {
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        if g1 != g2 {
            return false;
        }
        assert!(
            !self.an_alias_parametric(g1),
            "make_equal_parameter (0xa3e540) of an alias parametric comes with task B.5"
        );
        false
    }

    /// `DCM2_id_pruner::do_prune()` (0xa3e740) of the bonds `h1` (+24) and `h2` (+32) of the pruner, in the partition
    /// `p`. The result is 2 for the prune of the d node of `h2`, and 1 for the prune of the d node of `h1`. O(1), plus
    /// the moves of the two bonds.
    ///
    /// The paths of the ranks r1 and r2 ([`Self::identity_rank`]) 0 and 7, with `use_t_nodes` false:
    ///
    /// 1. For the ranks 0 and 0: the two tests of `make_equal_parameter` ([`Self::make_equal_parameter_test`]) for
    ///    the two bonds and for their pairs give `false`, and the d node of `h2` has no bit 6 of +296 (measured in
    ///    `x2_comsol_pattern`). For a rank 7, the d nodes have no bit 6 (`LABEL_56`).
    /// 2. `LABEL_26`: `collect_constraint_loops(2)` is false.
    /// 3. If r2 ≤ r1, the d node of `h2`, else the d node of `h1` (the rank 0 is not in 2 thru 4), gets slot 58
    ///    (`DCM2_d_node::prune`, 0x4145f0) with the status 15 and the bit 0x40000 of +296, if it has no bit 1 of +296.
    ///    A d node between fixed geometries does not change, and the result does not change.
    ///
    /// With no t node, slot 58 is `prune_without_t_nodes` and a read of `in_parallel_with_dependence`.
    /// `DCM2_t_node::original_bond_pruned` needs t nodes, and the port has none.
    ///
    /// # Panics
    ///
    /// For the ranks that are not 0 or 7, for a result `true` of a `make_equal_parameter` test, for the bit 6 of +296
    /// (`find_equal_para`), and for a constraint loop of the kind 3 ("prune_identical"). These paths are not measured
    /// (task B.5).
    fn do_prune_identical(&mut self, p: Id<Partition>, h1: Id<Bond>, h2: Id<Bond>) -> i32 {
        let (d1, d2) = (self.bonds[h1].d_node, self.bonds[h2].d_node);
        let (r1, r2) = (self.identity_rank(p, d1), self.identity_rank(p, d2));
        assert!(
            matches!(r1, 0 | 7) && matches!(r2, 0 | 7),
            "the ranks {r1} and {r2} of DCM2_id_pruner::do_prune (0xa3e740) come with task B.5"
        );
        let both_zero = r1 == 0 && r2 == 0;
        if both_zero {
            let pair = |b: Id<Bond>| self.bonds[b].pair.expect("a bond of a d node has a pair");
            let made = self.make_equal_parameter_test(h1, h2) || self.make_equal_parameter_test(pair(h1), pair(h2));
            assert!(
                !made,
                "the ranks after make_equal_parameter (0xa3e540) in DCM2_id_pruner::do_prune (0xa3e740) come with task \
                 B.5"
            );
        }
        let equal_parameter = self.d_nodes[d2].flags & D_EQUAL_PARAMETER != 0
            || (!both_zero && self.d_nodes[d1].flags & D_EQUAL_PARAMETER != 0);
        assert!(
            !equal_parameter,
            "find_equal_para (0x469400) in DCM2_id_pruner::do_prune (0xa3e740) comes with task B.5"
        );
        assert!(
            !self.collect_constraint_loops(p, 2),
            "the constraint loop prune_identical (kind 3) of DCM2_id_pruner::do_prune (0xa3e740) comes with task B.5"
        );
        let (pruned, result) = if r2 <= r1 { (d2, 2) } else { (d1, 1) };
        if self.d_nodes[pruned].flags & D_BETWEEN_FIXED == 0 {
            self.prune_without_t_nodes(pruned, NodeStatus::Redundant);
            self.d_nodes[pruned].flags |= D_ID_PRUNED;
        }
        result
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::model::list::{NodeList, move_to_list};
    use crate::system::test_app::{Shape, TestApp};

    /// The measured shape of `x2_comsol_pattern` with one identity bond: the identical points A (1) and B (2) in the
    /// class 3, the lines L1 (3, the class 8) and L2 (4, the class 10), and the COINCIDENT d nodes 10 (L1, A), 11 (B,
    /// L1), 12 (L2, B), and 13 (L2, A). The d node 14 (A, B) is the identity bond. `unknown_list` holds [A, B, L1,
    /// L2] from the head. The outer d nodes 10 and 13 have the line first, as the measured c1 and c6. Return the
    /// system, the four g nodes, and the d nodes 10 to 14.
    fn shape() -> (System<TestApp>, [Id<GNode>; 4], [Id<DNode>; 5]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.shapes.insert(4, Shape::Line([0.0, 0.0], [0.0, 1.0]));
        for a in 10..=14 {
            app.dimensions.insert(a, (DType::Coincident, 0.0));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3, 4].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"));
        let [a, b, l1, l2] = g;
        let ends = [(l1, a), (b, l1), (l2, b), (l2, a), (a, b)];
        let mut d = Vec::new();
        for (i, (x, y)) in ends.into_iter().enumerate() {
            d.push(s.add_d(AppPtr::from_addr(10 + i), x, y).expect("a coincident"));
        }
        let d: [Id<DNode>; 5] = d.try_into().expect("five d nodes");
        s.d_nodes[d[4]].flags |= D_IDENTITY;
        for (x, class) in [(a, 3), (b, 3), (l1, 8), (l2, 10)] {
            s.g_nodes[x].identity_class = class;
        }
        // `add_g` puts each new node at the head of `unknown_list`. A move through a second list gives the sequence
        // of `g` from the head.
        let (unknown, temp) = (s.partitions[s.main].unknown, s.g_lists.insert(NodeList::new()));
        for list in [temp, unknown] {
            for &x in g.iter().rev() {
                move_to_list(&mut s.g_nodes, &mut s.g_lists, x, Some(list), None);
            }
        }
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, unknown), g);
        (s, g, d)
    }

    /// `true` if the two bonds of `d` are passive.
    fn passive(s: &System<TestApp>, d: Id<DNode>) -> bool {
        s.d_nodes[d].bonds.iter().all(|&h| s.bonds[h].passive)
    }

    #[test]
    fn each_coincident_of_a_partner_to_an_identical_is_pruned_once() {
        let (mut s, _, d) = shape();
        let before = d.map(|x| s.d_status(x));
        s.prune_identical(s.main, false);
        // The outer COINCIDENT 10 prunes the inner 11, and the outer 13 prunes the inner 12, as c1 prunes c132 and c6
        // prunes c133 in x2_comsol_pattern.
        for (i, pruned) in [false, true, true, false].into_iter().enumerate() {
            let x = d[i];
            assert_eq!(passive(&s, x), pruned, "the d node {}", 10 + i);
            let (status, mark) = if pruned {
                (NodeStatus::Redundant as i32, D_ID_PRUNED)
            } else {
                (before[i], 0)
            };
            assert_eq!(s.d_status(x), status);
            assert_eq!(s.d_nodes[x].flags & D_ID_PRUNED, mark);
        }
        assert!(!passive(&s, d[4]), "the identity bond stays");
        // A second call finds no pair: the pruned bonds are passive.
        s.prune_identical(s.main, true);
        assert!(!passive(&s, d[0]) && !passive(&s, d[3]));
    }

    #[test]
    fn a_line_root_prunes_through_its_line_pair() {
        let (mut s, g, d) = shape();
        // [L2, L1, B, A] from the head: the root L2 reaches the identical A through the partner B. Its outer bond is
        // at the line (the outer type 1), which gives the prune.
        let (unknown, temp) = (s.partitions[s.main].unknown, s.g_lists.insert(NodeList::new()));
        for list in [temp, unknown] {
            for &x in &g {
                move_to_list(&mut s.g_nodes, &mut s.g_lists, x, Some(list), None);
            }
        }
        s.prune_identical(s.main, false);
        // Each line keeps one COINCIDENT to the identicals A and B, and the identity bond stays.
        let pruned = d[..4].iter().filter(|&&x| passive(&s, x)).count();
        assert_eq!(pruned, 2);
        assert!(!passive(&s, d[4]));
    }

    #[test]
    fn without_an_identity_class_no_d_node_is_pruned() {
        let (mut s, g, d) = shape();
        for x in g {
            s.g_nodes[x].identity_class = 0;
        }
        s.prune_identical(s.main, false);
        assert!(d.iter().all(|&x| !passive(&s, x)));
    }

    #[test]
    fn the_outer_bonds_come_from_the_root_and_its_identicals() {
        let (s, g, d) = shape();
        let [a, ..] = g;
        let bonds = s.identity_rule_bonds(a, false);
        let owners: Vec<_> = bonds.iter().map(|&h| (s.bonds[h].d_node, s.bonds[h].g_node)).collect();
        // The newest bond is at the head of each bond list. The identity bond 14 goes on to B without itself.
        assert_eq!(owners, [(d[2], g[1]), (d[1], g[1]), (d[3], a), (d[0], a)]);
        assert_eq!(s.identity_rule_bonds(a, true), bonds);
    }

    #[test]
    #[should_panic(expected = "the COINCIDENT of an offset in store_all_active_inc_offsets (0x5e88b0)")]
    fn the_walk_with_offsets_stops_at_an_offset_coincident() {
        let (mut s, g, d) = shape();
        s.d_nodes[d[4]].flags = D_OFFSET;
        // Without offsets, the bond to B has the class of A and is not pushed.
        assert_eq!(s.identity_rule_bonds(g[0], false).len(), 2);
        let _ = s.identity_rule_bonds(g[0], true);
    }

    #[test]
    fn the_counted_kinds_are_the_types_of_the_original() {
        assert!(counted_kind(ConstraintKind::COINCIDENT, false));
        assert!(counted_kind(ConstraintKind::TANGENT, false));
        assert!(counted_kind(ConstraintKind::DISTANCE, true));
        assert!(!counted_kind(ConstraintKind::DISTANCE, false));
        assert!(counted_kind(ConstraintKind::SYMMETRY, false));
        assert!(counted_kind(ConstraintKind(64), false));
        assert!(!counted_kind(ConstraintKind::PARALLEL, false));
    }

    #[test]
    fn the_measured_rank_is_0() {
        let (s, _, d) = shape();
        assert_eq!(s.identity_rank(s.main, d[0]), 0);
    }

    #[test]
    #[should_panic(expected = "a rank that is not 0 in DCM2_id_pruner::ranking (0xa2e5e0)")]
    fn a_half_space_stops_the_rank() {
        let (mut s, _, d) = shape();
        s.d_nodes[d[0]].data.half_spaces = [0, 1];
        let _ = s.identity_rank(s.main, d[0]);
    }

    #[test]
    #[should_panic(expected = "a rank that is not 0 in DCM2_id_pruner::ranking (0xa2e5e0)")]
    fn an_equal_parameter_bond_stops_the_prune() {
        let (mut s, _, d) = shape();
        s.d_nodes[d[0]].flags = D_EQUAL_PARAMETER;
        s.prune_identical(s.main, false);
    }

    #[test]
    fn requires_move_gives_2_for_a_free_point_on_a_fixed_line() {
        let (mut s, g, d) = shape();
        s.fix(g[2]);
        // The line first (10) and the point first (11): the point (0, 0) is on the fixed line L1.
        assert_eq!(s.requires_move(d[0]), 2);
        assert_eq!(s.requires_move(d[1]), 2);
        // A fixed point gives 0, and the identity of two points gives 0.
        s.fix(g[0]);
        assert_eq!(s.requires_move(d[0]), 0);
        assert_eq!(s.requires_move(d[4]), 0);
        // The prune with a fixed line: no outer COINCIDENT gives 1, thus the bonds do not change places.
        s.prune_identical(s.main, false);
        assert!(passive(&s, d[1]) && passive(&s, d[2]));
    }

    #[test]
    fn requires_move_gives_0_for_a_free_line_and_a_free_point() {
        let (s, _, d) = shape();
        assert_eq!(s.requires_move(d[0]), 0);
        assert_eq!(s.requires_move(d[1]), 0);
        assert_eq!(s.requires_move(d[3]), 0);
        assert!(!s.make_equal_parameter_test(s.d_nodes[d[0]].bonds[0], s.d_nodes[d[1]].bonds[0]));
    }
}
