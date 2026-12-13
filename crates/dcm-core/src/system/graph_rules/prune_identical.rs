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
/// The d node type 71 (`T_VALUE`): the d nodes of a t star, which `remove_t_values` (0xa2b430) takes out of a stack.
const T_VALUE: i32 = 71;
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

/// The switch of the TANGENT path of `gn_prune_identical` (0xa3f4e0, the decompiled lines 432 thru 540) on the
/// geometry type `outer` of the owner of the outer bond and the type `inner` of the owner of the inner bond: the
/// result, or `None` for a case of `DCM2_st_same_tangent` (0xa8af00). Refer to
/// `System::identity_tangent_test`. O(1).
fn identity_tangent_types(outer: i32, inner: i32) -> Option<bool> {
    let curve = |t: i32| matches!(t, 3..=6 | 18..=21);
    match outer {
        1 => match inner {
            2 | 12 => Some(true),
            t if curve(t) => None,
            _ => Some(false),
        },
        2 | 12 => match inner {
            1 | 2 | 12 => Some(true),
            t if curve(t) => None,
            _ => Some(false),
        },
        3 => match inner {
            1 => Some(true),
            2..=6 | 12 | 18..=21 => None,
            _ => Some(false),
        },
        4..=6 | 18..=21 => match inner {
            1..=6 | 12 | 18..=21 => None,
            _ => Some(false),
        },
        _ => Some(false),
    }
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
    ///    14 with a partner with the flag, and 8 inner bonds, each with the star of D). An inner E of a different
    ///    star whose third node has the identity class of P does not go on. Else Q is the star partner of k, and the
    ///    axes of D and E (slot 287, the third nodes of their stars) must have one identity class (more than 0).
    /// 5. The parameter nodes of the two bonds must agree ([`Self::fixed_parameters_agree`]), and the type of D
    ///    must permit the prune ([`Self::identity_coincident_test`] and [`Self::identity_tangent_test`]). A SYMMETRY
    ///    goes to the prune with no test.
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
    /// With `use_t_nodes`, the two stacks lose their `T_VALUE` bonds ([`Self::identity_rule_bonds`]), and the tests
    /// of the pairs of COINCIDENT and TANGENT bonds also call `DCM2_h_node::consistent_t_nodes(h, k, true)` (0x61df30),
    /// which gives `true` for two bonds and two other bonds with no t node (+80). The port makes no t node (refer to
    /// the module `t_nodes`), thus the test is `true`.
    ///
    /// For an outer EQUAL_RELATIVE_TRANSFORM_END (64), for the stops of [`Self::identity_tangent_test`], for a root of the types 4 to 6
    /// (`n_external_bonds`), and for the panics of the called functions. These paths are not measured (task B.5).
    fn gn_prune_identical(&mut self, p: Id<Partition>, a1: Id<GNode>, offsets: bool, flags: &mut IdentityFlags) {
        if flags.g.contains(&a1) || self.geometry(a1).type_bit & SKIPPED_TYPES != 0 {
            return;
        }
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
                // LABEL_75 of 0xa3f4e0: a third node of the class of the root goes to the next outer bond.
                let third = self.star_third_node(star);
                if class > 0 && class == self.g_nodes[third].identity_class {
                    continue;
                }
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
                let q = match star {
                    // Decompiled lines 253 thru 266: an inner SYMMETRY of the star of D, or with no star, goes to the
                    // next inner bond. So does an inner star whose third node has the class of P.
                    Some(star) => {
                        let Some(inner) = self.star_of_d(e).filter(|&inner| inner != star) else {
                            continue;
                        };
                        let pc = self.g_nodes[partner].identity_class;
                        if pc > 0 && pc == self.g_nodes[self.star_third_node(inner)].identity_class {
                            continue;
                        }
                        self.star_partner(k)
                    }
                    None => self.other_node(k),
                };
                if class <= 0 || class != self.g_nodes[q].identity_class {
                    continue;
                }
                if kind == ConstraintKind::SYMMETRY {
                    // Decompiled lines 283 thru 290: the two axes (slot 287, the third nodes of the two stars) must
                    // have one identity class.
                    let axis = |d: Id<DNode>| self.symmetry_axis(d).expect("a SYMMETRY d node has an axis (slot 287)");
                    let c = self.g_nodes[axis(d)].identity_class;
                    if c <= 0 || c != self.g_nodes[axis(e)].identity_class {
                        continue;
                    }
                }
                if !self.fixed_parameters_agree(h, k) {
                    continue;
                }
                let prune = match kind {
                    // LABEL_66 of 0xa3f4e0: a SYMMETRY goes to the prune with no other test.
                    ConstraintKind::SYMMETRY => true,
                    ConstraintKind::COINCIDENT => self.identity_coincident_test(h, k),
                    ConstraintKind::TANGENT => self.identity_tangent_test(h, k),
                    _ => self.identity_rigid_distance_test(d, e),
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
        // `remove_t_values` (0xa2b430) with `use_t_nodes` (decompiled lines 126 and 229): the bonds of the type 71
        // (`T_VALUE`) leave the stack, and the others keep their order (two reversals through a second stack).
        if self.use_t_nodes(self.partition_of(g)) {
            out.retain(|&h| self.d_nodes[self.bonds[h].d_node].kind.0 != T_VALUE);
        }
        out
    }

    /// `DCM2_g_node::store_all_active_inc_offsets(stack, d)` (0x5e88b0): push the active bonds of `g` in the order of
    /// the list. The function continues on the other node of each identity bond (bit 0 of d +296) and of each
    /// COINCIDENT with the bit 2 of +296 (two nodes of one offset tree), without the d node of that bond. A bond to a
    /// node of the same identity class (+144, more than 0) is not pushed. O(n + b) in the identicals.
    fn store_active_bonds_inc_offsets(&self, g: Id<GNode>, exclude: Option<Id<DNode>>, out: &mut Vec<Id<Bond>>) {
        let class = self.g_nodes[g].identity_class;
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(d) == exclude {
                continue;
            }
            let node = &self.d_nodes[d];
            let other = self.other_node(h);
            let offset = node.kind == ConstraintKind::COINCIDENT && node.flags & D_OFFSET != 0;
            if node.flags & D_IDENTITY != 0 || offset {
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
    /// and `DCM2_p_node_util::fixed_set(p, false, false)` (0x856a90) their fixed sets A and B. If A and B are not
    /// null, slot 85 of the geometry of the owner (`parameter_values_equal`) compares the parameter values of A and B
    /// (`DCM2_p_node::parameter_value`, 0x853440, of B first), and `false` stops the pair (0xa3f961 to `LABEL_70`, the
    /// next inner bond). Then the same for the owner of `k`, with `k` and the pair of `h`. The result is `false` for
    /// a stopped pair.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::parameter_values_equal`].
    fn fixed_parameters_agree(&self, h: Id<Bond>, k: Id<Bond>) -> bool {
        let pair = |b: Id<Bond>| self.bonds[b].pair.expect("a bond of a d node has a pair");
        let fixed = |g: Id<GNode>, b: Id<Bond>| self.parameter_node_of_bond(g, b).and_then(|n| self.fixed_set(n));
        for (g, a, b) in [(self.bonds[h].g_node, h, pair(k)), (self.bonds[k].g_node, k, pair(h))] {
            if let (Some(a), Some(b)) = (fixed(g, a), fixed(g, b)) {
                let vb = self.p_node_parameter_value(b);
                let va = self.p_node_parameter_value(a);
                if !self.parameter_values_equal(g, va, vb) {
                    return false;
                }
            }
        }
        true
    }

    /// The test of a pair of rigid DISTANCE d nodes, the outer `d` and the inner `e`, in `gn_prune_identical`
    /// (0xa3f4e0, decompiled lines 755 thru 770). The result is `true` if `e` is also rigid (+232 bit 0), if the two
    /// values (slot 95, [`Self::solved_value`]) differ by the linear resolution L or less (manager globals +88, a NaN
    /// passes), and if the two ends of `d` have no internal freedoms (`DCM2_g_node::internal_freedoms`,
    /// 0x591250) or the two d nodes have the same circle root of the chirality 1 (+244). O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::solved_value`].
    fn identity_rigid_distance_test(&self, d: Id<DNode>, e: Id<DNode>) -> bool {
        if !self.d_nodes[e].rigid {
            return false;
        }
        // `comisd` with `ja` at 0xa401b4: a NaN goes on to the tests of the ends.
        if (self.solved_value(d) - self.solved_value(e)).abs() > self.globals.resolutions.linear {
            return false;
        }
        let ends = self.d_nodes[d].bonds.map(|b| self.bonds[b].g_node);
        let fixed = ends
            .iter()
            .all(|&g| crate::system::resolve::internal_freedoms(self.geometry(g).kind) <= 0);
        fixed || self.d_nodes[d].circle_roots[1] == self.d_nodes[e].circle_roots[1]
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
    /// Before the switch, a d node of the two (D of `h`, then E of `k`) with no fixed parameter (bit 5 of +296) and a
    /// parallel dependence ([`Self::in_parallel_with_dependence`]) gets `lock_help_points(null)` (0x856560). After
    /// the switch, the same d nodes get `unlock_help_points(null)` (0x8566f0), D first. The help point of a d node
    /// with a fixed parameter is locked from `initialise_before_preprocess` (0x858500). The decompiled lines 398 thru
    /// 735 have three copies of the switch, one for each set of locks, with the same results.
    ///
    /// # Panics
    ///
    /// For `DCM2_st_same_coincident` (0xa8bb90) with no ellipse partner and no two locked partner ends (refer to
    /// [`Self::st_same_coincident_of_ellipse`]): task B.5. That function needs the
    /// help points of `DCM2_collect_bond_data`, `DCM2_gm_near_point`, `DCM2_gm_turning_point`,
    /// `DCM2_parametric_turning_bounds`, and the geometry slots 680 and 576, and no generated model reaches it.
    fn identity_coincident_test(&mut self, h: Id<Bond>, k: Id<Bond>) -> bool {
        let (d, e) = (self.bonds[h].d_node, self.bonds[k].d_node);
        let lock_d = self.d_nodes[d].flags & D_FIXED_PARAMETER == 0 && self.in_parallel_with_dependence(d);
        let lock_e = self.d_nodes[e].flags & D_FIXED_PARAMETER == 0 && self.in_parallel_with_dependence(e);
        for (x, lock) in [(d, lock_d), (e, lock_e)] {
            if lock {
                self.set_help_points_lock(x, true);
            }
        }
        let result = self.identity_coincident_types(h, k);
        for (x, lock) in [(d, lock_d), (e, lock_e)] {
            if lock {
                self.set_help_points_lock(x, false);
            }
        }
        result
    }

    /// The TANGENT path of `gn_prune_identical` (0xa3f4e0, the decompiled lines 350 thru 548) with no t node for the
    /// outer bond `h` and the inner bond `k`: `true` for the prune (`LABEL_117`). O(p) in the p nodes of a shared end.
    ///
    /// 1. If the owner of `h` is the other end of `k`, the p nodes (`DCM2_g_node::parameter_node(d)`, 0x854dc0) of
    ///    that node for the two d nodes D and E are the pair. Then, or else, if the other end of `h` is the owner of
    ///    `k`, the pair is the p node of that node for D and the p node of the owner of `k` for E. Two p nodes go to
    ///    the test of their discontinuity sides (`DCM2_p_node::discon_side`, 0x8543a0), which the port does not have.
    ///    With no p node, the path goes to `LABEL_99`.
    /// 2. The locks of the help points of D and E, as in [`Self::identity_coincident_test`].
    /// 3. The switch on the geometry types of the owners of `h` (outer) and `k` (inner):
    ///    - An outer line (1): an inner circle (2 or 12) gives `true` (`LABEL_133`). Each other inner type that is
    ///      not a curve (3 thru 6 or 18 thru 21) gives `false`.
    ///    - An outer circle (2 or 12): an inner line or circle (1, 2, or 12) gives `true`, and an inner point `false`.
    ///    - An outer ellipse (3): an inner line gives `true`, and an inner point `false`.
    ///    - Each other outer type: `false`, if the inner type is not 1 thru 6, 12, or 18 thru 21.
    ///
    ///    The other cases go to `DCM2_st_same_tangent` (0xa8af00) and `same_spline_tangent`, which the port does not
    ///    have.
    /// 4. The unlocks of the help points, D first.
    ///
    /// `gdb` measured the 6 CAD models of main 486c1fd6 that stopped at `DCM2_tan_tan_par_alignments` (the seeds 22500,
    /// 25069, 27810, 34972, 38178, and 39970, task C.1ih): two lines of one identity class with a TANGENT to one circle.
    ///
    /// # Panics
    ///
    /// For two p nodes of the step 1 (task B.5), and for the cases of `DCM2_st_same_tangent` (task B.5).
    fn identity_tangent_test(&mut self, h: Id<Bond>, k: Id<Bond>) -> bool {
        let (d, e) = (self.bonds[h].d_node, self.bonds[k].d_node);
        let (own_h, other_h) = (self.bonds[h].g_node, self.other_node(h));
        let (own_k, other_k) = (self.bonds[k].g_node, self.other_node(k));
        let p_node = |g: Id<GNode>, x: Id<DNode>| {
            let node = &self.d_nodes[x];
            let b = if self.bonds[node.bonds[0]].g_node == g {
                node.bonds[0]
            } else {
                node.bonds[1]
            };
            self.parameter_node_of_bond(g, b)
        };
        let pair = if other_h == own_k {
            Some((p_node(other_h, d), p_node(own_k, e)))
        } else if own_h == other_k {
            Some((p_node(own_h, d), p_node(own_h, e)))
        } else {
            None
        };
        assert!(
            !matches!(pair, Some((Some(_), Some(_)))),
            "DCM2_p_node::discon_side (0x8543a0) of the TANGENT pair of gn_prune_identical (0xa3f4e0) comes with task \
             B.5"
        );
        let lock_d = self.d_nodes[d].flags & D_FIXED_PARAMETER == 0 && self.in_parallel_with_dependence(d);
        let lock_e = self.d_nodes[e].flags & D_FIXED_PARAMETER == 0 && self.in_parallel_with_dependence(e);
        for (x, lock) in [(d, lock_d), (e, lock_e)] {
            if lock {
                self.set_help_points_lock(x, true);
            }
        }
        let outer = self.geometry(own_h).kind.0;
        let inner = self.geometry(own_k).kind.0;
        let Some(result) = identity_tangent_types(outer, inner) else {
            panic!(
                "DCM2_st_same_tangent (0xa8af00) of the TANGENT pair of the types {outer} and {inner} in \
                 gn_prune_identical (0xa3f4e0) comes with task B.5"
            )
        };
        for (x, lock) in [(d, lock_d), (e, lock_e)] {
            if lock {
                self.set_help_points_lock(x, false);
            }
        }
        result
    }

    /// The switch of the COINCIDENT path of `gn_prune_identical` (0xa3f4e0) on the geometry types of the owners of the
    /// outer bond `h` and the inner bond `k`: refer to [`Self::identity_coincident_test`]. O(1).
    fn identity_coincident_types(&self, h: Id<Bond>, k: Id<Bond>) -> bool {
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
        if !same_coincident {
            return false;
        }
        let pair = |x: Id<Bond>| self.bonds[x].pair.expect("a bond of a d node has the other bond (+64)");
        let (a, b) = if outer == 0 { (h, pair(k)) } else { (pair(h), k) };
        if let Some(result) = self.st_same_coincident_of_ellipse(a, b) {
            return result;
        }
        panic!(
            "DCM2_st_same_coincident (0xa8bb90) of the COINCIDENT pair of the types {outer} and {inner} in \
             gn_prune_identical (0xa3f4e0) comes with task B.5"
        )
    }

    /// `DCM2_st_same_coincident(a, b)` (0xa8bb90) with the bond data of the bonds `a` and `b`, for an ellipse
    /// partner: the result, or `None` if no partner is an ellipse. O(1).
    ///
    /// The partner of a bond is the geometry +8 of its bond data (the g node at the other end). The function first
    /// makes the help points of the two ends of each bond (`dm_help_point` and `dm_help_point_f`), and the near points
    /// of a partner end with no help point. These help points have no effect on the result for an ellipse:
    ///
    /// - If the help points of the two partner ends are locked (+28 or +32 is 1), the result is slot 85 of the
    ///   partner of `a` (`parameter_values_equal`, [`Self::parameter_values_equal`]) with the parameter
    ///   (`DCM2_help_point::parameter(true)`) of the partner end of `a`, then of `b` (0xa8bf96).
    /// - Else, if one of the two partners is an ellipse (the type 3), the result is `true` (decompiled lines 83 to
    ///   88).
    ///
    /// # Panics
    ///
    /// For a locked partner end with a help vector, and for the panics of [`Self::parameter_values_equal`].
    fn st_same_coincident_of_ellipse(&self, a: Id<Bond>, b: Id<Bond>) -> Option<bool> {
        self.st_same_coincident_of_ellipse_in(a, b, self.bond_globals().view.state)
    }

    /// [`Self::st_same_coincident_of_ellipse`] with the help parameters read in the apply state `state`: the status
    /// of the g2 globals at the call (11 in `DCM2_t_node_occ_base::equal_t_chirality_ok`, 0xb07ce0). O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::st_same_coincident_of_ellipse`].
    pub(crate) fn st_same_coincident_of_ellipse_in(
        &self,
        a: Id<Bond>,
        b: Id<Bond>,
        state: crate::model::view::ApplyState,
    ) -> Option<bool> {
        let partner_end = |x: Id<Bond>| {
            let node = &self.d_nodes[self.bonds[x].d_node];
            let end = usize::from(node.bonds[0] == x);
            (node.data.parameters[end], node.data.vectors[end])
        };
        let partner_locked = |x: Id<Bond>| {
            let (parameter, vector) = partner_end(x);
            parameter.is_some_and(|e| e.help.locked()) || vector.is_some_and(|e| e.locked())
        };
        if partner_locked(a) && partner_locked(b) {
            let globals = self.bond_globals();
            // `dm_help_point_f` (0x38c340): a new help point of the partner gets `new_parameter(parameter(true))` of
            // the help object of the end.
            let [ta, tb] = [a, b].map(|x| {
                let end = partner_end(x).0.expect(
                    "DCM2_help_point::parameter of a locked help vector in DCM2_st_same_coincident (0xa8bb90) comes \
                     with task B.5",
                );
                let limits = crate::system::normal_help::curve_limits(&self.bond_geometry(self.other_node(x)));
                let mut hp = crate::model::help_parameter::HelpParameter::new(false);
                hp.new_parameter(end.help.parameter(state, true), limits, globals.epsilon);
                hp.parameter(state, true)
            });
            return Some(self.parameter_values_equal(self.other_node(a), ta, tb));
        }
        let ellipse = [a, b]
            .iter()
            .any(|&x| self.geometry(self.other_node(x)).kind == crate::model::kinds::GeometryKind::ELLIPSE);
        ellipse.then_some(true)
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

    /// `DCM2_id_pruner::ranking(d)` (0xa2e5e0) of the partition `p`. O(b) for the test of a parallel dependence.
    ///
    /// The tests, in this sequence:
    ///
    /// 1. A d node between fixed geometries (bit 1 of +296) gives 7.
    /// 2. A parallel dependence ([`Self::in_parallel_with_dependence`]) gives 5, or 6 with a fixed parameter (bit 5).
    /// 3. With `use_t_nodes`, a t node (+80) of the first bond or of its pair whose byte +584 is set
    ///    ([`crate::system::t_nodes::TNodeData::interp_parameter`]) gives 9.
    /// 4. A fixed parameter (bit 5) gives 4, bit 7 gives 3, and the equal parameter bonds (bit 6) give 2.
    /// 5. An ellipse end with help points (`n_help_points` more than 0) gives 1.
    /// 6. Else 8 for a half space (`half_space_set`, 0x40e730: +92 or +96 of the data), or 0.
    ///
    /// The four `do_prune` calls of step 801 of `x2_comsol_pattern` read the ranks 0 and 0.
    ///
    /// # Panics
    ///
    /// For an EQUAL_DISTANCE with no half space in its data (slots 319 and 320 of
    /// `half_space_set`, task B.5).
    fn identity_rank(&self, p: Id<Partition>, d: Id<DNode>) -> i32 {
        let node = &self.d_nodes[d];
        if node.flags & D_BETWEEN_FIXED != 0 {
            return 7;
        }
        if self.in_parallel_with_dependence(d) {
            return if node.flags & D_FIXED_PARAMETER != 0 { 6 } else { 5 };
        }
        // With `use_t_nodes`: the t node (+80) of the first bond (+120), then of its pair (+64), with the byte +584
        // set gives 9.
        if self.use_t_nodes(p) {
            let first = node.bonds[0];
            let pair = self.bonds[first]
                .pair
                .expect("a bond of a d node has the other bond (+64)");
            let interp = |h: Id<Bond>| {
                self.bonds[h]
                    .t_node
                    .and_then(|t| self.g_nodes[t].t_node.as_deref())
                    .is_some_and(|data| data.interp_parameter)
            };
            if interp(first) || interp(pair) {
                return 9;
            }
        }
        if node.flags & D_FIXED_PARAMETER != 0 {
            return 4;
        }
        if node.flags & D_RANK_THREE != 0 {
            return 3;
        }
        if node.flags & D_EQUAL_PARAMETER != 0 {
            return 2;
        }
        let h = node.bonds[0];
        let ellipse = [self.bonds[h].g_node, self.other_node(h)]
            .iter()
            .any(|&g| self.geometry(g).kind == GeometryKind::ELLIPSE);
        if ellipse && self.n_help_points(d) > 0 {
            return 1;
        }
        if node.data.half_spaces != [0, 0] {
            return 8;
        }
        assert!(
            node.kind != ConstraintKind::EQUAL_DISTANCE,
            "half_space_set (0x40e730) of an EQUAL_DISTANCE (slots 319 and 320) in DCM2_id_pruner::ranking (0xa2e5e0) \
             comes with task B.5"
        );
        0
    }

    /// The static `make_equal_parameter(h1, h2, same_only)` (0xa3e540): `true` if the function makes an internal
    /// EQUAL_PARAMETER d node for the parameters of the bonds `h1` and `h2`. O(n) in the p nodes and the bonds of the
    /// two g nodes, plus the construct.
    ///
    /// 1. With two different g nodes g1 and g2 of the bonds: `same_only` gives `false`. Else the identity classes
    ///    (+144) of the offset bases of g1 and g2 must be more than 0 and the same.
    /// 2. g1 and g2 must be alias parametrics, and `make_parameter_node` of g1 with the d node of `h1` and of g2 with
    ///    the d node of `h2` must give the p nodes p1 and p2.
    /// 3. If `find_equal_para(p, true)` of p1 (on the two g nodes of its d node) gives a class, and p2 gives the same
    ///    class, the result is `false`.
    /// 4. Else the EQUAL_PARAMETER d node of p1 and p2 at the head of `system_dimension_list` of the partition of g1
    ///    (+144), with `construct` on `unknown_list` (+56): [`Self::make_internal_equal_parameter`]. The result is
    ///    `true`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::make_parameter_node`] and [`Self::make_internal_equal_parameter`].
    fn make_equal_parameter_of_bonds(&mut self, h1: Id<Bond>, h2: Id<Bond>, same_only: bool) -> bool {
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        if g1 != g2 {
            if same_only {
                return false;
            }
            let class = |s: &Self, g: Id<GNode>| s.g_nodes[s.offset_root(g)].identity_class;
            let c1 = class(self, g1);
            if c1 <= 0 || c1 != class(self, g2) {
                return false;
            }
        }
        if !(self.an_alias_parametric(g1) && self.an_alias_parametric(g2)) {
            return false;
        }
        let (d1, d2) = (self.bonds[h1].d_node, self.bonds[h2].d_node);
        let Some((p1, _)) = self.make_parameter_node(g1, d1) else {
            return false;
        };
        let Some((p2, _)) = self.make_parameter_node(g2, d2) else {
            return false;
        };
        let class_of = |s: &Self, d: Id<DNode>, p: Id<crate::system::p_node::PNode>| {
            let [a, b] = s.d_nodes[d].bonds.map(|x| s.bonds[x].g_node);
            s.find_equal_para(a, b, p, true)
        };
        let first = class_of(self, d1, p1);
        if first.is_some() && first == class_of(self, d2, p2) {
            return false;
        }
        let p = self.partition_of(g1);
        let lists = (self.partitions[p].unknown, self.partitions[p].system_dimensions);
        let _ = self.make_internal_equal_parameter(p1, p2, lists);
        true
    }

    /// `find_equal_para(other end, null, true)` (0x4693c0) on the g node of the bond `h`, with the g node of its pair
    /// as the other end. O(b) in the active bonds of the g node.
    fn equal_para_of_bond(&self, h: Id<Bond>) -> Option<Id<GNode>> {
        self.find_equal_para_of(self.bonds[h].g_node, self.other_node(h), None, true)
    }

    /// The prune of `do_prune` (0xa3e740) at `LABEL_24`: slot 58 of `d` (`DCM2_d_node::prune`, 0x4145f0) with the
    /// status 15, then the bits 0x20, 0x40, and 0x80 of +296 become 0. O(1), plus the moves of the two bonds.
    fn prune_identical_parameter(&mut self, d: Id<DNode>) {
        self.identity_prune(d);
        self.d_nodes[d].flags &= !(D_FIXED_PARAMETER | D_EQUAL_PARAMETER | D_RANK_THREE);
    }

    /// Slot 58 of `d` with the status 15 (`REDUNDANT`) in `do_prune` (0xa3e740). O(1), plus the moves of the bonds.
    ///
    /// A star d node of a symmetry star (the SYMMETRY of an outer bond) has `DCM2_star_d_node::prune` (0x9caf90):
    /// slot 367 of its star, `DCM2_rigid_star_node::prune_whole` (0x931c50), prunes the three star d nodes
    /// ([`Self::prune_symmetry_star_d_with`]). Each other d node has `DCM2_d_node::prune` (0x4145f0) with no t node
    /// ([`Self::prune_without_t_nodes`]).
    ///
    /// Measured with `gdb` in the CAD model of the seed 7677 (step 113): `imply_extra_symmetries_case_1` makes
    /// three SYMMETRIC constraints of the lines cn 5 and cn 2 about the axis cn 70. The root cn 7 (an identical of cn
    /// 5) then prunes two of the three stars, each with its three star d nodes.
    fn identity_prune(&mut self, d: Id<DNode>) {
        if self.symmetry_star_of_d(d).is_some() {
            self.prune_symmetry_star_d_with(d, NodeStatus::Redundant);
        } else {
            self.prune_without_t_nodes(d, NodeStatus::Redundant);
        }
    }

    /// `DCM2_id_pruner::do_prune()` (0xa3e740) of the bonds `h1` (+24) and `h2` (+32) of the pruner, in the partition
    /// `p`. The result is 2 for the prune of the d node of `h2`, and 1 for the prune of the d node of `h1`. O(1), plus
    /// the moves of the two bonds.
    ///
    /// r1 and r2 are the ranks of the two d nodes ([`Self::identity_rank`]), and the flags are the flag words +296 of
    /// the two d nodes at the start. The decompiled labels give the steps:
    ///
    /// 1. The ranks 0 and 0: `make_equal_parameter(.., true)` ([`Self::make_equal_parameter_of_bonds`]) of the two
    ///    bonds, then of their pairs. If one makes a d node, the ranks are read again and step 2 follows. Else, with
    ///    no bit 6 in the flags of `h2`, `LABEL_26` with the ranks 0. With the bit 6, the classes E1 and E2 of the
    ///    bonds `h1` and `h2` (`find_equal_para(null)`, [`Self::equal_para_of_bond`]), and n1 the fixed p nodes of
    ///    E1 (`n_fixed_pnode`), then `LABEL_11`.
    /// 2. The ranks 4 and 4: `conflicting_fixed_pnodes` of the bonds and of their pairs gives 0, else the d node of
    ///    `h2` gets the prune of `LABEL_24` ([`Self::prune_identical_parameter`]) and the result is 2.
    /// 3. `LABEL_33` (r1 < r2 with the bit 6 of `h1`, or r1 ≥ r2 with the bit 6 of `h2`, or the two bits): E1 and
    ///    E2. A rank r1 more than 2 gives n1 = 1. Else E1 gives n1, and with no E1 a rank r2 more than 2 goes to
    ///    `LABEL_50`. Each other path goes to `LABEL_26` (`LABEL_56`).
    /// 4. `LABEL_11`: no E2 goes to `LABEL_16`. Else n1 = 0, or no fixed p node of E2, also goes to `LABEL_16`. Else
    ///    `conflicting_fixed_pnodes` (`LABEL_15`) goes to `LABEL_16` or to `LABEL_26`.
    /// 5. `LABEL_16`: `make_equal_parameter(.., false)` of the two bonds, then of their pairs.
    /// 6. `LABEL_26`: `collect_constraint_loops(2)` must be false. If r2 ≤ r1, the d node of `h2` is pruned: a rank 2
    ///    thru 4 gives the prune of `LABEL_24`, else slot 58 (`DCM2_d_node::prune`, 0x4145f0) with the status 15 and
    ///    the bit 0x40000 of +296, if it has no bit 1 of +296. Else the d node of `h1` in the same way, with the rank
    ///    of step 3 or 4 (0 after step 1).
    ///
    /// With no t node, slot 58 is `prune_without_t_nodes` and a read of `in_parallel_with_dependence`.
    /// `DCM2_t_node::original_bond_pruned` needs t nodes, and the port has none. The four `do_prune` calls of step 801
    /// of `x2_comsol_pattern` read the ranks 0 and 0.
    ///
    /// # Panics
    ///
    /// For a constraint loop of the kind 3 ("prune_identical"): task B.5. Also for the panics of
    /// [`Self::identity_rank`], [`Self::make_equal_parameter_of_bonds`], and [`Self::conflicting_fixed_pnodes`].
    pub(crate) fn do_prune_identical(&mut self, p: Id<Partition>, h1: Id<Bond>, h2: Id<Bond>) -> i32 {
        /// The decompiled labels of `do_prune` after the tests of the ranks
        #[derive(Clone, Copy, PartialEq, Eq)]
        enum Step {
            Label11,
            Label13,
            Label15,
            Label16,
            Label26,
            Label50,
        }
        let (d1, d2) = (self.bonds[h1].d_node, self.bonds[h2].d_node);
        let first_flags = self.d_nodes[d1].flags;
        let second_flags = self.d_nodes[d2].flags;
        let pair = |s: &Self, b: Id<Bond>| s.bonds[b].pair.expect("a bond of a d node has a pair");
        let (q1, q2) = (pair(self, h1), pair(self, h2));
        let (mut r1, mut r2) = (self.identity_rank(p, d1), self.identity_rank(p, d2));
        // v10 of the original: the bit 6 of `h2`, then the rank r1 at some labels.
        let mut v10: i32 = if second_flags & D_EQUAL_PARAMETER != 0 { 0x40 } else { 0 };
        let (mut low1, mut low2) = (0, 0);
        let (mut n1, mut no_fixed_2) = (0, false);
        let mut e2 = None;
        let mut step = None;
        if r1 | r2 == 0 {
            let made =
                self.make_equal_parameter_of_bonds(h1, h2, true) || self.make_equal_parameter_of_bonds(q1, q2, true);
            if made {
                (r1, r2) = (self.identity_rank(p, d1), self.identity_rank(p, d2));
            } else {
                r2 = 0;
                if v10 == 0 {
                    step = Some(Step::Label26);
                } else {
                    let e1 = self.equal_para_of_bond(h1);
                    e2 = self.equal_para_of_bond(h2);
                    r1 = 0;
                    n1 = e1.map_or(0, |e| self.n_fixed_pnode(e));
                    step = Some(Step::Label11);
                }
            }
        }
        let mut step = match step {
            Some(s) => s,
            None => {
                if r2 == 4 && r1 == 4 {
                    if self.conflicting_fixed_pnodes(h1, h2) || self.conflicting_fixed_pnodes(q1, q2) {
                        return 0;
                    }
                    self.prune_identical_parameter(d2);
                    return 2;
                }
                (low1, low2) = (r1, r2);
                let to_33 = if first_flags & D_EQUAL_PARAMETER != 0 {
                    r1 < r2 || v10 != 0
                } else {
                    r1 >= r2 && v10 != 0
                };
                if to_33 {
                    let e1 = self.equal_para_of_bond(h1);
                    e2 = self.equal_para_of_bond(h2);
                    if r1 > 2 {
                        n1 = 1;
                        if r2 > 2 {
                            v10 = r1;
                            Step::Label15
                        } else {
                            Step::Label11
                        }
                    } else if let Some(e) = e1 {
                        n1 = self.n_fixed_pnode(e);
                        no_fixed_2 = r2 == 4 && r1 == 4;
                        if r2 > 2 {
                            v10 = r1;
                            Step::Label13
                        } else {
                            Step::Label11
                        }
                    } else if r2 > 2 {
                        Step::Label50
                    } else {
                        n1 = 0;
                        Step::Label11
                    }
                } else {
                    v10 = r1;
                    Step::Label26
                }
            }
        };
        while step != Step::Label26 {
            step = match step {
                Step::Label11 => match e2 {
                    None => Step::Label50,
                    Some(e) => {
                        v10 = r1;
                        no_fixed_2 = self.n_fixed_pnode(e) == 0;
                        Step::Label13
                    }
                },
                Step::Label13 if n1 == 0 || no_fixed_2 => Step::Label16,
                Step::Label13 => Step::Label15,
                Step::Label15 => {
                    if self.conflicting_fixed_pnodes(h1, h2) || self.conflicting_fixed_pnodes(q1, q2) {
                        Step::Label16
                    } else {
                        Step::Label26
                    }
                }
                Step::Label50 => {
                    v10 = r1;
                    Step::Label16
                }
                Step::Label16 => {
                    let _ = self.make_equal_parameter_of_bonds(h1, h2, false);
                    let _ = self.make_equal_parameter_of_bonds(q1, q2, false);
                    Step::Label26
                }
                Step::Label26 => Step::Label26,
            };
        }
        assert!(
            !self.collect_constraint_loops(p, 2),
            "the constraint loop prune_identical (kind 3) of DCM2_id_pruner::do_prune (0xa3e740) comes with task B.5"
        );
        let (pruned, rank, result) = if low2 <= low1 { (d2, r2, 2) } else { (d1, v10, 1) };
        if (2..=4).contains(&rank) {
            self.prune_identical_parameter(pruned);
        } else if self.d_nodes[pruned].flags & D_BETWEEN_FIXED == 0 {
            self.identity_prune(pruned);
            self.d_nodes[pruned].flags |= D_ID_PRUNED;
        }
        result
    }

    /// The static `conflicting_fixed_pnodes(h1, h2)` (0xa21120) of `do_prune`: the compare of the parameters of the
    /// fixed p nodes of the two bonds and of their equal parameter classes. O(b) in the bonds of the two g nodes.
    ///
    /// g1 and g2 are the g nodes of `h1` and `h2`, and d1 and d2 their d nodes.
    ///
    /// 1. P1 = `DCM2_g_node::parameter_node(d1)` (0x854dc0, [`Self::existing_p_node`]) of g1, and P2 the same of g2
    ///    with d2. If the two are fixed (+248 is 0), slot 85 of g1 (`parameter_values_equal`) of the parameters of P1
    ///    and P2 (`DCM2_p_node::parameter_value`, 0x853440) gives `false`: the result is `true`.
    /// 2. Else E1 = `find_equal_para(g1, o1, null, true)` with o1 the other end of d1, and E2 the same for g2. If E1
    ///    and E2 each have a fixed p node (`n_fixed_pnode(&q)`, 0x485790, which gives the last one, Q1 and Q2), the
    ///    result is the opposite of slot 85 of the g node of Q1 (`DCM2_p_node::parametric`) of the parameters of Q1
    ///    and Q2. Else the result is `false`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::parameter_values_equal`].
    fn conflicting_fixed_pnodes(&self, h1: Id<Bond>, h2: Id<Bond>) -> bool {
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let (d1, d2) = (self.bonds[h1].d_node, self.bonds[h2].d_node);
        let fixed = |p: Option<Id<crate::system::p_node::PNode>>| {
            p.filter(|&p| self.p_nodes.nodes[p].fixed == crate::system::nodes::FixedState::FIXED)
        };
        if let (Some(p1), Some(p2)) = (fixed(self.existing_p_node(g1, d1)), fixed(self.existing_p_node(g2, d2))) {
            let (t1, t2) = (self.p_node_parameter_value(p1), self.p_node_parameter_value(p2));
            if !self.parameter_values_equal(g1, t1, t2) {
                return true;
            }
        }
        let last_fixed = |h: Id<Bond>| self.equal_para_of_bond(h).and_then(|e| self.last_fixed_pnode(e));
        let Some(q1) = last_fixed(h1) else {
            return false;
        };
        let Some(q2) = last_fixed(h2) else {
            return false;
        };
        let (t1, t2) = (self.p_node_parameter_value(q1), self.p_node_parameter_value(q2));
        !self.parameter_values_equal(self.parametric(q1), t1, t2)
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::model::list::{NodeList, move_to_list};
    use crate::system::test_app::{Shape, TestApp};

    /// The switch of the TANGENT path: a line and a circle give the prune, a line and a line or a point do not, and
    /// a curve goes to `DCM2_st_same_tangent`.
    #[test]
    fn the_tangent_path_prunes_the_tangents_of_a_line_and_a_circle() {
        for (outer, inner, result) in [
            (1, 2, Some(true)),
            (1, 12, Some(true)),
            (2, 1, Some(true)),
            (12, 2, Some(true)),
            (3, 1, Some(true)),
            (1, 1, Some(false)),
            (1, 0, Some(false)),
            (2, 0, Some(false)),
            (0, 2, Some(false)),
            (1, 5, None),
            (2, 3, None),
            (3, 2, None),
            (5, 1, None),
            (5, 0, Some(false)),
        ] {
            assert_eq!(
                identity_tangent_types(outer, inner),
                result,
                "the types {outer} and {inner}"
            );
        }
    }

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
    fn a_second_symmetric_star_of_the_same_ends_and_axis_is_pruned_whole() {
        // The lines A (1) and B (2) with two SYMMETRIC constraints about the line X (3), as in CAD 7677.
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        app.shapes.insert(2, Shape::Line([0.0, -1.0], [1.0, 0.0]));
        app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        for a in [10, 11] {
            app.dimensions.insert(a, (DType::Symmetric, 0.0));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let [a, b, x] = [1, 2, 3].map(|n| s.add_g(AppPtr::from_addr(n)).expect("a line"));
        for (g, class) in [(a, 1), (b, 2), (x, 3)] {
            s.g_nodes[g].identity_class = class;
        }
        let stars = [10, 11].map(|n| {
            let d = s.add_d3(AppPtr::from_addr(n), a, b, x).expect("a SYMMETRIC");
            s.prepare_symmetric_for_resolve(d, true);
            s.d_nodes[d].star.expect("the star")
        });
        s.prune_identical(s.main, false);
        let pruned = |s: &System<TestApp>, star| s.star_d_nodes(star).map(|d| passive(s, d));
        let states = stars.map(|star| pruned(&s, star));
        // One star keeps its three star d nodes, and the other loses all three (DCM2_star_d_node::prune).
        assert!(states.contains(&[false; 3]), "{states:?}");
        assert!(states.contains(&[true; 3]), "{states:?}");
        let gone = stars[usize::from(states[0] == [false; 3])];
        let rigid = s.g_nodes[gone].rigid_star.expect("a rigid star");
        assert_eq!(rigid.component, 0, "prune_whole (0x931c50) clears the component");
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
    fn the_walk_with_offsets_goes_through_an_offset_coincident() {
        let (mut s, g, d) = shape();
        let identity = s.identity_rule_bonds(g[0], false);
        s.d_nodes[d[4]].flags = D_OFFSET;
        // Without offsets, the bond to B has the class of A and is not pushed.
        assert_eq!(s.identity_rule_bonds(g[0], false).len(), 2);
        // With offsets, the COINCIDENT with the bit 2 goes on to B as the identity bond did.
        assert_eq!(s.identity_rule_bonds(g[0], true), identity);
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
    fn the_flags_and_the_half_spaces_give_the_ranks_of_the_original() {
        let (mut s, _, d) = shape();
        s.d_nodes[d[0]].data.half_spaces = [0, 1];
        assert_eq!(s.identity_rank(s.main, d[0]), 8);
        for (flags, rank) in [
            (D_EQUAL_PARAMETER, 2),
            (D_RANK_THREE | D_EQUAL_PARAMETER, 3),
            (D_FIXED_PARAMETER | D_RANK_THREE, 4),
            (D_BETWEEN_FIXED | D_FIXED_PARAMETER, 7),
        ] {
            s.d_nodes[d[0]].flags = flags;
            assert_eq!(s.identity_rank(s.main, d[0]), rank, "the flags {flags:#x}");
        }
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
        let (mut s, _, d) = shape();
        assert_eq!(s.requires_move(d[0]), 0);
        assert_eq!(s.requires_move(d[1]), 0);
        assert_eq!(s.requires_move(d[3]), 0);
        // Two bonds on lines and points: no alias parametric, thus no EQUAL_PARAMETER d node.
        let (h0, h1) = (s.d_nodes[d[0]].bonds[0], s.d_nodes[d[1]].bonds[0]);
        assert!(!s.make_equal_parameter_of_bonds(h0, h1, true));
        assert!(!s.make_equal_parameter_of_bonds(h0, h1, false));
    }
}
