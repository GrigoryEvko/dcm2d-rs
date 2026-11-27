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

/// The geometry types that need `DCM2_st_same_coincident` (0xa4bb90) in the COINCIDENT path of
/// `gn_prune_identical`: the types 3 to 6 and 18 to 21. O(1).
const fn needs_same_coincident(t: i32) -> bool {
    matches!(t, 3..=6 | 18..=21)
}

/// The COINCIDENT path of `gn_prune_identical` (0xa3f4e0, decompiled lines 553 to 735) with no fixed parameter and
/// no parallel dependence: `Some(true)` for the prune (`LABEL_117`), `Some(false)` for no prune (`LABEL_70`), and
/// `None` for `DCM2_st_same_coincident`. `outer` is the geometry type of the owner of the outer bond, and `inner` the
/// type of the owner of the inner bond. O(1).
const fn coincident_decision(outer: i32, inner: i32) -> Option<bool> {
    match outer {
        1 | 2 | 12 => Some(true),
        0 => match inner {
            1 | 2 | 12 => Some(true),
            t if needs_same_coincident(t) => None,
            _ => Some(false),
        },
        t if needs_same_coincident(t) => None,
        _ => Some(false),
    }
}

impl<F: Application> System<F> {
    /// `DCM2_prune_identical(unknown_list, a2)` (0xa405e0) of the partition `p`, with `offsets` for `a2`. O(n · b²)
    /// for n nodes and b bonds in the identicals of a root and of a partner.
    ///
    /// 1. Each node of `unknown_list` with no type bit of 0xA703800, from the head, that has no flag:
    ///    [`Self::gn_prune_identical`], then the flag on the node and its active identicals (`set_flag_on_identicals`).
    /// 2. Each node of the type 4 (`PARAMETRIC`) of the list: a second DEPENDENCE or SIMPLE_DEPENDENCE to the same
    ///    dependee gets `prune(14)`.
    ///
    /// # Panics
    ///
    /// For a set (the original also walks its member list, which the port does not have), for a parametric node with
    /// a DEPENDENCE or SIMPLE_DEPENDENCE of which it is the dependent, and for the panics of
    /// [`Self::gn_prune_identical`].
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
            assert!(
                self.geometry(g).type_bit & SET_TYPE_BITS == 0,
                "the members of a set in DCM2_prune_identical (0xa405e0) come with task B.5: the port has no member list"
            );
        }
        for &g in &nodes {
            if self.geometry(g).kind != GeometryKind::PARAMETRIC {
                continue;
            }
            let dependent = self.active_bonds(g).into_iter().any(|h| {
                let d = self.bonds[h].d_node;
                let node = &self.d_nodes[d];
                matches!(
                    node.kind,
                    ConstraintKind::DEPENDENCE | ConstraintKind::SIMPLE_DEPENDENCE
                ) && self.bonds[node.bonds[0]].g_node == g
            });
            assert!(
                !dependent,
                "the dependences of a parametric geometry in DCM2_prune_identical (0xa405e0) come with task B.5"
            );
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
    /// 6. `DCM2_id_pruner(h, k')` (0xa2e560) and `do_prune` ([`Self::do_prune_identical`]). k' is the pair of k,
    ///    unless the owners of h and k have one identity class.
    ///
    /// # Panics
    ///
    /// With t nodes (`remove_t_values`), for an outer EQUAL_RELATIVE_TRANSFORM_END (64), for an inner SYMMETRY of a
    /// different star (slot 287), for a TANGENT or a rigid DISTANCE pair, for a root of the types 4 to 6 (`n_external_bonds`), for the swap of the bonds after
    /// `requires_move`, and for the panics of the called functions. These paths are not measured (task B.5).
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
                if let Some(star) = star {
                    let other = self.star_of_d(e);
                    assert!(
                        other.is_none() || other == Some(star),
                        "two SYMMETRY stars in gn_prune_identical (0xa3f4e0) come with task B.5"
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
                assert!(
                    kind != ConstraintKind::COINCIDENT || self.requires_move(d) != 1,
                    "the swap of the bonds after requires_move (0xa269b0) in gn_prune_identical (0xa3f4e0) comes with \
                     task B.5"
                );
                let (gh, gk) = (self.bonds[h].g_node, self.bonds[k].g_node);
                let other_class = self.g_nodes[gk].identity_class;
                let second = if other_class <= 0 || other_class != self.g_nodes[gh].identity_class {
                    self.bonds[k].pair.expect("a bond of a d node has a pair")
                } else {
                    k
                };
                self.do_prune_identical(p, h, second);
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
    fn store_active_bonds_inc_offsets(&self, g: Id<GNode>, exclude: Option<Id<DNode>>, out: &mut Vec<Id<Bond>>) {
        let class = self.g_nodes[g].identity_class;
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(d) == exclude {
                continue;
            }
            let node = &self.d_nodes[d];
            let other = self.other_node(h);
            if node.flags & D_IDENTITY != 0 || (node.kind == ConstraintKind::COINCIDENT && node.flags & D_OFFSET != 0) {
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
    /// the inner bond `k`: `true` for the prune. Refer to [`coincident_decision`]. O(b) for the dependence tests.
    ///
    /// # Panics
    ///
    /// For a d node with a fixed parameter (bit 5 of +296) or a parallel dependence: the paths of `lock_help_points`
    /// (0x856500) are not measured. For `DCM2_st_same_coincident` (0xa4bb90). Both come with task B.5.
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
        coincident_decision(outer, inner).unwrap_or_else(|| {
            panic!(
                "DCM2_st_same_coincident (0xa4bb90) of the types {outer} and {inner} in gn_prune_identical (0xa3f4e0) \
                 comes with task B.5"
            )
        })
    }

    /// `DCM2_d_node::in_parallel_with_dependence(false)` (0x408ab0) of `d`: `false` if no end of `d` has the type 4,
    /// 5, or 6. O(1).
    ///
    /// # Panics
    ///
    /// For an end of the types 4 to 6: the walk of the dependences is not measured (task B.5).
    fn in_parallel_with_dependence(&self, d: Id<DNode>) -> bool {
        let h = self.d_nodes[d].bonds[0];
        let ends = [self.bonds[h].g_node, self.other_node(h)];
        assert!(
            ends.iter().all(|&g| !matches!(self.geometry(g).kind.0, 4..=6)),
            "DCM2_d_node::in_parallel_with_dependence (0x408ab0) with an end of the types 4 to 6 in \
             DCM2_prune_identical comes with task B.5"
        );
        false
    }

    /// `requires_move(d)` (0xa269b0, the part of the COINCIDENT) of `d`: 0 unless the ends are a free point and a fixed
    /// line. O(1).
    ///
    /// # Panics
    ///
    /// For a free point and a fixed line: `DCM2_gm_distance_to_point` and the results 1 and 2 are not measured (task
    /// B.5).
    fn requires_move(&self, d: Id<DNode>) -> i32 {
        let h = self.d_nodes[d].bonds[0];
        let (g1, g2) = (self.bonds[h].g_node, self.other_node(h));
        let (t1, t2) = (self.geometry(g1).kind.0, self.geometry(g2).kind.0);
        let (point, other, other_type) = if t1 == 0 {
            (g1, g2, t2)
        } else if t2 == 0 {
            (g2, g1, t1)
        } else {
            return 0;
        };
        if other_type != 1 || self.g_nodes[point].fixed.0 == 0 || self.g_nodes[other].fixed.0 != 0 {
            return 0;
        }
        panic!("requires_move (0xa269b0) of a free point and a fixed line comes with task B.5")
    }

    /// `DCM2_id_pruner::ranking(d)` (0xa2e5e0) of the partition `p`. O(1).
    ///
    /// 7 for a d node between fixed geometries (bit 1 of +296), 5 or 6 for a parallel dependence, 4 for a fixed
    /// parameter (bit 5), 3 for bit 7, 2 for the equal parameter bonds (bit 6), 1 for an ellipse end with help points,
    /// and else 8 for a half space (`half_space_set`, 0x40e730) or 0.
    ///
    /// # Panics
    ///
    /// With t nodes (the rank 9), for an ellipse end (`n_help_points`), and for an EQUAL_DISTANCE with no half space
    /// (slots 319 and 320): task B.5.
    fn identity_rank(&self, p: Id<Partition>, d: Id<DNode>) -> i32 {
        let node = &self.d_nodes[d];
        if node.flags & D_BETWEEN_FIXED != 0 {
            return 7;
        }
        if self.in_parallel_with_dependence(d) {
            return 5 + i32::from(node.flags & D_FIXED_PARAMETER != 0);
        }
        assert!(
            !self.use_t_nodes(p),
            "the t nodes of DCM2_id_pruner::ranking (0xa2e5e0) come with task B.5"
        );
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
        assert!(
            [self.bonds[h].g_node, self.other_node(h)]
                .iter()
                .all(|&g| self.geometry(g).kind != GeometryKind::ELLIPSE),
            "n_help_points of an ellipse end in DCM2_id_pruner::ranking (0xa2e5e0) comes with task B.5"
        );
        if node.data.half_spaces != [0, 0] {
            return 8;
        }
        assert!(
            node.kind != ConstraintKind::EQUAL_DISTANCE,
            "half_space_set (0x40e730) of an EQUAL_DISTANCE (slots 319 and 320) comes with task B.5"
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
    /// `p`. The result is 2 for the prune of the d node of `h2`. O(1), plus the moves of the two bonds.
    ///
    /// The measured path: the ranks ([`Self::identity_rank`]) are 0 and 0, `use_t_nodes` is false, the two tests of
    /// `make_equal_parameter` ([`Self::make_equal_parameter_test`]) for the two bonds and for their pairs give
    /// `false`, and the d node of `h2` has no bit 6 of +296. Then `collect_constraint_loops(2)` is false, and the tie of
    /// the ranks prunes the d node of `h2`: slot 58 (`DCM2_d_node::prune`, 0x4145f0) with the status 15 and the bit
    /// 0x40000 of +296. With no t node, slot 58 is `prune_without_t_nodes` and a read of
    /// `in_parallel_with_dependence`. `DCM2_t_node::original_bond_pruned` needs t nodes, and the port has none.
    ///
    /// # Panics
    ///
    /// For the ranks that are not 0 and 0, for a result `true` of a `make_equal_parameter` test, for the bit 6 of +296
    /// of the d node of `h2` (`find_equal_para`), and for a constraint loop of the kind 3 ("prune_identical"). These
    /// paths are not measured (task B.5).
    fn do_prune_identical(&mut self, p: Id<Partition>, h1: Id<Bond>, h2: Id<Bond>) -> i32 {
        let (d1, d2) = (self.bonds[h1].d_node, self.bonds[h2].d_node);
        let (r1, r2) = (self.identity_rank(p, d1), self.identity_rank(p, d2));
        assert!(
            r1 == 0 && r2 == 0,
            "the ranks {r1} and {r2} of DCM2_id_pruner::do_prune (0xa3e740) come with task B.5"
        );
        let pair = |b: Id<Bond>| self.bonds[b].pair.expect("a bond of a d node has a pair");
        let made = self.make_equal_parameter_test(h1, h2) || self.make_equal_parameter_test(pair(h1), pair(h2));
        assert!(
            !made,
            "the ranks after make_equal_parameter (0xa3e540) in DCM2_id_pruner::do_prune (0xa3e740) come with task B.5"
        );
        assert!(
            self.d_nodes[d2].flags & D_EQUAL_PARAMETER == 0,
            "find_equal_para (0x469400) in DCM2_id_pruner::do_prune (0xa3e740) comes with task B.5"
        );
        assert!(
            !self.collect_constraint_loops(p, 2),
            "the constraint loop prune_identical (kind 3) of DCM2_id_pruner::do_prune (0xa3e740) comes with task B.5"
        );
        // The ranks 0 and 0 give the second d node. The rank 0 has no bit 1 of +296, thus the prune occurs.
        self.prune_without_t_nodes(d2, NodeStatus::Redundant);
        self.d_nodes[d2].flags |= D_ID_PRUNED;
        2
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
    /// L1), 12 (L2, B), and 13 (A, L2). The d node 14 (A, B) is the identity bond. `unknown_list` holds [A, B, L1,
    /// L2] from the head. Return the system, the four g nodes, and the d nodes 10 to 14.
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
        let ends = [(l1, a), (b, l1), (l2, b), (a, l2), (a, b)];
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
    fn the_sequence_of_the_roots_selects_the_pruned_d_nodes() {
        let (mut s, g, d) = shape();
        // [L2, L1, B, A] from the head: the root L2 reaches the identical A through the partner B and prunes the inner
        // COINCIDENT 13. Then the root L1 prunes the inner COINCIDENT 11.
        let (unknown, temp) = (s.partitions[s.main].unknown, s.g_lists.insert(NodeList::new()));
        for list in [temp, unknown] {
            for &x in &g {
                move_to_list(&mut s.g_nodes, &mut s.g_lists, x, Some(list), None);
            }
        }
        s.prune_identical(s.main, false);
        let pruned: Vec<bool> = d.iter().map(|&x| passive(&s, x)).collect();
        assert_eq!(pruned, [false, true, false, true, false]);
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
        let [a, b, ..] = g;
        s.d_nodes[d[4]].flags = D_OFFSET;
        let without: Vec<_> = s.identity_rule_bonds(a, false);
        let with: Vec<_> = s.identity_rule_bonds(a, true);
        // Without offsets, the bond to B has the class of A and is not pushed. With offsets, the walk goes on to B.
        assert_eq!(without.len(), 2);
        assert_eq!(with.len(), 4);
        assert!(with.iter().any(|&h| s.bonds[h].g_node == b));
    }

    #[test]
    fn the_coincident_decision_follows_the_two_switches() {
        assert_eq!(coincident_decision(0, 1), Some(true));
        assert_eq!(coincident_decision(0, 12), Some(true));
        assert_eq!(coincident_decision(0, 0), Some(false));
        assert_eq!(coincident_decision(0, 9), Some(false));
        assert_eq!(coincident_decision(0, 5), None);
        assert_eq!(coincident_decision(1, 0), Some(true));
        assert_eq!(coincident_decision(2, 3), Some(true));
        assert_eq!(coincident_decision(3, 0), None);
        assert_eq!(coincident_decision(13, 0), Some(false));
        assert!(counted_kind(ConstraintKind::DISTANCE, true));
        assert!(!counted_kind(ConstraintKind::DISTANCE, false));
        assert!(counted_kind(ConstraintKind(64), false));
    }

    #[test]
    fn the_ranks_follow_the_flags() {
        let (mut s, _, d) = shape();
        let p = s.main;
        assert_eq!(s.identity_rank(p, d[0]), 0);
        for (flag, rank) in [
            (D_BETWEEN_FIXED, 7),
            (D_FIXED_PARAMETER, 4),
            (D_RANK_THREE, 3),
            (D_EQUAL_PARAMETER, 2),
        ] {
            s.d_nodes[d[0]].flags = flag;
            assert_eq!(s.identity_rank(p, d[0]), rank);
        }
        s.d_nodes[d[0]].flags = 0;
        s.d_nodes[d[0]].data.half_spaces = [0, 1];
        assert_eq!(s.identity_rank(p, d[0]), 8);
    }

    #[test]
    #[should_panic(expected = "the ranks 2 and 0 of DCM2_id_pruner::do_prune (0xa3e740)")]
    fn a_rank_that_is_not_measured_stops_the_prune() {
        let (mut s, _, d) = shape();
        s.d_nodes[d[0]].flags = D_EQUAL_PARAMETER;
        s.prune_identical(s.main, false);
    }

    #[test]
    #[should_panic(expected = "requires_move (0xa269b0) of a free point and a fixed line")]
    fn a_fixed_line_stops_at_requires_move() {
        let (mut s, g, _) = shape();
        s.fix(g[2]);
        s.prune_identical(s.main, false);
    }

    #[test]
    fn requires_move_gives_0_for_free_ends() {
        let (s, _, d) = shape();
        assert!(d[..4].iter().all(|&x| s.requires_move(x) == 0));
        assert!(!s.make_equal_parameter_test(s.d_nodes[d[0]].bonds[0], s.d_nodes[d[1]].bonds[0]));
    }
}
