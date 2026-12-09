//! The body of `DCM2_pre_resolve_general(sys)` (0x861a20, task B.4, part v).
//!
//! The function pre-resolves the stars of the SYMMETRIC, PATTERNED, and EQUAL_RELATIVE_TRANSFORM d nodes before the
//! plan. The entry test is in `System::pre_resolve` (`plan.rs`). The port does the steps of the measured path, and
//! each step that it does not have stops with a panic that names the original address.
//!
//! # The measured path (`gdb` in `p4_relative_transform`)
//!
//! Only the first call of the first solve runs the body. Each other call (after the solve, in the second solve, and in
//! `DCM_constraint_balance`) returns at the entry test, after the read of option 10280. The body makes no abort test:
//! the abort count is 14 at the entry and 14 at `prune_overconstrained`.
//!
//! The call sites that the first call hit, in their sequence (the address of the call instruction):
//!
//! 1. 0x861a6c and 0x861a78: option 10280 and `conv_pre_resolving_level` (the level 3).
//! 2. 0x861ab6 `prune_identity`, 0x861ad3 `prune_equivalent(unknown, &c1, &c2, false)`, 0x861adc
//!    `prune_pre_pre_resolve_case_1(unknown)`.
//! 3. 0x861b10 `DCM2_auto_reset_flag` (A, on the flag controller of the d nodes: global data +256, then +140), 0x861b28
//!    `prune_pre_resolve_case_2(system_dimension_list, A)` (the level 3).
//! 4. 0x861e49 the flag B, 0x861e8e and 0x861e9a option 10280. Then the loop on `system_dimension_list` (+144): 9 calls
//!    of `prg_pre_res_support` (0x861ef0). For 6 of them: slot 135 (`pattern_node`, 0x861f13), slot 152
//!    (`relative_transform_node`, 0x861f25), `stack_all_identicals` (0x861f6f), `store_all_active(6)` (0x864335),
//!    and `notify_flagged_node` (0x862042).
//! 5. 0x862125 the flag C on the head of `unknown_list`. Then 6 times: slot 28 (0x862161), option 10280 (0x862187,
//!    0x862193), and `prg_g_node_suitable_pre_resolve` (0x8621b5). Then `notify_flagged_node` (0x86221d).
//! 6. 0x862291 `reserve_ints`. Then 10 times: `DCM2_shared_h_node_stack` (0x8622c9), `prg_propagate_keep`
//!    (0x8622dd), and its destructor (0x8622e5). Then `reset_int` (0x862340) and `release_ints` (0x86234c).
//! 7. 0x86236b and 0x862386: two flags on g nodes. 0x862419 `DCM2_s_node::status`, slot 28 (0x862468), option 10280
//!    (0x86249c, 0x8624a8), `store_all_active` with three types (0x86252e), slot 279 (`star_node`, 0x862994), and
//!    `prg_prune_type` (0x8629b1).
//! 8. 0x86463c thru 0x8646f3: a `DCM2_bond_data`, slot 326 (0x864653, `load_into_bond`), a `DCM2_geometry_solver`,
//!    `s_index(true)` (`mov edx, 1` at 0x864674), `DCM2_s_index_data::resolvable`, `prg_pre_resolvable_d_node`, and
//!    the destructors.
//! 9. 0x862f05 the flag D, 0x862fb9 `DCM2_do_pre_resolve(g, b)`, 0x862fd2 slot 185 of a star d node
//!    (`pre_resolve_and_passify`, 0x861720), and 2 calls of `prg_pre_res_support` (0x86301c).
//! 10. 0x861b87 the destructor of a flag. Then slot 28 (0x8632bc), option 10280 (0x8632e6, 0x8632f2), and
//!     `prg_g_node_suitable_pre_resolve` (0x86330a).
//! 11. 0x861cfb and 0x861d04: `reset_equivalence_classes` two times, then the destructors of the flags (0x861d10 thru
//!     0x861d74).
//!
//! The candidate of the loop is the free point 6, and its star d node of the type 64 is the d node of the pre-resolve.
//! The test `the_body_pre_resolves_the_free_point_and_the_star_of_its_pair` gives the `gdb` state at 0x861cfb.
//!
//! The module text of `relative_transform.rs` gives the other functions of the measured path: two
//! `DCM2_do_pre_resolve(g)` (from 0x862fbe and 0x861756) and three `DCM2_do_pre_resolve(d)` (from
//! `pre_resolve_and_passify`).

pub(crate) mod kept;
pub(crate) mod prg;
pub(crate) mod pruned;

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::{Bond, DNode, GNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};

/// The type of a bond of a pattern star that `prune_pre_pre_resolve_case_1` (0x861220) looks for.
const PATTERN_STAR_BOND: ConstraintKind = ConstraintKind(42);
/// The star types of `store_all_active(42, 40, 64)` in the pre-resolve: a pattern star, a symmetry star, and an equal
/// relative transform star
const STAR_KINDS: [ConstraintKind; 3] = [
    PATTERN_STAR_BOND,
    ConstraintKind::SYMMETRY,
    ConstraintKind::EQUAL_RELATIVE_TRANSFORM_END,
];
/// The bit 0x8000 of the g node flags (+488): the node is pre-resolved
const PRE_RESOLVED_FLAG: u32 = 0x8000;
/// Bit 0 of the d node flags (+296): an identity
const D_IDENTITY: u32 = 1;

/// The d node of the pre-resolve, the second d node (`constraint`), and the third d node (`v119`) of a candidate
type KeptTriple = (Id<DNode>, Option<Id<DNode>>, Option<Id<DNode>>);

/// The result of the test of one candidate of `DCM2_pre_resolve_general` (decompiled lines 959 thru 1924): refer to
/// [`System::prg_candidate_data`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PrgCandidate {
    /// The d node of the pre-resolve (`v311[1]`). Its slot 185 gives the next node.
    pub kept: Id<DNode>,
    /// The second d node (`constraint`), for example the internal EQUAL_RADIUS of a symmetry of two circles. Its slot
    /// 185 gives the second next node.
    pub constraint: Option<Id<DNode>>,
    /// The third d node (`v119`) of an ellipse with three kept bonds. Its slot 185 also gives the second next node,
    /// after the slot 185 of `constraint`.
    pub third: Option<Id<DNode>>,
    /// The pruned d nodes (+v342) in the sequence of the pushes: refer to [`System::prg_pruned_bonds`]
    pub pruned: Vec<Id<DNode>>,
}

impl<F: Application> System<F> {
    /// The body of `DCM2_pre_resolve_general` (0x861a20) after its entry test, with the converted `level` (option
    /// 10280). O(n) in the nodes of the partition for the steps that the port has.
    ///
    /// 1. `prune_identity` and `prune_equivalent(unknown_list, &c1, &c2, false)`. The function ignores c1 and c2.
    /// 2. `prune_pre_pre_resolve_case_1(unknown_list)`: refer to [`Self::prune_pre_pre_resolve_case_1`].
    /// 3. The flag A, then for the level 3 `prune_pre_resolve_case_2`: refer to [`Self::prune_pre_resolve_case_2`].
    /// 4. The flag B: refer to [`Self::prg_flag_b`]. With an empty `unknown_list`, the function stops here.
    /// 5. The candidates: refer to [`Self::prg_candidates`].
    /// 6. `reserve_ints`, then [`Self::prg_propagate_keep`] of each node of the keep stack (the last one first), then
    ///    the sort of the candidates with `prg_order_fn` (0x85fe20, [`Self::prg_sort_candidates`]), then `reset_int`
    ///    of `unknown_list` and `release_ints`.
    /// 7. The loop of the candidates (the last one first, the flag C): refer to [`Self::prg_pre_resolve_nodes`]. The
    ///    next node of a pre-resolve with the flag B and with no flag C, of a type 2 or less (3 or less at the
    ///    level 3), and suitable, goes on the stack with the flag C. Then the second next node gets the same test.
    /// 8. `reset_equivalence_classes` of `unknown_list` and `resolved_list`.
    ///
    /// # Panics
    ///
    /// Where the functions of the steps panic (for example more than 35 candidates in the sort): task B.4. For a level
    /// that is not 1 to 3: the branch at 0x861a83 comes with task B.4.
    pub(crate) fn pre_resolve_general_body(&mut self, p: Id<Partition>, level: i32) {
        assert!(
            (1..=3).contains(&level),
            "the branch of DCM2_pre_resolve_general (0x861a83) for the level {level} comes with task B.4"
        );
        let _ = self.prune_identity(p);
        let _ = self.prune_equivalent(p, false);
        let unknown = self.partitions[p].unknown;
        self.prune_pre_pre_resolve_case_1(unknown);
        let duplicate_stars = if level == 3 {
            self.prune_pre_resolve_case_2(p, level)
        } else {
            HashSet::new()
        };
        let flag_b = self.prg_flag_b(p, level);
        if self.g_lists[unknown].is_empty() {
            return;
        }
        let (mut candidates, keep) = self.prg_candidates(unknown, level, &flag_b);
        let mut budget = prg::RECURSION_BUDGET;
        for &g in keep.iter().rev() {
            let _ = self.prg_propagate_keep(g, None, level, &mut budget);
        }
        self.prg_sort_candidates(&mut candidates);
        self.reset_int(unknown);
        let mut flag_c: HashSet<Id<GNode>> = candidates.iter().copied().collect();
        // The flags v363 and v365 (made at 0x86236b, decompiled line 952) live for all the candidates of the call.
        let mut pp = pruned::PpFlags {
            duplicate_stars,
            ..pruned::PpFlags::default()
        };
        while let Some(g) = candidates.pop() {
            flag_c.remove(&g);
            let Some((next, second)) = self.prg_pre_resolve_nodes_with(g, level, &mut pp) else {
                continue;
            };
            for x in std::iter::once(next).chain(second) {
                if !flag_c.contains(&x)
                    && flag_b.contains(&x)
                    && self.prg_small_type(x, level)
                    && self.prg_g_node_suitable_pre_resolve(x, level)
                {
                    candidates.push(x);
                    flag_c.insert(x);
                }
            }
        }
        let resolved = self.partitions[p].resolved;
        for list in [unknown, resolved] {
            let nodes = nodes_of(&self.g_nodes, &self.g_lists, list);
            self.reset_equivalence_classes(&nodes);
        }
    }

    /// The loop of the flag B in `DCM2_pre_resolve_general` (0x861e49 thru 0x862042, decompiled lines 422 thru 586).
    /// The result is the nodes with the flag B. O(d·b).
    ///
    /// For each d node of `system_dimension_list` (+144) with [`Self::prg_pre_res_support`], X is the g node of the
    /// first bond. If X is not a pattern node (slot 135) or a relative transform node (slot 152), and has no flag B,
    /// a stack gets X and its identicals ([`Self::prg_stack_all_identicals`]). Then, with the active bonds of one
    /// type of X (`store_all_active`, 0x5ea880), the stack gets the identicals of each partner of one type:
    ///
    /// - A point X: each line at a COINCIDENT.
    /// - A line X: each point at a COINCIDENT.
    /// - A circle (2 or 12), or an ellipse at the level 3: each point at a CONCENTRIC.
    ///
    /// Each node of the stack gets the flag B.
    pub fn prg_flag_b(&self, p: Id<Partition>, level: i32) -> HashSet<Id<GNode>> {
        let mut flagged = HashSet::new();
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].system_dimensions) {
            if !self.prg_pre_res_support(d, level) {
                continue;
            }
            let x = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            let node = &self.g_nodes[x];
            if node.pattern.is_some() || node.relative_transform.is_some() || flagged.contains(&x) {
                continue;
            }
            let mut stack = self.prg_stack_all_identicals(x);
            let kind = self.geometry(x).kind.0;
            let partners = match kind {
                0 => Some((ConstraintKind::COINCIDENT, 1)),
                1 => Some((ConstraintKind::COINCIDENT, 0)),
                2 | 12 => Some((ConstraintKind::CONCENTRIC, 0)),
                3 if level == 3 => Some((ConstraintKind::CONCENTRIC, 0)),
                _ => None,
            };
            if let Some((bond_kind, partner_kind)) = partners {
                let mut bonds = Vec::new();
                self.store_active_bonds_of_kind(x, bond_kind, None, &mut bonds);
                for &h in bonds.iter().rev() {
                    let partner = self.other_node(h);
                    if self.geometry(partner).kind.0 == partner_kind {
                        stack.extend(self.prg_stack_all_identicals(partner));
                    }
                }
            }
            flagged.extend(stack);
        }
        flagged
    }

    /// The loop of `unknown_list` in `DCM2_pre_resolve_general` (0x862125 thru 0x86221d, decompiled lines 588 thru
    /// 706). The result is the stack of the candidates (with the flag C) and the keep stack, each in the sequence of
    /// the pushes. O(n·b).
    ///
    /// Each node loses the bit 0x8000 of +488. A node with the flag B, of a type 2 or less (3 or less at the level 3),
    /// and with [`Self::prg_g_node_suitable_pre_resolve`] is a candidate. Each other node goes on the keep stack.
    pub fn prg_candidates(
        &mut self,
        unknown: Id<NodeList<GNode>>,
        level: i32,
        flag_b: &HashSet<Id<GNode>>,
    ) -> (Vec<Id<GNode>>, Vec<Id<GNode>>) {
        let mut candidates = Vec::new();
        let mut keep = Vec::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            self.g_nodes[g].flags &= !PRE_RESOLVED_FLAG;
            if flag_b.contains(&g) && self.prg_small_type(g, level) && self.prg_g_node_suitable_pre_resolve(g, level) {
                candidates.push(g);
            } else {
                keep.push(g);
            }
        }
        (candidates, keep)
    }

    /// The d node of the pre-resolve of the candidate `g`: the `kept` field of [`Self::prg_candidate_data`]. O(b) in
    /// the bonds of `g`, plus the search of [`Self::prg_pruned_bonds`].
    ///
    /// # Panics
    ///
    /// Where [`Self::prg_candidate_data`] panics.
    pub fn prg_candidate(&self, g: Id<GNode>, level: i32) -> Option<Id<DNode>> {
        self.prg_candidate_data(g, level).map(|candidate| candidate.kept)
    }

    /// The test of one candidate `g` in `DCM2_pre_resolve_general` (0x8623a0 thru 0x863020, decompiled lines 959
    /// thru 1924). The result is the d nodes of the pre-resolve, or `None`. O(b) in the bonds of `g`, plus the search
    /// of [`Self::prg_pruned_bonds`].
    ///
    /// 1. A node with the status 2 or with no bond gives `None`.
    /// 2. B is `true` if `store_all_active(42, 40, 64)` ([`Self::store_all_active_of_kinds`]) finds a bond. Else, at
    ///    a level that is not 3, B is `true` if the same search finds a bond on a node of `stack_concentric(g, true)`
    ///    (0x60b630, from the top). Else B is `false`.
    /// 3. With no active bond, the result is `None`. Each active bond of a d node of [`Self::prg_prune_type`] with B
    ///    is pruned. A d node with a star (slot 279) with the flag A ([`Self::prune_pre_resolve_case_2`]) is also
    ///    pruned. The other bonds are kept.
    /// 4. A circle goes to [`Self::prg_circle_kept`]. A point or a line with exactly one kept bond continues. A point
    ///    needs [`Self::prg_bond_resolvable`] and [`Self::prg_pre_resolvable_d_node`], or a CONCENTRIC (2), or an
    ///    identity (bit 0 of +296). A line needs [`Self::prg_pre_resolvable_d_node`] or an identity. Two kept bonds
    ///    go to [`Self::prg_two_kept`]. Each other count gives `None`. An ellipse at the level 3 goes to the test of
    ///    the ellipse (`prg_ellipse_kept`, decompiled lines 1267 thru 1476), and each other type more than 2 gives
    ///    `None`.
    /// 5. Each kept CONCENTRIC with a pattern node at an end has more tests (LABEL_161).
    /// 6. The pruned bonds need a mirror: refer to [`Self::prg_pruned_bonds`].
    ///
    /// # Panics
    ///
    /// For a kept CONCENTRIC with a pattern node, and where [`Self::prg_circle_kept`], [`Self::prg_two_kept`], and
    /// [`Self::prg_pruned_bonds`] panic: task B.4.
    pub fn prg_candidate_data(&self, g: Id<GNode>, level: i32) -> Option<PrgCandidate> {
        self.prg_candidate_data_with(g, level, &mut pruned::PpFlags::default())
    }

    /// The test of one candidate `g` (refer to [`Self::prg_candidate_data`]), with the d nodes of the flags `v363` and
    /// `v365` (`pp`) of this call of `DCM2_pre_resolve_general`: refer to [`Self::prg_pruned_bonds_with`]. O(b) in
    /// the bonds of `g`, plus the search of [`Self::prg_pruned_bonds_with`].
    ///
    /// # Panics
    ///
    /// Where [`Self::prg_candidate_data`] panics: task B.4.
    pub fn prg_candidate_data_with(&self, g: Id<GNode>, level: i32, pp: &mut pruned::PpFlags) -> Option<PrgCandidate> {
        if self.g_status(g) == 2 || self.bond_lists[self.g_nodes[g].bonds].is_empty() {
            return None;
        }
        let mut stars = Vec::new();
        self.store_all_active_of_kinds(g, STAR_KINDS, None, &mut stars);
        // With no star bond outside the level 3 (0x8625d2): each node of `stack_concentric(g, true)` (0x60b630), from
        // the top, adds its star bonds to the same stack, and the first node that makes the stack not empty gives B.
        if stars.is_empty() && level != 3 {
            for n in self.stack_concentric_active(g).into_iter().rev() {
                self.store_all_active_of_kinds(n, STAR_KINDS, None, &mut stars);
                if !stars.is_empty() {
                    break;
                }
            }
        }
        let b = !stars.is_empty();
        let active = self.active_bonds(g);
        if active.is_empty() {
            return None;
        }
        let (pruned, kept): (Vec<Id<Bond>>, Vec<Id<Bond>>) = active.into_iter().partition(|&h| {
            let x = self.bonds[h].d_node;
            self.star_of_d(x).is_some_and(|star| pp.duplicate_stars.contains(&star))
                || (self.prg_prune_type(x, level) && b)
        });
        let kind = self.geometry(g).kind.0;
        let (d, constraint, third) = match kept[..] {
            // Only an ellipse at the level 3 goes on (decompiled line 1268).
            _ if kind > 2 => {
                if kind != 3 || level != 3 {
                    return None;
                }
                self.prg_ellipse_kept(&kept, level)?
            }
            _ if kind == 2 => {
                let (d, constraint) = self.prg_circle_kept(&kept, level)?;
                (d, constraint, None)
            }
            [h] => (self.prg_one_kept(kind, h, level)?, None, None),
            [second, top] => {
                let (d, constraint) = self.prg_two_kept(g, [second, top], level)?;
                (d, constraint, None)
            }
            _ => return None,
        };
        for &h in &kept {
            let x = self.bonds[h].d_node;
            if self.d_nodes[x].kind != ConstraintKind::CONCENTRIC {
                continue;
            }
            let ends = self.d_nodes[x].bonds.map(|b| self.bonds[b].g_node);
            assert!(
                ends.iter().all(|&e| self.g_nodes[e].pattern.is_none()),
                "a CONCENTRIC to a pattern node in DCM2_pre_resolve_general (0x861a20, decompiled lines 1282 thru \
                 1330) comes with task B.4"
            );
        }
        let pruned = self.prg_pruned_bonds_with(d, constraint, &pruned, level, pp)?;
        Some(PrgCandidate {
            kept: d,
            constraint: pruned.constraint,
            third,
            pruned: pruned.stack,
        })
    }

    /// The test of an ellipse `g` at the level 3 in `DCM2_pre_resolve_general` (decompiled lines 1267 thru 1476).
    /// `kept` holds the kept bonds in the sequence of the bond list. The result is the d node of the pre-resolve, the
    /// second d node (`constraint`), and the third d node (`v119`), or `None`. O(1).
    ///
    /// - One kept bond: its d node, if it is an identity (bit 0 of +296).
    /// - Three kept bonds, with the d nodes T (the top of the stack, the last bond), M, and B: one of the three must be
    ///   pre-resolvable ([`Self::prg_pre_resolvable_d_node`]), and the other two must be an EQUAL_MAJOR_RADIUS (44) and
    ///   an EQUAL_MINOR_RADIUS (45). The pre-resolvable d node X must be between the same nodes as each other d node
    ///   ([`Self::prg_between_same`] of X and each, in the sequence of the original). Then the result is (T, M, B) for
    ///   X = T, (M, B, T) for X = M, and (B, T, M) for X = B. The original decides X with the tests of the decompiled
    ///   lines 1361 thru 1476 (the labels 184 thru 186, 493 thru 495, and 512), in their sequence.
    ///
    /// Each other count gives `None`.
    fn prg_ellipse_kept(&self, kept: &[Id<Bond>], level: i32) -> Option<KeptTriple> {
        /// The labels of the decision of the three kept d nodes.
        enum Label {
            L184,
            L185,
            L186,
            L493,
            L494,
            L495,
            L512,
        }
        const MAJOR: i32 = 44;
        const MINOR: i32 = 45;
        let (b, m, t) = match *kept {
            [h] => {
                let d = self.bonds[h].d_node;
                return (self.d_nodes[d].flags & D_IDENTITY != 0).then_some((d, None, None));
            }
            [b, m, t] => (self.bonds[b].d_node, self.bonds[m].d_node, self.bonds[t].d_node),
            _ => return None,
        };
        let ppr = |x: Id<DNode>| self.prg_pre_resolvable_d_node(x, level);
        let (pt, pm, pb) = (ppr(t), ppr(m), ppr(b));
        let (kt, km, kb) = (self.d_nodes[t].kind.0, self.d_nodes[m].kind.0, self.d_nodes[b].kind.0);
        let bs = |x: Id<DNode>, y: Id<DNode>| self.prg_between_same(x, y, level);
        let (v133, v134, mut label) = if kt != MAJOR {
            let v133 = kt == MINOR && km == MAJOR;
            let v134 = km != MAJOR && km == MINOR && kb == MAJOR;
            let label = if km == MAJOR && kb == MINOR {
                if pt { Label::L186 } else { Label::L494 }
            } else if kb == MAJOR && kt == MINOR {
                if pt { Label::L185 } else { Label::L512 }
            } else {
                Label::L184
            };
            (v133, v134, label)
        } else if km == MAJOR {
            let label = match kb {
                MINOR if pt => Label::L186,
                MINOR => Label::L512,
                MAJOR => Label::L184,
                _ => Label::L493,
            };
            (false, false, label)
        } else {
            let v133 = km == MINOR;
            let v134 = v133 && kb == MAJOR;
            let label = if kb != MINOR {
                if kb == MAJOR { Label::L184 } else { Label::L493 }
            } else if pt {
                return None;
            } else {
                Label::L512
            };
            (v133, v134, label)
        };
        loop {
            label = match label {
                Label::L184 => {
                    if pt {
                        Label::L185
                    } else {
                        Label::L494
                    }
                }
                Label::L185 => {
                    if !v134 {
                        return None;
                    }
                    Label::L186
                }
                Label::L186 => return (bs(t, m) && bs(t, b)).then_some((t, Some(m), Some(b))),
                Label::L493 => {
                    if pt {
                        return None;
                    }
                    Label::L494
                }
                Label::L494 => {
                    if pm {
                        return None;
                    }
                    Label::L495
                }
                Label::L495 => {
                    return (pb && v133 && bs(b, t) && bs(b, m)).then_some((b, Some(t), Some(m)));
                }
                Label::L512 => {
                    if !pm {
                        Label::L495
                    } else {
                        return (bs(m, b) && bs(m, t)).then_some((m, Some(b), Some(t)));
                    }
                }
            };
        }
    }

    /// The test of a point (`kind` 0) or a line (1) with the one kept bond `h` in `DCM2_pre_resolve_general`
    /// (decompiled lines 1562 thru 1569 and 1617 thru 1652). The result is the d node of `h`, or `None`. O(1).
    ///
    /// A point needs [`Self::prg_bond_resolvable`] and [`Self::prg_pre_resolvable_d_node`], or a CONCENTRIC (2), or
    /// an identity (bit 0 of +296). A line needs [`Self::prg_pre_resolvable_d_node`] or an identity.
    ///
    /// The original calculates the s index first. The port tests [`Self::prg_pre_resolvable_d_node`] first. The two
    /// tests only read nodes, thus the result is the same. With this sequence, the port calculates no s index of a d
    /// node that is not pre-resolvable, for example of the kept COINCIDENT of the point 44 in `x2_comsol_mirror`
    /// (`s_index_from_one` of the type 6, task L.6).
    fn prg_one_kept(&self, kind: i32, h: Id<Bond>, level: i32) -> Option<Id<DNode>> {
        let d = self.bonds[h].d_node;
        let identity = self.d_nodes[d].flags & D_IDENTITY != 0;
        let ok = if kind == 0 {
            (self.prg_pre_resolvable_d_node(d, level) && self.prg_bond_resolvable(h))
                || self.d_nodes[d].kind == ConstraintKind::CONCENTRIC
                || identity
        } else {
            self.prg_pre_resolvable_d_node(d, level) || identity
        };
        ok.then_some(d)
    }

    /// The next node of the pre-resolve of one candidate `g`: the first node of [`Self::prg_pre_resolve_nodes`].
    /// O(b) in the bonds of `g`, plus the search of [`Self::prg_pruned_bonds`].
    ///
    /// # Panics
    ///
    /// Where [`Self::prg_pre_resolve_nodes`] panics.
    pub fn prg_pre_resolve_node(&mut self, g: Id<GNode>, level: i32) -> Option<Id<GNode>> {
        self.prg_pre_resolve_nodes(g, level).map(|(next, _)| next)
    }

    /// The pre-resolve of one candidate `g` in `DCM2_pre_resolve_general` (0x862f05 thru 0x86330a, decompiled lines
    /// 1923 thru 2125). The result is the next node and the second next node, or `None` if
    /// [`Self::prg_candidate_data`] gives no d node. O(b) in the bonds of `g`, plus the search of
    /// [`Self::prg_pruned_bonds`].
    ///
    /// 1. The flag D and the prune of the pruned d nodes: refer to [`Self::prg_prune_pruned`].
    /// 2. `DCM2_do_pre_resolve(g, true)`: refer to [`Self::do_pre_resolve_g_with_roots`].
    /// 3. Slot 185 of the d node with `g` gives the next node (`v323`): [`Self::pre_resolve_and_passify`] for a star
    ///    d node (0x861720), else [`Self::d_pre_resolve_and_passify`] (0x8617c0, for example a DISTANCE or a
    ///    COINCIDENT).
    /// 4. For each bond of the full list of `g` with a d node of [`Self::prg_pre_res_support`] whose two bonds are
    ///    passive, `DCM2_do_pre_resolve(star, false)` of its star (slot 279).
    /// 5. A line with a linear pattern d node (`DCM2_d_node_util::is_linear_pattern`, 0x417440) or an identity
    ///    (decompiled lines 2038 thru 2056): with no second d node, the second d node becomes the PARALLEL of the
    ///    line and the next node (`prg_make_parallel`). Then slot 268 of the d node (`prune_angle_component`):
    ///    0x9cb610 ([`Self::prune_rigid_star_angle_component`]) for a linear pattern d node, and 0x3fe240 (no change)
    ///    for a plain d node.
    /// 6. Slot 185 of the second d node: [`Self::d_pre_resolve_and_passify`] gives the second next node (`v324`).
    ///
    /// # Panics
    ///
    /// Where [`Self::prg_candidate_data`] and [`Self::prg_prune_pruned`] panic, for a supported d node of step 4 that
    /// is not a star d node (slot 279), and for a line with an identity star d node that is not a linear pattern d
    /// node (slot 268 of that d node): task B.4.
    pub fn prg_pre_resolve_nodes(&mut self, g: Id<GNode>, level: i32) -> Option<(Id<GNode>, Option<Id<GNode>>)> {
        self.prg_pre_resolve_nodes_with(g, level, &mut pruned::PpFlags::default())
    }

    /// The pre-resolve of one candidate `g` (refer to [`Self::prg_pre_resolve_nodes`]), with the d nodes of the flag
    /// `v363` and `v365` (`pp`) of this call of `DCM2_pre_resolve_general`. O(b) in the bonds of `g`, plus the search of
    /// [`Self::prg_pruned_bonds_with`].
    ///
    /// # Panics
    ///
    /// Where [`Self::prg_pre_resolve_nodes`] panics: task B.4.
    pub fn prg_pre_resolve_nodes_with(
        &mut self,
        g: Id<GNode>,
        level: i32,
        pp: &mut pruned::PpFlags,
    ) -> Option<(Id<GNode>, Option<Id<GNode>>)> {
        let candidate = self.prg_candidate_data_with(g, level, pp)?;
        let d = candidate.kept;
        self.prg_prune_pruned(g, &candidate.pruned);
        self.do_pre_resolve_g_with_roots(g, true);
        // Slot 185 at 0x862fd2 with `g` (r12): 0x861720 for a star d node, else 0x8617c0.
        let next = if self.star_of_d(d).is_some() {
            self.pre_resolve_and_passify(d)
        } else {
            self.d_pre_resolve_and_passify(d, g)
        };
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let x = self.bonds[h].d_node;
            if !self.prg_pre_res_support(x, level) || !self.d_nodes[x].bonds.iter().all(|&b| self.bonds[b].passive) {
                continue;
            }
            let star = self.star_of_d(x).expect("a supported d node is a star d node");
            self.do_pre_resolve_g(star);
        }
        let mut constraint = candidate.constraint;
        if self.geometry(g).kind == GeometryKind::LINE {
            let star = self.pattern_star_of_d(d);
            let linear =
                star.is_some_and(|s| self.geometry(self.star_third_node(s)).kind == GeometryKind::LINEAR_PATTERN);
            let identity = self.d_nodes[d].flags & D_IDENTITY != 0;
            if linear || identity {
                if constraint.is_none() {
                    constraint = Some(self.prg_make_parallel(g, next));
                }
                if let Some(star) = star.filter(|_| linear) {
                    let _ = self.prune_rigid_star_angle_component(star);
                } else {
                    // Slot 268 of a plain d node is 0x3fe240, which gives 0 and changes nothing.
                    assert!(
                        self.star_of_d(d).is_none(),
                        "slot 268 of an identity star d node of a line in DCM2_pre_resolve_general (0x861a20, \
                         decompiled line 2054) comes with task B.4"
                    );
                }
            }
        }
        let mut second = constraint.map(|c| self.d_pre_resolve_and_passify(c, g));
        // Slot 185 of the third d node writes the same out node (decompiled line 2063).
        if let Some(third) = candidate.third {
            second = Some(self.d_pre_resolve_and_passify(third, g));
        }
        Some((next, second))
    }

    /// `DCM2_g_node::make_constraint(PARALLEL, next, null, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0) on the
    /// line `g` of `DCM2_pre_resolve_general` (decompiled line 2044). O(1) plus the class update.
    ///
    /// The null list is the system dimension list (+144) of the partition of `g`. Then `make_constraint` (0x5f0ff0,
    /// [`Self::make_constraint`]) with its slot 210 ([`Self::update_type_classes_of_new_d`]), and
    /// `update_parallel_class(next, class of g)` with the parallel class (+148) of `g`. The alignment is not
    /// specified, thus `DCM2_pp_alignment_handler::add_constraint` does not occur.
    fn prg_make_parallel(&mut self, g: Id<GNode>, next: Id<GNode>) -> Id<super::nodes::DNode> {
        let p = self.partition_of(g);
        let list = self.partitions[p].system_dimensions;
        let parallel = self.make_constraint(g, next, ConstraintKind::PARALLEL, list);
        self.update_type_classes_of_new_d(p, parallel);
        let class = self.g_nodes[g].classes[0];
        self.update_parallel_class(p, next, class);
        parallel
    }

    /// `prg_pre_res_support(d)` (0x85faf0): `true` for the star d nodes that the pre-resolve uses. With the converted
    /// level 1 to 3 (option 10280), the types 40, 42, and 64. Else only the type 64. O(1).
    #[must_use]
    pub fn prg_pre_res_support(&self, d: Id<super::nodes::DNode>, level: i32) -> bool {
        let kind = self.d_nodes[d].kind.0;
        if (1..=3).contains(&level) {
            kind == 64 || kind & !2 == 40
        } else {
            kind == 64
        }
    }

    /// `prune_pre_resolve_case_2(system_dimension_list, A)` (0x860d70): the duplicate stars. O(d·b) in the d nodes and
    /// the bonds.
    ///
    /// For each d node of `system_dimension_list` (+144) with [`Self::prg_pre_res_support`], a star with no flag A, and
    /// a bond that is not passive: G is the g node of the first bond and P its star partner. The types of G must be 2 or
    /// less (3 or less at the level 3). Two nodes with the same identity class (+144, more than 0) go to the next d
    /// node. Of G and P, the node with the smaller number of active bonds (+16 of the bond list, P if they are equal)
    /// is N. A circle N (the types 2 and 12) needs an active EQUAL_RADIUS to the other node M
    /// (`constrained_directly_to` with `true`, 0x5e75f0), else the loop goes to the next d node. An ellipse N needs an
    /// EQUAL_MAJOR_RADIUS or an EQUAL_MINOR_RADIUS to M. Then `store_all_active(N, 40, 42, 64)`
    /// gives the star bonds of N ([`Self::store_all_active_of_kinds`], from the top of the stack). A bond of a
    /// different d node, with a star that has no flag A, and with a star partner Q that has the identity class of M
    /// (more than 0), is a candidate, unless the bond is on N and Q is M. If its star has the same third node (slot
    /// 281) as the star of the d node, and if `prg_multiplier` gives the same value for the two d nodes (with N and
    /// M), its star gets the flag A.
    ///
    /// The result is the stars with the flag A. The flag lives until the end of `DCM2_pre_resolve_general` (the
    /// destructor of v310 at decompiled line 2216): the candidates prune each bond of a d node whose star has the flag
    /// (refer to [`Self::prg_candidate_data_with`]).
    ///
    /// Measured with `gdb` in `x2_comsol_mirror` (the symmetry of two circles in each solve): the two circles have 7
    /// active bonds and 8 bonds, thus N is the star partner. `constrained_directly_to(N, 12, M, true)` (the call at
    /// 0x86111a) finds the internal EQUAL_RADIUS of the SYMMETRIC d node, and the stack of `store_all_active` holds
    /// only the bond of the d node itself. No `prg_multiplier` occurs.
    ///
    /// # Panics
    ///
    /// Where [`Self::prg_multiplier`] panics (a star d node of the type 64): task B.4.
    pub fn prune_pre_resolve_case_2(&self, p: Id<Partition>, level: i32) -> HashSet<Id<GNode>> {
        let list = self.partitions[p].system_dimensions;
        let max_kind = if level == 3 { 3 } else { 2 };
        let mut flagged = HashSet::new();
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            if !self.prg_pre_res_support(d, level) {
                continue;
            }
            let star = self
                .star_of_d(d)
                .expect("a supported d node of the pre-resolve is a star d node");
            if flagged.contains(&star) {
                continue;
            }
            let [h1, h2] = self.d_nodes[d].bonds;
            if self.bonds[h1].passive && self.bonds[h2].passive {
                continue;
            }
            let g = self.bonds[h1].g_node;
            if self.geometry(g).kind.0 > max_kind {
                continue;
            }
            let partner = self
                .star_partner_of(star, g)
                .expect("an end of a star has a star partner (DCM2_h_node::star_partner)");
            let class = self.g_nodes[partner].identity_class;
            if class > 0 && self.g_nodes[g].identity_class == class {
                continue;
            }
            // The active counts of the two bond lists (+168, then +16).
            let count = |x: Id<GNode>| self.g_nodes[x].bond_counts.0[0];
            let (n, m) = if count(partner) <= count(g) {
                (partner, g)
            } else {
                (g, partner)
            };
            match self.geometry(n).kind.0 {
                2 | 12 => {
                    if self
                        .constrained_directly_to(n, ConstraintKind::EQUAL_RADIUS, m, true)
                        .is_none()
                    {
                        continue;
                    }
                }
                3 => {
                    // An ellipse needs an EQUAL_MAJOR_RADIUS or an EQUAL_MINOR_RADIUS to the other end (0x860e9b).
                    let major = self.constrained_directly_to(n, ConstraintKind::EQUAL_MAJOR_RADIUS, m, true);
                    if major.is_none()
                        && self
                            .constrained_directly_to(n, ConstraintKind::EQUAL_MINOR_RADIUS, m, true)
                            .is_none()
                    {
                        continue;
                    }
                }
                _ => {}
            }
            let third = self.star_third_node(star);
            let class = self.g_nodes[m].identity_class;
            let mut bonds = Vec::new();
            self.store_all_active_of_kinds(n, STAR_KINDS, None, &mut bonds);
            for h in bonds.into_iter().rev() {
                let x = self.bonds[h].d_node;
                if x == d {
                    continue;
                }
                let other = self
                    .star_of_d(x)
                    .expect("a bond of the types 40, 42, and 64 has a star (slot 279)");
                if flagged.contains(&other) {
                    continue;
                }
                let q = self
                    .star_partner_of(other, self.bonds[h].g_node)
                    .expect("an end of a star has a star partner (DCM2_h_node::star_partner)");
                let c = self.g_nodes[q].identity_class;
                if c <= 0 || c != class || (self.bonds[h].g_node == n && q == m) {
                    continue;
                }
                if self.star_third_node(other) == third && self.prg_multiplier(d, n, m) == self.prg_multiplier(x, n, m)
                {
                    flagged.insert(other);
                }
            }
        }
        flagged
    }

    /// `prune_pre_pre_resolve_case_1(list)` (0x861220). O(n·b) in the nodes and their bonds.
    ///
    /// The function acts only on a point (the type 0) with exactly one active bond of the type 42 (a pattern star),
    /// in the walk of the active count from the head of its bond list (+168). A second such bond ends the walk of
    /// the point. Then `DCM2_h_node::pattern_node` of that bond ([`Self::bond_pattern_node`]) must be a circular
    /// pattern (17). Only then do `bad_bonds`, the partner with two or more bonds of the type 42 to the same pattern
    /// node, `DCM2_d_node_util::pattern_multiplier` (0x418280), and the COINCIDENT (6) bonds follow.
    ///
    /// Measured with `gdb` in `x2_comsol_pattern` at step 1219: `DCM2_d_node_util::pattern_multiplier` (0x418280) gets
    /// no call, and the d nodes that follow have the creation numbers and the types of the original. In the whole
    /// scenario, `bad_bonds` gets 16 calls and gives `false` each time, and no partner has two such bonds.
    ///
    /// For a circular pattern node C and no bad bonds (`bad_bonds`, 0x860840), with the partner P of the point G
    /// (`DCM2_h_node::star_partner`): P must have two or more active bonds of the type 42 to C. Then m is
    /// `DCM2_d_node_util::pattern_multiplier(h, P, G)` ([`Self::util_pattern_multiplier`]). For each active COINCIDENT
    /// bond of G, from the head, to a node Q with no bad bonds:
    ///
    /// 1. `find_p_n_plus_1` (0x8609a0) of Q, P, m, and C must give the d node E.
    /// 2. Q must have exactly one active bond k of the type 42 to C. The star partner R of k must be coincident to P
    ///    (`coincident_to`), and R must have two or more active bonds of the type 42 to C.
    /// 3. If `find_p1` (0x860c50) of R, P, and C is `true`, E gets slot 58 (`prune(14)`, [`Self::prg_prune_d_node`]).
    ///
    /// # Panics
    ///
    /// For a multiplier that `DCM2_d_node_util::pattern_multiplier` does not write: the original reads a value that
    /// it did not set. Also as [`Self::prg_prune_d_node`].
    pub fn prune_pre_pre_resolve_case_1(&mut self, list: Id<crate::model::list::NodeList<super::nodes::GNode>>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if self.geometry(g).kind != GeometryKind::POINT {
                continue;
            }
            let pattern: Vec<_> = self
                .active_bonds(g)
                .into_iter()
                .filter(|&h| self.d_nodes[self.bonds[h].d_node].kind == PATTERN_STAR_BOND)
                .take(2)
                .collect();
            let [h] = pattern[..] else {
                continue;
            };
            let node = self
                .bond_pattern_node(h)
                .expect("a bond of the type 42 has a pattern node");
            if self.geometry(node).kind != GeometryKind::CIRCULAR_PATTERN || self.bad_bonds(g, node) {
                continue;
            }
            let star = self
                .pattern_star_of_d(self.bonds[h].d_node)
                .expect("a bond of the type 42 has a pattern star");
            let partner = self
                .star_partner_of(star, g)
                .expect("an end of a pattern star has a partner (DCM2_h_node::star_partner)");
            if self.pattern_bonds_to(partner, node).len() <= 1 {
                continue;
            }
            let m = self.written_multiplier(h, partner, g, "prune_pre_pre_resolve_case_1 (0x861220)");
            for b in self.active_bonds(g) {
                if self.d_nodes[self.bonds[b].d_node].kind != ConstraintKind::COINCIDENT {
                    continue;
                }
                let q = self.other_node(b);
                if self.bad_bonds(q, node) {
                    continue;
                }
                let Some(e) = self.find_p_n_plus_1(q, partner, m, node) else {
                    continue;
                };
                let [k] = self.pattern_bonds_to(q, node)[..] else {
                    continue;
                };
                let r = self.pattern_bond_partner(k);
                if !self.coincident_to(r, partner) || self.pattern_bonds_to(r, node).len() <= 1 {
                    continue;
                }
                if self.find_p1(r, partner, node) {
                    self.prg_prune_d_node(e);
                }
            }
        }
    }

    /// The active bonds of `g` of the type 42 whose pattern node ([`Self::bond_pattern_node`]) is `pattern`, in the
    /// walk of the active count from the head of the bond list. O(b).
    fn pattern_bonds_to(&self, g: Id<GNode>, pattern: Id<GNode>) -> Vec<Id<Bond>> {
        self.active_bonds(g)
            .into_iter()
            .filter(|&x| {
                self.d_nodes[self.bonds[x].d_node].kind == PATTERN_STAR_BOND
                    && self.bond_pattern_node(x) == Some(pattern)
            })
            .collect()
    }

    /// `DCM2_h_node::star_partner(h)` (0x61dd70) of a bond `h` of the type 42: the partner of the node of `h` in its
    /// pattern star. O(1).
    ///
    /// # Panics
    ///
    /// If the d node of `h` has no pattern star.
    fn pattern_bond_partner(&self, h: Id<Bond>) -> Id<GNode> {
        let star = self
            .pattern_star_of_d(self.bonds[h].d_node)
            .expect("a bond of the type 42 has a pattern star");
        self.star_partner_of(star, self.bonds[h].g_node)
            .expect("an end of a pattern star has a partner (DCM2_h_node::star_partner)")
    }

    /// `DCM2_d_node_util::pattern_multiplier(h, a2, a3, &out)` (0x418280) of the bond `h` of a pattern star d node D.
    /// The result is the value that the function writes into `out`, or `None` if it gives 0 and writes nothing. O(1).
    ///
    /// With A and B the ends of the star (slots 282 and 283), c the identity class (+144), and s = slot 293 of D
    /// (`pattern_multiplier(A, B)`, [`Self::signed_pattern_multiplier`]): c(A) must be more than 0, and c(B) too.
    ///
    /// - c(a2) = c(A): c(B) = c(a3) gives s. Else c(a2) = c(a3) and c(a2) = c(B) give −s.
    /// - Else c(A) = c(a3) and c(a2) = c(B) give −s.
    ///
    /// Each other case gives `None`.
    ///
    /// # Panics
    ///
    /// If D is not a star d node of a pattern star.
    #[must_use]
    pub fn util_pattern_multiplier(&self, h: Id<Bond>, a2: Id<GNode>, a3: Id<GNode>) -> Option<i32> {
        let d = self.bonds[h].d_node;
        let (a, b) = (self.star_orig_gact(d), self.star_orig_goth(d));
        let class = |x: Id<GNode>| self.g_nodes[x].identity_class;
        let (ca, cb, c2, c3) = (class(a), class(b), class(a2), class(a3));
        if ca <= 0 || cb <= 0 {
            return None;
        }
        let multiplier = || {
            let origin = self.pattern_star_origin(d).expect("a pattern star has its origin");
            self.signed_pattern_multiplier(origin, a, b)
        };
        if c2 == ca && cb == c3 {
            return Some(multiplier());
        }
        let label_10 = if c2 == ca { c2 == c3 } else { ca == c3 };
        (label_10 && c2 == cb).then(|| multiplier().wrapping_neg())
    }

    /// [`Self::util_pattern_multiplier`] where the caller reads the value that the function writes. O(1).
    ///
    /// # Panics
    ///
    /// If the function writes no value: `caller` reads a value that the original did not set.
    fn written_multiplier(&self, h: Id<Bond>, a2: Id<GNode>, a3: Id<GNode>, caller: &str) -> i32 {
        self.util_pattern_multiplier(h, a2, a3).unwrap_or_else(|| {
            panic!(
                "the multiplier of DCM2_d_node_util::pattern_multiplier (0x418280) in {caller} with no write is not \
                 defined"
            )
        })
    }

    /// `find_p_n_plus_1(q, partner, m, pattern, &p, &d)` (0x8609a0): the d node of the COINCIDENT of `q` and the next
    /// point of the pattern, or `None`. O(b²) in the bonds of `q` and of its points.
    ///
    /// For each active COINCIDENT bond of `q`, from the head, to a point V: the first two active bonds of V of the
    /// type 42 to `pattern` (a third one skips V) are F and S. With no F, V is skipped. With S: the star partners of F
    /// and S must be one node, and with the multipliers m1 of F and m2 of S (each with its star partner and V), m1 =
    /// −1 makes S the bond F, else m2 must be −1. Then V must have no bad bonds, the star partner of F must have the
    /// identity class of `partner` (more than 0), and slot 367 of `pattern` (`equal_multipliers(m3, m + 1, false)`,
    /// [`Self::equal_multipliers`]) must be `true` with m3 the multiplier of F with `partner` and V. The result is
    /// the d node of the COINCIDENT bond.
    ///
    /// # Panics
    ///
    /// As [`Self::written_multiplier`].
    fn find_p_n_plus_1(&self, q: Id<GNode>, partner: Id<GNode>, m: i32, pattern: Id<GNode>) -> Option<Id<DNode>> {
        const CALLER: &str = "find_p_n_plus_1 (0x8609a0)";
        for b in self.active_bonds(q) {
            let d = self.bonds[b].d_node;
            if self.d_nodes[d].kind != ConstraintKind::COINCIDENT {
                continue;
            }
            let v = self.other_node(b);
            if self.geometry(v).kind != GeometryKind::POINT {
                continue;
            }
            let bonds = self.pattern_bonds_to(v, pattern);
            let mut first = match bonds[..] {
                [f] | [f, _] => f,
                _ => continue,
            };
            if let [f, s] = bonds[..] {
                let (pf, ps) = (self.pattern_bond_partner(f), self.pattern_bond_partner(s));
                if pf != ps {
                    continue;
                }
                let m1 = self.written_multiplier(f, pf, v, CALLER);
                let m2 = self.written_multiplier(s, ps, v, CALLER);
                if m1 == -1 {
                    first = s;
                } else if m2 != -1 {
                    continue;
                }
            }
            if self.bad_bonds(v, pattern) {
                continue;
            }
            let c = self.g_nodes[self.pattern_bond_partner(first)].identity_class;
            if c <= 0 || c != self.g_nodes[partner].identity_class {
                continue;
            }
            let m3 = self.written_multiplier(first, partner, v, CALLER);
            if self.equal_multipliers(pattern, m3, m.wrapping_add(1)) {
                return Some(d);
            }
        }
        None
    }

    /// `find_p1(r, partner, pattern)` (0x860c50): `true` if a point on `r` is the first point of the pattern. O(b²) in
    /// the bonds of `r` and of its points.
    ///
    /// For each active COINCIDENT bond of `r`, from the head, to a point V with exactly one active bond k of the type
    /// 42 (to any pattern node): the star partner of k must have the identity class of `partner` (more than 0), the
    /// pattern node of k must be `pattern`, and the multiplier of k with `partner` and V
    /// ([`Self::util_pattern_multiplier`]) must be 1.
    ///
    /// # Panics
    ///
    /// As [`Self::written_multiplier`].
    fn find_p1(&self, r: Id<GNode>, partner: Id<GNode>, pattern: Id<GNode>) -> bool {
        self.active_bonds(r).into_iter().any(|b| {
            if self.d_nodes[self.bonds[b].d_node].kind != ConstraintKind::COINCIDENT {
                return false;
            }
            let v = self.other_node(b);
            if self.geometry(v).kind != GeometryKind::POINT {
                return false;
            }
            let stars: Vec<_> = self
                .active_bonds(v)
                .into_iter()
                .filter(|&x| self.d_nodes[self.bonds[x].d_node].kind == PATTERN_STAR_BOND)
                .take(2)
                .collect();
            let [k] = stars[..] else {
                return false;
            };
            let c = self.g_nodes[self.pattern_bond_partner(k)].identity_class;
            c > 0
                && c == self.g_nodes[partner].identity_class
                && self.bond_pattern_node(k) == Some(pattern)
                && self.written_multiplier(k, partner, v, "find_p1 (0x860c50)") == 1
        })
    }

    /// `bad_bonds(g, pattern)` (0x860840) of the point `g` and the pattern node `pattern`. O(b) in the active bonds,
    /// plus the walk of [`Self::count_all_active`].
    ///
    /// The result is `true` for a geometry type more than 1 (unsigned). Then the walk of the active count of bonds
    /// from the head: a bond of the type 42 to another pattern node, and a bond of a type other than 42 and 6
    /// (COINCIDENT), give `true`. A COINCIDENT that is not an identity (bit 0 of +296) gives `false` if its other
    /// node has a type more than 1, or if it is the third such bond. After the walk, one such bond or none gives
    /// `false`. Else the result is `true` if the count is less than the count of `store_all_active(COINCIDENT)`.
    fn bad_bonds(&self, g: Id<GNode>, pattern: Id<GNode>) -> bool {
        if !(0..=1).contains(&self.geometry(g).kind.0) {
            return true;
        }
        let mut count = 0;
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            let kind = self.d_nodes[d].kind;
            if kind == PATTERN_STAR_BOND {
                if self.bond_pattern_node(h) != Some(pattern) {
                    return true;
                }
            } else if kind != ConstraintKind::COINCIDENT {
                return true;
            } else if self.d_nodes[d].flags & D_IDENTITY == 0 {
                if !(0..=1).contains(&self.geometry(self.other_node(h)).kind.0) {
                    return false;
                }
                count += 1;
                if count > 2 {
                    return false;
                }
            }
        }
        count > 1 && count < self.count_all_active(g, ConstraintKind::COINCIDENT, None)
    }

    /// The count of the bonds of `DCM2_g_node::store_all_active(kind, stack, from)` (0x5ea880) of `g`. O(b) in the
    /// bonds of the walk.
    ///
    /// For each of the active count of bonds from the head whose d node is not `from`: an identity (bit 0 of +296)
    /// whose pair bond is not passive (+52) gives the walk on the other node, with the d node as `from`. Else a d node
    /// of the type `kind` counts if the identity class of `g` (+144) is not more than 0, or the other node has
    /// another class.
    fn count_all_active(&self, g: Id<GNode>, kind: ConstraintKind, from: Option<Id<DNode>>) -> usize {
        let class = self.g_nodes[g].identity_class;
        let mut count = 0;
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(d) == from {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            if self.d_nodes[d].flags & D_IDENTITY != 0 && !self.bonds[pair].passive {
                count += self.count_all_active(self.bonds[pair].g_node, kind, Some(d));
            } else if self.d_nodes[d].kind == kind
                && (class <= 0 || self.g_nodes[self.bonds[pair].g_node].identity_class != class)
            {
                count += 1;
            }
        }
        count
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::D_IDENTITY;
    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use crate::model::list::nodes_of;
    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the points 1 and 2, the relative transform 10, the EQUAL_RELATIVE_TRANSFORM d node 20, and its
    /// star. The result is the system and the nodes g1, g2, and the relative transform node.
    fn system() -> (
        System<TestApp>,
        [crate::model::arena::Id<crate::system::nodes::GNode>; 3],
    ) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([1.0, 2.0]));
        s.app
            .relative_transforms
            .insert(10, [[1.0, 0.0, 0.5], [0.0, 1.0, 1.5], [0.0, 0.0, 1.0]]);
        s.app.dimensions.insert(20, (DType::EqualRelativeTransform, 0.0));
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let node = s.add_relative_transform(AppPtr::from_addr(10)).expect("a node");
        let d = s.add_d3(AppPtr::from_addr(20), g1, g2, node).expect("a d node");
        s.activate(d);
        (s, [g1, g2, node])
    }

    #[test]
    fn the_case_1_does_not_change_the_points_of_an_equal_relative_transform_star() {
        let (mut s, _) = system();
        let unknown = s.partitions[s.main].unknown;
        s.prune_pre_pre_resolve_case_1(unknown);
    }

    #[test]
    fn the_support_is_the_type_64_and_at_the_levels_1_to_3_also_the_types_40_and_42() {
        let (s, _) = system();
        let list = s.partitions[s.main].system_dimensions;
        let ds = crate::model::list::nodes_of(&s.d_nodes, &s.d_lists, list);
        let kinds = |level| -> Vec<i32> {
            ds.iter()
                .filter(|&&d| s.prg_pre_res_support(d, level))
                .map(|&d| s.d_nodes[d].kind.0)
                .collect()
        };
        assert_eq!(kinds(3), [64, 64]);
        assert_eq!(kinds(0), [64, 64]);
    }

    /// The stars of one pair get no flag A. A star to a point of the identity class of the partner has the same third
    /// node, thus `prg_multiplier` of the type 64 follows.
    #[test]
    #[should_panic(expected = "prg_multiplier (0x85f410) of the type 64")]
    fn the_case_2_passes_the_stars_of_one_pair_and_stops_at_a_star_to_an_equivalent_point() {
        let (mut s, [g1, g2, node]) = system();
        s.app.dimensions.insert(21, (DType::EqualRelativeTransform, 0.0));
        let d = s
            .add_d3(AppPtr::from_addr(21), g1, g2, node)
            .expect("a second d node on the same pair");
        s.activate(d);
        assert!(s.prune_pre_resolve_case_2(s.main, 3).is_empty());
        s.app.shapes.insert(3, Shape::Point([3.0, 0.0]));
        let g3 = s.add_g(AppPtr::from_addr(3)).expect("a point");
        for (a, (x, y)) in [(22, (g1, g3)), (23, (g2, g3))] {
            s.app.dimensions.insert(a, (DType::EqualRelativeTransform, 0.0));
            let d = s.add_d3(AppPtr::from_addr(a), x, y, node).expect("a d node");
            s.activate(d);
        }
        s.g_nodes[g1].identity_class = 5;
        s.g_nodes[g3].identity_class = 5;
        s.prune_pre_resolve_case_2(s.main, 3);
    }

    /// The circles 1, 2, 4, and 5 with the axis 3, and the SYMMETRIC d nodes (1, 2), (1, 4), and (2, 5). The circles
    /// 2 and 4 have the identity class 5. The result is the system, the four circles, and the EQUAL_RADIUS of the
    /// first SYMMETRIC d node.
    pub(super) fn mirror_circles() -> (
        System<TestApp>,
        [crate::model::arena::Id<crate::system::nodes::GNode>; 4],
        crate::model::arena::Id<crate::system::nodes::DNode>,
    ) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (a, y) in [(1, 1.0), (2, -1.0), (4, -2.0), (5, 2.0)] {
            s.app.shapes.insert(a, Shape::Circle([0.5, y], 0.25));
        }
        s.app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        let g = [1, 2, 4, 5].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a circle"));
        let axis = s.add_g(AppPtr::from_addr(3)).expect("a line");
        let mut radii = Vec::new();
        for (a, (x, y)) in [(10, (g[0], g[1])), (11, (g[0], g[2])), (12, (g[1], g[3]))] {
            s.app.dimensions.insert(a, (DType::Symmetric, 0.0));
            let d = s
                .add_d3(AppPtr::from_addr(a), x, y, axis)
                .expect("two circles and an axis");
            s.activate(d);
            radii.push(s.symmetric_equal_radii[&d][0].expect("the internal EQUAL_RADIUS"));
        }
        s.g_nodes[g[1]].identity_class = 5;
        s.g_nodes[g[2]].identity_class = 5;
        (s, g, radii[0])
    }

    /// For the star d node of the circle 2 in the first star, N is the circle 1 (4 active bonds, as the circle 2). The
    /// EQUAL_RADIUS from 1 to 2 lets the walk go on, and the second star of the circle 1 goes to the circle 4, which is
    /// equivalent to the circle 2. The two stars have the same axis, and `prg_multiplier` gives 0 for each symmetry
    /// star d node, thus the star of the circles 1 and 4 gets the flag A.
    #[test]
    fn the_case_2_of_two_circles_with_their_equal_radius_flags_the_duplicate_star() {
        let (s, g, radius) = mirror_circles();
        assert_eq!(
            s.constrained_directly_to(g[0], crate::model::kinds::ConstraintKind::EQUAL_RADIUS, g[1], true),
            Some(radius)
        );
        assert_eq!(s.g_nodes[g[0]].bond_counts.0[0], s.g_nodes[g[1]].bond_counts.0[0]);
        let flagged = s.prune_pre_resolve_case_2(s.main, 3);
        let ends: Vec<_> = flagged
            .iter()
            .map(|&star| (s.gact_node(star), s.goth_node(star)))
            .collect();
        assert_eq!(ends, [(g[0], g[2])]);
    }

    /// With a passive EQUAL_RADIUS from 1 to 2, the circles of the first star go to the next d node before the walk.
    #[test]
    fn the_case_2_of_two_circles_without_an_active_equal_radius_goes_to_the_next_d_node() {
        let (mut s, g, radius) = mirror_circles();
        s.make_passive(radius);
        assert_eq!(
            s.constrained_directly_to(g[0], crate::model::kinds::ConstraintKind::EQUAL_RADIUS, g[1], true),
            None
        );
        s.prune_pre_resolve_case_2(s.main, 3);
    }

    /// The state of `p4_relative_transform` after the body: the counts of the measured call sites (module text), and
    /// the pre-resolve of the free point 6 with the star of the d node 22. The `gdb` state at 0x861cfb (the first
    /// `reset_equivalence_classes`): the plan counter +2524 is 3, `resolved_list` is the star (+320 = 2) and the point
    /// 6 (+320 = 1), each with the status 11, the bit 0x8000 of +488, and the root 0. `pre_res_sys_dim_list` is d3,
    /// d2, d1 with the passive bonds (1, 0), (0, 1), and (1, 0). `unknown_list` has 9 nodes with +48 = 0 and no bit
    /// 0x8000.
    #[test]
    fn the_body_pre_resolves_the_free_point_and_the_star_of_its_pair() {
        let (mut s, g, node, d) = super::prg::tests::scenario();
        let main = s.main;
        s.initialise_nodes(main, false);
        let level = 3;
        let system = s.partitions[main].system_dimensions;
        let dimensions = crate::model::list::nodes_of(&s.d_nodes, &s.d_lists, system);
        assert_eq!(dimensions.len(), 9, "the calls of prg_pre_res_support at 0x861ef0");
        let supported = dimensions.iter().filter(|&&x| s.prg_pre_res_support(x, level)).count();
        assert_eq!(supported, 6);
        let flag_b = s.prg_flag_b(main, level);
        assert_eq!(flag_b.len(), 6, "the six points of the stars");
        let unknown = s.partitions[main].unknown;
        let (candidates, keep) = s.prg_candidates(unknown, level, &flag_b);
        assert_eq!(candidates, [g[5]], "one candidate");
        assert_eq!(keep.len(), 10, "the calls of prg_propagate_keep at 0x8622dd");
        let star = s.equal_relative_transform_d(d[2]).and_then(|x| x.star).expect("a star");
        let [d1, d2, d3] = s.star_d_nodes(star);
        assert_eq!(s.prg_candidate(g[5], level), Some(d2));
        s.pre_resolve(main);
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        let partition = &s.partitions[main];
        let resolved = crate::model::list::nodes_of(&s.g_nodes, &s.g_lists, partition.resolved);
        assert_eq!(resolved, [star, g[5]]);
        assert_eq!(partition.plan_counter, 3);
        let sequence: Vec<i32> = resolved.iter().map(|&x| s.g_nodes[x].sequence).collect();
        assert_eq!(sequence, [2, 1]);
        assert!(resolved.iter().all(|&x| {
            let node = &s.g_nodes[x];
            node.s_status[k] == 11 && node.flags & super::PRE_RESOLVED_FLAG != 0 && node.root_number == 0
        }));
        let unknown = crate::model::list::nodes_of(&s.g_nodes, &s.g_lists, partition.unknown);
        assert_eq!(unknown.len(), 9);
        assert!(unknown.iter().all(|&x| {
            let node = &s.g_nodes[x];
            node.number == 0 && node.flags & super::PRE_RESOLVED_FLAG == 0
        }));
        let pre_res = crate::model::list::nodes_of(&s.d_nodes, &s.d_lists, partition.pre_res_system_dimensions);
        assert_eq!(pre_res, [d3, d2, d1]);
        let passive = [d1, d2, d3].map(|x| s.d_nodes[x].bonds.map(|h| s.bonds[h].passive));
        assert_eq!(passive, [[true, false], [false, true], [true, false]]);
        assert!(s.g_nodes[node].flags & super::PRE_RESOLVED_FLAG == 0);
    }

    /// In a localised mode, `pre_resolve` (0x864d40) takes the branch of `just_pre_resolve_patt2d_nodes`, which acts
    /// only on the 2D pattern nodes. Thus the model of the test above, which has none, does not change: the star and
    /// the free point stay in the unknown list, and the star d nodes stay in the system dimension list.
    #[test]
    fn a_localised_mode_does_not_pre_resolve_the_free_point() {
        let (mut s, _, _, _) = super::prg::tests::scenario();
        let main = s.main;
        s.initialise_nodes(main, false);
        s.partitions[main].mode = 4;
        let lists = |s: &System<TestApp>| {
            let partition = &s.partitions[main];
            (
                crate::model::list::nodes_of(&s.g_nodes, &s.g_lists, partition.resolved),
                crate::model::list::nodes_of(&s.g_nodes, &s.g_lists, partition.unknown),
                crate::model::list::nodes_of(&s.d_nodes, &s.d_lists, partition.system_dimensions),
                partition.plan_counter,
            )
        };
        let before = lists(&s);
        s.pre_resolve(main);
        assert_eq!(lists(&s), before);
        assert_eq!(before.2.len(), 9, "the star d nodes stay in the system dimension list");
    }

    /// The point A of the mirror model keeps its star bond and prunes its COINCIDENT to the line L, which has the
    /// mirror COINCIDENT of A' and L'.
    #[test]
    fn a_point_on_a_line_of_a_mirror_keeps_its_star_and_prunes_its_coincident() {
        let m = super::pruned::tests::mirror();
        let a = m.g[0];
        let star = super::pruned::tests::star_d_node(&m.s, a);
        assert_eq!(
            m.s.prg_candidate_data(a, 3),
            Some(super::PrgCandidate {
                kept: star,
                constraint: None,
                third: None,
                pruned: vec![m.coincident[0]],
            })
        );
        assert_eq!(m.s.prg_candidate(a, 3), Some(star));
    }

    /// The circle 4 of the mirror circles has one symmetry, to the circle 1. Its star d node and the internal
    /// EQUAL_RADIUS give the circle 1 two times, and the bond of the EQUAL_RADIUS on the circle 1 becomes passive.
    #[test]
    fn a_circle_of_a_mirror_is_pre_resolved_with_its_star_and_its_equal_radius() {
        let (mut s, g, _) = mirror_circles();
        let main = s.main;
        s.initialise_nodes(main, false);
        let radius = s
            .symmetric_equal_radii
            .values()
            .flatten()
            .flatten()
            .copied()
            .find(|&d| s.d_nodes[d].bonds.iter().any(|&h| s.bonds[h].g_node == g[2]))
            .expect("the EQUAL_RADIUS of the circles 1 and 4");
        let candidate = s.prg_candidate_data(g[2], 3).expect("a candidate");
        assert_eq!(candidate.constraint, Some(radius));
        assert!(candidate.pruned.is_empty());
        assert_eq!(s.prg_pre_resolve_nodes(g[2], 3), Some((g[0], Some(g[0]))));
        let bond = super::pruned::tests::bond_of(&s, radius, g[0]);
        assert!(s.bonds[bond].passive);
        assert_eq!(s.d_status(radius), 11);
    }

    #[test]
    #[should_panic(expected = "the branch of DCM2_pre_resolve_general (0x861a83) for the level 0")]
    fn the_body_stops_for_the_level_0() {
        let (mut s, _) = system();
        let main = s.main;
        s.pre_resolve_general_body(main, 0);
    }

    /// A system with the point 4 of `reference`, the points 2 and 3, a pattern of the point (a circular pattern) or of
    /// the line 1 (a linear pattern), and the pattern star of a PATTERNED d node of the points 2 and 3.
    fn pattern_of_points(circular: bool) -> System<TestApp> {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(3, Shape::Point([3.25, 0.5]));
        s.app.shapes.insert(4, Shape::Point([1.0, 1.0]));
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app.multipliers.insert(20, 1);
        let g: Vec<_> = (1..=4).map(|x| s.add_g(AppPtr::from_addr(x)).unwrap()).collect();
        let reference = if circular { g[3] } else { g[0] };
        let pattern = s.add_pattern(AppPtr::from_addr(10), reference).expect("a pattern");
        let d = s
            .add_d3(AppPtr::from_addr(20), g[1], g[2], pattern)
            .expect("a patterned dimension");
        s.prepare_patterned_for_resolve(d, true);
        s
    }

    #[test]
    fn the_case_1_does_not_change_a_point_with_one_bond_of_a_linear_pattern_star() {
        let mut s = pattern_of_points(false);
        let unknown = s.partitions[s.main].unknown;
        s.prune_pre_pre_resolve_case_1(unknown);
    }

    #[test]
    fn the_case_1_reads_the_bad_bonds_of_a_point_with_one_bond_of_a_circular_pattern_star() {
        let mut s = pattern_of_points(true);
        let unknown = s.partitions[s.main].unknown;
        let points: Vec<_> = nodes_of(&s.g_nodes, &s.g_lists, unknown)
            .into_iter()
            .filter(|&g| s.geometry(g).kind == GeometryKind::POINT)
            .collect();
        let pattern = nodes_of(&s.g_nodes, &s.g_lists, unknown)
            .into_iter()
            .find(|&g| s.geometry(g).kind == GeometryKind::CIRCULAR_PATTERN)
            .expect("the circular pattern node");
        // The two ends have one bond of the type 42 and no COINCIDENT, and the reference has no bond.
        let bad: Vec<_> = points.iter().map(|&g| s.bad_bonds(g, pattern)).collect();
        assert_eq!(bad, [false; 3]);
        // The partner of each end has one bond of the type 42 to the pattern, thus the walk stops there.
        s.prune_pre_pre_resolve_case_1(unknown);
    }

    #[test]
    fn the_identicals_of_a_point_follow_the_identity_bonds_with_the_flag() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for a in 1..=3 {
            s.app.shapes.insert(a, Shape::Point([0.0, 0.0]));
        }
        s.app.dimensions.insert(10, (DType::Coincident, 0.0));
        s.app.dimensions.insert(11, (DType::Coincident, 0.0));
        let g: Vec<_> = (1..=3).map(|x| s.add_g(AppPtr::from_addr(x)).unwrap()).collect();
        let a = s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a coincident");
        let b = s.add_d(AppPtr::from_addr(11), g[1], g[2]).expect("a coincident");
        // The COINCIDENT of two points is an identity (bit 0 of +296).
        assert!(s.d_nodes[a].flags & s.d_nodes[b].flags & D_IDENTITY != 0);
        assert_eq!(s.prg_stack_all_identicals(g[0]), [g[0], g[1], g[2]]);
        assert_eq!(s.prg_stack_all_identicals(g[1]).len(), 3);
        s.d_nodes[b].flags &= !D_IDENTITY;
        assert_eq!(s.prg_stack_all_identicals(g[0]), [g[0], g[1]]);
        s.d_nodes[a].flags &= !D_IDENTITY;
        assert_eq!(s.prg_stack_all_identicals(g[0]), [g[0]], "no identity bit");
    }

    #[test]
    fn the_parallel_of_a_line_of_the_pre_resolve_goes_into_the_system_list_with_the_class() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(2, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        let g: Vec<_> = (1..=2).map(|x| s.add_g(AppPtr::from_addr(x)).unwrap()).collect();
        s.g_nodes[g[0]].classes[0] = 4;
        let counter = s.globals.node_counter;
        let parallel = s.prg_make_parallel(g[0], g[1]);
        let main = s.main;
        let system = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[main].system_dimensions);
        assert_eq!(system, [parallel]);
        assert_eq!(s.d_nodes[parallel].kind, ConstraintKind::PARALLEL);
        assert_eq!(s.d_nodes[parallel].creation_number, counter.wrapping_add(1));
        assert_eq!(s.d_nodes[parallel].bonds.map(|h| s.bonds[h].g_node), [g[0], g[1]]);
        assert_eq!(s.g_nodes[g[1]].classes[0], 4);
    }
}
