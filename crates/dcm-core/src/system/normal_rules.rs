//! The rules of the NORMAL constraints in `DCM2_idimension_system::prune_overconstrained` (0x644410, decompiled lines
//! 540 to 576): `DCM2_prune_identical_normals` (0x73f080), `DCM2_prune_circle_normals` (0x7423e0),
//! `DCM2_prune_circle_normals_2` (0x73f190), `DCM2_prune_circle_normals_3` (0x73f7a0), and
//! `process_normal_constraints` (0x73e7f0). The original ignores the results of the five functions, and an abort test
//! comes before each one and after the last one.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::{Bond, DNode, GNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;
use crate::model::status::NodeStatus;

/// The type bits that the walks of the rules skip (`& 0xA703800`): the nodes that are not geometries.
const NOT_GEOMETRY: u32 = 0x0A70_3800;
/// The type bits of the nodes with members (`& 0x4000380`): the rules walk the member list (slot 26).
const WITH_MEMBERS: u32 = 0x0400_0380;
/// The normal alignment `DCM_NORM_ALIGN_FREE` (3).
const NORM_ALIGN_FREE: i32 = 3;

/// The bit 0x20 of the d node flags (+296): a fixed parameter, whose help points are locked.
const D_FIXED_PARAMETER: u32 = 0x20;

/// Return `true` for a circle (2) or a fixed-radius circle (12).
fn is_circle(kind: i32) -> bool {
    matches!(kind, 2 | 12)
}

/// The switch of the geometry types in the static `prune_identical_normals` (0x73da50, decompiled lines 162 thru
/// 255): `true` if the NORMAL d nodes of the node of the type `t1` and of the node of the type `t2` are the same
/// normal. O(1).
///
/// - A line (1): a circle (2 or 12) gives `true`.
/// - A circle (2 or 12): a line or a circle (1, 2, or 12) gives `true`, a point (0) `false`.
/// - A curve (3 thru 6 or 18 thru 21): `DCM2_st_same_normal` (0xa89f70) for the types 1 thru 6, 12, and 18 thru 21
///   (the mask 0x3C107E).
/// - Each other case gives `false`.
///
/// # Panics
///
/// For the cases of `DCM2_st_same_normal` (a curve and a line, a circle, or a curve): task B.4.
fn same_normal_kind(t1: i32, t2: i32) -> bool {
    let curve = |t: i32| matches!(t, 3..=6 | 18..=21);
    let st_same_normal = match t1 {
        1 if is_circle(t2) => return true,
        2 | 12 if matches!(t2, 1 | 2 | 12) => return true,
        1 | 2 | 12 => curve(t2),
        _ if curve(t1) => matches!(t2, 1..=6 | 12 | 18..=21),
        _ => false,
    };
    assert!(
        !st_same_normal,
        "DCM2_st_same_normal (0xa89f70) of the NORMAL d nodes of the geometry types {t1} and {t2} in \
         DCM2_prune_identical_normals comes with task B.4"
    );
    false
}

impl<F: Application> System<F> {
    /// The active NORMAL bonds of `g` (`DCM2_g_node::store_all_active(18, stack, null)`, 0x5ea880), from the top of
    /// the stack. O(n + b) in the identicals.
    fn normal_bonds_from_top(&self, g: Id<GNode>) -> Vec<Id<Bond>> {
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::NORMAL, None, &mut bonds);
        bonds.reverse();
        bonds
    }

    /// Stop for a node with members in the walk of a rule of the normals (the type bits 0x4000380).
    ///
    /// # Panics
    ///
    /// If `g` has members: the member walk of the rule comes with task B.5. A set with no member has no walk.
    fn assert_no_members(&self, g: Id<GNode>, rule: &str) {
        assert!(
            self.geometry(g).type_bit & WITH_MEMBERS == 0 || self.set_members(g).is_empty(),
            "the member walk (slot 26) of {rule} comes with task B.5"
        );
    }

    /// `DCM2_prune_identical_normals(unknown_list, +96)` (0x73f080) with the static `prune_identical_normals(g, flag)`
    /// (0x73da50) for each node of `unknown_list`. O(n · b²) in the nodes and the NORMAL bonds.
    ///
    /// With the NORMAL count (+96) of the global data not 0, the function walks `unknown_list` from the head. For each
    /// node A with no flag and with no type bit of 0xA703800, the static function takes the active NORMAL bonds of A
    /// (h1). For each h1 to a node B with no flag, it takes the active NORMAL bonds of B (h2), other than the pair of
    /// h1. Two normals are candidates only if the offset bases of A and of the far end of h2 have the same identity
    /// class (+144, more than 0). Then the two normals are tested with `DCM2_collect_bond_data` and
    /// `DCM2_st_same_normal`, and `DCM2_id_pruner::do_prune` can prune one of them. After the static function, A and
    /// its identicals get the flag (`set_flag_on_identicals`, [`Self::flag_identicals`]).
    ///
    /// # Panics
    ///
    /// For a relative transform node with members (task B.5), and as [`Self::identical_normals_of`]. A set (the type
    /// bits 0x4000380) gets the static function, then each of its members.
    pub(crate) fn prune_identical_normals(&mut self, p: Id<Partition>) {
        if self.partitions[p].global_data.normals == 0 {
            return;
        }
        let mut flags = HashSet::new();
        for a in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if flags.contains(&a) || self.geometry(a).type_bit & NOT_GEOMETRY != 0 {
                continue;
            }
            self.identical_normals_of(p, a, &flags);
            self.flag_identicals(a, &mut flags);
            if self.is_app_set(a) {
                // The members of the set (slot 26), from the head, get the static function too.
                for m in self.set_members(a) {
                    self.identical_normals_of(p, m, &flags);
                    self.flag_identicals(m, &mut flags);
                }
            } else {
                self.assert_no_members(a, "DCM2_prune_identical_normals (0x73f080)");
            }
        }
    }

    /// The static `prune_identical_normals(g, flag)` (0x73da50) of the node `a` for [`Self::prune_identical_normals`].
    /// O(b²) in the NORMAL bonds, plus the prunes.
    ///
    /// A node with the flag or a type bit of 0xA703800 is skipped. Else, with the offset base O of `a` (slot 13 of the
    /// node data): for each active NORMAL bond h1 of `a` (from the top of the stack) to a node B with no flag, and for
    /// each active NORMAL bond h2 of B (from the top, not the pair of h1) to a far node F whose offset base F' has the
    /// identity class of O (more than 0):
    ///
    /// 1. The two d nodes D1 of h1 and D2 of h2 get the locks of their help points (`lock_help_points`, as in
    ///    `gn_prune_identical`), and then the unlocks, D1 first.
    /// 2. The test of the geometry types t1 of the node of h1 and t2 of the node of h2: [`same_normal_kind`].
    /// 3. With `true`: the bonds (h1, h2), or (h2, h1) if O is not in the class of `a` and F' is in the class of F,
    ///    go to `DCM2_id_pruner` (0xa2e560): the second bond becomes its pair if the two nodes are not in one
    ///    identity class. Then `do_prune`. The kept d node goes to the field +320 of the pruned d node
    ///    ([`super::normal::NormalClass::real`]).
    ///
    /// # Panics
    ///
    /// For the curves of `DCM2_st_same_normal` (0xa89f70, task B.4), and as `do_prune`.
    fn identical_normals_of(&mut self, p: Id<Partition>, a: Id<GNode>, flags: &HashSet<Id<GNode>>) {
        if flags.contains(&a) || self.geometry(a).type_bit & NOT_GEOMETRY != 0 {
            return;
        }
        let base = self.offset_base(a);
        let class = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        for h1 in self.normal_bonds_from_top(a) {
            if self.bonds[h1].passive {
                continue;
            }
            let b = self.other_node(h1);
            if flags.contains(&b) {
                continue;
            }
            let pair = self.bonds[h1].pair;
            for h2 in self.normal_bonds_from_top(b) {
                if Some(h2) == pair || self.bonds[h2].passive {
                    continue;
                }
                let far = self.other_node(h2);
                let far_base = self.offset_base(far);
                let c = class(self, base);
                if c <= 0 || c != class(self, far_base) {
                    continue;
                }
                let (d1, d2) = (self.bonds[h1].d_node, self.bonds[h2].d_node);
                let locks = [d1, d2]
                    .map(|d| self.d_nodes[d].flags & D_FIXED_PARAMETER == 0 && self.in_parallel_with_dependence(d));
                for (d, lock) in [d1, d2].into_iter().zip(locks) {
                    if lock {
                        self.set_help_points_lock(d, true);
                    }
                }
                let kinds = [h1, h2].map(|h| self.geometry(self.bonds[h].g_node).kind.0);
                let same = same_normal_kind(kinds[0], kinds[1]);
                for (d, lock) in [d1, d2].into_iter().zip(locks) {
                    if lock {
                        self.set_help_points_lock(d, false);
                    }
                }
                if !same {
                    continue;
                }
                let swap = (c <= 0 || c != class(self, a))
                    && class(self, far_base) > 0
                    && class(self, far_base) == class(self, far);
                let (first, second) = if swap { (h2, h1) } else { (h1, h2) };
                // `DCM2_id_pruner(first, second)` (0xa2e560).
                let (g1, g2) = (self.bonds[first].g_node, self.bonds[second].g_node);
                let c2 = class(self, g2);
                let pruner_second = if c2 > 0 && class(self, g1) == c2 {
                    second
                } else {
                    self.bonds[second].pair.expect("a bond of a d node has a pair")
                };
                let (kept, pruned) = match self.do_prune_identical(p, first, pruner_second) {
                    1 => (self.bonds[second].d_node, self.bonds[first].d_node),
                    2 => (self.bonds[first].d_node, self.bonds[second].d_node),
                    _ => continue,
                };
                self.normal_class_mut(pruned).real = Some(kept);
            }
        }
    }

    /// `DCM2_prune_circle_normals(unknown_list, global data)` (0x7423e0) with the static `prune_circle_normals(c)`
    /// (0x73d6d0). O(n · b) in the nodes and the bonds.
    ///
    /// With the circle count (+12) and the NORMAL count (+96) not 0, each circle C of `unknown_list` with no flag,
    /// from the head, gets the static function, and then C and its identicals get the flag. The static function
    /// needs the concentric point P of C (`concentric_point(C, false)`). For each active NORMAL bond of C from the top
    /// of the stack (`store_all_active(18)`), with the normal alignment `DCM_NORM_ALIGN_FREE` (data +84 is 3), let L be
    /// the end of the normal d node that is not in the identity class of C (the first end, else the second end). If L
    /// is a line that is coincident to P (`DCM2_g_node::coincident_to`), the normal d node gets slot 58
    /// (`DCM2_d_node::prune(14)`): a line through the centre is normal to the circle.
    ///
    /// # Panics
    ///
    /// For a node with members (task B.5), and for a normal d node with a helper object (+288) at its prune.
    pub(crate) fn prune_circle_normals(&mut self, p: Id<Partition>) {
        let data = &self.partitions[p].global_data;
        if data.circles == 0 || data.normals == 0 {
            return;
        }
        let mut flagged = HashSet::new();
        for c in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if flagged.contains(&c) {
                continue;
            }
            if !is_circle(self.geometry(c).kind.0) {
                if self.is_app_set(c) {
                    // The circle members of the set (slot 26), from the head, with no flag.
                    for m in self.set_members(c) {
                        if !flagged.contains(&m) && is_circle(self.geometry(m).kind.0) {
                            self.prune_normals_through_centre(m);
                            self.ctf_set_flag_on_identicals(m, None, false, &mut flagged);
                        }
                    }
                } else {
                    self.assert_no_members(c, "DCM2_prune_circle_normals (0x7423e0)");
                }
                continue;
            }
            self.prune_normals_through_centre(c);
            self.ctf_set_flag_on_identicals(c, None, false, &mut flagged);
        }
    }

    /// The static `prune_circle_normals(c)` (0x73d6d0) of [`Self::prune_circle_normals`]. O(b) in the bonds of `c`.
    fn prune_normals_through_centre(&mut self, c: Id<GNode>) {
        let Some(centre) = self.concentric_point(c, false) else {
            return;
        };
        for h in self.normal_bonds_from_top(c) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].data.alignments[3] != NORM_ALIGN_FREE {
                continue;
            }
            let [first, second] = self.d_nodes[d].bonds.map(|b| self.bonds[b].g_node);
            let class = self.g_nodes[first].identity_class;
            let line = if class > 0 && class == self.g_nodes[c].identity_class {
                second
            } else {
                first
            };
            if self.geometry(line).kind.0 != 1 || !self.coincident_to(line, centre) {
                continue;
            }
            assert!(
                self.d_nodes[d].equal.is_none(),
                "DCM2_d_node::prune (0x4145f0) of a NORMAL with a helper object (+288) in prune_circle_normals \
                 (0x73d6d0) comes with task B.4"
            );
            self.prune_without_t_nodes(d, NodeStatus::Pruned);
        }
    }

    /// The line and the circle of a normal d node whose two ends are a line and a circle, in any sequence. O(1).
    fn normal_line_and_circle(&self, d: Id<DNode>) -> Option<(Id<GNode>, Id<GNode>)> {
        let [g1, g2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let (k1, k2) = (self.geometry(g1).kind.0, self.geometry(g2).kind.0);
        if k1 == 1 && is_circle(k2) {
            Some((g1, g2))
        } else if k2 == 1 && is_circle(k1) {
            Some((g2, g1))
        } else {
            None
        }
    }

    /// `DCM2_prune_circle_normals_2(unknown_list, global data)` (0x73f190): the guard of its make of an IDENTICAL.
    /// O(d² · b) in the d nodes and the bonds.
    ///
    /// With a node in `unknown_list` and more than one NORMAL (+96), the function walks each pair of normal d nodes
    /// (slot 207) of the dimension list, the first one before the second one, each between a line and a circle. If
    /// the circles C1 and C2 have the same identity class (more than 0), and the lines L1 and L2 do not, the
    /// function looks for a point P, the end of an active COINCIDENT bond of C1, that is coincident to L1 and to L2.
    /// With such a point, it makes an IDENTICAL of L1 and L2 and prunes the second normal (slot 58 with 14).
    ///
    /// # Panics
    ///
    /// For such a point: the `make_constraint(IDENTICAL)` of the two lines comes with task B.4.
    pub(crate) fn prune_circle_normals_2(&self, p: Id<Partition>) {
        if self.g_lists[self.partitions[p].unknown].is_empty() || self.partitions[p].global_data.normals <= 1 {
            return;
        }
        let normals: Vec<_> = nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions)
            .into_iter()
            .filter(|&d| self.is_normal_d(d))
            .filter_map(|d| self.normal_line_and_circle(d))
            .collect();
        for (i, &(l1, c1)) in normals.iter().enumerate() {
            let class = self.g_nodes[c1].identity_class;
            for &(l2, c2) in &normals[i + 1..] {
                let lines = self.g_nodes[l1].identity_class;
                if class <= 0
                    || class != self.g_nodes[c2].identity_class
                    || (lines > 0 && lines == self.g_nodes[l2].identity_class)
                {
                    continue;
                }
                let mut bonds = Vec::new();
                self.store_active_bonds_of_kind(c1, ConstraintKind::COINCIDENT, None, &mut bonds);
                let point =
                    bonds.into_iter().rev().map(|h| self.other_node(h)).find(|&q| {
                        self.geometry(q).kind.0 == 0 && self.coincident_to(q, l1) && self.coincident_to(q, l2)
                    });
                assert!(
                    point.is_none(),
                    "the IDENTICAL of two lines normal to one circle in DCM2_prune_circle_normals_2 (0x73f190) comes \
                     with task B.4"
                );
            }
        }
    }

    /// `DCM2_prune_circle_normals_3(unknown_list, global data)` (0x73f7a0). O(d · b) in the d nodes and the bonds.
    ///
    /// With a node in `unknown_list` and more than one NORMAL (+96), each normal d node N of the dimension list, from
    /// the head, with two active bonds and the normal alignment `DCM_NORM_ALIGN_FREE`, between a line L and a circle
    /// C, gets this step: each active NORMAL bond of L from the top of the stack (`store_all_active(18)`) whose d node
    /// M is not N, has two active bonds, the alignment `DCM_NORM_ALIGN_FREE`, and a line and a circle D as its ends,
    /// prunes M (slot 58 with 14) if D is concentric to C (`DCM2_g_node::concentric`, the concentric class +152).
    ///
    /// # Panics
    ///
    /// For a normal d node with a helper object (+288) at its prune.
    pub(crate) fn prune_circle_normals_3(&mut self, p: Id<Partition>) {
        if self.g_lists[self.partitions[p].unknown].is_empty() || self.partitions[p].global_data.normals <= 1 {
            return;
        }
        let free = |s: &Self, d: Id<DNode>| {
            let [h1, h2] = s.d_nodes[d].bonds;
            !s.bonds[h1].passive && !s.bonds[h2].passive && s.d_nodes[d].data.alignments[3] == NORM_ALIGN_FREE
        };
        for n in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions) {
            if !self.is_normal_d(n) || !free(self, n) {
                continue;
            }
            let Some((line, circle)) = self.normal_line_and_circle(n) else {
                continue;
            };
            for h in self.normal_bonds_from_top(line) {
                let m = self.bonds[h].d_node;
                if m == n || !free(self, m) {
                    continue;
                }
                let Some((_, other)) = self.normal_line_and_circle(m) else {
                    continue;
                };
                let class = self.g_nodes[other].classes[1];
                if class != 0 && class == self.g_nodes[circle].classes[1] {
                    assert!(
                        self.d_nodes[m].equal.is_none(),
                        "DCM2_d_node::prune (0x4145f0) of a NORMAL with a helper object (+288) in \
                         DCM2_prune_circle_normals_3 (0x73f7a0) comes with task B.4"
                    );
                    self.prune_without_t_nodes(m, NodeStatus::Pruned);
                }
            }
        }
    }

    /// `DCM2_idimension_system::process_normal_constraints()` (0x73e7f0). O(d) in the d nodes.
    ///
    /// With the NORMAL count (+96) not 0, each d node of the dimension list (+104), then of the auto-dimension list
    /// (+2912), from the head, with an active first bond (+52 is not 1) and with slot 207 (`normal_constraint`), gets
    /// slot 89 (`prepare_for_resolve(true, null, null)`). With one such d node or more, the function then walks the
    /// nodes of `unknown_list` for the equal parameter nodes (slot 272, the base `equal_para` of a plain node), and
    /// calls `debug_plot`.
    ///
    /// # Panics
    ///
    /// For the panics of slot 89 (`prepare_normal_for_resolve`).
    pub(crate) fn process_normal_constraints(&mut self, p: Id<Partition>) {
        if self.partitions[p].global_data.normals == 0 {
            return;
        }
        for list in [self.partitions[p].dimensions, self.partitions[p].auto_dimensions] {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                let first = self.d_nodes[d].bonds[0];
                if !self.bonds[first].passive && self.is_normal_d(d) {
                    self.prepare_normal_for_resolve(d);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::same_normal_kind;

    /// A line and a circle, a circle and a line, and two circles are the same normal. A point, two lines, and the
    /// other types are not.
    #[test]
    fn the_same_normal_of_lines_and_circles() {
        assert!(same_normal_kind(1, 2) && same_normal_kind(1, 12));
        assert!(same_normal_kind(2, 1) && same_normal_kind(12, 2) && same_normal_kind(2, 12));
        assert!(!same_normal_kind(1, 1) && !same_normal_kind(2, 0) && !same_normal_kind(0, 2));
        assert!(!same_normal_kind(7, 3) && !same_normal_kind(3, 0) && !same_normal_kind(1, 7));
    }

    /// A line and an ellipse need `DCM2_st_same_normal`.
    #[test]
    #[should_panic(expected = "DCM2_st_same_normal (0xa89f70) of the NORMAL d nodes of the geometry types 1 and 3")]
    fn a_line_and_an_ellipse_need_st_same_normal() {
        let _ = same_normal_kind(1, 3);
    }
}
