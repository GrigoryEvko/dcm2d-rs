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

/// Return `true` for a circle (2) or a fixed-radius circle (12).
fn is_circle(kind: i32) -> bool {
    matches!(kind, 2 | 12)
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
    /// its identicals get the flag.
    ///
    /// The port tests each node with no flag test: the flags only skip a pair that the walk tested before, and a
    /// candidate stops.
    ///
    /// # Panics
    ///
    /// For a candidate pair: the measure of the two normals and the `DCM2_id_pruner` come with task B.4. For a
    /// relative transform node with members (task B.5). A set (the type bits 0x4000380) gets the static function,
    /// then each of its members.
    pub(crate) fn prune_identical_normals(&self, p: Id<Partition>) {
        if self.partitions[p].global_data.normals == 0 {
            return;
        }
        for a in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if self.geometry(a).type_bit & NOT_GEOMETRY != 0 {
                continue;
            }
            self.identical_normals_of(a);
            if self.is_app_set(a) {
                // The members of the set (slot 26), from the head, get the static function too.
                for m in self.set_members(a) {
                    self.identical_normals_of(m);
                }
            } else {
                self.assert_no_members(a, "DCM2_prune_identical_normals (0x73f080)");
            }
        }
    }

    /// The static `prune_identical_normals(g, flag)` (0x73da50) of the node `a` for [`Self::prune_identical_normals`].
    /// O(b²) in the NORMAL bonds.
    ///
    /// # Panics
    ///
    /// For a candidate pair (task B.4).
    fn identical_normals_of(&self, a: Id<GNode>) {
        let class = self.g_nodes[self.offset_base(a)].identity_class;
        if class <= 0 {
            return;
        }
        for h1 in self.normal_bonds_from_top(a) {
            let b = self.other_node(h1);
            let pair = self.bonds[h1].pair;
            for h2 in self.normal_bonds_from_top(b) {
                if Some(h2) == pair {
                    continue;
                }
                let far = self.offset_base(self.other_node(h2));
                assert!(
                    self.g_nodes[far].identity_class != class,
                    "two NORMAL d nodes between the same identity classes in DCM2_prune_identical_normals \
                     (0x73da50, DCM2_st_same_normal and DCM2_id_pruner) come with task B.4"
                );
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
