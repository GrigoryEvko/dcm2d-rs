//! `imply_ed_constraints_case_2(unknown_list, system_dimension_list)` (0x8ce850), the second rule of
//! `DCM2_constraints_implied_by_equal_distances` (0x8d03c0): an equal size with a hes node of zero length (its two ends
//! are one geometry) makes the ends of each other hes node identical, and prunes the other internal distances.
//!
//! Measured with `gdb` in the CAD models of the seeds 37122, 38259, and 38612 (size 30): each zero hes node has two
//! points of one identity class, and each other hes node has two points of different classes. In 37122 the rule makes
//! the IDENTICAL of the two points and prunes the other internal distance. Then `equal_bond_pruned` prunes the zero
//! hes node. In 38259 and 38612, `causes_tc_contradiction` gives `true` for each other hes node, and the rule does
//! nothing.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::graph_rules::{CircleLoopStep, IdenticalCircleLoop};
use super::nodes::{Bond, DNode, GNode};
use super::type_classes::GComp;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::model::status::NodeStatus;

/// The geometry type 12: a circle with a fixed radius
const FIXED_RADIUS_CIRCLE: GeometryKind = GeometryKind(12);

/// The zero hes node of an equal size: v96 and v85 of 0x8ce850
#[derive(Clone, Copy)]
struct ZeroHes {
    /// The d node of the hes node (v96)
    d: Id<DNode>,
    /// The COINCIDENT bond of the first end to a geometry of the identity class of the second end (v85), for two ends
    /// of different types
    bond: Option<Id<Bond>>,
}

/// `true` for a circle (2) or a circle with a fixed radius (12)
fn circle(kind: GeometryKind) -> bool {
    kind == GeometryKind::CIRCLE || kind == FIXED_RADIUS_CIRCLE
}

impl<F: Application> System<F> {
    /// `imply_ed_constraints_case_2(unknown_list, system_dimension_list)` (0x8ce850) for the partition `p`. The
    /// result is `true` if the rule makes an IDENTICAL or prunes a d node. O(n·h·b) in the nodes of the unknown list,
    /// the active hes nodes, and the bonds of their ends.
    ///
    /// The walk of the unknown list from its head. Each equal distance (slot 270, `equal_dist`, [`Self::is_equal_dist`])
    /// with no flag: the node gets the flag on its identicals. With two active hes nodes or more (`DCM2_equal_size_util`, the count +1064):
    ///
    /// 1. Z is the first active hes node of zero length ([`Self::zero_hes`]). With no Z, the walk goes to the next
    ///    node. Z goes into the flagged nodes.
    /// 2. Each other active hes node, with the ends A (the first bond +120) and B: refer to [`Self::zero_hes_pair`].
    /// 3. The d node of each active hes node with no flag goes onto a stack, and each d node of the stack (from the
    ///    top) gets slot 58 (`prune(14)`).
    ///
    /// # Panics
    ///
    /// For an equal size with identicals ([`Self::equal_size_util_counts`]), and as [`Self::zero_hes_pair`].
    pub(crate) fn imply_ed_constraints_case_2(&mut self, p: Id<Partition>) -> bool {
        let list = self.partitions[p].system_dimensions;
        let mut flagged = HashSet::new();
        let mut result = false;
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if !self.is_equal_dist(g) || flagged.contains(&g) {
                continue;
            }
            self.flag_active_identicals(g, &mut flagged);
            if self.equal_size_util_counts(g).active_hes <= 1 {
                continue;
            }
            let hes = self.active_hes(g);
            let Some(zero) = self.zero_hes(&hes) else {
                continue;
            };
            let mut kept = HashSet::from([zero.d]);
            let mut acted = false;
            for &e in &hes {
                if e != zero.d {
                    acted |= self.zero_hes_pair(p, list, e, zero, &mut kept);
                }
            }
            let prune: Vec<Id<DNode>> = self.active_hes(g).into_iter().filter(|e| !kept.contains(e)).collect();
            for &d in prune.iter().rev() {
                self.prune_d_node(d, NodeStatus::Pruned);
                acted = true;
            }
            result |= acted;
        }
        result
    }

    /// Step 1 of [`Self::imply_ed_constraints_case_2`]: the first hes node of `hes` (from the head) whose ends A and
    /// B are one geometry. O(h·b).
    ///
    /// - A and B of one type: the identity class (+144) of A is more than 0 and is the class of B.
    /// - A and B of different types: the first bond of the active COINCIDENT stack of A (`store_all_active(6)`, from
    ///   the top) whose other node has the identity class of B (more than 0).
    fn zero_hes(&self, hes: &[Id<DNode>]) -> Option<ZeroHes> {
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        hes.iter().find_map(|&d| {
            let [a, b] = self.hes_ends(d);
            if self.geometry(a).kind == self.geometry(b).kind {
                return (class(a) > 0 && class(a) == class(b)).then_some(ZeroHes { d, bond: None });
            }
            self.active_stack(a, ConstraintKind::COINCIDENT)
                .into_iter()
                .find(|&h| {
                    let c = class(self.other_node(h));
                    c > 0 && c == class(b)
                })
                .map(|h| ZeroHes { d, bond: Some(h) })
        })
    }

    /// Step 2 of [`Self::imply_ed_constraints_case_2`] for the hes node `e` (the d node) with the ends A and B, and
    /// the zero hes node `zero`. The result is `true` if the rule makes an IDENTICAL. O(b) plus the make.
    ///
    /// `DCM2_g_node::allowed_implication(A, B)` must be `true`. Then:
    ///
    /// 1. Two points, two lines, or two concentric circles (the types 2 and 12) go to step 3. For the other pairs, A
    ///    and B with one offset base go to step 3. Else, for a curve (geometry slot 3 gives 3) or a circle: two ends
    ///    that are not points must be tangent (`DCM2_g_node::tangent_to`), else the TANGENT of a help point d node.
    ///    Else the two ends must be coincident (`DCM2_g_node::coincident_to`), else the COINCIDENT (of a help point d
    ///    node for a curve or a circle). A `causes_tc_contradiction` of that type puts `e` into `kept`.
    /// 2. The makes of step 1 are not ported.
    /// 3. With A and B of one identity class (+144, more than 0), nothing occurs. Else, if exactly one of A and B is
    ///    an offset node, one offset base and `coincident_to(A, B)` make nothing. Else `causes_tc_contradiction(A, B,
    ///    IDENTICAL)` puts `e` into `kept`, and else `make_constraint(IDENTICAL)` of A and B in `list`
    ///    ([`Self::make_identical`]). `make_equal_offset_base_tangent_t_value` (0x8c4760) reads the t nodes of the
    ///    TANGENT bonds, and the port has no t node, thus it gives no d node. With `collect_constraint_loops(0)`, the
    ///    loop "imply_ed_case_2" of the d nodes of `e` and Z, the path of Z, and the new IDENTICAL.
    ///
    /// # Panics
    ///
    /// For the makes of step 1, for two ends of one offset tree in `causes_tc_contradiction`, and as
    /// [`Self::causes_identical_contradiction`], [`Self::causes_coincident_contradiction`], and
    /// [`Self::make_identical`].
    fn zero_hes_pair(
        &mut self,
        p: Id<Partition>,
        list: Id<NodeList<DNode>>,
        e: Id<DNode>,
        zero: ZeroHes,
        kept: &mut HashSet<Id<DNode>>,
    ) -> bool {
        let [a, b] = self.hes_ends(e);
        if !self.allowed_implication(a, b) {
            return false;
        }
        let (ka, kb) = (self.geometry(a).kind, self.geometry(b).kind);
        let same = (ka == GeometryKind::POINT && kb == GeometryKind::POINT)
            || (ka == GeometryKind::LINE && kb == GeometryKind::LINE)
            || (circle(ka) && circle(kb) && self.concentric(a, b));
        if !same && self.offset_base(a) != self.offset_base(b) {
            self.zero_hes_other_types(a, b, e, kept);
            return false;
        }
        let class = self.g_nodes[a].identity_class;
        if class > 0 && class == self.g_nodes[b].identity_class {
            return false;
        }
        let offset = |s: &Self, g: Id<GNode>| s.g_nodes[g].offset_parent.is_some();
        if offset(self, a) != offset(self, b) && self.offset_base(a) == self.offset_base(b) && self.coincident_to(a, b)
        {
            return false;
        }
        assert!(
            !self.shares_offset_tree(a, b),
            "causes_tc_contradiction (0x5e6ac0) of an IDENTICAL in one offset tree in imply_ed_constraints_case_2 \
             (0x8ce850) comes with task C.1hr"
        );
        let tt = self.active_tt(p);
        if self.causes_identical_contradiction(a, b, tt) {
            kept.insert(e);
            return false;
        }
        let implied = self.make_identical(p, a, b, list);
        if self.collect_constraint_loops(p, 0) {
            let steps = self.add_path_steps(self.zero_hes_loop_steps(e, zero));
            self.partitions[p]
                .plan
                .zero_equal_distance_loops
                .push(IdenticalCircleLoop { steps, implied });
        }
        true
    }

    /// The first part of step 1 of [`Self::zero_hes_pair`] for two ends of other types with different offset bases.
    /// O(b).
    ///
    /// # Panics
    ///
    /// For a make, and as [`Self::causes_coincident_contradiction`].
    fn zero_hes_other_types(&mut self, a: Id<GNode>, b: Id<GNode>, e: Id<DNode>, kept: &mut HashSet<Id<DNode>>) {
        let (ka, kb) = (self.geometry(a).kind, self.geometry(b).kind);
        let curve = |k: GeometryKind| k.class_alias() == GeometryKind::ELLIPSE || circle(k);
        if curve(ka) || curve(kb) {
            if ka != GeometryKind::POINT && kb != GeometryKind::POINT {
                // `causes_tc_contradiction` of a TANGENT is `false`: the make of the help point d node follows.
                assert!(
                    self.tangent_to(a, b),
                    "the TANGENT help point d node of imply_ed_constraints_case_2 (0x8cf393) comes with task C.1hr"
                );
                return;
            }
            if self.coincident_to(a, b) {
                return;
            }
            assert!(
                self.causes_coincident_contradiction(a, b),
                "the COINCIDENT help point d node of imply_ed_constraints_case_2 (0x8cf393) comes with task C.1hr"
            );
            kept.insert(e);
            return;
        }
        if self.coincident_to(a, b) {
            return;
        }
        assert!(
            self.causes_coincident_contradiction(a, b),
            "the COINCIDENT of imply_ed_constraints_case_2 (0x8cf00c) comes with task C.1hr"
        );
        kept.insert(e);
    }

    /// The calls on the loop "imply_ed_case_2" before `add_implied`: `add` of the d nodes of `e` and of the zero hes
    /// node Z, then for a bond of Z its d node and the two paths from its ends to the ends of Z, else the path between
    /// the two ends of Z (`DCM2_g_node::g_comp` of the first end). O(1).
    fn zero_hes_loop_steps(&self, e: Id<DNode>, zero: ZeroHes) -> Vec<CircleLoopStep> {
        let [z1, z2] = self.hes_ends(zero.d);
        let comp = |g: Id<GNode>| GComp::of_kind(self.geometry(g).kind);
        let mut steps = vec![CircleLoopStep::Add(e), CircleLoopStep::Add(zero.d)];
        match zero.bond {
            Some(h) => steps.extend([
                CircleLoopStep::Add(self.bonds[h].d_node),
                CircleLoopStep::Path(self.bonds[h].g_node, z1, comp(z1)),
                CircleLoopStep::Path(self.other_node(h), z2, comp(z2)),
            ]),
            None => steps.push(CircleLoopStep::Path(z1, z2, comp(z1))),
        }
        steps
    }
}
