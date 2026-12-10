//! The cases of `DCM2_constraints_implied_by_offsets` (0xa1eb30) for a base curve with a TANGENT bond:
//! `imply_from_offsets_case_1` (0xa1bdd0), `imply_from_offsets_case_2` (0xa01750), and
//! `imply_prune_from_offsets_case_3` (0xa1e360), with their static helpers.
//!
//! - Case 1: a base curve and an offset of its tree are each TANGENT to a line L at a point P, and a second line M
//!   goes through P. If M of the base and M of the offset are of one identity class, a PERPENDICULAR of M and L on
//!   one side implies the PERPENDICULAR on the other side. The prune form prunes the COINCIDENT of M and P on the
//!   offset if both sides are PERPENDICULAR.
//! - Case 2: a base curve and an offset at a rigid distance are TANGENT to one circle C, and a line through the
//!   centre of C goes through a point Q on C, on the base, and on the offset. The two TANGENT bonds then get one
//!   equal parameter class.
//! - Case 3: as case 2, with an equal parameter of the two TANGENT bonds. The imply form gives C a rigid RADIUS of
//!   half the rigid distance. The prune form prunes the TANGENT of the offset and C.
//!
//! The stacks of `store_all_active` and `store_all_bonds` are read from the top (the last push first).

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::{Bond, DNode, GNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::model::status::NodeStatus;

/// The bit 0 of d +296: an identity.
const D_IDENTITY: u32 = 1;

/// `true` for the circle types 2 and 12.
pub(super) const fn is_circle(kind: GeometryKind) -> bool {
    matches!(kind.0, 2 | 12)
}

/// One push of `stack_nodes_for_offset_case_1` (0xa1b710) on its three stacks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Case1Entry {
    /// The line L that is TANGENT to the curve (the first stack)
    line: Id<GNode>,
    /// The second line M through the point of contact (the second stack)
    other: Id<GNode>,
    /// The d node of the COINCIDENT bond of the point to M (the third stack, h +56)
    coincident: Id<DNode>,
}

impl<F: Application> System<F> {
    /// `DCM2_g_node::gather_offset_tree(stack, true, false)` (0x76aa90) of `g`: the trees of the offsets of the list
    /// +192 from its head (the newest offset first), then `g`. The result holds the pushes in their sequence, thus the
    /// top of the stack is the last item. O(n) in the tree.
    pub(super) fn gather_offset_tree_with_root(&self, g: Id<GNode>, tree: &mut Vec<Id<GNode>>) {
        for &o in self.g_nodes[g].offsets.iter().rev() {
            self.gather_offset_tree_with_root(o, tree);
        }
        tree.push(g);
    }

    /// Slot 36 of the node data of `g` (`set_flag_on_dependees(F, identicals)`), as slot 128 of the g node
    /// (`DCM2_g_node::set_flag_on_dependees`, 0x277310) calls it. With `identicals`, each flag goes to the node and to
    /// its identicals (`set_flag_on_identicals`, 0x5efc50). Without it, each flag goes to the node only (slot 18,
    /// `set_flag`). O(b) in the bonds of `g` and of the identicals.
    ///
    /// - The conic node data (0x309b30): each control g node that is not null, then the rho variable (node data +40)
    ///   if it is not fixed (+140 is not 0), with no identicals in both modes.
    /// - The base function (0x795ff0): for a geometry of the type 4 to 6, each bond of the bond list (+168) from the
    ///   head whose d node has the type 15 or 24 and whose first bond (+120) is on `g` flags the g node of the pair of
    ///   that first bond.
    pub(super) fn flag_dependees(&self, g: Id<GNode>, identicals: bool, flag: &mut HashSet<Id<GNode>>) {
        let set = |x: Id<GNode>, flag: &mut HashSet<Id<GNode>>| {
            if identicals {
                self.flag_identicals(x, flag);
            } else {
                flag.insert(x);
            }
        };
        if let Some(conic) = self.geometry(g).conic.as_deref() {
            for &cp in conic.control_nodes.iter().flatten() {
                set(cp, flag);
            }
            if let Some(v) = conic.rho_variable
                && self.g_nodes[v].fixed != super::nodes::FixedState::FIXED
            {
                flag.insert(v);
            }
        }
        if !matches!(self.geometry(g).kind.0, 4..=6) {
            return;
        }
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = &self.d_nodes[self.bonds[h].d_node];
            if !matches!(d.kind.0, 15 | 24) {
                continue;
            }
            let first = d.bonds[0];
            if self.bonds[first].g_node == g {
                set(self.other_node(first), flag);
            }
        }
    }

    /// `DCM2_g_node_util::implied_tangent_at_spline_ends(g, line)` (0x609b40): `false` for a curve that is not a
    /// spline (the type 5). O(1) for the other types.
    ///
    /// # Panics
    ///
    /// For a spline: the end parameters (slot 66 of the geometry), the COINCIDENT tests of the end control points, and
    /// `check_knot_multiplicity` (0x609ab0) have no port (task C.1ew).
    fn implied_tangent_at_spline_ends(&self, g: Id<GNode>, line: Id<GNode>) -> bool {
        let _ = line;
        assert!(
            self.geometry(g).kind != GeometryKind::SPLINE,
            "DCM2_g_node_util::implied_tangent_at_spline_ends (0x609b40) of a spline with a passive TANGENT to a line \
             has no port (task C.1ew)"
        );
        false
    }

    /// `stack_nodes_for_offset_case_1(g, A, B, C)` (0xa1b710, `constprop`): the pushes of the three stacks, in their
    /// sequence. O(t·c²) in the TANGENT and COINCIDENT bonds of the walk.
    ///
    /// 1. The dependees of `g` get a flag ([`Self::flag_dependees_with_identicals`]).
    /// 2. Each TANGENT bond h of `g` (`store_all_bonds(7)`, also the passive bonds) to a line L, if h is active
    ///    (+52 is not 1) or [`Self::implied_tangent_at_spline_ends`] holds.
    /// 3. Each active COINCIDENT of L (`store_all_active(6)`) to a point P with a COINCIDENT d node D of P to the
    ///    identity class of `g` (`all_coincident_to(g, &D)`). The first bond of D must be active, or P must have the
    ///    flag.
    /// 4. Each active COINCIDENT of P to a line M that is not TANGENT to `g` (`tangent_to`) and not parallel to L (the
    ///    parallel class +148): L goes to A, M to B, and the d node of the bond of P to M to C.
    fn stack_nodes_for_offset_case_1(&self, g: Id<GNode>) -> Vec<Case1Entry> {
        let mut flag = HashSet::new();
        self.flag_dependees(g, true, &mut flag);
        let mut tangents = Vec::new();
        self.store_all_bonds_of_kind(g, ConstraintKind::TANGENT, None, &mut tangents);
        let mut out = Vec::new();
        for &h in tangents.iter().rev() {
            let line = self.other_node(h);
            if self.geometry(line).kind != GeometryKind::LINE {
                continue;
            }
            if self.bonds[h].passive && !self.implied_tangent_at_spline_ends(g, line) {
                continue;
            }
            for h1 in self.active_stack(line, ConstraintKind::COINCIDENT) {
                let point = self.other_node(h1);
                if self.geometry(point).kind != GeometryKind::POINT {
                    continue;
                }
                let Some(d) = self.all_coincident_d(point, g) else {
                    continue;
                };
                let first = self.d_nodes[d].bonds[0];
                if self.bonds[first].passive && !flag.contains(&point) {
                    continue;
                }
                for h2 in self.active_stack(point, ConstraintKind::COINCIDENT) {
                    let other = self.other_node(h2);
                    if self.geometry(other).kind != GeometryKind::LINE {
                        continue;
                    }
                    if !self.tangent_to(other, g) && !self.same_parallel_class(other, line) {
                        out.push(Case1Entry {
                            line,
                            other,
                            coincident: self.bonds[h2].d_node,
                        });
                    }
                }
            }
        }
        out
    }

    /// `DCM2_g_node::make_constraint(kind, b, list, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0) on `a` for a
    /// PARALLEL or a PERPENDICULAR: `make_constraint` (0x5f0ff0) with slot 210 (`update_type_classes`) and
    /// `prune_identity_class` for an identity, then `update_parallel_class(b, ±class of a)` (0x5e2850): the class of
    /// `a` (+148) for a PARALLEL, its negative for a PERPENDICULAR. The alignment is not specified, thus
    /// `DCM2_pp_alignment_handler::add_constraint` does not occur. The result is the new d node. O(n) in the g nodes of
    /// the partition.
    ///
    /// # Panics
    ///
    /// For a type other than 4 and 5, and as [`Self::update_parallel_class`].
    pub(crate) fn make_parallel_class_constraint(
        &mut self,
        p: Id<Partition>,
        a: Id<GNode>,
        b: Id<GNode>,
        kind: ConstraintKind,
        list: Id<NodeList<DNode>>,
    ) -> Id<DNode> {
        let class = match kind {
            ConstraintKind::PARALLEL => self.g_nodes[a].classes[0],
            ConstraintKind::PERPENDICULAR => self.g_nodes[a].classes[0].wrapping_neg(),
            _ => panic!(
                "make_constraint (0x5f12d0) of the type {} is not a PARALLEL or a PERPENDICULAR",
                kind.0
            ),
        };
        let d = self.make_unpruned_constraint(a, b, kind, list);
        self.update_type_classes_of_new_d(p, d);
        self.prune_new_identity(a, b, d);
        self.update_parallel_class(p, b, class);
        d
    }

    /// `DCM2_dimension_data::copy_pp_alignment_from` (0x384c30) of the dimension data (slot 40) of `from` into the
    /// dimension data of `to`. O(1).
    pub(crate) fn copy_pp_alignment_from(&mut self, to: Id<DNode>, from: Id<DNode>) {
        let source = self.d_nodes[from].data.flags;
        self.d_nodes[to].data.copy_pp_alignment_from(source);
    }

    /// `imply_from_offsets_case_1(g, list)` (0xa1bdd0, static) of the base curve `g`: the imply form with the system
    /// dimension list `list`, or the prune form with `None`. The result is `true` if the case made a PERPENDICULAR.
    /// O(n·e²) for n nodes of the tree with e entries of the stacks.
    ///
    /// 1. E = [`Self::stack_nodes_for_offset_case_1`] of `g`. With no entry, the result is `false`.
    /// 2. Each node O of `gather_offset_tree(true, false)` of `g` (from the top, thus `g` first) that is not of the
    ///    identity class of `g` (+144, more than 0) gets its entries E′.
    /// 3. Each entry (L, M) of E and each entry (L′, M′, D′) of E′, both from the top, with M′ of the identity class
    ///    of M: with the list, if M and L are perpendicular (the parallel class +148) and M′ and L′ are not,
    ///    `make_constraint(M′, PERPENDICULAR, L′)`. Else, if M′ and L′ are perpendicular, `make_constraint(M,
    ///    PERPENDICULAR, L)`. With no list, D′ gets `prune(14)` (slot 58) if both pairs are perpendicular.
    ///
    /// The result is `true` after a make.
    fn imply_from_offsets_case_1(&mut self, p: Id<Partition>, g: Id<GNode>, list: Option<Id<NodeList<DNode>>>) -> bool {
        let base = self.stack_nodes_for_offset_case_1(g);
        if base.is_empty() {
            return false;
        }
        let mut tree = Vec::new();
        self.gather_offset_tree_with_root(g, &mut tree);
        let class = self.g_nodes[g].identity_class;
        let mut result = false;
        for &node in tree.iter().rev() {
            let c = self.g_nodes[node].identity_class;
            if c > 0 && c == class {
                continue;
            }
            let entries = self.stack_nodes_for_offset_case_1(node);
            for b in base.iter().rev() {
                for e in entries.iter().rev() {
                    let c = self.g_nodes[e.other].identity_class;
                    if !(c > 0 && c == self.g_nodes[b.other].identity_class) {
                        continue;
                    }
                    let base_perpendicular = self.perpendicular(b.other, b.line);
                    let entry_perpendicular = self.perpendicular(e.other, e.line);
                    match list {
                        Some(list) if base_perpendicular => {
                            if !entry_perpendicular {
                                self.make_parallel_class_constraint(
                                    p,
                                    e.other,
                                    e.line,
                                    ConstraintKind::PERPENDICULAR,
                                    list,
                                );
                                result = true;
                            }
                        }
                        Some(list) => {
                            if entry_perpendicular {
                                self.make_parallel_class_constraint(
                                    p,
                                    b.other,
                                    b.line,
                                    ConstraintKind::PERPENDICULAR,
                                    list,
                                );
                                result = true;
                            }
                        }
                        None => {
                            if base_perpendicular && entry_perpendicular {
                                let _ = self.prune_d_node(e.coincident, NodeStatus::Pruned);
                            }
                        }
                    }
                }
            }
        }
        result
    }

    /// `effectively_offset_rigid_distanced(base, offset, &d)` (0x9fbc70, static): the rigid DISTANCE d node that the
    /// original writes into `d`, or `None` for the result `false`. O(h·b) for h hes nodes with b bonds.
    ///
    /// 1. `equal_distance_class(offset, &E)` (0x464fe0) of `base`: E is the internal equal distance of `base` to the
    ///    identity class of `offset` (`any_equal_distances`), and the class number (+544) of its equal size must be
    ///    more than 0.
    /// 2. Each hes node of the equal size of E (`get_next_hes_all`, from the head, active or passive), with the ends
    ///    A (the g node of the first bond +120 of its d node) and B (of the pair): the walk of the bond list of A from
    ///    the head. The first active bond (+52 is not 1) to B whose d node is a DISTANCE (the type 0) with the rigid
    ///    bit (+232 bit 0) gives the result.
    ///
    /// # Panics
    ///
    /// For an equal size with an identity bond: `DCM2_equal_size_util` (0x486770) also walks the equal sizes of the
    /// identicals (`stack_all_identicals`), which has no port.
    fn effectively_offset_rigid_distanced(&self, base: Id<GNode>, offset: Id<GNode>) -> Option<Id<DNode>> {
        let e = self.equal_distance_to(base, offset)?;
        let size = self.equal_size_of_d(e)?;
        if self.equal_size(size).class <= 0 {
            return None;
        }
        let identity = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[size].bonds)
            .into_iter()
            .any(|h| self.d_nodes[self.bonds[h].d_node].flags & D_IDENTITY != 0);
        assert!(
            !identity,
            "DCM2_equal_size_util (0x486770) of an equal size with identicals in effectively_offset_rigid_distanced \
             (0x9fbc70) has no port (task C.1ew)"
        );
        for &x in &self.equal_size(size).hes {
            let [h1, _] = self.d_nodes[x].bonds;
            let a = self.bonds[h1].g_node;
            let b = self.other_node(h1);
            let found = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[a].bonds)
                .into_iter()
                .filter(|&h| !self.bonds[h].passive && self.other_node(h) == b)
                .map(|h| self.bonds[h].d_node)
                .find(|&d| self.d_nodes[d].kind == ConstraintKind::DISTANCE && self.d_nodes[d].rigid);
            if found.is_some() {
                return found;
            }
        }
        None
    }

    /// `tangent_to_common_circle(base, offset, &h1, &h2)` (0x9fbd90, static): the bonds h1 and h2, or `None` for the
    /// result `false`. O(b) in the bonds of the two curves.
    ///
    /// 1. Each active bond (+52 is not 1) of the bond list of `base` from the head, with a TANGENT d node, to a circle
    ///    (the types 2 and 12): the circle gets a flag (`DCM2_flagged_nodes_base::push`), and h1 becomes the bond. Thus
    ///    h1 is the last such bond.
    /// 2. The first active bond of the bond list of `offset` from the head, with a TANGENT d node, to a circle with
    ///    the flag is h2.
    ///
    /// The result needs h1 and h2.
    fn tangent_to_common_circle(&self, base: Id<GNode>, offset: Id<GNode>) -> Option<(Id<Bond>, Id<Bond>)> {
        let tangent_to_circle = |h: Id<Bond>| {
            !self.bonds[h].passive
                && is_circle(self.geometry(self.other_node(h)).kind)
                && self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::TANGENT
        };
        let mut flagged = HashSet::new();
        let mut h1 = None;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[base].bonds) {
            if tangent_to_circle(h) {
                flagged.insert(self.other_node(h));
                h1 = Some(h);
            }
        }
        let h2 = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[offset].bonds)
            .into_iter()
            .find(|&h| tangent_to_circle(h) && flagged.contains(&self.other_node(h)))?;
        Some((h1?, h2))
    }

    /// The offsets of `base` (the list +192 from its head) for which [`Self::effectively_offset_rigid_distanced`]
    /// holds, with their rigid DISTANCE d nodes, in the sequence of the pushes of `imply_from_offsets_case_2` and
    /// `imply_prune_from_offsets_case_3`. The two cases pop the stack, thus they read the result in reverse. O(o·h·b).
    fn rigid_distanced_offsets(&self, base: Id<GNode>) -> Vec<(Id<GNode>, Id<DNode>)> {
        self.g_nodes[base]
            .offsets
            .iter()
            .rev()
            .filter_map(|&o| self.effectively_offset_rigid_distanced(base, o).map(|d| (o, d)))
            .collect()
    }

    /// `DCM2_h_node::parameter_node()` (0x85a9a0) of the bond `h`: `DCM2_g_node::parameter_node(d)` (0x854dc0) of its
    /// g node for its d node. O(n) in the p nodes of the g node.
    fn h_parameter_node(&self, h: Id<Bond>) -> Option<Id<super::p_node::PNode>> {
        self.existing_p_node(self.bonds[h].g_node, self.bonds[h].d_node)
    }

    /// `imply_from_offsets_case_2(base, unknown_list, list)` (0xa01750, static) of the base curve `base`, with the
    /// system dimension list. The result is `true` if a call of `make_equal_para` gave a result. O(o·c⁴) in the
    /// offsets and in the bonds of the walks.
    ///
    /// 1. With t nodes (`use_t_nodes`) or no offset, the result is `false`.
    /// 2. Each offset O of [`Self::rigid_distanced_offsets`], from the top of the stack, with the bonds h1 and h2 of
    ///    [`Self::tangent_to_common_circle`]. The p node P1 of h1 must exist, and h2 must have no p node.
    /// 3. The circle C of h1: each active CONCENTRIC of C to a point, each active COINCIDENT of that point to a line,
    ///    and each active COINCIDENT of that line to a point Q that is `coincident_to` C. Each active COINCIDENT of Q
    ///    to a node of the identity class of `base` (the g node of h1) sets the flag `on_base`, and to a node of the
    ///    class of O (the g node of h2) sets `on_offset`. The two flags hold over all the points Q of O. When both are
    ///    set, the walk stops.
    /// 4. Then `make_parameter_node(d of h2)` (0x857540) on O gives P2, and `make_equal_para(P1, P2)` (0x858ef0).
    ///
    /// # Panics
    ///
    /// As [`Self::make_parameter_node`] and [`Self::make_equal_para`].
    fn imply_from_offsets_case_2(&mut self, p: Id<Partition>, base: Id<GNode>) -> bool {
        if self.use_t_nodes(p) || self.g_nodes[base].offsets.is_empty() {
            return false;
        }
        let mut result = false;
        for (offset, _) in self.rigid_distanced_offsets(base).into_iter().rev() {
            let Some((h1, h2)) = self.tangent_to_common_circle(base, offset) else {
                continue;
            };
            let Some(p1) = self.h_parameter_node(h1) else {
                continue;
            };
            if self.h_parameter_node(h2).is_some() {
                continue;
            }
            if !self.radial_point_on_both(h1, h2) {
                continue;
            }
            let owner = self.bonds[h2].g_node;
            if let Some((p2, _)) = self.make_parameter_node(owner, self.bonds[h2].d_node)
                && self.make_equal_para(p1, p2)
            {
                result = true;
            }
        }
        result
    }

    /// The step 3 of [`Self::imply_from_offsets_case_2`]: `true` if the walk from the circle C of `h1` finds the
    /// points on the base (the g node of `h1`) and on the offset (the g node of `h2`). O(c⁴) in the bonds of the
    /// walk.
    fn radial_point_on_both(&self, h1: Id<Bond>, h2: Id<Bond>) -> bool {
        let circle = self.other_node(h1);
        let base_class = self.g_nodes[self.bonds[h1].g_node].identity_class;
        let offset_class = self.g_nodes[self.bonds[h2].g_node].identity_class;
        let (mut on_base, mut on_offset) = (false, false);
        for c in self.active_stack(circle, ConstraintKind::CONCENTRIC) {
            let centre = self.other_node(c);
            if self.geometry(centre).kind != GeometryKind::POINT {
                continue;
            }
            for l in self.active_stack(centre, ConstraintKind::COINCIDENT) {
                let line = self.other_node(l);
                if self.geometry(line).kind != GeometryKind::LINE {
                    continue;
                }
                for q in self.active_stack(line, ConstraintKind::COINCIDENT) {
                    let point = self.other_node(q);
                    if self.geometry(point).kind != GeometryKind::POINT || !self.coincident_to(point, circle) {
                        continue;
                    }
                    for k in self.active_stack(point, ConstraintKind::COINCIDENT) {
                        let class = self.g_nodes[self.other_node(k)].identity_class;
                        if class > 0 && class == base_class {
                            on_base = true;
                        } else if class > 0 && class == offset_class {
                            on_offset = true;
                        }
                        if on_base && on_offset {
                            return true;
                        }
                    }
                }
            }
        }
        false
    }

    /// `DCM2_h_node::equal_parameter(h2)` (0x85a9c0) of `h1`. O(b) in the bonds of the geometries of the two d nodes.
    ///
    /// With a t node on `h1` (+80), or with t nodes in the system (`use_t_nodes`), the result is
    /// `DCM2_t_node::t_identical` (0xb00820) of the two t nodes, and `false` if one of them is null. Else
    /// [`Self::h_equal_parameter`].
    ///
    /// # Panics
    ///
    /// For two t nodes: `t_identical` has no port (task C.1ew).
    pub(super) fn h_node_equal_parameter(&self, p: Id<Partition>, h1: Id<Bond>, h2: Id<Bond>) -> bool {
        if self.bonds[h1].t_node.is_some() || self.use_t_nodes(p) {
            assert!(
                self.bonds[h1].t_node.is_none() || self.bonds[h2].t_node.is_none(),
                "DCM2_t_node::t_identical (0xb00820) of DCM2_h_node::equal_parameter in \
                 imply_prune_from_offsets_case_3 (0xa1e360) has no port (task C.1ew)"
            );
            return false;
        }
        self.h_equal_parameter(h1, h2)
    }

    /// `imply_prune_from_offsets_case_3(base, r_list)` (0xa1e360, static) of the base curve `base`: the imply form with
    /// the system radius list (`imply` set), or the prune form. The result is `true` if the case acted. O(o·b) in the
    /// offsets and in the bonds of the walks.
    ///
    /// Each offset O of [`Self::rigid_distanced_offsets`] (from the top of the stack) with its rigid DISTANCE D, the
    /// bonds h1 and h2 of [`Self::tangent_to_common_circle`], and an equal parameter of h1 and h2
    /// ([`Self::h_node_equal_parameter`]). C is the circle of h1.
    ///
    /// - The imply form: if C is not in a rigid set (`in_rigid_set`), is not fixed (+140 is not 0), is not fixed by a
    ///   lock (`fixing_by_lock(true)`), and has no active radius bond (`store_all_active_radii`), C gets a rigid
    ///   RADIUS r node of the value 0.5·v at the head of the list, with v the value of D (`DCM2_d_node::value`, slot
    ///   95). The result becomes `true`.
    /// - The prune form: a C that is not fixed must be fixed by a lock, be in a rigid set, or have a rigid RADIUS on
    ///   the top bond of `store_all_active_radii`. Then each active TANGENT of O to a circle of the type 2
    ///   (`store_all_active(7, 2)`, from the top) whose other node is C gets `prune(14)` (slot 58), or
    ///   `prune_with_t_nodes(5, PRUNED)` with t nodes. The result becomes `true`.
    ///
    /// # Panics
    ///
    /// As [`Self::h_node_equal_parameter`] and [`Self::prune_d_node`].
    fn imply_prune_from_offsets_case_3(&mut self, p: Id<Partition>, base: Id<GNode>, imply: bool) -> bool {
        let mut result = false;
        for (offset, distance) in self.rigid_distanced_offsets(base).into_iter().rev() {
            let Some((h1, h2)) = self.tangent_to_common_circle(base, offset) else {
                continue;
            };
            if !self.h_node_equal_parameter(p, h1, h2) {
                continue;
            }
            let circle = self.other_node(h1);
            let free = self.g_nodes[circle].fixed != super::nodes::FixedState::FIXED;
            if imply {
                if !self.in_rigid_set(circle)
                    && free
                    && !self.fixing_by_lock(circle)
                    && self.store_all_active_radii(circle).is_empty()
                {
                    let value = 0.5 * self.solved_value(distance);
                    let list = self.system_radius_list(p);
                    self.new_rigid_radius(list, circle, value);
                    result = true;
                }
                continue;
            }
            if free && !self.fixing_by_lock(circle) && !self.in_rigid_set(circle) {
                let Some(&top) = self.store_all_active_radii(circle).last() else {
                    continue;
                };
                let r = self.radius_bonds[top].r_node;
                if !(self.r_nodes[r].kind == ConstraintKind::RADIUS && self.r_nodes[r].rigid) {
                    continue;
                }
            }
            let mut stack = Vec::new();
            self.store_active_bonds_of_kind(offset, ConstraintKind::TANGENT, None, &mut stack);
            for &h in stack.iter().rev() {
                let other = self.other_node(h);
                if self.geometry(other).kind.0 != 2 || other != circle {
                    continue;
                }
                let d = self.bonds[h].d_node;
                if self.use_t_nodes(p) {
                    self.prune_with_t_nodes(d, NodeStatus::Pruned);
                } else {
                    let _ = self.prune_d_node(d, NodeStatus::Pruned);
                }
                result = true;
            }
        }
        result
    }

    /// The part of `DCM2_constraints_implied_by_offsets` (0xa1eb30) for one base curve `g` (the types 3 thru 6 with an
    /// offset): the imply form with the system dimension list `list`, or the prune form with `None`. The result is
    /// the new value of the flag `result` of the function. O(n·b²) in the nodes of the tree and the bonds of the
    /// walks.
    ///
    /// c1 is `imply_from_offsets_case_1` or `result`. The imply form: if `imply_from_offsets_case_2` or c1 holds, case
    /// 3 and case 4 run, and the result is `true`. Else the result is case 3, or case 4 if case 3 is `false` (case 4
    /// runs in both paths). The prune form runs case 3, case 4, `prune_offsets_case_1`, `prune_offsets_case_3`, and
    /// `prune_offsets_case_4` in this sequence: the first that is `true` (case 3 or c1 for the first) gives the result
    /// `true`, and all the steps after it still run. With no such step, the result is `prune_offsets_case_4`.
    pub(crate) fn constraints_implied_by_offsets_of_base(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        list: Option<Id<NodeList<DNode>>>,
        result: bool,
    ) -> bool {
        let c1 = self.imply_from_offsets_case_1(p, g, list) || result;
        if list.is_some() {
            if self.imply_from_offsets_case_2(p, g) || c1 {
                let _ = self.imply_prune_from_offsets_case_3(p, g, true);
                let _ = self.case4_process(g);
                return true;
            }
            let three = self.imply_prune_from_offsets_case_3(p, g, true);
            let four = self.case4_process(g);
            return three || four;
        }
        let steps: [fn(&mut Self, Id<GNode>) -> bool; 4] = [
            Self::case4_process,
            Self::prune_offsets_case_1,
            Self::prune_offsets_case_3_behind_stop,
            Self::prune_offsets_case_4_behind_stop,
        ];
        let mut acted = self.imply_prune_from_offsets_case_3(p, g, false) || c1;
        for (i, step) in steps.into_iter().enumerate() {
            let last = i == steps.len() - 1;
            let r = step(self, g);
            if acted {
                continue;
            }
            if last {
                return r;
            }
            acted = r;
        }
        true
    }
}
