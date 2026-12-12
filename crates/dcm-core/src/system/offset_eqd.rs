//! `DCM2_prune_offset_equal_distances(unknown_list, global_data, dlist)` (0x8e2110) and its search object
//! `DCM2_offset_eqd_occ_search` (constructor 0x8df1d0), with the edge connections `DCM2_ec_coi_pts` and
//! `DCM2_ec_tangent`.
//!
//! # Design
//!
//! The rule looks for diamonds of two curves A and B and their offset partners A′ and B′. A and B are joined by an
//! edge connection, and A′ and B′ by a second edge connection. If the two connections are equivalent, the equal
//! distance of A and A′ is the equal distance of B and B′:
//!
//! - The imply form (`dlist` is the system dimension list) adds the missing EQUAL_DISTANCE of the four nodes
//!   (`ensure_eqd`, 0x8e0000) or the missing TANGENT of each connection (`ensure_tangent`, 0x8e0450).
//! - The prune form (`dlist` is null, `prune_constraints`, 0x8e1fb0) marks the redundant constraint of the diamond for
//!   the prune (the internal equal distance, a TANGENT, or a COINCIDENT), and marks the other constraints of the two
//!   connections for keeping. At the end, each marked d node gets `prune(14)`.
//!
//! The search object of the original holds these stacks. The port holds them in [`OffsetEqdSearch`]:
//!
//! - The visited pairs (+1024 and +2080): each pair (A, A′) that `find_offset_eqd_diamonds` (0x8e0ce0) took.
//! - The pairs of one call (+3136 and +4192) and the pairs for the recursion (+4224 and +5280): the port holds them
//!   in the locals of [`System::find_offset_eqd_diamonds`].
//! - The d nodes for the prune (+6336, the push of `mark_for_pruning`, 0x8df550, also inline).
//! - The d nodes for keeping (+7392, `mark_for_keeping`, 0x8df640) with the flag of the object (+8448): a set.
//! - The d node list (+8480) and the result byte (+8488).
//!
//! An edge connection ([`EdgeConn`]) joins a curve (+8) to another curve (+16), with the p nodes of the two ends
//! (+24 and +32) and the d nodes of the connection (`stack_bonds`, slot 3):
//!
//! - `DCM2_ec_coi_pts` (the type 0): a point P COINCIDENT to the curve and to the other curve, through a path of
//!   identity bonds (`find_connections`, 0x8de560, and the constructor 0x8de130).
//! - `DCM2_ec_tangent` (the type 1): a TANGENT of the two curves (`find_direct_connections`, 0x8de9a0), or a TANGENT
//!   of the symmetric images of the two curves about one axis (`find_sym_connections`, 0x8debf0).
//!
//! The stacks of the original are read from the top: a port vector in push order is read with `.iter().rev()`.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::{Bond, DNode, FixedState, GNode};
use super::p_node::PNode;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::model::status::NodeStatus;

/// The bit 0 of d +296: an identity.
const D_IDENTITY: u32 = 1;

/// The type bits of a set (0x4000380): `process_list` (0x8df380) walks the members of a set.
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// The type of a DEPENDENCE d node (15), in `active_or_par_dep` (0x8dd900).
const DEPENDENCE: ConstraintKind = ConstraintKind(15);

/// The type of a symmetry star d node (40).
const SYMMETRY_STAR: ConstraintKind = ConstraintKind(40);

/// The class of an edge connection: slot 2 (`type`) gives 0 for `DCM2_ec_coi_pts` (0x8e24c0) and 1 for
/// `DCM2_ec_tangent` (0x8e24d0).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum EdgeKind {
    /// `DCM2_ec_coi_pts`: a point COINCIDENT to the two curves
    CoiPts,
    /// `DCM2_ec_tangent`: a TANGENT of the two curves
    Tangent,
}

/// One edge connection of the search (`DCM2_edge_conn`).
#[derive(Clone, Debug, PartialEq, Eq)]
struct EdgeConn {
    /// The class of the connection (slot 2)
    kind: EdgeKind,
    /// The curve (+8)
    curve: Id<GNode>,
    /// The other curve (+16)
    other: Id<GNode>,
    /// The p node of the end on `curve` (+24)
    p_curve: Option<Id<PNode>>,
    /// The p node of the end on `other` (+32)
    p_other: Option<Id<PNode>>,
    /// A COINCIDENT connection: the point P (+40). Null for a TANGENT
    point: Option<Id<GNode>>,
    /// A COINCIDENT connection: the identical of P with the bond to `other` (+48). Null for a TANGENT
    owner: Option<Id<GNode>>,
    /// The d nodes of the connection in push order: the stack +56 of a COINCIDENT connection, or the TANGENT d node
    /// (+40)
    bonds: Vec<Id<DNode>>,
}

impl EdgeConn {
    /// Slot 3 (`stack_bonds`) of the connection: `DCM2_ec_coi_pts::stack_bonds` (0x8ddd20) pushes the d nodes of its
    /// stack from the index 0 (the top), and `DCM2_ec_tangent::stack_bonds` (0x8dde70) pushes the TANGENT d node.
    /// O(n) in the d nodes.
    fn stack_bonds(&self, target: &mut Vec<Id<DNode>>) {
        target.extend(self.bonds.iter().rev());
    }
}

/// The state of one `DCM2_offset_eqd_occ_search` object.
#[derive(Debug, Default)]
pub(crate) struct OffsetEqdSearch {
    /// The visited pairs (+1024 and +2080), in push order
    visited: Vec<(Id<GNode>, Id<GNode>)>,
    /// The d nodes for the prune (+6336), in push order
    prune: Vec<Id<DNode>>,
    /// The d nodes with the flag of the object (`mark_for_keeping`)
    keep: HashSet<Id<DNode>>,
    /// The d node list of the imply form (+8480), or `None` for the prune form
    list: Option<Id<NodeList<DNode>>>,
    /// The result byte (+8488)
    result: bool,
}

impl OffsetEqdSearch {
    /// `true` if the pair (a, b) or (b, a) is in the visited pairs. O(n) in the pairs.
    fn visited(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        self.visited.iter().any(|&p| p == (a, b) || p == (b, a))
    }

    /// `DCM2_edge_conn::still_connected(prune_stack, global_data)` (0x8ddf60): `true` if no d node of the connection
    /// is in the prune stack. O(n·m) in the d nodes.
    fn still_connected(&self, ec: &EdgeConn) -> bool {
        !ec.bonds.iter().any(|d| self.prune.contains(d))
    }

    /// The inline `mark_for_pruning` (0x8df550) of the rules: a d node with no flag of keeping that is not in the
    /// prune stack goes onto it, and the result byte becomes 1. The result is `true` after the push. O(n).
    fn mark_for_pruning(&mut self, d: Id<DNode>) -> bool {
        if self.keep.contains(&d) || self.prune.contains(&d) {
            return false;
        }
        self.prune.push(d);
        self.result = true;
        true
    }
}

impl<F: Application> System<F> {
    /// `DCM2_prune_offset_equal_distances(unknown_list, global_data, dlist)` (0x8e2110): the imply form (decompiled line
    /// 1331, `imply` set, with the system dimension list) or the prune form (line 1691, with no d node list). The
    /// result is the result byte (+8488). O(n·c²) for n curves with c edge connections.
    ///
    /// - The imply form: `process_list` (0x8df380) and `process_stack` (0x8e1df0).
    /// - The prune form: `prune_constraints` (0x8e1fb0): the same walk, then each d node of the prune stack, from the
    ///   top, gets `prune(14)` (slot 58). The flags of keeping go away.
    ///
    /// # Panics
    ///
    /// As [`Self::find_offset_eqd_diamonds`] and [`Self::prune_d_node`].
    pub(crate) fn prune_offset_equal_distances(&mut self, p: Id<Partition>, imply: bool) -> bool {
        let mut search = OffsetEqdSearch {
            list: imply.then_some(self.partitions[p].system_dimensions),
            ..OffsetEqdSearch::default()
        };
        let mut stack = Vec::new();
        self.offset_eqd_process_list(self.partitions[p].unknown, &mut stack);
        self.offset_eqd_process_stack(&mut search, stack);
        if !imply {
            while let Some(d) = search.prune.pop() {
                let _ = self.prune_d_node(d, NodeStatus::Pruned);
            }
        }
        search.result
    }

    /// `DCM2_offset_eqd_occ_search::process_list(stack, list)` (0x8df380): each node of `list` from the head. A set
    /// (the type bits 0x4000380) gives the walk of its members (slot 26). Else a node with the alias 3
    /// (`an_alias_parametric`) goes onto `stack`. O(n) in the nodes.
    fn offset_eqd_process_list(&self, list: Id<NodeList<GNode>>, stack: &mut Vec<Id<GNode>>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if self.geometry(g).type_bit & SET_TYPE_BITS != 0 {
                self.offset_eqd_process_list(self.set_members_list(g), stack);
            } else if self.an_alias_parametric(g) {
                stack.push(g);
            }
        }
    }

    /// `DCM2_offset_eqd_occ_search::process_stack(stack)` (0x8e1df0): each node A popped from the top of `stack`. Each
    /// offset A′ of A (the list +192 from its head) that is not in a visited pair with A gets
    /// [`Self::find_offset_eqd_diamonds`]. O(n·o) in the nodes and their offsets.
    fn offset_eqd_process_stack(&mut self, search: &mut OffsetEqdSearch, mut stack: Vec<Id<GNode>>) {
        while let Some(a) = stack.pop() {
            for offset in self.g_nodes[a].offsets.clone().into_iter().rev() {
                if !search.visited(a, offset) {
                    self.find_offset_eqd_diamonds(search, a, offset);
                }
            }
        }
    }

    /// `is_base_offset_pair(a1, a2)` (0x8dda30, static). O(1).
    ///
    /// 1. Two circles (the types 2 and 12): `true` if they are concentric (the class +152).
    /// 2. Two lines (the type 1): `true` if they are parallel (the class +148).
    /// 3. `true` if `a1` has the alias 3 (`an_alias_parametric`), `a2` is an offset node (slot 12 of the node data),
    ///    and the root of the tree of `a2` (slot 13) has the identity class of `a1` (+144, more than 0).
    /// 4. The test of step 3 with `a1` and `a2` in the other roles.
    fn is_base_offset_pair(&self, a1: Id<GNode>, a2: Id<GNode>) -> bool {
        let (t1, t2) = (self.geometry(a1).kind.0, self.geometry(a2).kind.0);
        let circle = |t: i32| matches!(t, 2 | 12);
        if circle(t1) && circle(t2) && self.concentric(a1, a2) {
            return true;
        }
        if t1 == 1 && t2 == 1 && self.same_parallel_class(a1, a2) {
            return true;
        }
        let offset_of = |base: Id<GNode>, offset: Id<GNode>| {
            if !self.an_alias_parametric(base) || self.g_nodes[offset].offset_parent.is_none() {
                return false;
            }
            let class = self.g_nodes[self.offset_root(offset)].identity_class;
            class > 0 && class == self.g_nodes[base].identity_class
        };
        offset_of(a1, a2) || offset_of(a2, a1)
    }

    /// `true` if the identity classes (+144) of `a` and `b` are the same and more than 0. O(1).
    fn eqd_same_class(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let class = self.g_nodes[a].identity_class;
        class > 0 && class == self.g_nodes[b].identity_class
    }

    /// `active_or_par_dep(h)` (0x8dd900, static): `true` for an active bond (+52 is 0). Else `true` if an active
    /// DEPENDENCE (the type 15) of the node of `h` (`store_all_active(15)`, from the top) goes to a node of the
    /// identity class of the other node of `h` (more than 0). O(b) in the bonds of the identicals.
    fn active_or_par_dep(&self, h: Id<Bond>) -> bool {
        if !self.bonds[h].passive {
            return true;
        }
        let other = self.other_node(h);
        self.active_stack(self.bonds[h].g_node, DEPENDENCE)
            .into_iter()
            .any(|k| self.eqd_same_class(self.other_node(k), other))
    }

    /// `DCM2_g_node::store_path_to(target, 1, stack)` (0x5fc440, with `store_path_to_fl`, 0x5eb8e0) of `from`: the walk
    /// with the mask 1 follows the identity bonds (bit 0 of d +296) of the active bonds of each node (the first c
    /// bonds of the list, from the head), to a node with no flag, depth first. The walk ends at `target` itself. The
    /// result is the bonds of the path from `from` to `target`, in the read order of the stack (the bond of `from`
    /// first), or `None`. O(n + b) in the walk.
    fn identity_path_to(&self, from: Id<GNode>, target: Id<GNode>) -> Option<Vec<Id<Bond>>> {
        let mut flag = HashSet::new();
        let mut path = Vec::new();
        self.identity_path_walk(from, target, &mut flag, &mut path)
            .then(|| path.into_iter().rev().collect())
    }

    /// One step of [`Self::identity_path_to`]. `path` gets the bonds in the push order of the original: the bond at
    /// `target` first. O(n + b).
    fn identity_path_walk(
        &self,
        g: Id<GNode>,
        target: Id<GNode>,
        flag: &mut HashSet<Id<GNode>>,
        path: &mut Vec<Id<Bond>>,
    ) -> bool {
        flag.insert(g);
        for h in self.active_bonds(g) {
            let other = self.other_node(h);
            if flag.contains(&other) || self.d_nodes[self.bonds[h].d_node].flags & D_IDENTITY == 0 {
                continue;
            }
            if other == target || self.identity_path_walk(other, target, flag, path) {
                path.push(h);
                return true;
            }
        }
        false
    }

    /// `true` for a partner of an edge connection: a line or a circle (the types 1, 2, and 12), or a node with the
    /// alias 3 (`an_alias_parametric`). O(1).
    fn edge_partner(&self, g: Id<GNode>) -> bool {
        matches!(self.geometry(g).kind.0, 1 | 2 | 12) || self.an_alias_parametric(g)
    }

    /// The constructor of `DCM2_ec_coi_pts(curve, other, p1, p2, point, owner)` (0x8de130): the stack +56 gets the d
    /// node of `coincident_to(curve, point)` (0x5f2150), then the d nodes of the identity path from `point` to `owner`
    /// (`store_path_to(owner, 1)`, from the top), then the d node of `coincident_to(other, owner)`. O(n + b).
    fn coi_pts_conn(
        &self,
        curve: Id<GNode>,
        other: Id<GNode>,
        p: [Option<Id<PNode>>; 2],
        point: Id<GNode>,
        owner: Id<GNode>,
    ) -> EdgeConn {
        let mut bonds = Vec::new();
        bonds.extend(self.coincident_d_node(curve, point));
        if let Some(path) = self.identity_path_to(point, owner) {
            bonds.extend(path.into_iter().map(|h| self.bonds[h].d_node));
        }
        bonds.extend(self.coincident_d_node(other, owner));
        EdgeConn {
            kind: EdgeKind::CoiPts,
            curve,
            other,
            p_curve: p[0],
            p_other: p[1],
            point: Some(point),
            owner: Some(owner),
            bonds,
        }
    }

    /// A `DCM2_ec_tangent` (vptr 0xd990a8) of `curve` and `other` with the TANGENT d node `d`. O(1).
    fn tangent_conn(&self, curve: Id<GNode>, other: Id<GNode>, p: [Option<Id<PNode>>; 2], d: Id<DNode>) -> EdgeConn {
        EdgeConn {
            kind: EdgeKind::Tangent,
            curve,
            other,
            p_curve: p[0],
            p_other: p[1],
            point: None,
            owner: None,
            bonds: vec![d],
        }
    }

    /// `DCM2_ec_coi_pts::find_connections(a, stack)` (0x8de560), then `DCM2_ec_tangent::find_connections(a, stack)`
    /// (0x8defe0): the edge connections of `a` in push order. O(i·c²) for i identicals with c COINCIDENT bonds.
    ///
    /// The COINCIDENT connections: each identical X of `a` (`stack_all_identicals`, from the top), each bond h of
    /// `store_all_bonds(6)` of X (also the passive bonds, from the top) with `active_or_par_dep(h)` to a point P (the
    /// type 0), and each bond k of `store_all_bonds(6)` of P (from the top) whose pair k′ passes `active_or_par_dep`
    /// and goes to a node C that is not of the identity class of X and is an edge partner
    /// ([`Self::edge_partner`]). Each (X, C) gets a connection with the p nodes `parameter_node(h)` of X and
    /// `parameter_node(k′)` of C, the point P, and the node of k (P or an identical of P).
    ///
    /// The TANGENT connections: each identical T of `a`, from the top:
    ///
    /// - `find_direct_connections` (0x8de9a0): each bond h of `store_all_active(7)` of T, from the top, to a node C
    ///   that is not of the class of T and is an edge partner.
    /// - `find_sym_connections` (0x8debf0): each star bond s of `store_all_active(40)` of T, from the top, with the
    ///   partner S (`star_partner`) and the axis X (slot 287). Each bond t of `store_all_active(7)` of S, from the top,
    ///   to a node U, and each star bond s′ of `store_all_active(40)` of U, from the top, with the axis X: a connection
    ///   of T and the partner of s′, with the p nodes of t on S and of its pair on U, and the d node of t.
    fn find_edge_connections(&self, a: Id<GNode>) -> Vec<EdgeConn> {
        let mut out = Vec::new();
        let identicals = self.stack_all_identicals(a);
        for &x in identicals.iter().rev() {
            let mut bonds = Vec::new();
            self.store_all_bonds_of_kind(x, ConstraintKind::COINCIDENT, None, &mut bonds);
            for &h in bonds.iter().rev() {
                let point = self.other_node(h);
                if !self.active_or_par_dep(h) || self.geometry(point).kind != GeometryKind::POINT {
                    continue;
                }
                let mut second = Vec::new();
                self.store_all_bonds_of_kind(point, ConstraintKind::COINCIDENT, None, &mut second);
                for &k in second.iter().rev() {
                    let pair = self.bonds[k].pair.expect("a bond of a d node has a pair (+64)");
                    let c = self.bonds[pair].g_node;
                    if !self.active_or_par_dep(pair) || self.eqd_same_class(c, x) || !self.edge_partner(c) {
                        continue;
                    }
                    let p = [self.parameter_node_of_bond(x, h), self.parameter_node_of_bond(c, pair)];
                    out.push(self.coi_pts_conn(x, c, p, point, self.bonds[k].g_node));
                }
            }
        }
        for &t in identicals.iter().rev() {
            for h in self.active_stack(t, ConstraintKind::TANGENT) {
                let pair = self.bonds[h].pair.expect("a bond of a d node has a pair (+64)");
                let c = self.bonds[pair].g_node;
                if self.eqd_same_class(c, t) || !self.edge_partner(c) {
                    continue;
                }
                let p = [self.parameter_node_of_bond(t, h), self.parameter_node_of_bond(c, pair)];
                out.push(self.tangent_conn(t, c, p, self.bonds[h].d_node));
            }
            for s in self.active_stack(t, SYMMETRY_STAR) {
                let partner = self.star_partner(s);
                let axis = self.offset_eqd_star_axis(self.bonds[s].d_node);
                for k in self.active_stack(partner, ConstraintKind::TANGENT) {
                    let pair = self.bonds[k].pair.expect("a bond of a d node has a pair (+64)");
                    let u = self.bonds[pair].g_node;
                    let p = [
                        self.parameter_node_of_bond(partner, k),
                        self.parameter_node_of_bond(u, pair),
                    ];
                    for s2 in self.active_stack(u, SYMMETRY_STAR) {
                        let image = self.star_partner(s2);
                        if self.offset_eqd_star_axis(self.bonds[s2].d_node) == axis {
                            out.push(self.tangent_conn(t, image, p, self.bonds[k].d_node));
                        }
                    }
                }
            }
        }
        out
    }

    /// Slot 287 (`symmetry_axis`) of the symmetry star d node `d`: the third node of its star. O(log n).
    ///
    /// # Panics
    ///
    /// For a d node that is not a star d node of a symmetry star.
    fn offset_eqd_star_axis(&self, d: Id<DNode>) -> Id<GNode> {
        let star = self
            .symmetry_star_of_d(d)
            .expect("a d node of the type 40 is a star d node of a symmetry star");
        self.star_third_node(star)
    }

    /// `DCM2_offset_eqd_occ_search::find_offset_eqd_diamonds(A, A′)` (0x8e0ce0). O(c²·o) for c edge connections and o
    /// offset partners, plus the recursion.
    ///
    /// 1. A and A′ of one identity class, or not a base and offset pair ([`Self::is_base_offset_pair`]), or a visited
    ///    pair: nothing. Else (A, A′) becomes a visited pair.
    /// 2. Each edge connection e of A ([`Self::find_edge_connections`], from the top) to a curve B. The stack S gets
    ///    each other node X of the bond list of B (from the head, also the passive bonds) for which (B, X) is a base
    ///    and offset pair, then for a spline B (the type 5) each offset of B (the list +192 from its head). A node
    ///    goes onto S only once.
    /// 3. Each node B′ popped from S. A B′ of the identity class of B ends the function at once: the pairs of step 4
    ///    of this call go away with no recursion. Else each edge connection e′ of B′, from the top, whose other curve
    ///    has the identity class of A′ (more than 0), where (B′, B) is not a visited pair: `check_occ_cases(e, e′)`
    ///    (0x8e0c60, inline). Then the pair (B, B′), if it is not a pair of this call yet, becomes a pair of this call
    ///    and a pair for the recursion.
    /// 4. Each pair (B, B′) for the recursion, from the last one: `find_offset_eqd_diamonds(B, B′)`.
    ///
    /// # Panics
    ///
    /// As [`Self::offset_eqd_check_occ_cases`].
    fn find_offset_eqd_diamonds(&mut self, search: &mut OffsetEqdSearch, a: Id<GNode>, a2: Id<GNode>) {
        if self.eqd_same_class(a, a2) || !self.is_base_offset_pair(a, a2) || search.visited(a, a2) {
            return;
        }
        search.visited.push((a, a2));
        let mut pairs: Vec<(Id<GNode>, Id<GNode>)> = Vec::new();
        for e in self.find_edge_connections(a).iter().rev() {
            let b = e.other;
            let mut partners: Vec<Id<GNode>> = Vec::new();
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[b].bonds) {
                let x = self.other_node(h);
                if self.is_base_offset_pair(b, x) && !partners.contains(&x) {
                    partners.push(x);
                }
            }
            if self.geometry(b).kind == GeometryKind::SPLINE {
                for &o in self.g_nodes[b].offsets.iter().rev() {
                    if !partners.contains(&o) {
                        partners.push(o);
                    }
                }
            }
            while let Some(b2) = partners.pop() {
                if self.eqd_same_class(b, b2) {
                    return;
                }
                for e2 in self.find_edge_connections(b2).iter().rev() {
                    if !self.eqd_same_class(e2.other, a2) || search.visited(b2, b) {
                        continue;
                    }
                    self.offset_eqd_check_occ_cases(search, e, e2);
                    if !pairs.iter().any(|&q| q == (b, b2) || q == (b2, b)) {
                        pairs.push((b, b2));
                    }
                }
            }
        }
        for &(b, b2) in pairs.iter().rev() {
            self.find_offset_eqd_diamonds(search, b, b2);
        }
    }

    /// `DCM2_offset_eqd_occ_search::check_occ_cases(e1, e2, global_data)` (0x8e0c60, inline in
    /// `find_offset_eqd_diamonds`): the imply form runs `process_eqds` and `process_tans`, the prune form
    /// `process_tans`, `process_cois`, and `process_eqds`. O(n) in the d nodes of the stacks.
    ///
    /// # Panics
    ///
    /// As [`Self::offset_eqd_process_eqds`] and [`Self::offset_eqd_process_tans`].
    fn offset_eqd_check_occ_cases(&mut self, search: &mut OffsetEqdSearch, e1: &EdgeConn, e2: &EdgeConn) {
        if search.list.is_some() {
            self.offset_eqd_process_eqds(search, e1, e2);
            self.offset_eqd_process_tans(search, e1, e2);
        } else {
            self.offset_eqd_process_tans(search, e1, e2);
            self.offset_eqd_process_cois(search, e1, e2);
            self.offset_eqd_process_eqds(search, e1, e2);
        }
    }

    /// `parameters_equivalent(p1, p2)` (0x8ddc70, static): `false` if a p node is null. Else `true` with one equal
    /// parameter class (`DCM2_p_node_util::equal_parameter(p1, p2, true)`). Else, for two fixed p nodes (+248 is 0),
    /// `a > |v1 − v2|` (`comisd` with `setnbe`) with a the parametric accuracy (slot 187) of the curve of p1 and the
    /// parameter values v1 and v2. O(b) in the bonds of the equal parameter walks.
    fn parameters_equivalent(&self, p1: Option<Id<PNode>>, p2: Option<Id<PNode>>) -> bool {
        let (Some(p1), Some(p2)) = (p1, p2) else {
            return false;
        };
        if self.equal_parameter(p1, p2) {
            return true;
        }
        let fixed = |p: Id<PNode>| self.p_nodes.nodes[p].fixed == FixedState::FIXED;
        if !fixed(p1) || !fixed(p2) {
            return false;
        }
        let accuracy = self.parametric_accuracy(self.parametric(p1));
        let difference = (self.p_node_parameter_value(p1) - self.p_node_parameter_value(p2)).abs();
        accuracy > difference
    }

    /// `DCM2_offset_eqd_occ_search::find_remaining_eqds(a1, a2, a3, a4, &e1, &e2)` (0x8df930): e1 is
    /// `any_equal_distances(a1, a2)` and e2 is `any_equal_distances(a3, a4)` (0x4649b0). The result is `true` if both
    /// exist, have one class number (`DCM2_d_node::class_number`), and are not in the prune stack. O(b + n).
    fn find_remaining_eqds(
        &self,
        search: &OffsetEqdSearch,
        a: [Id<GNode>; 4],
    ) -> (bool, Option<Id<DNode>>, Option<Id<DNode>>) {
        let e1 = self.equal_distance_to(a[0], a[1]);
        let e2 = self.equal_distance_to(a[2], a[3]);
        let found = match (e1, e2) {
            (Some(x), Some(y)) => {
                self.class_number(x) == self.class_number(y) && !search.prune.contains(&x) && !search.prune.contains(&y)
            }
            _ => false,
        };
        (found, e1, e2)
    }

    /// `DCM2_offset_eqd_occ_search::process_eqds(e1, e2, global_data)` (0x8e00b0). O(n) in the d nodes of the stacks.
    ///
    /// 1. Both connections must be still connected ([`OffsetEqdSearch::still_connected`]).
    /// 2. q12 = `parameters_equivalent(p1 of e1, p2 of e2)`, q21 = `parameters_equivalent(p2 of e1, p1 of e2)`. Two
    ///    COINCIDENT connections need q12 and q21. A COINCIDENT and a TANGENT connection need q12 or q21. Two TANGENT
    ///    connections give nothing.
    /// 3. `find_remaining_eqds(curve of e1, other of e2, other of e1, curve of e2)` gives r, E1, and E2.
    /// 4. The imply form: with no r, `ensure_eqd(curve of e1, other of e2, other of e1, curve of e2)` (0x8e0000) and
    ///    the result byte 1. The prune form: with r, E1 goes onto the prune stack (if it has no flag of keeping and is
    ///    not on it). After the push, the d nodes of the two connections (`stack_bonds`) get the flag of keeping.
    ///
    /// # Panics
    ///
    /// For the imply form with no r: `ensure_eqd` has no port (task C.1ew).
    fn offset_eqd_process_eqds(&mut self, search: &mut OffsetEqdSearch, e1: &EdgeConn, e2: &EdgeConn) {
        if !search.still_connected(e1) || !search.still_connected(e2) {
            return;
        }
        let (t1, t2) = (e1.kind == EdgeKind::Tangent, e2.kind == EdgeKind::Tangent);
        let q12 = self.parameters_equivalent(e1.p_curve, e2.p_other);
        let q21 = self.parameters_equivalent(e1.p_other, e2.p_curve);
        let go = match (t1, t2) {
            (false, false) => q12 && q21,
            (true, true) => false,
            _ => q12 || q21,
        };
        if !go {
            return;
        }
        let (found, d1, _) = self.find_remaining_eqds(search, [e1.curve, e2.other, e1.other, e2.curve]);
        if search.list.is_some() {
            assert!(
                found,
                "DCM2_offset_eqd_occ_search::ensure_eqd (0x8e0000) of an offset diamond with no equal distance has \
                 no port (task C.1ew)"
            );
            return;
        }
        if found
            && let Some(d1) = d1
            && search.mark_for_pruning(d1)
        {
            let mut stack = Vec::new();
            e1.stack_bonds(&mut stack);
            e2.stack_bonds(&mut stack);
            search.keep.extend(stack);
        }
    }

    /// `DCM2_offset_eqd_occ_search::process_tans(e1, e2, global_data)` (0x8e0650). O(n) in the d nodes of the stacks.
    ///
    /// 1. Both connections must be still connected. t1 and t2 are the types of the connections. q12 and q21 are the
    ///    tests of [`Self::offset_eqd_process_eqds`]. r, E1, and E2 come from `find_remaining_eqds(curve of e1, other
    ///    of e2, other of e1, curve of e2)`. c is `true` if e2 has p1 and q21 holds, or if e2 has no p1.
    /// 2. With two COINCIDENT connections (t1 and t2 are 0): with p1 of e2 and q21, the step 3 needs r. Else it needs
    ///    q12, r, and no p1 of e2. Both paths need q12 or no p1 of e1.
    /// 3. The imply form: `ensure_tangent(curve of e1, other of e1, p1, p2)` and `ensure_tangent(other of e2, curve
    ///    of e2, p2, p1)` (0x8e0450). The prune form: S is the d nodes of the two connections, then E1 and E2. For a
    ///    spline (the type 5) at the other or at the curve of e2, `try_prune_tangent(curve of e1, other of e1, S)` and
    ///    then `try_prune_tangent(other of e2, curve of e2, S)`, else in the other sequence.
    /// 4. Else, in the prune form, with two TANGENT connections, q12, q21, a p1 of e2, and r: S′ is E1, E2, then the
    ///    TANGENT d node of e2 for a spline at e2, else of e1. For a spline at e2, `try_prune_tangent(curve of e1,
    ///    other of e1, S′)`, else `try_prune_tangent(other of e2, curve of e2, S′)`.
    ///
    /// # Panics
    ///
    /// For the imply form at step 3: `ensure_tangent` has no port (task C.1ew).
    fn offset_eqd_process_tans(&mut self, search: &mut OffsetEqdSearch, e1: &EdgeConn, e2: &EdgeConn) {
        if !search.still_connected(e1) || !search.still_connected(e2) {
            return;
        }
        let (t1, t2) = (e1.kind == EdgeKind::Tangent, e2.kind == EdgeKind::Tangent);
        let q12 = self.parameters_equivalent(e1.p_curve, e2.p_other);
        let q21 = self.parameters_equivalent(e1.p_other, e2.p_curve);
        let path_a = e2.p_curve.is_some() && q21;
        let c = path_a || e2.p_curve.is_none();
        let (found, d1, d2) = self.find_remaining_eqds(search, [e1.curve, e2.other, e1.other, e2.curve]);
        let spline = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::SPLINE;
        let spline_at_e2 = spline(e2.other) || spline(e2.curve);
        if !t1 && !t2 {
            if !path_a && !q12 && !q21 {
                return;
            }
            let ready = if path_a { found } else { found && c };
            if (q12 || e1.p_curve.is_none()) && ready {
                assert!(
                    search.list.is_none(),
                    "DCM2_offset_eqd_occ_search::ensure_tangent (0x8e0450) of an offset diamond has no port (task \
                     C.1ew)"
                );
                let mut stack = Vec::new();
                e1.stack_bonds(&mut stack);
                e2.stack_bonds(&mut stack);
                stack.extend(d1);
                stack.extend(d2);
                let first = (e1.curve, e1.other);
                let second = (e2.other, e2.curve);
                let order = if spline_at_e2 { [first, second] } else { [second, first] };
                for (x, y) in order {
                    self.offset_eqd_try_prune_tangent(search, x, y, &stack);
                }
                return;
            }
        }
        if t1 && t2 && q12 && q21 && found && c && search.list.is_none() {
            let (Some(d1), Some(d2)) = (d1, d2) else {
                return;
            };
            if spline_at_e2 {
                let stack = [d1, d2, e2.bonds[0]];
                self.offset_eqd_try_prune_tangent(search, e1.curve, e1.other, &stack);
            } else {
                let stack = [d1, d2, e1.bonds[0]];
                self.offset_eqd_try_prune_tangent(search, e2.other, e2.curve, &stack);
            }
        }
    }

    /// `DCM2_offset_eqd_occ_search::try_prune_tangent(a1, a2, stack)` (0x8df770): the TANGENT bond h of `a2` to the
    /// class of `a1` (`tangent_to(a1, &h)`, 0x5f2d20). Its d node D goes onto the prune stack if it has no flag of
    /// keeping and is not on it. After the push, each d node of `stack` that is not D gets the flag of keeping. O(n)
    /// in the d nodes.
    fn offset_eqd_try_prune_tangent(
        &self,
        search: &mut OffsetEqdSearch,
        a1: Id<GNode>,
        a2: Id<GNode>,
        stack: &[Id<DNode>],
    ) {
        let Some(h) = self.offset_eqd_tangent_bond(a2, a1) else {
            return;
        };
        let d = self.bonds[h].d_node;
        if search.mark_for_pruning(d) {
            search.keep.extend(stack.iter().copied().filter(|&x| x != d));
        }
    }

    /// `DCM2_g_node::tangent_to(g, &h, null)` (0x5f2d20) of `a`: the active TANGENT bond of `a` (`store_all_active(7)`,
    /// from the top of the stack) to a node with the identity class (+144, more than 0) of `g`. O(b) in the bonds of
    /// `a` and its identicals.
    pub(super) fn offset_eqd_tangent_bond(&self, a: Id<GNode>, g: Id<GNode>) -> Option<Id<Bond>> {
        self.active_stack(a, ConstraintKind::TANGENT)
            .into_iter()
            .find(|&h| self.eqd_same_class(self.other_node(h), g))
    }

    /// `DCM2_offset_eqd_occ_search::process_cois(e1, e2, global_data)` (0x8df9f0). O(n) in the d nodes of the stacks.
    ///
    /// 1. Both connections must be still connected. A COINCIDENT e1 with a TANGENT e2 swap, and the tests start again.
    /// 2. q12, q21, r, E1, and E2 as in [`Self::offset_eqd_process_tans`]. The rule needs a TANGENT e1, a COINCIDENT
    ///    e2, r, q21, q12, and the prune form.
    /// 3. D1 is the d node of `coincident_to(other of e2, owner of e2)`, D2 the d node of `coincident_to(curve of e2,
    ///    point of e2)`. D1 goes onto the prune stack if it exists, has no flag of keeping, and is not on it. Else D2,
    ///    with the same tests. With no push, the rule ends.
    /// 4. The stack S gets the d nodes of e1 and of e2 (`stack_bonds`), then E1 and E2. Each d node of S that is not
    ///    the pushed d node gets the flag of keeping.
    fn offset_eqd_process_cois(&mut self, search: &mut OffsetEqdSearch, e1: &EdgeConn, e2: &EdgeConn) {
        let (mut e1, mut e2) = (e1, e2);
        loop {
            if !search.still_connected(e1) || !search.still_connected(e2) {
                return;
            }
            if e2.kind == EdgeKind::Tangent && e1.kind == EdgeKind::CoiPts {
                std::mem::swap(&mut e1, &mut e2);
                continue;
            }
            break;
        }
        let q12 = self.parameters_equivalent(e1.p_curve, e2.p_other);
        let q21 = self.parameters_equivalent(e1.p_other, e2.p_curve);
        let (found, d1, d2) = self.find_remaining_eqds(search, [e1.curve, e2.other, e1.other, e2.curve]);
        if e2.kind != EdgeKind::CoiPts || e1.kind != EdgeKind::Tangent {
            return;
        }
        if !(found && q21 && q12) || search.list.is_some() {
            return;
        }
        let (Some(point), Some(owner)) = (e2.point, e2.owner) else {
            return;
        };
        let first = self.coincident_d_node(e2.other, owner);
        let second = self.coincident_d_node(e2.curve, point);
        let Some(pushed) = [first, second]
            .into_iter()
            .flatten()
            .find(|&d| search.mark_for_pruning(d))
        else {
            return;
        };
        let mut stack = Vec::new();
        e1.stack_bonds(&mut stack);
        e2.stack_bonds(&mut stack);
        stack.extend(d1);
        stack.extend(d2);
        search.keep.extend(stack.into_iter().filter(|&x| x != pushed));
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::{EdgeKind, OffsetEqdSearch};
    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the shapes 1, 2, ... in this sequence. Each g node gets its own identity class, from 1.
    fn system(shapes: &[Shape]) -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (a, &shape) in (1..).zip(shapes) {
            s.app.shapes.insert(a, shape);
        }
        let g: Vec<_> = (1..=shapes.len())
            .map(|a| s.add_g(AppPtr::from_addr(a)).unwrap())
            .collect();
        for (class, &x) in (1..).zip(&g) {
            s.g_nodes[x].identity_class = class;
        }
        (s, g)
    }

    /// The active d node `a` of the type `kind` between `x` and `y`.
    fn constraint(s: &mut System<TestApp>, a: usize, kind: DType, x: Id<GNode>, y: Id<GNode>) -> Id<DNode> {
        s.app.dimensions.insert(a, (kind, 0.0));
        let d = s.add_d(AppPtr::from_addr(a), x, y).expect("a d node");
        s.activate(d);
        d
    }

    /// Two circles of one concentric class (+152) and two lines of one parallel class (+148) are base and offset
    /// pairs (`is_base_offset_pair`, 0x8dda30). A circle and a line are not.
    #[test]
    fn concentric_circles_and_parallel_lines_are_base_and_offset_pairs() {
        let (mut s, g) = system(&[
            Shape::Circle([0.0, 0.0], 1.0),
            Shape::Circle([0.0, 0.0], 2.0),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Line([0.0, 1.0], [1.0, 0.0]),
        ]);
        assert!(!s.is_base_offset_pair(g[0], g[1]));
        s.g_nodes[g[0]].classes[1] = 5;
        s.g_nodes[g[1]].classes[1] = 5;
        s.g_nodes[g[2]].classes[0] = 3;
        s.g_nodes[g[3]].classes[0] = 3;
        assert!(s.is_base_offset_pair(g[0], g[1]));
        assert!(s.is_base_offset_pair(g[2], g[3]));
        assert!(!s.is_base_offset_pair(g[0], g[2]));
    }

    /// The line 1 is TANGENT to the circle 2, and the point 3 is COINCIDENT to the line and to the circle 4. The
    /// edge connections of the line (`find_connections`, 0x8de560 and 0x8defe0) are the COINCIDENT connection to the
    /// circle 4 through the point, then the TANGENT connection to the circle 2. A prune of the TANGENT ends the second
    /// connection (`still_connected`, 0x8ddf60).
    #[test]
    fn a_line_has_a_coincident_and_a_tangent_connection() {
        let (mut s, g) = system(&[
            Shape::Line([0.0, 1.0], [1.0, 0.0]),
            Shape::Circle([0.0, 0.0], 1.0),
            Shape::Point([2.0, 1.0]),
            Shape::Circle([2.0, 2.0], 1.0),
        ]);
        let t = constraint(&mut s, 11, DType::Tangent, g[0], g[1]);
        let c1 = constraint(&mut s, 12, DType::Coincident, g[2], g[0]);
        let c2 = constraint(&mut s, 13, DType::Coincident, g[2], g[3]);
        let found = s.find_edge_connections(g[0]);
        assert_eq!(found.len(), 2);
        let (coi, tangent) = (&found[0], &found[1]);
        assert_eq!((coi.kind, coi.curve, coi.other), (EdgeKind::CoiPts, g[0], g[3]));
        assert_eq!((coi.point, coi.owner), (Some(g[2]), Some(g[2])));
        assert_eq!(coi.bonds, vec![c1, c2]);
        assert_eq!(
            (tangent.kind, tangent.curve, tangent.other),
            (EdgeKind::Tangent, g[0], g[1])
        );
        assert_eq!(tangent.bonds, vec![t]);

        let mut search = OffsetEqdSearch::default();
        assert!(search.still_connected(tangent));
        assert!(search.mark_for_pruning(t));
        assert!(
            !search.mark_for_pruning(t),
            "a d node goes onto the prune stack one time"
        );
        assert!(!search.still_connected(tangent));
        assert!(search.still_connected(coi));
        assert!(search.result);
    }
}
