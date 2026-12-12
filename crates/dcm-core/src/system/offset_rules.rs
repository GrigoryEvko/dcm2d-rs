//! The rules of `prune_overconstrained` (0x644410) for the offset curves. Each rule acts only if the global data
//! counts an offset geometry (+36). The port has the walks of each rule and the tests that decide if the rule acts. A
//! rule that can act on a model of the port stops by name, with its address and the task C.1ew, where the action has
//! no port.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::{Bond, DNode, FixedState, GNode};
use super::offset_implied::is_circle;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::status::NodeStatus;

/// The ends of a TANGENT in `prune_offset_bonds_case_3` (0xa00980) and `prune_offset_bonds_case_5` (0xa112f0).
#[derive(Clone, Copy, Debug)]
struct OffsetCircleEnds {
    /// The end in the offset tree (case 3) or the end with offsets (case 5)
    curve: Id<GNode>,
    /// The other end, a circle of the type 2 or 12
    circle: Id<GNode>,
    /// The root of the offset tree of `curve` (case 3), or `curve` (case 5)
    root: Id<GNode>,
    /// The concentric point of `circle`
    centre: Id<GNode>,
    /// The first bond of the TANGENT (case 3), or the bond of the TANGENT on `curve` (case 5)
    bond: Id<Bond>,
}

impl<F: Application> System<F> {
    /// `DCM2_process_offset_angle_constraints(unknown_list, global_data)` (0xa36b40, decompiled line 660 of
    /// `prune_overconstrained`). The result is `true` if the rule changed the graph. O(n·b) for n nodes and b bonds.
    ///
    /// With an offset count (+36) that is not 0, each offset node (slot 12 of the node data) of the unknown list with
    /// an internal status other than 2 gets the walk of `store_all_active(4, 5)` (0x5eaf30) and `store_all_active(1)`
    /// (0x5ea880): its active PARALLEL, PERPENDICULAR, and ANGLE bonds, on one stack. The loop reads the stack from the
    /// top (the ANGLE bonds first). For each bond whose d node D has the bit 1 of +296 clear, the roots of the two
    /// offset trees (slot 13 of the node data) give the identity classes (+144). The flag `result` holds over the
    /// whole rule:
    ///
    /// - The same class (more than 0): a PARALLEL D gets `prune(14)` (slot 58), whose result becomes `result`, only
    ///   while `result` is `false`. An ANGLE or a PERPENDICULAR D gives the internal status 2 to the partner (slot 29).
    /// - Different classes: a D that is not an ANGLE gets `prune(14)`. If the prune succeeds, `make_constraint(type of
    ///   D, root of the partner, null, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0) on the root of the node
    ///   joins the two roots with a d node of the system dimension list (+144), `copy_pp_alignment_from` (0x384c30)
    ///   gives it the pp alignment of D, and `result` becomes `true`.
    ///
    /// # Panics
    ///
    /// As [`Self::prune_d_node`] and [`Self::make_parallel_class_constraint`].
    pub(crate) fn process_offset_angle_constraints(&mut self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.offsets == 0 {
            return false;
        }
        let mut result = false;
        let unknown = self.partitions[p].unknown;
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if self.s_status(g) == 2 || self.g_nodes[g].offset_parent.is_none() {
                continue;
            }
            let mut stack = Vec::new();
            let kinds = (ConstraintKind::PARALLEL, ConstraintKind::PERPENDICULAR);
            self.store_active_bonds_of_kinds(g, kinds, None, &mut stack);
            self.store_active_bonds_of_kind(g, ConstraintKind::ANGLE, None, &mut stack);
            for &h in stack.iter().rev() {
                let d = self.bonds[h].d_node;
                if self.d_nodes[d].flags & 2 != 0 {
                    continue;
                }
                let partner = self.other_node(h);
                let (root, partner_root) = (self.offset_root(g), self.offset_root(partner));
                let class = self.g_nodes[root].identity_class;
                let kind = self.d_nodes[d].kind;
                if class > 0 && class == self.g_nodes[partner_root].identity_class {
                    if kind == ConstraintKind::PARALLEL {
                        if !result {
                            result = self.prune_d_node(d, NodeStatus::Pruned);
                        }
                    } else {
                        self.set_g_status(partner, 2);
                    }
                } else if kind != ConstraintKind::ANGLE && self.prune_d_node(d, NodeStatus::Pruned) {
                    let list = self.partitions[p].system_dimensions;
                    let new = self.make_parallel_class_constraint(p, root, partner_root, kind, list);
                    self.copy_pp_alignment_from(new, d);
                    result = true;
                }
            }
        }
        result
    }

    /// `DCM2_prune_bonds_between_offsets(unknown_list, dimension_list, system_dimension_list, global_data)` (0xa11af0,
    /// decompiled line 1648). The caller does not read a result. O(n·b) for n nodes and b bonds.
    ///
    /// With an offset count (+36) that is not 0, the cases of the function act only on these shapes (the bonds count
    /// with no test of the status or of the passive flag, as `store_all_active` 0x5ea880 does):
    ///
    /// - `prune_offset_bonds_case_1` (0x9fdd70): a base curve (the types 3 thru 6 with offsets) with a COINCIDENT and a
    ///   TANGENT.
    /// - `prune_offset_bonds_case_6` (0xa040b0): more than one offset geometry (+36), more than one circle (+12), and
    ///   more than two nodes in the tree of a base without its RESOLVED offsets.
    /// - `prune_offset_bonds_case_7` (0x9fd2c0): a fixed base curve with a COINCIDENT.
    /// - `prune_offset_bonds_case_4` (0x9ff160): a base curve with more than one offset and an internal equal distance.
    /// - `prune_offset_bonds_case_2` (0xa00dc0): an internal equal distance of the system dimension list, active at its
    ///   first bond, between two nodes of one offset tree.
    /// - `prune_offset_bonds_case_3` and `_5` (0xa00980, 0xa112f0): a TANGENT, active at its first bond, with an end in
    ///   an offset tree whose root has offsets.
    ///
    /// The original runs the cases in this sequence: for each base curve of the unknown list, case 1 (not for a node
    /// in a set), case 6, and case 7. Then cases 2 and 3 for the system dimension list, cases 3 and 5 for the
    /// dimension list, and case 4 for each base curve with more than one offset.
    ///
    /// The cases 1, 6, and 7 have a port ([`Self::prune_offset_bonds_case_1`], [`Self::prune_offset_bonds_case_6`],
    /// [`Self::prune_offset_bonds_case_7`]). The
    /// cases 3 and 5 have a port ([`Self::prune_offset_bonds_case_3`], [`Self::prune_offset_bonds_case_5`]) that stays
    /// behind its stop. The other cases stop by name at the shapes above: their prunes and status changes have no
    /// port.
    ///
    /// # Panics
    ///
    /// For a shape where a case can act (task C.1ew).
    pub(crate) fn prune_bonds_between_offsets(&mut self, p: Id<Partition>) {
        if self.partitions[p].global_data.offsets == 0 {
            return;
        }
        let stop = |case: &str| -> ! {
            panic!("{case} of DCM2_prune_bonds_between_offsets (0xa11af0) can act: it has no port (task C.1ew)")
        };
        let unknown = self.partitions[p].unknown;
        for b in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if !(3..=6).contains(&self.geometry(b).kind.0) || self.g_nodes[b].offsets.is_empty() {
                continue;
            }
            if self.my_set(b).is_none() {
                self.prune_offset_bonds_case_1(p, b);
            }
            self.prune_offset_bonds_case_6(p, b);
            self.prune_offset_bonds_case_7(b);
        }
        let lists = [self.partitions[p].system_dimensions, self.partitions[p].dimensions];
        for (i, list) in lists.into_iter().enumerate() {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                let [h1, h2] = self.d_nodes[d].bonds;
                if self.bonds[h1].passive {
                    continue;
                }
                let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
                let (r1, r2) = (self.offset_root(g1), self.offset_root(g2));
                if i == 0 && self.an_internal_equal_distance(d) && r1 == r2 {
                    stop("prune_offset_bonds_case_2 (0xa00dc0)");
                }
                if self.d_nodes[d].kind != ConstraintKind::TANGENT {
                    continue;
                }
                // The stop of the two cases (refer to `prune_offset_bonds_case_3`): the matrix model of the seed 2397
                // passes the cases with no prune and then differs in the resolve (task C.1ow).
                let in_tree = |r: Id<GNode>| !self.g_nodes[r].offsets.is_empty();
                if in_tree(r1) || in_tree(r2) {
                    stop("prune_offset_bonds_case_3 or _5 (0xa00980, 0xa112f0)");
                }
                self.prune_offset_bonds_case_3(p, d);
                if i == 1 {
                    self.prune_offset_bonds_case_5(p, d);
                }
            }
        }
        for b in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if !(3..=6).contains(&self.geometry(b).kind.0) || self.g_nodes[b].offsets.len() <= 1 {
                continue;
            }
            let equal = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[b].bonds)
                .into_iter()
                .any(|h| self.an_internal_equal_distance(self.bonds[h].d_node));
            if equal {
                stop("prune_offset_bonds_case_4 (0x9ff160)");
            }
        }
    }

    /// `DCM2_g_node::gather_offset_tree(stack, false, false)` (0x76aa90) of `g`: the trees of the offsets of the list
    /// +192 from its head (the newest offset first), then the node, unless it is an offset node (slot 12 of the node
    /// data) with the internal status 11. The result holds the pushes in their sequence: the top of the stack is the
    /// last item. O(n) in the tree.
    fn gather_offset_tree_unresolved(&self, g: Id<GNode>, tree: &mut Vec<Id<GNode>>) {
        for &o in self.g_nodes[g].offsets.iter().rev() {
            self.gather_offset_tree_unresolved(o, tree);
        }
        if self.g_nodes[g].offset_parent.is_none() || self.s_status(g) != 11 {
            tree.push(g);
        }
    }

    /// `prune_offset_bonds_case_1(g)` (0x9fdd70, static) of the base curve `g` (the types 3 thru 6 with offsets, not in
    /// a set). O(t·c⁴) in the TANGENT and COINCIDENT bonds of the walks.
    ///
    /// 1. With t nodes (`use_t_nodes`), or with no active COINCIDENT of `g` (`store_all_active(6)`), nothing.
    /// 2. The nodes of the offset tree of `g` (`gather_offset_tree(true, false)`, with `g`) get a flag F.
    /// 3. Each active TANGENT h of `g` (`store_all_active(7)`, from the top) to a line L, and each active COINCIDENT
    ///    c of `g` (from the top) to a point P: the p node of `g` for h (`parameter_node(h)`) if the d node of h has
    ///    the bit 0x20 of +296, else for c if the d node of c has the bit. A null or not fixed (+248 is not 0) p node
    ///    gives the next c. t1 is its parameter value.
    /// 4. P must be `implied_coincident_to` L (0x5f4910). Each active COINCIDENT of P (from the top) to a line M that
    ///    is `perpendicular` to L, each active COINCIDENT k of M (from the top) to a point Q that is not of the identity
    ///    class of P, and each active COINCIDENT n of Q (from the top) whose other node C is not of the class of `g`,
    ///    has F, and whose d node has the bit 0x20: the p node of C for the pair of n must be fixed, with the value t2.
    /// 5. If slot 85 of the geometry of `g` (`parameter_values_equal(t1, t2)`) holds, the d node of k gets `prune(14)`
    ///    (slot 58), and the walk goes to the next k. Else Q and M get the internal status 2 (`set_status(2, false)`,
    ///    slot 29), and the walk goes to the next n.
    ///
    /// # Panics
    ///
    /// As [`Self::implied_coincident_to`], [`Self::parameter_values_equal`], and [`Self::prune_d_node`].
    fn prune_offset_bonds_case_1(&mut self, p: Id<Partition>, g: Id<GNode>) {
        if self.use_t_nodes(p) {
            return;
        }
        let coincidents = self.active_stack(g, ConstraintKind::COINCIDENT);
        if coincidents.is_empty() {
            return;
        }
        let mut tree = Vec::new();
        self.gather_offset_tree_with_root(g, &mut tree);
        let flag: HashSet<Id<GNode>> = tree.into_iter().collect();
        let class_of = |s: &Self, x: Id<GNode>| s.g_nodes[x].identity_class;
        let bit = |s: &Self, h: Id<Bond>| s.d_nodes[s.bonds[h].d_node].flags & 0x20 != 0;
        let fixed = |s: &Self, x: Id<super::p_node::PNode>| s.p_nodes.nodes[x].fixed == FixedState::FIXED;
        for h in self.active_stack(g, ConstraintKind::TANGENT) {
            let line = self.other_node(h);
            if self.geometry(line).kind != GeometryKind::LINE {
                continue;
            }
            for &c in &coincidents {
                let point = self.other_node(c);
                if self.geometry(point).kind != GeometryKind::POINT {
                    continue;
                }
                let own = if bit(self, h) {
                    self.parameter_node_of_bond(g, h)
                } else if bit(self, c) {
                    self.parameter_node_of_bond(g, c)
                } else {
                    continue;
                };
                let Some(own) = own.filter(|&x| fixed(self, x)) else {
                    continue;
                };
                let t1 = self.p_node_parameter_value(own);
                if !self.implied_coincident_to(point, line).0 {
                    continue;
                }
                for m in self.active_stack(point, ConstraintKind::COINCIDENT) {
                    let second = self.other_node(m);
                    if self.geometry(second).kind != GeometryKind::LINE || !self.perpendicular(second, line) {
                        continue;
                    }
                    for k in self.active_stack(second, ConstraintKind::COINCIDENT) {
                        let q = self.other_node(k);
                        if self.geometry(q).kind != GeometryKind::POINT {
                            continue;
                        }
                        let cq = class_of(self, q);
                        if cq > 0 && cq == class_of(self, point) {
                            continue;
                        }
                        for n in self.active_stack(q, ConstraintKind::COINCIDENT) {
                            let pair = self.bonds[n].pair.expect("a bond of a d node has a pair (+64)");
                            let curve = self.bonds[pair].g_node;
                            let cc = class_of(self, curve);
                            if (cc > 0 && cc == class_of(self, g)) || !flag.contains(&curve) || !bit(self, n) {
                                continue;
                            }
                            let Some(other) = self.parameter_node_of_bond(curve, pair).filter(|&x| fixed(self, x))
                            else {
                                continue;
                            };
                            let t2 = self.p_node_parameter_value(other);
                            if self.parameter_values_equal(g, t1, t2) {
                                let _ = self.prune_d_node(self.bonds[k].d_node, NodeStatus::Pruned);
                                break;
                            }
                            self.set_g_status(q, 2);
                            self.set_g_status(second, 2);
                        }
                    }
                }
            }
        }
    }

    /// `prune_offset_bonds_case_6(g)` (0xa040b0, static) of the base curve `g`. O(t³) in the TANGENT bonds of the
    /// walks.
    ///
    /// 1. The global data must count more than one offset geometry (+36) and more than one circle (+12). The offset
    ///    tree T of `g` ([`Self::gather_offset_tree_unresolved`]) must have more than two nodes.
    /// 2. Each node O of T (from the top) that is not of the identity class of `g`, with more than one active TANGENT
    ///    (`store_all_active(7)`, the stack S). Each bond a of S (from the top) to a circle C (the types 2 and 12)
    ///    whose concentric point (`concentric_point(false)`) is `coincident_to` `g`, with more than one active
    ///    TANGENT of C. Each such bond b of C (from the top) to a node X that is not of the class of O, is an offset
    ///    node (slot 12), and whose root (slot 13) has the class of `g`.
    /// 3. Each bond e of S (from the top) to a circle D that is not of the class of C, with a TANGENT bond t of D to
    ///    X (`tangent_to(X, &t)`), and whose concentric point is `coincident_to` `g`: P is the d node of t, Q the d
    ///    node of e. With a parameter on the pair of t and no parameter on e, P and Q swap. With
    ///    `DCM2_h_node::equal_parameter(pair of t, e)`, P gets `prune_with_t_nodes(5, PRUNED)`, else `prune(14)`.
    ///    Then `DCM2_prune_repeated_constraint(P, S′, true)` (0x8e72d0), with S′ the d nodes of a, b, and Q.
    ///
    /// # Panics
    ///
    /// As [`Self::h_node_equal_parameter`], [`Self::prune_d_node`], and
    /// [`Self::prune_repeated_constraint_of_stack`].
    fn prune_offset_bonds_case_6(&mut self, p: Id<Partition>, g: Id<GNode>) {
        let data = &self.partitions[p].global_data;
        if data.offsets <= 1 || data.circles <= 1 {
            return;
        }
        let mut tree = Vec::new();
        self.gather_offset_tree_unresolved(g, &mut tree);
        if tree.len() <= 2 {
            return;
        }
        let class_of = |s: &Self, x: Id<GNode>| s.g_nodes[x].identity_class;
        let same = |s: &Self, x: Id<GNode>, y: Id<GNode>| class_of(s, x) > 0 && class_of(s, x) == class_of(s, y);
        let circle = |s: &Self, x: Id<GNode>| is_circle(s.geometry(x).kind);
        let centre_on_g = |s: &Self, x: Id<GNode>| s.concentric_point(x, false).is_some_and(|c| s.coincident_to(c, g));
        for &o in tree.iter().rev() {
            if same(self, o, g) {
                continue;
            }
            let stack = self.active_stack(o, ConstraintKind::TANGENT);
            if stack.len() <= 1 {
                continue;
            }
            for &a in &stack {
                let c = self.other_node(a);
                if !circle(self, c) || !centre_on_g(self, c) {
                    continue;
                }
                let second = self.active_stack(c, ConstraintKind::TANGENT);
                if second.len() <= 1 {
                    continue;
                }
                for &b in &second {
                    let x = self.other_node(b);
                    if same(self, x, o)
                        || self.g_nodes[x].offset_parent.is_none()
                        || !same(self, self.offset_root(x), g)
                    {
                        continue;
                    }
                    for &e in &stack {
                        let dc = self.other_node(e);
                        if !circle(self, dc) || same(self, dc, c) {
                            continue;
                        }
                        let Some(t) = self.offset_eqd_tangent_bond(dc, x) else {
                            continue;
                        };
                        if !centre_on_g(self, dc) {
                            continue;
                        }
                        let pair = self.bonds[t].pair.expect("a bond of a d node has a pair (+64)");
                        let (mut pruned, mut kept) = (self.bonds[t].d_node, self.bonds[e].d_node);
                        let equal = self.h_node_equal_parameter(p, pair, e);
                        if self.bond_has_parameter(p, pair) && !self.bond_has_parameter(p, e) {
                            std::mem::swap(&mut pruned, &mut kept);
                        }
                        if equal {
                            self.prune_with_t_nodes(pruned, NodeStatus::Pruned);
                        } else {
                            let _ = self.prune_d_node(pruned, NodeStatus::Pruned);
                        }
                        let used = [self.bonds[a].d_node, self.bonds[b].d_node, kept];
                        self.prune_repeated_constraint_of_stack(pruned, &used, true);
                    }
                }
            }
        }
    }

    /// `prune_offset_bonds_case_7(g)` (0x9fd2c0, static) of the base curve `g`. O(c⁴) in the COINCIDENT bonds of the
    /// walks.
    ///
    /// 1. `g` must be fixed (+140 is 0). Each active COINCIDENT of `g` (`store_all_active(6)`, from the top) to a point
    ///    P with no fixed info (`DCM2_idimension_system::fixed_info`), with an active equal distance
    ///    (`store_all_active_equal_dist`, the stack E) and more than one active COINCIDENT.
    /// 2. Each active COINCIDENT m of P (from the top) to a line L with a fixed info that is fixed
    ///    (`DCM2_fixed_info::fixed`): if [`Self::case_7_fixed_line_point`] holds, the d node of m gets `prune(14)`
    ///    (slot 58) and `DCM2_prune_repeated_constraint(d, null, null, false, false)` (0x8e70d0).
    ///
    /// # Panics
    ///
    /// As [`Self::case_7_fixed_line_point`], [`Self::prune_d_node`], and [`Self::prune_repeated_constraint_with`].
    fn prune_offset_bonds_case_7(&mut self, g: Id<GNode>) {
        if self.g_nodes[g].fixed != FixedState::FIXED {
            return;
        }
        for h in self.active_stack(g, ConstraintKind::COINCIDENT) {
            let point = self.other_node(h);
            if self.geometry(point).kind != GeometryKind::POINT || self.fixed_info(point).is_some() {
                continue;
            }
            let mut equals = Vec::new();
            self.store_all_active_equal_dist(point, None, &mut equals);
            if equals.is_empty() {
                continue;
            }
            let lines = self.active_stack(point, ConstraintKind::COINCIDENT);
            if lines.len() <= 1 {
                continue;
            }
            for &m in &lines {
                let line = self.other_node(m);
                if self.geometry(line).kind != GeometryKind::LINE {
                    continue;
                }
                let Some(info) = self.fixed_info(line).filter(|i| self.fixed_info_fixed(i)) else {
                    continue;
                };
                if self.case_7_fixed_line_point(g, point, &equals, &info) {
                    let d = self.bonds[m].d_node;
                    let _ = self.prune_d_node(d, NodeStatus::Pruned);
                    let _ = self.prune_repeated_constraint_with(d, None, false, false);
                }
            }
        }
    }

    /// The inner walk of [`Self::prune_offset_bonds_case_7`] for the point P (`point`) of `g`, the equal distance bonds
    /// E of P (push order), and the fixed info of the line. O(c³).
    ///
    /// Each bond e of E (from the top) to a circle Z (the types 2 and 12) that is `concentric` to P. Each active
    /// COINCIDENT of Z (from the top) to a point Q that is not of the identity class of P, with more than one active
    /// COINCIDENT. Each such bond n of Q (from the top) to an offset node C (slot 12) whose root (slot 13) has the
    /// class of `g`. The p node of C for the pair of n must be fixed (+248 is 0), and `any_equal_distances(g, C)`
    /// (0x4649b0) must give a d node of the class number of the d node of e. Then P(t) of `g` (slot 61 with
    /// `transformed` and the side 2) at the parameter value t of the p node, and its distance to the geometry of the
    /// fixed info (`DCM2_gm_distance_to_point`, 0x5c2ec0). The result is `true` at the first absolute distance that is
    /// not more than L (manager globals +88, `comisd` with `ja`).
    ///
    /// # Panics
    ///
    /// For a fixed info with no geometry, and as [`crate::construct::spline_root::curve_point`].
    fn case_7_fixed_line_point(
        &self,
        g: Id<GNode>,
        point: Id<GNode>,
        equals: &[Id<Bond>],
        info: &super::effectively_fixed::FixedInfo,
    ) -> bool {
        let class_of = |x: Id<GNode>| self.g_nodes[x].identity_class;
        let same = |x: Id<GNode>, y: Id<GNode>| class_of(x) > 0 && class_of(x) == class_of(y);
        let globals = self.bond_globals();
        let geometry = info
            .geometry
            .as_ref()
            .expect("the fixed info of a fixed line of prune_offset_bonds_case_7 (0x9fd2c0) has a geometry (+8)");
        for &e in equals.iter().rev() {
            let z = self.other_node(e);
            if !is_circle(self.geometry(z).kind) || !self.concentric(z, point) {
                continue;
            }
            for k in self.active_stack(z, ConstraintKind::COINCIDENT) {
                let q = self.other_node(k);
                if self.geometry(q).kind != GeometryKind::POINT || same(q, point) {
                    continue;
                }
                let around = self.active_stack(q, ConstraintKind::COINCIDENT);
                if around.len() <= 1 {
                    continue;
                }
                for &n in &around {
                    let c = self.other_node(n);
                    if self.g_nodes[c].offset_parent.is_none() || !same(self.offset_root(c), g) {
                        continue;
                    }
                    let pair = self.bonds[n].pair.expect("a bond of a d node has a pair (+64)");
                    let Some(pn) = self
                        .parameter_node_of_bond(c, pair)
                        .filter(|&x| self.p_nodes.nodes[x].fixed == FixedState::FIXED)
                    else {
                        continue;
                    };
                    let Some(eq) = self.equal_distance_to(g, c) else {
                        continue;
                    };
                    if self.class_number(eq) != self.class_number(self.bonds[e].d_node) {
                        continue;
                    }
                    let t = self.p_node_parameter_value(pn);
                    let at = crate::construct::spline_root::curve_point(&self.bond_geometry(g), &globals.view, t, 2);
                    let distance = crate::measure::geometries::gm_distance_to_point(at, geometry, &globals.view).abs();
                    if crate::branch::jbe(distance, globals.linear) {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// `DCM2_h_node::has_parameter()` (0x859d40) of the bond `h`: with t nodes (`use_t_nodes`), `true` if `h` has a
    /// t node (+80). Else `DCM2_g_node::parameter_node(h)` of the g node of `h` is not null. O(1).
    fn bond_has_parameter(&self, p: Id<Partition>, h: Id<Bond>) -> bool {
        if self.use_t_nodes(p) {
            self.bonds[h].t_node.is_some()
        } else {
            self.has_parameter(h)
        }
    }

    /// `DCM2_h_node::has_fixed_parameter()` (0x859d90) of the bond `h`. O(1).
    ///
    /// - With a t node T (+80): `true` if T is not free (`DCM2_g_node::free`, 0x5e5510: the fixed state +140 is 1 or
    ///   less as an unsigned value). Else `true` if the type class of T (`DCM2_g_node::type_class`, 0xb39120) exists
    ///   and has the state 3 (`fc_state`, 0xb327a0).
    /// - Else the p node of `h` (+88) has the fixed state 0 ([`Self::has_fixed_parameter`]).
    ///
    /// # Panics
    ///
    /// As [`Self::node_type_class`].
    fn bond_has_fixed_parameter(&self, h: Id<Bond>) -> bool {
        let Some(t) = self.bonds[h].t_node else {
            return self.has_fixed_parameter(h);
        };
        if (0..=1).contains(&self.g_nodes[t].fixed.0) {
            return true;
        }
        self.node_type_class(t)
            .is_some_and(|c| self.type_classes.classes[c].state == super::type_classes::FcState::Fixed)
    }

    /// The steps 1 and 2 of [`Self::prune_offset_bonds_case_3`] for the TANGENT `d`: the ends, or `None` where the
    /// case ends. O(n + b) for the concentric point.
    fn offset_bonds_case_3_ends(&self, d: Id<DNode>) -> Option<OffsetCircleEnds> {
        let h0 = self.d_nodes[d].bonds[0];
        let (mut curve, mut circle) = (self.bonds[h0].g_node, self.other_node(h0));
        let mut root = self.offset_root(curve);
        if self.g_nodes[root].offsets.is_empty() {
            root = self.offset_root(circle);
            if self.g_nodes[root].offsets.is_empty() {
                return None;
            }
            std::mem::swap(&mut curve, &mut circle);
        }
        if !is_circle(self.geometry(circle).kind) {
            return None;
        }
        let centre = self.concentric_point(circle, false)?;
        Some(OffsetCircleEnds {
            curve,
            circle,
            root,
            centre,
            bond: h0,
        })
    }

    /// The steps 1 and 2 of [`Self::prune_offset_bonds_case_5`] for the TANGENT `d`: the ends, with the bond h in
    /// `bond`, or `None` where the case ends. O(n + b) for the concentric point.
    ///
    /// # Panics
    ///
    /// As [`Self::bond_has_fixed_parameter`].
    fn offset_bonds_case_5_ends(&self, p: Id<Partition>, d: Id<DNode>) -> Option<OffsetCircleEnds> {
        let h0 = self.d_nodes[d].bonds[0];
        let pair0 = self.bonds[h0].pair.expect("a bond of a d node has a pair (+64)");
        if !self.bond_has_fixed_parameter(h0) && !self.bond_has_fixed_parameter(pair0) {
            return None;
        }
        let (mut h, mut curve, mut circle) = (h0, self.bonds[h0].g_node, self.bonds[pair0].g_node);
        if self.g_nodes[curve].offsets.is_empty() {
            if self.g_nodes[circle].offsets.is_empty() {
                return None;
            }
            h = pair0;
            std::mem::swap(&mut curve, &mut circle);
        }
        if !is_circle(self.geometry(circle).kind) {
            return None;
        }
        let centre = self.concentric_point(circle, false)?;
        self.bond_has_parameter(p, h).then_some(OffsetCircleEnds {
            curve,
            circle,
            root: curve,
            centre,
            bond: h,
        })
    }

    /// `prune_offset_bonds_case_3(d)` (0xa00980, static) of the TANGENT `d`, called by
    /// [`Self::prune_bonds_between_offsets`] for each TANGENT of the two d node lists that is active at its first bond
    /// (+120). O(c²) in the COINCIDENT bonds of the curve and of the centre.
    ///
    /// 1. The ends of `d`: A is the g node of the first bond (+120), B the g node of its pair (+64). R is the root of
    ///    the offset tree of A (slot 13 of the node data). If R has no offset, R becomes the root of B, and A and B
    ///    swap. If that root also has no offset, the case does nothing.
    /// 2. B must be a circle (the types 2 and 12) with a concentric point C (`concentric_point(false)`, 0x5ff0e0).
    /// 3. S1 is `store_all_bonds(6)` (0x5ecc80, also the passive bonds) of C. With S1 empty, the case does nothing.
    /// 4. The dependees of R get a flag F, with no identicals (`set_flag_on_dependees(F, false)`).
    /// 5. Each bond h of `store_all_bonds(6)` of A, from the top, to a point P (the type 0): the d node of h must be
    ///    active at its first bond, or have the bit 1 of +296, or P must have F. Then h must have a parameter
    ///    (`DCM2_h_node::has_parameter`), and P must be `coincident_to` B.
    /// 6. Each bond k of S1, from the top, to a node X that is not A and whose root is R: the same activity test on
    ///    the d node of k (with F on C), a parameter on the pair of k, and `DCM2_h_node::equal_parameter(h, pair of
    ///    k)`. The first such k gives `prune_with_t_nodes(5, PRUNED)` (0x407d90) on `d`, and the case ends.
    ///
    /// The call site keeps the case behind a named stop for each TANGENT with an end in a tree with offsets. Matrix
    /// seed 2397 (the size 40) has the shape of step 2. `gdb` measured no prune of the two cases. The model then
    /// differs at the entry 394 in the first `re_evaluate`. The original resolves the internal point before the offset
    /// curve 0xdc00170 (the type 21), and gives the spline 0xdc00120 the resolvable code 23
    /// (`DCM2_local_subdiagram::mark_resolved`, then `estimate_size` with `DCM2_lines_intersect`). The port resolves
    /// the offset curve first and gives the spline the code 4. The api seeds 587, 1730, 400, and 1274 show the same
    /// sequence (an offset ellipse that the original resolves before a circle). The cause is in the resolve (task
    /// C.1ow), not in this case.
    ///
    /// Measured on 2026-12-10 (task C.1ov): with the stop only at the shape of step 2 of case 3 or of case 5, the
    /// matrix profile moves 86 of the 87 models of the stop to later stops, and seed 2397 to a difference (no TANGENT
    /// of that model has the shape of step 2). Thus the stop holds for each TANGENT with an end in a tree with
    /// offsets. When the resolve of task C.1ow agrees, remove the stop.
    fn prune_offset_bonds_case_3(&mut self, p: Id<Partition>, d: Id<DNode>) {
        let Some(OffsetCircleEnds {
            curve,
            circle,
            root,
            centre,
            ..
        }) = self.offset_bonds_case_3_ends(d)
        else {
            return;
        };
        let mut centre_bonds = Vec::new();
        self.store_all_bonds_of_kind(centre, ConstraintKind::COINCIDENT, None, &mut centre_bonds);
        if centre_bonds.is_empty() {
            return;
        }
        let mut flag = HashSet::new();
        self.flag_dependees(root, false, &mut flag);
        let mut curve_bonds = Vec::new();
        self.store_all_bonds_of_kind(curve, ConstraintKind::COINCIDENT, None, &mut curve_bonds);
        let active = |s: &Self, x: Id<DNode>, g: Id<GNode>| {
            !s.bonds[s.d_nodes[x].bonds[0]].passive || s.d_nodes[x].flags & 2 != 0 || flag.contains(&g)
        };
        for &h in curve_bonds.iter().rev() {
            let point = self.other_node(h);
            if self.geometry(point).kind != GeometryKind::POINT || !active(self, self.bonds[h].d_node, point) {
                continue;
            }
            if !self.bond_has_parameter(p, h) || !self.coincident_to(point, circle) {
                continue;
            }
            for &k in centre_bonds.iter().rev() {
                let pair = self.bonds[k].pair.expect("a bond of a d node has a pair (+64)");
                let other = self.bonds[pair].g_node;
                if other == curve || self.offset_root(other) != root {
                    continue;
                }
                if active(self, self.bonds[k].d_node, centre)
                    && self.bond_has_parameter(p, pair)
                    && self.h_node_equal_parameter(p, h, pair)
                {
                    self.prune_with_t_nodes(d, NodeStatus::Pruned);
                    return;
                }
            }
        }
    }

    /// `prune_offset_bonds_case_5(d)` (0xa112f0, static) of the TANGENT `d` of the dimension list, called after
    /// [`Self::prune_offset_bonds_case_3`]. O(c³) in the COINCIDENT bonds of the walks.
    ///
    /// 1. The first bond h (+120) of `d` or its pair must have a fixed parameter (`has_fixed_parameter`).
    /// 2. A is the g node of h, B the g node of the pair. If A has no offset (`n_offsets`), B must have one: then h
    ///    becomes the pair, and A and B swap. B must be a circle (the types 12 and 2) with a concentric point C
    ///    (`concentric_point(false)`), and h must have a parameter.
    /// 3. The dependees of A get a flag F, with identicals (`set_flag_on_dependees(F, true)`).
    /// 4. Each bond k of `store_all_bonds(6)` of A, from the top, to a point P (the type 0) whose identity class
    ///    (+144) is 0 or less or is not the class of C: k must be active (+52 is not 1) or P must have F, and
    ///    `equal_parameter(h, k)` must hold. Then `line_through_points(P, C, &hp, &hc, true)` (0x5f18d0) gives the line
    ///    L, with hp the bond of P and hc the bond of C.
    /// 5. Each bond m of `store_all_active(6)` of L, from the top, to a point Q whose class is 0 or less or is not the
    ///    class of C or of P: the first bond n of `store_all_active(6)` of Q, from the top, whose other node has a
    ///    root (slot 13) of the class of A (more than 0) and with `equal_parameter(h, pair of n)`. With no such n, the
    ///    walk goes to the next m.
    /// 6. The d node of m gets `prune(14)` (slot 58), then `DCM2_prune_repeated_constraint(d of m, S, true)`
    ///    (0x8e72d0) with S the d nodes of n, hc, hp, and k.
    /// 7. Each bond t of `store_all_active(7)` of B, from the top, to a line M that is `perpendicular` to L and
    ///    `coincident_to` P: the d node of hp gets `prune(14)`, then `DCM2_prune_repeated_constraint(d of hp, S′,
    ///    true)` with S′ the d nodes of k, hc, and n. The first such t ends the step.
    ///
    /// The call site keeps the case behind the named stop of [`Self::prune_offset_bonds_case_3`].
    ///
    /// # Panics
    ///
    /// As [`Self::bond_has_fixed_parameter`], [`Self::h_node_equal_parameter`], and
    /// [`Self::prune_repeated_constraint_of_stack`].
    fn prune_offset_bonds_case_5(&mut self, p: Id<Partition>, d: Id<DNode>) {
        let Some(OffsetCircleEnds {
            curve: base,
            circle,
            centre,
            bond: h,
            ..
        }) = self.offset_bonds_case_5_ends(p, d)
        else {
            return;
        };
        let mut flag = HashSet::new();
        self.flag_dependees(base, true, &mut flag);
        let mut base_bonds = Vec::new();
        self.store_all_bonds_of_kind(base, ConstraintKind::COINCIDENT, None, &mut base_bonds);
        let class_of = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        for &k in base_bonds.iter().rev() {
            let point = self.other_node(k);
            if self.geometry(point).kind != GeometryKind::POINT {
                continue;
            }
            let class = class_of(self, point);
            let other_class = class <= 0 || class_of(self, centre) != class;
            if !other_class || (self.bonds[k].passive && !flag.contains(&point)) {
                continue;
            }
            let x = self.bonds[k].d_node;
            if !self.h_node_equal_parameter(p, h, k) {
                continue;
            }
            let Some((line, hp, hc)) = self.line_through_points_bonds(point, centre) else {
                continue;
            };
            for m in self.active_stack(line, ConstraintKind::COINCIDENT) {
                let q = self.other_node(m);
                if self.geometry(q).kind != GeometryKind::POINT {
                    continue;
                }
                let c = class_of(self, q);
                if c > 0 && (c == class_of(self, centre) || c == class_of(self, point)) {
                    continue;
                }
                let found = self.active_stack(q, ConstraintKind::COINCIDENT).into_iter().find(|&n| {
                    let r = class_of(self, self.offset_root(self.other_node(n)));
                    let pair = self.bonds[n].pair.expect("a bond of a d node has a pair (+64)");
                    r > 0 && r == class_of(self, base) && self.h_node_equal_parameter(p, h, pair)
                });
                let Some(n) = found else {
                    continue;
                };
                let (dn, dm) = (self.bonds[n].d_node, self.bonds[m].d_node);
                let (dp, dc) = (self.bonds[hp].d_node, self.bonds[hc].d_node);
                let _ = self.prune_d_node(dm, NodeStatus::Pruned);
                self.prune_repeated_constraint_of_stack(dm, &[dn, dc, dp, x], true);
                for t in self.active_stack(circle, ConstraintKind::TANGENT) {
                    let l = self.other_node(t);
                    if self.geometry(l).kind == GeometryKind::LINE
                        && self.perpendicular(l, line)
                        && self.coincident_to(l, point)
                    {
                        let _ = self.prune_d_node(dp, NodeStatus::Pruned);
                        self.prune_repeated_constraint_of_stack(dp, &[x, dc, dn], true);
                        break;
                    }
                }
            }
        }
    }

    /// `DCM2_imply_prune_from_offsets_case4::valid_seed(g)` (0xa0b730): `true` for a spline base `g` (the type 5)
    /// that is rigid in effect, has no extension, has limits, and has an offset. O(n) in the control points.
    ///
    /// 1. A type other than 5 gives `false`.
    /// 2. A spline that is not fixed (+140 is not 0) must be fixed in effect: its fixed info (`fixed_info`, the
    ///    partition +2680) is fixed, or [`Self::case4_effectively_fixed`] holds, or it is in a set of the type 10, or
    ///    slot 24 of its node data (`rigid`, the rigidity 0) is true. Else `false`.
    /// 3. A lower or an upper extension (slots 108 and 109) gives `false`, after a call of slot 70 that has no effect.
    ///    The port has no extension of a spline.
    /// 4. Slot 70 (`has_limits`) of the geometry gives `false` for a periodic spline.
    /// 5. The result is `n_offsets() != 0`.
    fn case4_valid_seed(&self, g: Id<GNode>) -> bool {
        if self.geometry(g).kind != GeometryKind::SPLINE {
            return false;
        }
        if self.g_nodes[g].fixed != FixedState::FIXED {
            let info_fixed = self.fixed_info(g).is_some_and(|info| self.fixed_info_fixed(&info));
            let rigid_set = self.my_set(g).is_some_and(|s| self.geometry(s).kind.0 == 10);
            if !info_fixed && !self.case4_effectively_fixed(g) && !rigid_set && self.spline(g).rigidity != 0 {
                return false;
            }
        }
        !self.spline(g).periodic && !self.g_nodes[g].offsets.is_empty()
    }

    /// `DCM2_imply_prune_from_offsets_case4::effectively_fixed(g)` (0xa01650, the spline part of 0xa0b960): `true` if
    /// each control point of the spline `g` (slot 33 of the node data, from the index 0) is fixed (+140 is 0), has a
    /// fixed info that is fixed, or is a spline that is effectively fixed. A spline with no control point gives
    /// `true`, and a missing control g node gives `false`. O(n) in the control points.
    fn case4_effectively_fixed(&self, g: Id<GNode>) -> bool {
        for i in 0..self.spline(g).control_nodes.len() {
            let Some(cp) = self.control_point(g, i) else {
                return false;
            };
            let fixed = self.g_nodes[cp].fixed == FixedState::FIXED
                || self.fixed_info(cp).is_some_and(|info| self.fixed_info_fixed(&info));
            if !fixed && (self.geometry(cp).kind != GeometryKind::SPLINE || !self.case4_effectively_fixed(cp)) {
                return false;
            }
        }
        true
    }

    /// `DCM2_mark_not_resolvable_offsets(dimension_list)` (0x76ac50, decompiled line 2226): with an offset count (+36)
    /// that is not 0, each DISTANCE (the type 0, not the effective type) between two nodes of one offset tree (the same
    /// root) whose two half spaces (+92, +96 of the dimension data) are the same and not 0 gets the internal status 2
    /// (`set_status(2, false)`, slot 29). O(n) in the d nodes of the list.
    pub(crate) fn mark_not_resolvable_offsets(&mut self, p: Id<Partition>) {
        if self.partitions[p].global_data.offsets == 0 {
            return;
        }
        let list = self.partitions[p].dimensions;
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            if self.d_nodes[d].kind != ConstraintKind::DISTANCE {
                continue;
            }
            let [h1, h2] = self.d_nodes[d].bonds;
            let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            let [s1, s2] = self.d_nodes[d].data.half_spaces;
            if self.offset_root(g1) == self.offset_root(g2) && s1 == s2 && s1 != 0 {
                self.set_d_status(d, 2);
            }
        }
    }

    /// `DCM2_constraints_implied_by_offsets(global_data, unknown_list, dlist, a4, a5)` (0xa1eb30): the imply form
    /// (decompiled line 1314, with a4 = a3 = `system_dimension_list` and a5 = the r node list) or the prune form (line
    /// 2099, with a4 = a5 = null, `prune` set). The result is `true` if a rule acted. O(n·b) for n nodes and b bonds.
    ///
    /// With an offset count (+36) that is not 0, each node of the unknown list of the types 3 thru 6 with an offset (a
    /// base curve) gets the cases of the function ([`Self::constraints_implied_by_offsets_of_base`]):
    ///
    /// - `imply_from_offsets_case_1` (0xa1bdd0), `imply_from_offsets_case_2` (0xa01750, imply form), and
    ///   `imply_prune_from_offsets_case_3` (0xa1e360): refer to the module `offset_implied`.
    /// - `DCM2_imply_prune_from_offsets_case4::process` (0xa0cda0): a spline base (`valid_seed`, 0xa0b730).
    /// - `prune_offsets_case_1` (0x9ffdb0, prune form): more than two nodes in the tree of the base and of its offsets
    ///   with an internal status other than 11 (`gather_offset_tree(.., false, false)`).
    /// - `prune_offsets_case_3` and `_4` (0x9fea00, 0xa12530, prune form): [`Self::prune_offsets_case_3`] and
    ///   [`Self::prune_offsets_case_4`], behind the named stop of [`Self::prune_offsets_case_3_behind_stop`] for a
    ///   base curve with a COINCIDENT bond.
    ///
    /// Then, in the prune form, each d node of the d node list that is not passive at its two bonds and is an internal
    /// equal distance gets `prune_offsets_case_2` (0x9fbf10), which needs more than one offset geometry (+36).
    ///
    /// The port has the tests of the needs of case 4, of `prune_offsets_case_1`, and of `prune_offsets_case_2`. A
    /// model with one of them stops by name: their actions have no port.
    ///
    /// # Panics
    ///
    /// If case 4, `prune_offsets_case_1`, or `prune_offsets_case_2` can act (task C.1ew), and for the panics of the
    /// other cases.
    pub(crate) fn constraints_implied_by_offsets(&mut self, p: Id<Partition>, prune: bool) -> bool {
        let offsets = self.partitions[p].global_data.offsets;
        if offsets == 0 {
            return false;
        }
        let list = (!prune).then_some(self.partitions[p].system_dimensions);
        let mut result = false;
        let unknown = self.partitions[p].unknown;
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if !(3..=6).contains(&self.geometry(g).kind.0) || self.g_nodes[g].offsets.is_empty() {
                continue;
            }
            result = self.constraints_implied_by_offsets_of_base(p, g, list, result);
        }
        if prune && offsets > 1 {
            let system = self.partitions[p].system_dimensions;
            for d in nodes_of(&self.d_nodes, &self.d_lists, system) {
                let [h1, h2] = self.d_nodes[d].bonds;
                let passive = self.bonds[h1].passive && self.bonds[h2].passive;
                assert!(
                    passive || !self.an_internal_equal_distance(d),
                    "prune_offsets_case_2 (0x9fbf10) of an internal equal distance with more than one offset geometry \
                     has no port (task C.1ew)"
                );
            }
        }
        result
    }

    /// `DCM2_imply_prune_from_offsets_case4::process(g, list)` (0xa0cda0) of the base curve `g`: `false` if `g` is not
    /// a valid seed ([`Self::case4_valid_seed`]). O(n) in the control points.
    ///
    /// # Panics
    ///
    /// For a valid seed: `gather_offset_constrained_circles` (0xa0bb90) and the rest of the case have no port (task
    /// C.1ew).
    pub(crate) fn case4_process(&mut self, g: Id<GNode>) -> bool {
        assert!(
            !self.case4_valid_seed(g),
            "DCM2_imply_prune_from_offsets_case4::gather_offset_constrained_circles (0xa0bb90) of a valid spline seed \
             has no port (task C.1ew)"
        );
        false
    }

    /// `prune_offsets_case_1(g)` (0x9ffdb0, static) of the base curve `g`: `false` if the tree of `g` and of its
    /// offsets with an internal status other than 11 has two nodes or less. O(n) in the tree.
    ///
    /// # Panics
    ///
    /// For a tree of more than two nodes: the case has no port (task C.1ew).
    pub(crate) fn prune_offsets_case_1(&mut self, g: Id<GNode>) -> bool {
        let tree = 1 + self
            .offset_tree(g)
            .into_iter()
            .filter(|&o| self.s_status(o) != 11)
            .count();
        assert!(
            tree <= 2,
            "prune_offsets_case_1 (0x9ffdb0) of an offset tree with {tree} nodes has no port (task C.1ew)"
        );
        false
    }

    /// `true` if a bond of the bond list of `g` (also a passive bond) has a COINCIDENT d node. O(b).
    fn has_coincident_bond(&self, g: Id<GNode>) -> bool {
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .any(|h| self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::COINCIDENT)
    }

    /// The call site of [`Self::prune_offsets_case_3`] in the prune form of `DCM2_constraints_implied_by_offsets`
    /// (0xa1eb30): a named stop for a base curve with a COINCIDENT bond. O(b), plus the case.
    ///
    /// Measured on 2026-12-10 (task C.1ov): with the stop away, 41 matrix models of the stop (the seeds 190, 317,
    /// 353, 368, 594, 770, 858, 973, 1037, 1152, 1158, 1247, 1449, 1545, 1805, 1821, 1857, 1954, 2076, 2358, 2380,
    /// 2395, 2481, 2621, 2664, 2735, 2767, 2837, 2839, 2965, 3096, 3156, 3477, 3595, 3768, 3782, 3831, 4105, 4251,
    /// 4460, and 4546) go to a difference, and no model goes to "agree". In seed 594 (the size 40), neither the
    /// original (`gdb`: no stop at the prune calls 0x9ff11c and 0xa12e9c) nor the port prunes in the two cases. The
    /// first difference is at the entry 99 of `DCM_re_evaluate(1)` (step 17): after the reads of the geometries, the
    /// original sends `g_status(0, 11, app#14)`, and the port reads `offset_orientation(app#12, app#6)` and
    /// `offset_distance` again, several times. Thus the cause is after the prune pass, in a path that these models reach
    /// first with the two cases. When that path agrees, remove the stop.
    ///
    /// # Panics
    ///
    /// For a base curve with a COINCIDENT bond (task C.1ew).
    pub(crate) fn prune_offsets_case_3_behind_stop(&mut self, g: Id<GNode>) -> bool {
        assert!(
            !self.has_coincident_bond(g),
            "prune_offsets_case_3 and _4 (0x9fea00, 0xa12530) of a base curve with a COINCIDENT bond have no port \
             (task C.1ew)"
        );
        self.prune_offsets_case_3(g)
    }

    /// The call site of [`Self::prune_offsets_case_4`], with the stop of [`Self::prune_offsets_case_3_behind_stop`].
    /// O(b), plus the case.
    ///
    /// # Panics
    ///
    /// For a base curve with a COINCIDENT bond (task C.1ew).
    pub(crate) fn prune_offsets_case_4_behind_stop(&mut self, g: Id<GNode>) -> bool {
        assert!(
            !self.has_coincident_bond(g),
            "prune_offsets_case_3 and _4 (0x9fea00, 0xa12530) of a base curve with a COINCIDENT bond have no port \
             (task C.1ew)"
        );
        self.prune_offsets_case_4(g)
    }

    /// The first test of `prune_offsets_case_3` and `_4` for the bond h of `store_all_bonds(6)` of the base: the other
    /// node P of h if it is a point (the type 0), and h is active (+52 is 0), or P has the flag of the dependees of
    /// the base, or the d node of h has the bit 1 of +296. Else `None`. O(1).
    fn offsets_case_point(&self, h: Id<Bond>, flag: &HashSet<Id<GNode>>) -> Option<Id<GNode>> {
        let point = self.other_node(h);
        let reached =
            !self.bonds[h].passive || flag.contains(&point) || self.d_nodes[self.bonds[h].d_node].flags & 2 != 0;
        (reached && self.geometry(point).kind == GeometryKind::POINT).then_some(point)
    }

    /// `prune_offsets_case_3(g)` (0x9fea00, static) of the base curve `g`. The result is always `false`. O(c⁵) in the
    /// COINCIDENT bonds of the walks.
    ///
    /// 1. The dependees of `g` get a flag F, with identicals (`set_flag_on_dependees(F, true)`).
    /// 2. Each bond h of `store_all_bonds(6)` of `g` (also the passive bonds, from the top) to a point P that passes
    ///    [`Self::offsets_case_point`]. Each active COINCIDENT of P (from the top) to a line L. Each active COINCIDENT of
    ///    L (from the top) to a point Q that is not of the identity class of P, with more than one active COINCIDENT
    ///    (the stack S).
    /// 3. Each bond k of S (from the top) to an offset node C (slot 12) whose root (slot 13) has the class of `g`, with
    ///    the bit 0x40 of +296 on its d node and a p node P1 of C for the pair of k (`parameter_node`), with an active
    ///    TANGENT of C (the stack T).
    /// 4. Each bond of S (from the top) to a circle Z (the types 2 and 12) that is `concentric` to P, with
    ///    `equal_distance_with(P, Z, g, C)` (0x464c00) or `tangent_to(Z, C)`: the first bond t of T (from the top)
    ///    that is active, goes to a line `perpendicular` to L, and has a p node P2 of C with one equal parameter class
    ///    with P1 (`DCM2_p_node_util::equal_parameter(P1, P2, true)`) gets `prune(14)` (slot 58), and the walk goes to
    ///    the next k.
    ///
    /// # Panics
    ///
    /// As [`Self::equal_distance_with`] and [`Self::prune_d_node`].
    pub(crate) fn prune_offsets_case_3(&mut self, g: Id<GNode>) -> bool {
        let mut flag = HashSet::new();
        self.flag_dependees(g, true, &mut flag);
        let mut bonds = Vec::new();
        self.store_all_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut bonds);
        let class_of = |s: &Self, x: Id<GNode>| s.g_nodes[x].identity_class;
        let same = |s: &Self, x: Id<GNode>, y: Id<GNode>| class_of(s, x) > 0 && class_of(s, x) == class_of(s, y);
        for &h in bonds.iter().rev() {
            let Some(point) = self.offsets_case_point(h, &flag) else {
                continue;
            };
            for m in self.active_stack(point, ConstraintKind::COINCIDENT) {
                let line = self.other_node(m);
                if self.geometry(line).kind != GeometryKind::LINE {
                    continue;
                }
                for n in self.active_stack(line, ConstraintKind::COINCIDENT) {
                    let q = self.other_node(n);
                    if self.geometry(q).kind != GeometryKind::POINT || same(self, q, point) {
                        continue;
                    }
                    let around = self.active_stack(q, ConstraintKind::COINCIDENT);
                    if around.len() <= 1 {
                        continue;
                    }
                    for &k in &around {
                        let c = self.other_node(k);
                        if self.g_nodes[c].offset_parent.is_none()
                            || !same(self, self.offset_root(c), g)
                            || self.d_nodes[self.bonds[k].d_node].flags & 0x40 == 0
                        {
                            continue;
                        }
                        let pair = self.bonds[k].pair.expect("a bond of a d node has a pair (+64)");
                        let Some(p1) = self.parameter_node_of_bond(c, pair) else {
                            continue;
                        };
                        let tangents = self.active_stack(c, ConstraintKind::TANGENT);
                        if tangents.is_empty() {
                            continue;
                        }
                        'circles: for &z_bond in &around {
                            let z = self.other_node(z_bond);
                            if !is_circle(self.geometry(z).kind) || !self.concentric(z, point) {
                                continue;
                            }
                            if !self.equal_distance_with(point, z, g, c) && self.offset_eqd_tangent_bond(z, c).is_none()
                            {
                                continue;
                            }
                            for &t in &tangents {
                                let other = self.other_node(t);
                                if self.bonds[t].passive
                                    || self.geometry(other).kind != GeometryKind::LINE
                                    || !self.perpendicular(other, line)
                                {
                                    continue;
                                }
                                let Some(p2) = self.parameter_node_of_bond(c, t) else {
                                    continue;
                                };
                                if self.equal_parameter(p1, p2) {
                                    let _ = self.prune_d_node(self.bonds[t].d_node, NodeStatus::Pruned);
                                    break 'circles;
                                }
                            }
                        }
                    }
                }
            }
        }
        false
    }

    /// `prune_offsets_case_4(g)` (0xa12530, static) of the base curve `g`. The result is always `false`. O(c⁶) in the
    /// COINCIDENT bonds of the walks.
    ///
    /// 1. The dependees of `g` get a flag F, with identicals. Each bond h of `store_all_bonds(6)` of `g` (from the top)
    ///    to a point P that passes [`Self::offsets_case_point`]. Each active equal distance of P
    ///    (`store_all_active_equal_dist`, from the top) to a circle Z that is `concentric` to P. Each active COINCIDENT
    ///    of Z (from the top) to a point Q that is not of the identity class of P, with more than two active COINCIDENT
    ///    bonds (the stack S).
    /// 2. Each bond k of S (from the top) to an offset node C (slot 12) whose root (slot 13) is `g`, with the bit 0x40
    ///    of +296 on its d node, `equal_distance_with(g, C, P, Z)`, and a p node P1 of C for the pair of k. Each active
    ///    TANGENT t of C (from the top) to a line M with a p node P2 of C for t of one equal parameter class with P1.
    /// 3. Each bond of S (from the top) to a line N `perpendicular` to M, with more than one active COINCIDENT. Each such
    ///    bond (from the top) to a point R whose class is 0 or less, or is not the class of Q or of P: refer to
    ///    [`Self::offsets_case_4_prune`].
    ///
    /// # Panics
    ///
    /// As [`Self::equal_distance_with`], [`Self::class_number`], and [`Self::prune_d_node`].
    pub(crate) fn prune_offsets_case_4(&mut self, g: Id<GNode>) -> bool {
        let mut flag = HashSet::new();
        self.flag_dependees(g, true, &mut flag);
        let mut bonds = Vec::new();
        self.store_all_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut bonds);
        let class_of = |s: &Self, x: Id<GNode>| s.g_nodes[x].identity_class;
        let same = |s: &Self, x: Id<GNode>, y: Id<GNode>| class_of(s, x) > 0 && class_of(s, x) == class_of(s, y);
        let offset_of_g = |s: &Self, x: Id<GNode>| s.g_nodes[x].offset_parent.is_some() && s.offset_root(x) == g;
        for &h in bonds.iter().rev() {
            let Some(point) = self.offsets_case_point(h, &flag) else {
                continue;
            };
            let mut equals = Vec::new();
            self.store_all_active_equal_dist(point, None, &mut equals);
            for &e in equals.iter().rev() {
                let z = self.other_node(e);
                if !is_circle(self.geometry(z).kind) || !self.concentric(z, point) {
                    continue;
                }
                for zk in self.active_stack(z, ConstraintKind::COINCIDENT) {
                    let q = self.other_node(zk);
                    if self.geometry(q).kind != GeometryKind::POINT || same(self, q, point) {
                        continue;
                    }
                    let around = self.active_stack(q, ConstraintKind::COINCIDENT);
                    if around.len() <= 2 {
                        continue;
                    }
                    for &k in &around {
                        let c = self.other_node(k);
                        if !offset_of_g(self, c)
                            || self.d_nodes[self.bonds[k].d_node].flags & 0x40 == 0
                            || !self.equal_distance_with(g, c, point, z)
                        {
                            continue;
                        }
                        let pair = self.bonds[k].pair.expect("a bond of a d node has a pair (+64)");
                        let Some(p1) = self.parameter_node_of_bond(c, pair) else {
                            continue;
                        };
                        for t in self.active_stack(c, ConstraintKind::TANGENT) {
                            let m = self.other_node(t);
                            if self.geometry(m).kind != GeometryKind::LINE {
                                continue;
                            }
                            if !self
                                .parameter_node_of_bond(c, t)
                                .is_some_and(|p2| self.equal_parameter(p1, p2))
                            {
                                continue;
                            }
                            for &nb in &around {
                                let n = self.other_node(nb);
                                if self.geometry(n).kind != GeometryKind::LINE || !self.perpendicular(n, m) {
                                    continue;
                                }
                                let on_n = self.active_stack(n, ConstraintKind::COINCIDENT);
                                if on_n.len() <= 1 {
                                    continue;
                                }
                                for rb in on_n {
                                    let r = self.other_node(rb);
                                    if self.geometry(r).kind != GeometryKind::POINT {
                                        continue;
                                    }
                                    let cr = class_of(self, r);
                                    if cr > 0 && (cr == class_of(self, q) || cr == class_of(self, point)) {
                                        continue;
                                    }
                                    self.offsets_case_4_prune(g, c, point, r);
                                }
                            }
                        }
                    }
                }
            }
        }
        false
    }

    /// The last step of [`Self::prune_offsets_case_4`] for the point R, with more than two active COINCIDENT bonds
    /// (the stack U). Each bond of U (from the top) to an offset node W whose root is `g`, that is not C, with
    /// `any_equal_distances(g, W)` E1: the first bond u of U (from the top) to a circle Y `concentric` to P with
    /// `any_equal_distances(P, Y)` E2 of the class number of E1 gets `prune(14)`, and the walk ends. O(c²) in the
    /// COINCIDENT bonds of R.
    ///
    /// # Panics
    ///
    /// As [`Self::class_number`] and [`Self::prune_d_node`].
    fn offsets_case_4_prune(&mut self, g: Id<GNode>, c: Id<GNode>, point: Id<GNode>, r: Id<GNode>) {
        let around = self.active_stack(r, ConstraintKind::COINCIDENT);
        if around.len() <= 2 {
            return;
        }
        for &wb in &around {
            let w = self.other_node(wb);
            if self.g_nodes[w].offset_parent.is_none() || self.offset_root(w) != g || w == c {
                continue;
            }
            let Some(e1) = self.equal_distance_to(g, w) else {
                continue;
            };
            for &u in &around {
                let y = self.other_node(u);
                if !is_circle(self.geometry(y).kind) || !self.concentric(y, point) {
                    continue;
                }
                let Some(e2) = self.equal_distance_to(point, y) else {
                    continue;
                };
                if self.class_number(e1) == self.class_number(e2) {
                    let _ = self.prune_d_node(self.bonds[u].d_node, NodeStatus::Pruned);
                    return;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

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

    /// The points 1 and 2 are COINCIDENT to the line 3. `line_through_points(2, &a2, &a3, true)` (0x5f18d0) of the
    /// point 1 gives the line, the bond of the point 1 to the line in `a2`, and the bond of the point 2 in `a3`. The
    /// circle 4 at the end of a TANGENT has no offset, thus `prune_offset_bonds_case_3` and `_5` do nothing.
    #[test]
    fn the_line_through_two_points_gives_the_two_bonds_and_a_tangent_with_no_offset_stays() {
        let (mut s, g) = system(&[
            Shape::Point([0.0, 0.0]),
            Shape::Point([1.0, 0.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Circle([0.5, 1.0], 1.0),
        ]);
        let d1 = constraint(&mut s, 11, DType::Coincident, g[0], g[2]);
        let d2 = constraint(&mut s, 12, DType::Coincident, g[1], g[2]);
        let (line, hp, hq) = s
            .line_through_points_bonds(g[0], g[1])
            .expect("a line through the points");
        assert_eq!(line, g[2]);
        assert_eq!((s.bonds[hp].g_node, s.bonds[hp].d_node), (g[0], d1));
        assert_eq!((s.bonds[hq].g_node, s.bonds[hq].d_node), (g[1], d2));
        assert_eq!(s.line_through_points(g[0], g[1]), Some(g[2]));
        assert_eq!(s.line_through_points_bonds(g[0], g[3]), None);

        let t = constraint(&mut s, 13, DType::Tangent, g[2], g[3]);
        let p = s.partition_of_d(t);
        s.prune_offset_bonds_case_3(p, t);
        s.prune_offset_bonds_case_5(p, t);
        assert!(!s.bonds[s.d_nodes[t].bonds[0]].passive, "the TANGENT stays active");
    }
}
