//! The rules of `DCM2_imply_equal_t` (task C.1ml): `imply(list)` (0xb0aeb0) of `DCM2_make_t_node_implications`, with
//! the equal t values of the fixed t nodes, of the identical bonds, and of the singular tangents.
//!
//! As in the module `implications`, `make_equal_t_value` of the module [`crate::system::value_nodes`] makes the t
//! value g nodes, and each call that makes a constraint is a named stop.

use dcm_frustum::app::Application;

use super::occ::{COINCIDENT, D_BIT_18, TANGENT};
use super::t_node_stop;
use crate::model::arena::Id;
use crate::model::list::{NodeList, nodes_of};
use crate::system::nodes::{Bond, GNode};
use crate::system::star::StarKind;
use crate::system::type_classes::GComp;
use crate::system::{Partition, System};

/// The kind of a circle class (`DCM2_g_component` 514)
const CIRCLE: GComp = GComp::CIRCLE;

impl<F: Application> System<F> {
    /// `DCM2_imply_equal_t::imply(list)` (0xb0aeb0) of the list `list` in the partition `p`, with the pass `pass` of
    /// `DCM2_make_t_node_implications` (+24). The result is `true` if a rule changed the graph. O(n·b²) in the nodes of
    /// the list (with the members of their sets) and their bond items.
    ///
    /// An empty list gives `false`. Else:
    ///
    /// 1. `imply_from_fixed_t(list, true)` and `imply_from_fixed_t(list, false)` ([`Self::imply_from_fixed_t_list`]),
    ///    then `imply_from_singular_tangents_on_offsets` ([`Self::imply_from_singular_tangents_on_offsets`]).
    /// 2. For each node of the list from the head: a set (slot 26) gets `imply` of its member list. A node whose
    ///    offset base (slot 13 of the node data) is an alias parametric gets `imply_from_identity`
    ///    ([`Self::imply_from_identity`]), and with a pass more than 1 `imply_from_singular_tangents`
    ///    ([`Self::imply_from_singular_tangents`]) and `imply_from_tangents` ([`Self::imply_from_tangents`]).
    ///
    /// The byte +28 of the `DCM2_imply_equal_t` is 0, thus a walk with no change gives `false`.
    pub(super) fn imply_equal_t(&mut self, p: Id<Partition>, list: Id<NodeList<GNode>>, pass: i32) -> bool {
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, list);
        if nodes.is_empty() {
            return false;
        }
        let first = self.imply_from_fixed_t_list(list, true);
        let second = self.imply_from_fixed_t_list(list, false);
        let offsets = self.imply_from_singular_tangents_on_offsets(p);
        let mut result = first || second || offsets;
        for g in nodes {
            if self.g_nodes[g].app_set.is_some() {
                let members = self.set_members_list(g);
                result |= self.imply_equal_t(p, members, pass);
            }
            if !self.an_alias_parametric(self.offset_base(g)) {
                continue;
            }
            result |= self.imply_from_identity(g);
            if pass > 1 {
                let singular = self.imply_from_singular_tangents(g);
                let tangents = self.imply_from_tangents(g);
                result = singular || result || tangents;
            }
        }
        result
    }

    /// `DCM2_imply_equal_t::imply_from_fixed_t(list, a2)` (0xb09730): for each node of `list` from the head, a set
    /// (slot 26) gets the same walk of its member list, and a node whose offset base (slot 13 of the node data) is an
    /// alias parametric gets `imply_from_fixed_t(g, a2)` ([`Self::imply_from_fixed_t`]). O(n·b²).
    fn imply_from_fixed_t_list(&mut self, list: Id<NodeList<GNode>>, a2: bool) -> bool {
        let mut result = false;
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if self.g_nodes[g].app_set.is_some() {
                let members = self.set_members_list(g);
                result |= self.imply_from_fixed_t_list(members, a2);
            }
            if self.an_alias_parametric(self.offset_base(g)) {
                result |= self.imply_from_fixed_t(g, a2);
            }
        }
        result
    }

    /// The t node of the bond `h` for `imply_from_fixed_t` and `stack_bonds_with_t`: the t node of the bond (+80), else
    /// slot 279 (`t_node`) of the g node of the bond (a t node gives itself), else the t node of the ted star of the
    /// d node (slot 223, `ted_star_d_node`). The port makes no ted star: the ted stars of
    /// `DCM2_t_equal_derivative_d_node::activate` (0xaf70b0) are a named stop. O(1).
    fn t_of_bond(&self, h: Id<Bond>) -> Option<Id<GNode>> {
        let g = self.bonds[h].g_node;
        self.bonds[h]
            .t_node
            .or_else(|| self.g_nodes[g].t_node.is_some().then_some(g))
    }

    /// `DCM2_imply_equal_t::stack_bonds_with_t(g, stack)` (0xb08e20): for each active bond of `g` (the first +16 bonds
    /// of the list +168, from the head), the bond goes onto `stack` if it has a t node ([`Self::t_of_bond`]). Then, if
    /// its d node is a star d node of a tcl star (slot 222, `tcl_star_d_node`), the first bonds (+120) of the first
    /// and of the second star d node of the star (+528 and +536) go onto the stack. O(b).
    fn stack_bonds_with_t(&self, g: Id<GNode>, stack: &mut Vec<Id<Bond>>) {
        for h in self.active_bonds(g) {
            if self.t_of_bond(h).is_some() {
                stack.push(h);
            }
            let d = self.bonds[h].d_node;
            if let Some(star) = self.star_of_d(d)
                && self.g_nodes[star]
                    .star
                    .as_ref()
                    .is_some_and(|s| s.kind == StarKind::TCurveLength)
            {
                let [first, second, _] = self.star_d_nodes(star);
                stack.push(self.d_nodes[first].bonds[0]);
                stack.push(self.d_nodes[second].bonds[0]);
            }
        }
    }

    /// `DCM2_type_class::fixed_member(false, null, NOT_GEOMETRY)` (0xb33e10) of the class of the t node `t`: the first
    /// member of the class (the list +72, from the head) whose `global_fixed_state` is 0. A class with a contradiction
    /// gives `None`, as the callers skip it. O(m) for m members.
    fn fixed_t_member(&self, t: Id<GNode>) -> Option<Id<GNode>> {
        let class = self.type_classes.class(self.t_class(t));
        if class.includes_contradiction() {
            return None;
        }
        class.members.iter().copied().find(|&m| self.global_fixed_state(m) == 0)
    }

    /// `DCM2_imply_equal_t::imply_from_fixed_t(g, a2)` (0xb09210). O(n + b²) in the nodes and their bonds.
    ///
    /// 1. With `a2`, the nodes of `stack_identical_parametrics(g)` ([`Self::stack_identical_parametrics`]). Else a node
    ///    that is not its own root curve (slot 127) gives `false`, and the nodes are the stack of
    ///    `gather_offset_tree(g, false, true)` ([`Self::gather_offset_tree_full`]).
    /// 2. The stack S of the bonds of these nodes from the top ([`Self::stack_bonds_with_t`]).
    /// 3. For each bond A of S from the top with a t node T whose class has a fixed member F (no contradiction), each
    ///    later bond B of S with a t node U that is not `t_identical` to T, whose class has a fixed member G: if the
    ///    values of the t nodes of F and G are equal (`DCM2_t_node::value_equal_to`, 0xb007c0) and
    ///    `can_make_equal_t_value` is `true`, `make_equal_t_value(F, G, stack)` ([`Self::make_equal_t_value`]) with a
    ///    local stack, and the result becomes `true`. The walk goes on with the classes that the call changed.
    ///
    /// Measured with `gdb` at the return of `value_equal_to` in the `feat` sessions of the seeds 193 (120 calls, each
    /// `false`), 489 (132 `false`, 6 `true`), and 3308 (28 `false`).
    ///
    /// # Panics
    ///
    /// With `collect_constraint_loops(2)` after a call of `make_equal_t_value` (the constraint loop has no port). For
    /// the panics of [`Self::t_value_equal_to`] and of [`Self::make_equal_t_value`]. For a bond of S with no t node
    /// (the original reads a null pointer).
    fn imply_from_fixed_t(&mut self, g: Id<GNode>, a2: bool) -> bool {
        let nodes = if a2 {
            self.stack_identical_parametrics(g)
        } else {
            if self.root_curve(g) != g {
                return false;
            }
            let mut tree = Vec::new();
            self.gather_offset_tree_full(g, false, true, &mut tree);
            tree
        };
        let mut pushes = Vec::new();
        for &x in nodes.iter().rev() {
            self.stack_bonds_with_t(x, &mut pushes);
        }
        let stack: Vec<Id<Bond>> = pushes.into_iter().rev().collect();
        let t_of = |s: &Self, h: Id<Bond>| {
            s.t_of_bond(h)
                .expect("a bond of the stack of imply_from_fixed_t (0xb09210) has a t node")
        };
        // Slot 279 (`t_node`) of a fixed member: the member of the scalar class of a t node is a t node.
        let member_t = |s: &Self, m: Id<GNode>| {
            assert!(
                s.g_nodes[m].t_node.is_some(),
                "slot 279 of the fixed member of the class of a t node in imply_from_fixed_t (0xb09210) gives a t node"
            );
            m
        };
        let p = self.partition_of(g);
        let mut result = false;
        for (i, &a) in stack.iter().enumerate() {
            let t10 = t_of(self, a);
            let Some(m35) = self.fixed_t_member(t10) else {
                continue;
            };
            let t35 = member_t(self, m35);
            for &b in &stack[i + 1..] {
                let t14 = t_of(self, b);
                if self.t_identical(t14, t10) {
                    continue;
                }
                let Some(m17) = self.fixed_t_member(t14) else {
                    continue;
                };
                let t17 = member_t(self, m17);
                if self.t_value_equal_to(t35, t17) && self.can_make_equal_t_value(t35, t17) {
                    // The stack of the new d nodes (v38) is local: only the constraint loop reads it.
                    let mut made = Vec::new();
                    let _ = self.make_equal_t_value(t35, t17, Some(&mut made));
                    assert!(
                        !self.collect_constraint_loops(p, 2),
                        "the DCM2_constraint_loop \"imply_from_fixed_t\" of imply_from_fixed_t (0xb09210) comes with \
                         task {}",
                        crate::system::value_nodes::TASK
                    );
                    result = true;
                }
            }
        }
        result
    }

    /// `DCM2_imply_equal_t::imply_from_singular_tangents_on_offsets()` (0xb0ac80) of the partition `p`: the walk of
    /// the point classes (the table of the index 1) of the active tt. O(k·b²) for k classes and b items.
    ///
    /// For each class from the head, the items from the head except the last one (the walk of the original stops when
    /// the next item is the head: one item gets its test). An active COINCIDENT item ([`Self::active_for_rules`]) whose
    /// other end is an offset class (the bit 0x80 of the kind) and whose partner bond supports a t node starts the
    /// walk of the later items for a second such item, and `imply_from_singular_tangents_on_offsets(A, B)` (0xb0a8e0)
    /// of the pair. Thus with no offset class, the result is `false`.
    ///
    /// # Panics
    ///
    /// For an item to an offset class with a partner bond that supports a t node: the walk of the pairs and the rule
    /// of a pair have no port.
    fn imply_from_singular_tangents_on_offsets(&self, p: Id<Partition>) -> bool {
        let tt = self.active_tt(p);
        for class in self.type_classes.classes_of(p, tt, 1) {
            let items = &self.type_classes.class(class).items;
            let tested = items.len().saturating_sub(1).max(1).min(items.len());
            for &t in &items[..tested] {
                let d = self.bonds[self.type_classes.items[t].bond].d_node;
                if self.d_nodes[d].kind.0 != COINCIDENT || !self.active_for_rules(d) {
                    continue;
                }
                let other = self.partner_class(t);
                if self.type_classes.class(other).kind().0 & 0x80 != 0
                    && self.supports_t_node(self.item_partner_bond(t))
                {
                    t_node_stop(
                        "the pairs of DCM2_imply_equal_t::imply_from_singular_tangents_on_offsets (an offset class)",
                        0xb0_a8e0,
                    );
                }
            }
        }
        false
    }

    /// `DCM2_imply_equal_t::imply_from_identity(g)` (0xb099d0): the pairs of the bond items of the class of `g` that
    /// join one other end to two identical curves. O(b²) for b items.
    ///
    /// With fewer than two items, the result is `false`. Else for each item A from the head except the last one, and
    /// each later item B: A and B have active bonds and pairs (+52 is 0), d nodes of one type (a COINCIDENT or a
    /// TANGENT), and bonds that support a t node ([`Self::supports_t_node`]). Their t nodes are not `t_identical`
    /// (a bond with no t node counts as not identical), and their other ends are one class C. The curves of the two
    /// bonds are the same node, or they have one identity class (+144, more than 0) and are not fixed or have
    /// identical geometries. Then, if C is a point class (512) or the other class of B is a line class (1025), and
    /// `equal_t_chirality_ok(A, B)` is `true`, the original calls `make_equal_t(A, B)`.
    ///
    /// # Panics
    ///
    /// At the call of `DCM2_imply_equal_t::make_equal_t` (0xb09830). For two fixed curves: `DCM2_geometry::identical`
    /// has no port here. For the panics of [`Self::equal_t_chirality_ok`].
    fn imply_from_identity(&self, g: Id<GNode>) -> bool {
        let class = self
            .own_type_class(g)
            .expect("DCM2_imply_equal_t::imply_from_identity (0xb099d0) of a node with a type class");
        let items = self.type_classes.class(class).items.clone();
        if items.len() < 2 {
            return false;
        }
        let active = |s: &Self, h: Id<Bond>| {
            let pair = s.bonds[h].pair.expect("a bond of a d node has a pair");
            !s.bonds[h].passive && !s.bonds[pair].passive
        };
        for (i, &a) in items[..items.len() - 1].iter().enumerate() {
            let v6 = self.type_classes.items[a].bond;
            let kind = self.d_nodes[self.bonds[v6].d_node].kind.0;
            if !active(self, v6) || !matches!(kind, COINCIDENT | TANGENT) {
                continue;
            }
            let v29 = self.partner_class(a);
            if !self.supports_t_node(v6) {
                continue;
            }
            let t30 = self.bonds[v6].t_node;
            for &b in &items[i + 1..] {
                let bond = self.type_classes.items[b].bond;
                if !active(self, bond) || self.d_nodes[self.bonds[bond].d_node].kind.0 != kind {
                    continue;
                }
                if !self.supports_t_node(bond) {
                    continue;
                }
                if let (Some(x), Some(y)) = (t30, self.bonds[bond].t_node)
                    && self.t_identical(x, y)
                {
                    continue;
                }
                let v17 = self.partner_class(b);
                if v29 != v17 {
                    continue;
                }
                let (g18, g19) = (self.bonds[bond].g_node, self.bonds[v6].g_node);
                if g19 != g18 {
                    let fixed = |x: Id<GNode>| self.g_nodes[x].fixed.0 == 0;
                    if fixed(g19) && fixed(g18) {
                        t_node_stop(
                            "DCM2_geometry::identical of two fixed curves in DCM2_imply_equal_t::imply_from_identity",
                            0xb0_99d0,
                        );
                    }
                    let identity = self.g_nodes[g19].identity_class;
                    if identity <= 0 || identity != self.g_nodes[g18].identity_class {
                        continue;
                    }
                }
                let point = self.type_classes.class(v29).kind() == GComp::POSITION;
                if (point || self.type_classes.class(v17).kind() == GComp::LINE) && self.equal_t_chirality_ok(v6, bond)
                {
                    t_node_stop(
                        "DCM2_imply_equal_t::make_equal_t of DCM2_imply_equal_t::imply_from_identity",
                        0xb0_9830,
                    );
                }
            }
        }
        false
    }

    /// `DCM2_imply_equal_t::imply_from_singular_tangents(g)` (0xb09d50): the equal t values of a COINCIDENT of a point
    /// and a TANGENT at that point, both on `g`. O(b²) for b items of the class of `g`.
    ///
    /// For each COINCIDENT item A of the class of `g` from the head that is active for the rules
    /// ([`Self::active_for_rules`]), has no bit 18 (+296), goes to a point class P (512), supports a t node, and is
    /// not on a discontinuity in parallel with a dependence ([`Self::on_discontinuity`]): each TANGENT item B of the
    /// class with the same tests (and `parametrics_locally_coincident` false) and a COINCIDENT bond H of the class of
    /// the pair of B to P (`coi_po_in_same_chirality(P, pair of B, false)`,
    /// [`Self::coi_po_in_same_chirality`]). Unless the two t nodes are fixed or `t_identical`, and if
    /// `equal_t_chirality_ok(A, B)`, the satisfied tests of the d nodes of A, B, and H (slot 126, `satisfied_cached`),
    /// and `excluded_case(A, B)` allow it, the original calls `make_equal_t(A, B)`.
    ///
    /// # Panics
    ///
    /// After a pass of `equal_t_chirality_ok`: the satisfied tests (`satisfied_cached` of three d nodes, the value of
    /// a t node, and `value_equal_to`), `excluded_case`, and `make_equal_t` (0xb09830) have no port. For the panics
    /// of the called tests.
    fn imply_from_singular_tangents(&self, g: Id<GNode>) -> bool {
        let class = self
            .own_type_class(g)
            .expect("DCM2_imply_equal_t::imply_from_singular_tangents (0xb09d50) of a node with a type class");
        let items = &self.type_classes.class(class).items;
        let usable = |s: &Self, t: Id<crate::system::type_classes::TcItem>, kind: i32| {
            let h = s.type_classes.items[t].bond;
            let d = s.bonds[h].d_node;
            s.d_nodes[d].kind.0 == kind && s.active_for_rules(d) && s.d_nodes[d].flags & D_BIT_18 == 0
        };
        for &a in items {
            if !usable(self, a, COINCIDENT) {
                continue;
            }
            let h43 = self.type_classes.items[a].bond;
            let d7 = self.bonds[h43].d_node;
            let v10 = self.partner_class(a);
            if self.type_classes.class(v10).kind() != GComp::POSITION
                || !self.supports_t_node(h43)
                || (self.on_discontinuity(h43) && self.in_parallel_with_dependence(d7))
            {
                continue;
            }
            for &b in items {
                if !usable(self, b, TANGENT) {
                    continue;
                }
                let h45 = self.type_classes.items[b].bond;
                let d14 = self.bonds[h45].d_node;
                if !self.supports_t_node(h45)
                    || (self.on_discontinuity(h45) && self.in_parallel_with_dependence(d14))
                    || self.parametrics_locally_coincident(d14)
                {
                    continue;
                }
                let pair = self.bonds[h45].pair.expect("a bond of a d node has a pair");
                if self.coi_po_in_same_chirality(v10, pair, false).is_none() {
                    continue;
                }
                let (t47, t23) = (self.bonds[h43].t_node, self.bonds[h45].t_node);
                if let (Some(x), Some(y)) = (t47, t23) {
                    let fixed = |t: Id<GNode>| self.g_nodes[t].fixed.0 == 0;
                    if (fixed(x) && fixed(y)) || self.t_identical(x, y) {
                        continue;
                    }
                }
                if self.equal_t_chirality_ok(h43, h45) {
                    t_node_stop(
                        "the satisfied tests and make_equal_t of DCM2_imply_equal_t::imply_from_singular_tangents",
                        0xb0_9d50,
                    );
                }
            }
        }
        false
    }

    /// `DCM2_t_node_occ_base::parametrics_locally_coincident(d)` (0xb05520) of the d node `d`: `false` unless `d` is a
    /// TANGENT of two splines (the type 5 at the two bonds). O(1).
    ///
    /// # Panics
    ///
    /// For a TANGENT of two splines: the compare of three points of the two splines near the parameter (0xb04b50)
    /// has no port.
    fn parametrics_locally_coincident(&self, d: Id<crate::system::nodes::DNode>) -> bool {
        if self.d_nodes[d].kind.0 != TANGENT {
            return false;
        }
        let h = self.d_nodes[d].bonds[0];
        let spline = |g: Id<GNode>| self.geometry(g).kind == crate::model::kinds::GeometryKind::SPLINE;
        if spline(self.bonds[h].g_node) && spline(self.other_node(h)) {
            t_node_stop(
                "the points of two splines of DCM2_t_node_occ_base::parametrics_locally_coincident",
                0xb0_4b50,
            );
        }
        false
    }

    /// `DCM2_imply_equal_t::imply_from_tangents(g)` (0xb0a250): the COINCIDENT of a circle to a point on `g` that a
    /// TANGENT of a line to `g` and to the circle implies. O(b³) for b items of the classes.
    ///
    /// For each TANGENT item A of the class V2 of `g` from the head that is active for the rules, has no bit 18, and
    /// goes to a line class L (1025): each COINCIDENT item B of V2 with the same tests whose bond has an equal
    /// parameter (`DCM2_h_node::equal_parameter`, 0x85a9c0: two `t_identical` t nodes) and whose curve is the curve of
    /// A (or two identical curves that are not fixed). Then each COINCIDENT item C of L with the same tests to a circle
    /// class K (514): if K is COINCIDENT to the class at the other end of B (slot 32), and K has no TANGENT to V2
    /// (`constrained(V2, 7, false, false, true)`), and `parametric_locally_coi_to_circle` is `false`, the original
    /// makes the COINCIDENT of the circle and the point and calls `make_equal_t`.
    ///
    /// # Panics
    ///
    /// At the call of `DCM2_t_node_occ_base::parametric_locally_coi_to_circle` (0xb07f00, no port). For two different
    /// curves that are not fixed (`parametrics_identical`). For the panics of [`Self::class_constrained`].
    fn imply_from_tangents(&self, g: Id<GNode>) -> bool {
        let v2 = self
            .own_type_class(g)
            .expect("DCM2_imply_equal_t::imply_from_tangents (0xb0a250) of a node with a type class");
        let usable = |s: &Self, t: Id<crate::system::type_classes::TcItem>, kind: i32| {
            let d = s.bonds[s.type_classes.items[t].bond].d_node;
            s.d_nodes[d].kind.0 == kind && s.active_for_rules(d) && s.d_nodes[d].flags & D_BIT_18 == 0
        };
        let items = &self.type_classes.class(v2).items;
        for &a in items {
            if !usable(self, a, TANGENT) {
                continue;
            }
            let v9 = self.partner_class(a);
            if self.type_classes.class(v9).kind() != GComp::LINE {
                continue;
            }
            let ha = self.type_classes.items[a].bond;
            for &b in items {
                if !usable(self, b, COINCIDENT) {
                    continue;
                }
                let hb = self.type_classes.items[b].bond;
                let equal = match (self.bonds[ha].t_node, self.bonds[hb].t_node) {
                    (Some(x), Some(y)) => self.t_identical(x, y),
                    _ => false,
                };
                if !equal {
                    continue;
                }
                let v38 = self.partner_class(b);
                let (g15, g16) = (self.bonds[hb].g_node, self.bonds[ha].g_node);
                let fixed = |x: Id<GNode>| self.g_nodes[x].fixed.0 == 0;
                if g15 != g16 && fixed(g16) && fixed(g15) && !self.parametrics_identical(g16, g15) {
                    continue;
                }
                for &c in &self.type_classes.class(v9).items {
                    if !usable(self, c, COINCIDENT) {
                        continue;
                    }
                    let v24 = self.partner_class(c);
                    if self.type_classes.class(v24).kind() != CIRCLE {
                        continue;
                    }
                    if self.coincident_bond(v24, v38, false).is_none() {
                        continue;
                    }
                    if self.class_constrained(v24, v2, TANGENT, false, false).is_some() {
                        continue;
                    }
                    t_node_stop(
                        "DCM2_t_node_occ_base::parametric_locally_coi_to_circle of DCM2_imply_equal_t::imply_from_tangents",
                        0xb0_7f00,
                    );
                }
            }
        }
        false
    }
}
