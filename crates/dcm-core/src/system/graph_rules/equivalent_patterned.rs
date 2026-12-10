//! `DCM2_equivalent_and_patterned(unknown_list, system_dimension_list, patterned)` (0x7f1ea0, decompiled line 834 of
//! `prune_overconstrained`, 0x644410): the identities and the concentric constraints of the ends of the pattern stars
//! that a pattern makes equivalent.
//!
//! Measured with `callgrind` on the 800 `matrix` scenarios of the seeds 0 thru 799 (task C.1md): the function runs in
//! each scenario, and its body (after the PATTERNED count) in 385. `coi_to_centre_from_closed_value_1` (0x7f1b10) runs
//! in 385, and its propagation (0x7f16b0) in 203. The makes at 0x7f2832 (the seed 688), 0x7f294e (7 scenarios),
//! 0x7f2b4e (2), 0x7f2b9a (2), and 0x7f2d9c (the seed 91), the status 2 of the perpendicular linear case (0x7f29fd, 3),
//! and the prunes of slot 58 (0x7f2b00, 0x7f2bae) run. The makes at 0x7f21f2, 0x7f23f5, 0x7f25a1, 0x7f2726, 0x7f2c52,
//! and 0x7f2d37 get no hit.

use std::collections::{HashMap, HashSet};

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::model::status::NodeStatus;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::pattern_star::PATTERN_STAR_D;
use crate::system::patterns::{PatternTree, only_circles};
use crate::system::type_classes::GComp;
use crate::system::zero_triangles::D_IDENTITY;
use crate::system::{Partition, System};

/// The status `NOT_RESOLVABLE` of `DCM2_node_status`.
const NOT_RESOLVABLE: i32 = 2;

/// `true` for a point, a circle, or a fixed-radius circle: the types 0, 2, and 12 (`(t & ~2) == 0 || t == 12`).
fn point_or_circle(kind: GeometryKind) -> bool {
    kind.0 & !2 == 0 || kind == GeometryKind::FIXED_RADIUS_CIRCLE
}

/// `true` for a circle or a fixed-radius circle: the types 2 and 12.
fn circle(kind: GeometryKind) -> bool {
    kind == GeometryKind::CIRCLE || kind == GeometryKind::FIXED_RADIUS_CIRCLE
}

impl<F: Application> System<F> {
    /// `DCM2_equivalent_and_patterned(unknown_list, system_dimension_list, patterned)` (0x7f1ea0) of the partition
    /// `p`. The result is `true` if the rule makes a d node that starts the rules again. O(d · n + t²) for d star d
    /// nodes, n nodes of the walks, and t nodes of a pattern tree.
    ///
    /// 1. The PATTERNED count (global data +80) 0, or an empty system dimension list D, gives `false`.
    /// 2. r = [`Self::coi_to_centre_from_closed_value_1`].
    /// 3. Each d node of D from the head, whose first bond (+120) is not passive and whose type is 42, with G the g
    ///    node of its first bond: [`Self::equivalent_and_lpatterned`] for a linear pattern G (16), and
    ///    [`Self::equivalent_and_cpatterned`] for a circular pattern G (17). Their results go into r.
    /// 4. If the unknown list is not empty, the PATTERNED count is not 0, and the circle count (global data +12) is
    ///    more than 1: [`Self::concentric_circles_of_patterns`]. Its result `true` is the result, else r.
    ///
    /// # Panics
    ///
    /// For the constraint loops, which come with task C.1md. As the callees.
    pub(crate) fn equivalent_and_patterned(&mut self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.patterned == 0 {
            return false;
        }
        let list = self.partitions[p].system_dimensions;
        let ds = nodes_of(&self.d_nodes, &self.d_lists, list);
        if ds.is_empty() {
            return false;
        }
        let mut result = self.coi_to_centre_from_closed_value_1(p);
        for d in ds {
            let first = self.d_nodes[d].bonds[0];
            if self.bonds[first].passive || self.d_nodes[d].kind != PATTERN_STAR_D {
                continue;
            }
            let g = self.bonds[first].g_node;
            match self.geometry(g).kind {
                GeometryKind::LINEAR_PATTERN => result |= self.equivalent_and_lpatterned(p, d, g, list),
                GeometryKind::CIRCULAR_PATTERN => result |= self.equivalent_and_cpatterned(p, d, g, list),
                _ => {}
            }
        }
        let unknown = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        let data = &self.partitions[p].global_data;
        if unknown.is_empty() || data.patterned == 0 || data.circles <= 1 {
            return result;
        }
        self.concentric_circles_of_patterns(p, &unknown, list) || result
    }

    /// The linear branch of [`Self::equivalent_and_patterned`] (decompiled lines 51 thru 175) for the star d node `d`
    /// of the linear pattern node `pattern`. The result is `true` for a make. O(1) plus the makes.
    ///
    /// A is the star gact (slot 282), which must be a line, B the star goth (slot 283), and R the reference.
    ///
    /// - A and B in one identity class (+144, more than 0), A perpendicular to R: with a step (slot 370,
    ///   `value_dimensioned`), no rigid value or a rigid value v with L ≤ |v| (L the linear resolution), and no
    ///   variable value: the status 2 (slot 29) to the pattern, A, B, and R.
    /// - A and B in one identity class, A not perpendicular to R: with no direction class of A, or with slot 36
    ///   (`can_be_merged`) of the direction classes of A and R, and with |`pattern_value(true)`| > L or the geometry of
    ///   A parallel to the geometry of R (`DCM2_geometry::parallel`): slot 58 (`prune(15)`) of `d`, and with A not
    ///   parallel to R (the class +148) and `allowed_implication(A, R)`, the PARALLEL of A and R.
    /// - Else, with A parallel to R and `allowed_implication(A, B)`: the IDENTICAL of A and B, and `prune(15)` of `d`.
    ///
    /// # Panics
    ///
    /// For the constraint loop "equivalent_and_lpatterned" (`collect_constraint_loops(2)`): task C.1md. For a
    /// direction class of A with no direction class of R. As the makes.
    fn equivalent_and_lpatterned(
        &mut self,
        p: Id<Partition>,
        d: Id<DNode>,
        pattern: Id<GNode>,
        list: Id<NodeList<DNode>>,
    ) -> bool {
        let a = self.star_orig_gact(d);
        if self.geometry(a).kind != GeometryKind::LINE {
            return false;
        }
        let b = self.star_orig_goth(d);
        let reference = self.pattern_reference(pattern);
        let linear = self.globals.resolutions.linear;
        let class = self.g_nodes[a].identity_class;
        if class > 0 && class == self.g_nodes[b].identity_class {
            if self.perpendicular(a, reference) {
                if self.pattern_value_dimensioned(pattern) == 0 {
                    return false;
                }
                // `comisd` of L and |v| with `ja` (0x7f29da): a NaN does not skip.
                if self.pattern_rigid_value(pattern).is_some_and(|v| linear > v.abs())
                    || self.pattern_variable_value(pattern)
                {
                    return false;
                }
                for g in [pattern, a, b, reference] {
                    self.set_node_status(g, NOT_RESOLVABLE);
                }
                return false;
            }
            let tt = self.active_tt(p);
            if let Some(da) = self.type_classes.type_class(a, GComp::DIRECTION, tt) {
                let dr = self
                    .type_classes
                    .type_class(reference, GComp::DIRECTION, tt)
                    .expect("slot 36 of DCM2_equivalent_and_patterned (0x7f1ea0) reads the direction class of R");
                let merged = self
                    .can_be_merged(da, dr)
                    .unwrap_or_else(|e| panic!("DCM2_equivalent_and_patterned (0x7f1ea0) stops at {e}"));
                if !merged {
                    return false;
                }
            }
            if !(self.pattern_value(pattern, true).abs() > linear || self.geometry_parallel(a, reference)) {
                return false;
            }
            self.prune_star_d_with(d, NodeStatus::Redundant);
            if self.same_parallel_class(a, reference) || !self.allowed_implication(a, reference) {
                return false;
            }
            self.make_triangle_constraint(a, reference, ConstraintKind::PARALLEL, list);
            return true;
        }
        if !self.same_parallel_class(a, reference) || !self.allowed_implication(a, b) {
            return false;
        }
        assert!(
            !self.collect_constraint_loops(p, 2),
            "the constraint loop \"equivalent_and_lpatterned\" of DCM2_equivalent_and_patterned (0x7f1ea0) comes with \
             task C.1md"
        );
        self.make_identical(p, a, b, list);
        self.prune_star_d_with(d, NodeStatus::Redundant);
        true
    }

    /// The circular branch of [`Self::equivalent_and_patterned`] (decompiled lines 176 thru 415) for the star d node
    /// `d` of the circular pattern node `pattern`. The result is `true` for the result 1 of the original (`LABEL_61`).
    /// O(1) plus the makes.
    ///
    /// A is the star gact (slot 282), B the star goth (slot 283), R the reference, and L and E the linear and the
    /// angular resolutions. For a point or a circle A:
    ///
    /// 1. If A and R and B and R are not concentric (the class +152), and A and B are concentric: with the positions
    ///    of A and of B within L of R (`DCM2_geometries_concentric`) and `allowed_implication(A, R)`, the kind k is
    ///    IDENTICAL for two points and else CONCENTRIC. Without the type classes, or with no
    ///    `causes_tc_contradiction(A, R, k)`, the make of k (A, R) and `prune(15)` of `d`. Else, with m = slot 293
    ///    (`pattern_multiplier(A, B)`), a count +540 of the pattern, and no `equal_multipliers(|m|, 0)`: `prune(14)` of
    ///    `d`, then a CONCENTRIC of A and R if R or A is a circle (A and R not concentric, `allowed_implication`), else
    ///    an IDENTICAL of A and R (not one identity class, `allowed_implication`). The result is `false`.
    /// 2. If A or B is concentric to R: with A and B in one identity class, `prune(15)` of `d` and `false`. Else with
    ///    `allowed_implication(A, B)`: the IDENTICAL of A and B, then `prune(15)` of `d` if A and B are in one
    ///    identity class, and `true`.
    ///
    /// For an ellipse A (3): if A and B are concentric, A and R are not, the pattern has a count, m gives no
    /// `equal_multipliers(m, 0)`, and `allowed_implication(A, R)`: the CONCENTRIC of A and R, and `true` if A and B
    /// are concentric or `allowed_implication(A, B)` is `false`. Else nothing if A and B are concentric or
    /// `allowed_implication(A, B)` is `false`. Then, if A or B is concentric to R, the CONCENTRIC of A and B and
    /// `true`. Else `true` only after the first make.
    ///
    /// # Panics
    ///
    /// For the constraint loop "equivalent_and_cpatterned" (`collect_constraint_loops(2)`): task C.1md. As the makes.
    fn equivalent_and_cpatterned(
        &mut self,
        p: Id<Partition>,
        d: Id<DNode>,
        pattern: Id<GNode>,
        list: Id<NodeList<DNode>>,
    ) -> bool {
        let a = self.star_orig_gact(d);
        let b = self.star_orig_goth(d);
        let reference = self.pattern_reference(pattern);
        let kind = self.geometry(a).kind;
        let count = self.g_nodes[pattern].pattern.as_ref().map_or(0, |node| node.int_540);
        if point_or_circle(kind) {
            if !self.concentric(a, reference) && !self.concentric(b, reference) {
                if !self.concentric(a, b) {
                    return false;
                }
                if self.position_concentric(a, reference)
                    && self.position_concentric(b, reference)
                    && self.allowed_implication(a, reference)
                {
                    let points = kind == GeometryKind::POINT && self.geometry(reference).kind == GeometryKind::POINT;
                    let tt = self.active_tt(p);
                    let contradiction = self.use_type_classes()
                        && if points {
                            self.causes_identical_contradiction(a, reference, tt)
                        } else {
                            self.causes_concentric_contradiction(a, reference, tt)
                        };
                    if !contradiction {
                        if points {
                            self.make_identical(p, a, reference, list);
                        } else {
                            self.make_closed_concentric(p, a, reference, list);
                        }
                        self.prune_star_d_with(d, NodeStatus::Redundant);
                    }
                    return false;
                }
                let m = self.pin_multiplier(d, a, b);
                if count == 0 || self.equal_multipliers(pattern, m.wrapping_abs(), 0) {
                    return false;
                }
                self.prune_star_d_with(d, NodeStatus::Pruned);
                if circle(self.geometry(reference).kind) || circle(kind) {
                    if !self.concentric(a, reference) && self.allowed_implication(a, reference) {
                        self.make_closed_concentric(p, a, reference, list);
                    }
                } else {
                    let class = self.g_nodes[a].identity_class;
                    if (class <= 0 || class != self.g_nodes[reference].identity_class)
                        && self.allowed_implication(a, reference)
                    {
                        self.make_identical(p, a, reference, list);
                    }
                }
                return false;
            }
            let class = self.g_nodes[a].identity_class;
            if class > 0 && class == self.g_nodes[b].identity_class {
                self.prune_star_d_with(d, NodeStatus::Redundant);
                return false;
            }
            if !self.allowed_implication(a, b) {
                return false;
            }
            assert!(
                !self.collect_constraint_loops(p, 2),
                "the constraint loop \"equivalent_and_cpatterned\" of DCM2_equivalent_and_patterned (0x7f1ea0) comes \
                 with task C.1md"
            );
            self.make_identical(p, a, b, list);
            let class = self.g_nodes[a].identity_class;
            if class > 0 && class == self.g_nodes[b].identity_class {
                self.prune_star_d_with(d, NodeStatus::Redundant);
            }
            return true;
        }
        if kind != GeometryKind::ELLIPSE {
            return false;
        }
        let mut allowed = false;
        let first = self.concentric(a, b)
            && !self.concentric(a, reference)
            && count != 0
            && !self.equal_multipliers(pattern, self.pin_multiplier(d, a, b), 0)
            && self.allowed_implication(a, reference);
        if first {
            self.make_closed_concentric(p, a, reference, list);
            if self.concentric(a, b) {
                return true;
            }
            allowed = self.allowed_implication(a, b);
            if !allowed {
                return true;
            }
        } else if self.concentric(a, b) || !self.allowed_implication(a, b) {
            return false;
        }
        if self.concentric(a, reference) || self.concentric(b, reference) {
            self.make_closed_concentric(p, a, b, list);
            return true;
        }
        allowed
    }

    /// The last part of [`Self::equivalent_and_patterned`] (decompiled lines 416 thru 562): the CONCENTRIC of the
    /// reference R of a circular pattern and a circle of its pattern tree. The result is `true` for a make. O(n · t²)
    /// for n nodes and t nodes of a tree.
    ///
    /// For each node of the unknown list with the type 17, a `DCM2_pattern_tree(pattern, true, true, false,
    /// only_circles)`. For each tree node X from the head that is a circle, not concentric to R, with
    /// `allowed_implication(R, X)` and the position of X within L of R (`DCM2_geometries_concentric`): each tree node Y
    /// after X while `mult(X, Y, &m)` is `true`. If m is not 0, Y is a circle, X and Y are not in one identity class
    /// (+144, more than 0), Y is concentric to X, `causes_tc_contradiction(R, X, CONCENTRIC)` is `false` (with the
    /// type classes), and the position of Y is within L of R: the CONCENTRIC of R and X, and the walk goes to the next
    /// X.
    fn concentric_circles_of_patterns(
        &mut self,
        p: Id<Partition>,
        unknown: &[Id<GNode>],
        list: Id<NodeList<DNode>>,
    ) -> bool {
        let use_classes = self.use_type_classes();
        let mut result = false;
        for &g in unknown {
            if self.geometry(g).kind != GeometryKind::CIRCULAR_PATTERN {
                continue;
            }
            let reference = self.pattern_reference(g);
            let tree: PatternTree = self.pattern_tree_with(g, Some(only_circles));
            for i in 0..tree.nodes.len() {
                let x = tree.nodes[i].g;
                if !circle(self.geometry(x).kind)
                    || self.concentric(x, reference)
                    || !self.allowed_implication(reference, x)
                    || !self.position_concentric(x, reference)
                {
                    continue;
                }
                for j in i + 1..tree.nodes.len() {
                    let Some(m) = tree.mult_nodes(i, j, &self.g_nodes) else {
                        break;
                    };
                    let y = tree.nodes[j].g;
                    if m == 0 || !circle(self.geometry(y).kind) {
                        continue;
                    }
                    let class = self.g_nodes[y].identity_class;
                    if class > 0 && class == self.g_nodes[x].identity_class {
                        continue;
                    }
                    if !self.concentric(y, x) {
                        continue;
                    }
                    let tt = self.active_tt(p);
                    if use_classes && self.causes_concentric_contradiction(reference, x, tt) {
                        continue;
                    }
                    if !self.position_concentric(y, reference) {
                        continue;
                    }
                    self.make_closed_concentric(p, reference, x, list);
                    result = true;
                    break;
                }
            }
        }
        result
    }

    /// `DCM2_geometries_concentric(geometry of a, geometry of b, L, E)` (0x5c0580): L > |p − q| for the positions p
    /// of `a` and q of `b` (slot 169 with `true`) and the linear resolution L. O(1).
    fn position_concentric(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let view = self.bond_globals().view;
        let q = self.bond_geometry(b).value(&view);
        let p = self.bond_geometry(a).value(&view);
        self.globals.resolutions.linear > (p - q).length()
    }

    /// `DCM2_pattern_node::rigid_value(&v)` (0x7a06f0): the value of the rigid r nodes of the active radius bonds
    /// (+176) of `pattern` (slot 95), or `None`. O(r).
    ///
    /// The walk stops at the first passive bond. An r node with a variable (+128) or with no rigid bit is skipped. The
    /// first rigid value is v. A later one that differs from v by more than L (the linear resolution) gives `None`.
    pub(super) fn pattern_rigid_value(&self, pattern: Id<GNode>) -> Option<f64> {
        let list = self.g_nodes[pattern].radius_bonds?;
        if self.g_nodes[pattern].radius_bond_counts.0[0] == 0 {
            return None;
        }
        let mut value = None;
        for b in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list) {
            if self.radius_bonds[b].passive {
                break;
            }
            let r = self.radius_bonds[b].r_node;
            if self.r_nodes[r].variable.is_some() || !self.r_nodes[r].rigid {
                continue;
            }
            let v = self.r_solved_value(r);
            match value {
                None => value = Some(v),
                Some(first) => {
                    if (first - v).abs() > self.globals.resolutions.linear {
                        return None;
                    }
                }
            }
        }
        value
    }

    /// `DCM2_pattern_node::variable_value()` (0x7a07c0): `true` if the radius bond list (+176) has one active bond
    /// (+16 is 1) and its r node has a variable (+128). O(1).
    fn pattern_variable_value(&self, pattern: Id<GNode>) -> bool {
        let node = &self.g_nodes[pattern];
        let Some(list) = node.radius_bonds else {
            return false;
        };
        if node.radius_bond_counts.0[0] != 1 {
            return false;
        }
        nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
            .first()
            .is_some_and(|&b| self.r_nodes[self.radius_bonds[b].r_node].variable.is_some())
    }

    /// `coi_to_centre_from_closed_value_1(unknown_list)` (0x7f1b10) of the partition `p`: the IDENTICAL or the
    /// CONCENTRIC of the reference R of a circular pattern and the gact of a pin whose propagation closes. The result
    /// is `true` for a make. O(n · (b + w)) for n nodes and the walks w of the propagation.
    ///
    /// For each node of the unknown list with a circular pattern node C (slot 138), a flag set F and the integers
    /// +48 of the walks: each pin of `store_all_active(42)` of C from the top whose gact A (slot 282) is a point or a
    /// circle with no flag gets [`Self::coi_propagate`] from A with no star and the multiplier 0. With the result
    /// `true` and no stop, the kind k is CONCENTRIC if A or R is a circle (2 or 12), else IDENTICAL. Without the type
    /// classes, or with no `causes_tc_contradiction(A, R, k)`, the make `make_constraint(A, k, R, null, ...)` in the
    /// system dimension list, and the result `true`. At the end of the node, `reset_int` of the unknown list.
    ///
    /// # Panics
    ///
    /// As the makes.
    fn coi_to_centre_from_closed_value_1(&mut self, p: Id<Partition>) -> bool {
        let unknown = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        if unknown.is_empty() {
            return false;
        }
        let use_classes = self.use_type_classes();
        let list = self.partitions[p].system_dimensions;
        let mut result = false;
        for g in unknown {
            if self.geometry(g).kind != GeometryKind::CIRCULAR_PATTERN {
                continue;
            }
            let mut flagged: HashSet<Id<GNode>> = HashSet::new();
            let mut numbers: HashMap<Id<GNode>, i32> = HashMap::new();
            let mut pins = Vec::new();
            self.store_active_bonds_of_kind(g, PATTERN_STAR_D, None, &mut pins);
            for &h in pins.iter().rev() {
                let a = self.star_orig_gact(self.bonds[h].d_node);
                if !point_or_circle(self.geometry(a).kind) || flagged.contains(&a) {
                    continue;
                }
                let mut stop = false;
                if !self.coi_propagate(a, g, &mut flagged, &mut numbers, &mut stop, None, 0) || stop {
                    continue;
                }
                let reference = self.pattern_reference(g);
                let points = !circle(self.geometry(a).kind) && !circle(self.geometry(reference).kind);
                let tt = self.active_tt(p);
                let contradiction = use_classes
                    && if points {
                        self.causes_identical_contradiction(a, reference, tt)
                    } else {
                        self.causes_concentric_contradiction(a, reference, tt)
                    };
                if contradiction {
                    continue;
                }
                if points {
                    self.make_identical(p, a, reference, list);
                } else {
                    self.make_closed_concentric(p, a, reference, list);
                }
                result = true;
            }
        }
        result
    }

    /// `coi_to_centre_from_closed_value_1_propagate(A, F, C, &stop, star, m)` (0x7f16b0): `true` if the pattern stars
    /// of C close around A with the multiplier ±1. O(w) for the nodes and the bonds of the walk.
    ///
    /// The recursion budget of the system (+2672, 1100 for each level) is not ported: a pattern has few levels.
    ///
    /// 1. A concentric to the reference R (the class +152) sets `stop` and gives `false`. The position of A must be
    ///    within L of R (`DCM2_geometries_concentric`), else `false`.
    /// 2. A and each node of `stack_constrained(A, CONCENTRIC)` get the flag F and the integer m.
    /// 3. For each pin h of `store_all_active_from(A, CONCENTRIC, 42)` from the top: the star S (slot 291) is not
    ///    `star`, its third star d node (+544) has C at its first bond and is not the d node of h, and the star
    ///    partner Q of h (slot 277) exists. With n = m + slot 293 (`pattern_multiplier(g of h, Q)`): if Q has an
    ///    integer that is not 0, the result is `true` if the integer differs from n by 1. Else the result of the same
    ///    function on Q with S and n, if it is `true`. A `stop` gives `false` at once.
    #[allow(clippy::too_many_arguments)]
    fn coi_propagate(
        &self,
        a: Id<GNode>,
        pattern: Id<GNode>,
        flagged: &mut HashSet<Id<GNode>>,
        numbers: &mut HashMap<Id<GNode>, i32>,
        stop: &mut bool,
        star: Option<Id<GNode>>,
        m: i32,
    ) -> bool {
        let reference = self.pattern_reference(pattern);
        if self.concentric(a, reference) {
            *stop = true;
            return false;
        }
        if !self.position_concentric(a, reference) {
            return false;
        }
        flagged.insert(a);
        numbers.insert(a, m);
        for x in self.stack_constrained(a, ConstraintKind::CONCENTRIC) {
            flagged.insert(x);
            numbers.insert(x, m);
        }
        let mut pins = Vec::new();
        self.store_active_bonds_from(a, ConstraintKind::CONCENTRIC, PATTERN_STAR_D, &mut pins);
        let mut result = false;
        for &h in pins.iter().rev() {
            let d = self.bonds[h].d_node;
            let s = self.pattern_star_of_d(d);
            if s == star {
                continue;
            }
            let s = s.expect("a pin of 0x7f16b0 has a pattern star");
            let third = self.star_d_nodes(s)[2];
            if self.bonds[self.d_nodes[third].bonds[0]].g_node != pattern || d == third {
                continue;
            }
            let Some(q) = self.pin_partner(h) else {
                continue;
            };
            let n = m.wrapping_add(self.pin_multiplier(d, self.bonds[h].g_node, q));
            let known = numbers.get(&q).copied().unwrap_or(0);
            if known != 0 {
                if (known.wrapping_sub(n).wrapping_add(1)) & !2 == 0 {
                    result = true;
                }
                continue;
            }
            if self.coi_propagate(q, pattern, flagged, numbers, stop, Some(s), n) {
                result = true;
            }
            if *stop {
                return false;
            }
        }
        result
    }

    /// `DCM2_g_node_util::stack_constrained(g, kind, stack)` (0x60e1f0) with `internal_stack_constrained` (0x60da90):
    /// `g` and each node that the active bonds of the type `kind` or the identity bonds (bit 0 of +296) join to `g`,
    /// in the push order (a depth-first walk, each node one time). O(n + b).
    fn stack_constrained(&self, g: Id<GNode>, kind: ConstraintKind) -> Vec<Id<GNode>> {
        let mut flagged = HashSet::from([g]);
        let mut out = vec![g];
        self.stack_constrained_from(g, kind, None, &mut flagged, &mut out);
        out
    }

    /// The walk of [`Self::stack_constrained`] from `g`, without the d node `from`. O(n + b).
    fn stack_constrained_from(
        &self,
        g: Id<GNode>,
        kind: ConstraintKind,
        from: Option<Id<DNode>>,
        flagged: &mut HashSet<Id<GNode>>,
        out: &mut Vec<Id<GNode>>,
    ) {
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(d) == from {
                continue;
            }
            let other = self.other_node(h);
            if flagged.contains(&other) || !(self.d_nodes[d].kind == kind || self.d_nodes[d].flags & D_IDENTITY != 0) {
                continue;
            }
            flagged.insert(other);
            out.push(other);
            self.stack_constrained_from(other, kind, Some(d), flagged, out);
        }
    }

    /// `DCM2_g_node_util::store_all_active_from(g, via, kind, stack)` (0x60e3d0) with
    /// `internal_store_all_active_from` (0x60dc80): the active bonds of the type `kind` of `g` and of each node that
    /// the bonds of the type `via` or the identity bonds (bit 0 of +296) join to `g`, in the push order. A bond to a
    /// node in the identity class of its node (+144, more than 0) is not pushed. O(n + b).
    fn store_active_bonds_from(
        &self,
        g: Id<GNode>,
        via: ConstraintKind,
        kind: ConstraintKind,
        out: &mut Vec<Id<Bond>>,
    ) {
        let mut flagged = HashSet::new();
        self.store_active_bonds_from_walk(g, via, kind, None, &mut flagged, out);
    }

    /// The walk of [`Self::store_active_bonds_from`] from `g`, without the d node `from`. O(n + b).
    fn store_active_bonds_from_walk(
        &self,
        g: Id<GNode>,
        via: ConstraintKind,
        kind: ConstraintKind,
        from: Option<Id<DNode>>,
        flagged: &mut HashSet<Id<GNode>>,
        out: &mut Vec<Id<Bond>>,
    ) {
        if !flagged.insert(g) {
            return;
        }
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(d) == from {
                continue;
            }
            let other = self.other_node(h);
            let t = self.d_nodes[d].kind;
            if t == via || self.d_nodes[d].flags & D_IDENTITY != 0 {
                self.store_active_bonds_from_walk(other, via, kind, Some(d), flagged, out);
            } else if t == kind {
                let class = self.g_nodes[g].identity_class;
                if class <= 0 || class != self.g_nodes[other].identity_class {
                    out.push(h);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::model::view::ApplyState;
    use crate::system::test_app::{Shape, TestApp};

    /// A circular pattern of the fixed point 1 at the origin, with the point 2 at (2, 0), the point 3 at `p3`, the
    /// PATTERNED dimension 20 between the points 2 and 3 with the multiplier 1, and the step r node 21 of `step`.
    /// Return the system, the points 2 and 3, the pattern node, and the PATTERNED d node.
    fn model(p3: [f64; 2], step: f64) -> (System<TestApp>, [Id<GNode>; 2], Id<GNode>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([2.0, 0.0]));
        s.app.shapes.insert(3, Shape::Point(p3));
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app.multipliers.insert(20, 1);
        s.app.dimensions.insert(21, (DType::PatternValue, step));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let pattern = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a circular pattern");
        let d = s
            .add_d3(AppPtr::from_addr(20), g[1], g[2], pattern)
            .expect("the d node");
        s.add_r(AppPtr::from_addr(21), pattern).expect("the step");
        let main = s.main;
        s.initialise_g_node(main, pattern);
        s.prepare_patterned_for_resolve(d, true);
        s.prune_identity(main);
        s.globals.apply_state = ApplyState(1);
        (s, [g[1], g[2]], pattern, d)
    }

    #[test]
    fn the_rigid_value_of_a_pattern_needs_a_rigid_step() {
        let (mut s, _, pattern, _) = model([0.0, 2.0], 0.5);
        assert_eq!(s.pattern_rigid_value(pattern), None);
        assert!(!s.pattern_variable_value(pattern));
        let bond = s.g_nodes[pattern].radius_bonds.expect("the radius bonds");
        let first = nodes_of(&s.radius_bonds, &s.radius_bond_lists, bond)[0];
        let r = s.radius_bonds[first].r_node;
        s.r_nodes[r].rigid = true;
        assert_eq!(s.pattern_rigid_value(pattern), Some(0.5));
    }

    #[test]
    fn a_point_with_no_concentric_bond_is_its_own_concentric_stack() {
        let (s, [a, _], _, _) = model([0.0, 2.0], 0.5);
        assert_eq!(s.stack_constrained(a, ConstraintKind::CONCENTRIC), [a]);
        let mut pins = Vec::new();
        s.store_active_bonds_from(a, ConstraintKind::CONCENTRIC, PATTERN_STAR_D, &mut pins);
        assert_eq!(pins.len(), 1, "the pin of the pattern star of the point 2");
        assert_eq!(s.d_nodes[s.bonds[pins[0]].d_node].kind, PATTERN_STAR_D);
    }

    #[test]
    fn an_end_that_is_not_at_the_centre_gives_no_coincident() {
        let (mut s, _, pattern, _) = model([0.0, 2.0], 0.5);
        let mut flagged = HashSet::new();
        let mut numbers = HashMap::new();
        let mut stop = false;
        let pins = {
            let mut pins = Vec::new();
            s.store_active_bonds_of_kind(pattern, PATTERN_STAR_D, None, &mut pins);
            pins
        };
        let a = s.star_orig_gact(s.bonds[pins[0]].d_node);
        assert!(!s.coi_propagate(a, pattern, &mut flagged, &mut numbers, &mut stop, None, 0));
        assert!(!stop);
        let main = s.main;
        assert!(!s.coi_to_centre_from_closed_value_1(main));
    }

    #[test]
    fn the_kinds_of_the_ends_select_the_branches() {
        assert!(point_or_circle(GeometryKind::POINT));
        assert!(point_or_circle(GeometryKind::CIRCLE));
        assert!(point_or_circle(GeometryKind::FIXED_RADIUS_CIRCLE));
        assert!(!point_or_circle(GeometryKind::LINE));
        assert!(!point_or_circle(GeometryKind::ELLIPSE));
        assert!(circle(GeometryKind::FIXED_RADIUS_CIRCLE));
        assert!(!circle(GeometryKind::POINT));
    }
}
