//! The prune rules of the t values at the decompiled lines 1793 and 1794 of `prune_overconstrained` (task N02):
//! `DCM2_prune_rigid_spline_teds` (0xb0b280) and `DCM2_prune_t_values` (0xb0d120, `DCM2_equal_t_occ::prune`,
//! 0xb0cf70).
//!
//! Measured with `gdb` in the feat session of the seed 1: 80 calls of each rule, 48 calls of
//! `prune_equal_derivatives` with 24 calls of `DCM2_curve_end_constraints::prune`, 48 calls of `prune_triangles`, and
//! no call of `prune_offsets` or of `find_curve_join`.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::system::nodes::{Bond, GNode};
use crate::system::type_classes::{FcState, GComp, TypeClass};
use crate::system::{Partition, System};

/// The verify state +532 of a value g node with a contradiction
const CONTRADICTED: i32 = 5;
/// The verify state +532 after a fixed end gave the fixed value
const FIXED_END: i32 = 3;

/// A `DCM2_curve_join_end` (0x60 bytes) of `DCM2_curve_end_constraints`: the class of the curve (+8), the t value
/// (+16), and the bond of each `DCM2_cje_d_type` (+24 thru +88). The partner end (+0) is null in these constraints.
struct CurveJoinEnd {
    /// The class of the curve of the t value (`DCM2_g_node::type_class` of +568)
    class: Option<Id<TypeClass>>,
    /// The t value
    value: Id<GNode>,
    /// The bonds of the slots 0 thru 8: 0 a COINCIDENT, 1 the TANGENT of a line, 3 a TANGENT, and 4 thru 8 the ted
    /// star d node types 73 thru 77
    bonds: [Option<Id<Bond>>; 9],
}

/// `DCM2_curve_join_end::cje_d_type(type)` (0xaed6b0): 3 for a TANGENT (7), 4 thru 8 for the types 73 thru 77, and 0
/// for each other type. O(1).
const fn cje_d_type(kind: i32) -> usize {
    match kind {
        7 => 3,
        73 => 4,
        74 => 5,
        75 => 6,
        76 => 7,
        77 => 8,
        _ => 0,
    }
}

impl<F: Application> System<F> {
    /// `DCM2_prune_rigid_spline_teds(system)` (0xb0b280, decompiled line 1793 of `prune_overconstrained`) of the
    /// partition `p`. O(c·m) in the spline classes and their members.
    ///
    /// The rule acts with the type classes ([`Self::use_type_classes`]) and t nodes. It walks the classes of the spline
    /// table (the index 6) of the active tt from the head, and each class with members and with no contradiction gets
    /// `DCM2_type_class::collect_sets(&S, &M, false)` (0xb3c410): each set of the members with its first member.
    /// Each pair of a rigid set (10) or a scalable set (7) with its spline S:
    ///
    /// 1. A spline with no limits (slot 59 `spline_g_node_data`, then slot 70 `has_limits` of its geometry, and slot
    ///    66) does nothing. With the limits hi and lo (slot 66 gives hi first): P′(hi) and P′(lo) of slot 61
    ///    (`transformed`, the side 2).
    /// 2. `DCM2_parallel(P′, S)` (0x5c0030): A > |P′ × D| with D the direction of S (slot 172 with `(true, true)`)
    ///    and A the angular resolution (+96). With neither end tangent parallel, the pair does nothing.
    /// 3. Else `DCM2_aligned` (0x5c0080) gives the signs of the two ends, and the walk of the members of the class
    ///    prunes each `TANGENT_DIRECTION` ted star d node of a fixed t node at an end whose value has the alignment of
    ///    the end.
    ///
    /// With no such pair, the rule changes nothing and gives `false`.
    ///
    /// Measured with `gdb` in the feat session of the seed 1: 80 calls of the rule, 8 pairs with limits and the
    /// parallel tests, and no walk of step 3.
    ///
    /// # Panics
    ///
    /// For an end tangent that is parallel to the direction of its spline: the walk of the ted stars of step 3
    /// (`DCM2_aligned`, `relative_alignment_sign`, the fixed values of the classes, and the prune) has no port.
    pub(crate) fn prune_rigid_spline_teds(&self, p: Id<Partition>) -> bool {
        if !self.use_type_classes() || !self.use_t_nodes(p) {
            return false;
        }
        let tt = self.active_tt(p);
        let index = GComp::SPLINE.index().expect("the spline table has an index");
        for c in self.type_classes.classes_of(p, tt, index) {
            let class = self.type_classes.class(c);
            if class.members.is_empty() || class.includes_contradiction() {
                continue;
            }
            let mut sets: Vec<Id<GNode>> = Vec::new();
            for &m in &class.members {
                let Some(set) = self.my_set(m) else {
                    continue;
                };
                if sets.contains(&set) {
                    continue;
                }
                sets.push(set);
                if matches!(self.geometry(set).kind.0, 7 | 10) && self.end_tangent_parallel(m) {
                    super::t_node_stop(
                        "the ted stars of a spline with an end tangent parallel to its direction in a rigid or a \
                         scalable set in DCM2_prune_rigid_spline_teds",
                        0xb0_b280,
                    );
                }
            }
        }
        false
    }

    /// Steps 1 and 2 of [`Self::prune_rigid_spline_teds`] for the spline `g`: `true` if the spline has limits and
    /// `DCM2_parallel` (0x5c0030) of P′(hi) or of P′(lo) is `true`. O(p²) in the degree of the spline.
    fn end_tangent_parallel(&self, g: Id<GNode>) -> bool {
        let b = self.bond_geometry(g);
        let limits = b.spline_limits();
        if !limits.limited {
            return false;
        }
        let globals = self.bond_globals();
        let direction = b.spline_direction(&globals.view, true, true);
        let parallel = |t: f64| {
            let tangent = b.spline_evaluator(&globals.view, t, true, 2).first;
            globals.angular > tangent.cross(direction).abs()
        };
        parallel(limits.hi) || parallel(limits.lo)
    }

    /// `DCM2_prune_t_values(system)` (0xb0d120, decompiled line 1794 of `prune_overconstrained`) of the partition `p`:
    /// `DCM2_equal_t_occ::prune()` (0xb0cf70) on the unknown list (+56). The result is the byte +28 of the rule: `true`
    /// if a prune of the equal derivatives acted. O(n·b) in the n nodes of the unknown list and their bonds.
    ///
    /// An empty list gives `false`. Else two walks of the live list from the head:
    ///
    /// 1. Each t value (slot 287) gets slot 372 (`verify`). A value with no contradiction (the state +532 is not 5)
    ///    whose type class is new in the flagged nodes gets `prune_equal_derivatives` (0xb07b80,
    ///    [`Self::prune_equal_derivatives`]).
    /// 2. Each t value gets slot 372 again. A value with no contradiction gets `prune_triangles` (0xb0c8c0,
    ///    [`Self::prune_triangles`]), and `prune_offsets(V, W)` (0xb06f80) for each active bond whose other end is a
    ///    t value W.
    ///
    /// # Panics
    ///
    /// For `prune_offsets` (no port: `find_offset_pair`, 0xb06dc0, and the prune of a t star), for a t value with no
    /// type class, and for the panics of the callees.
    pub(crate) fn prune_t_values(&mut self, p: Id<Partition>) -> bool {
        let unknown = self.partitions[p].unknown;
        if self.g_lists[unknown].is_empty() {
            return false;
        }
        let mut result = false;
        let mut flagged: HashSet<Id<TypeClass>> = HashSet::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if self.t_value_g_node(g).is_none() {
                continue;
            }
            self.verify_value_g_node(g);
            if self.value_state(g) == CONTRADICTED {
                continue;
            }
            let class = self
                .own_type_class(g)
                .expect("DCM2_g_node::type_class (0xb39120) of a t value in DCM2_equal_t_occ::prune");
            if flagged.insert(class) && self.prune_equal_derivatives(class) {
                result = true;
            }
        }
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if self.t_value_g_node(g).is_none() {
                continue;
            }
            self.verify_value_g_node(g);
            if self.value_state(g) == CONTRADICTED {
                continue;
            }
            self.prune_triangles(g);
            for h in self.active_bonds(g) {
                if self.t_value_g_node(self.other_node(h)).is_some() {
                    super::t_node_stop(
                        "DCM2_equal_t_occ::prune_offsets (find_offset_pair and the prune of a t star) of two t values",
                        0xb0_6f80,
                    );
                }
            }
        }
        result
    }

    /// The verify state (+532) of the value `v`. O(1).
    fn value_state(&self, v: Id<GNode>) -> i32 {
        self.value_node(v).expect("a value g node has its data").state
    }

    /// `DCM2_equal_t_occ::prune_equal_derivatives(class)` (0xb07b80) of the class `class` of a t value. O(m·b) in the
    /// members of the class and their bonds.
    ///
    /// 1. `DCM2_curve_join_constraints::collect_from(class)` ([`Self::curve_join_collect_from`]), which stops at the
    ///    first curve join; with no join, no prune.
    /// 2. `DCM2_curve_end_constraints::collect_from(class)` (0xaf0d80, [`Self::curve_end_collect_from`]), and with a
    ///    curve end, `DCM2_curve_end_constraints::prune` (0xaf1160, [`Self::curve_end_prune`]).
    ///
    /// # Panics
    ///
    /// At the first curve join, and for the panics of the collect and of the prune.
    fn prune_equal_derivatives(&mut self, class: Id<TypeClass>) -> bool {
        if self.curve_join_collect_from(class) {
            super::t_node_stop(
                "DCM2_curve_join_constraints::prune of the curve joins of a t value",
                0xae_ef10,
            );
        }
        let ends = self.curve_end_collect_from(class);
        !ends.is_empty() && self.curve_end_prune(&ends)
    }

    /// `DCM2_curve_end_constraints::collect_from(class)` (0xaf0d80) of the class `class` of a t value: the curve ends
    /// (`DCM2_curve_join_end`, 0x60 bytes) in the sequence of their pushes. O(m·b) in the members of the class and
    /// their bonds.
    ///
    /// For each member M of the class from the head that is a t node (slot 279), each active bond of M (the count
    /// read at each step): a d node of the type 71 (a t star d node) gives `collect_end_from_t_value(M)` (0xaf0a90),
    /// and a d node of the types 73 thru 77 (a ted star d node) gives `collect_end_from_equal_derivative` (0xaf0be0)
    /// of the bond of the curve of its ted star.
    ///
    /// - `collect_end_from_t_value(T)`: with B the bond of T (+528) and P its pair bond, a COINCIDENT B whose class
    ///   of P (`DCM2_h_node::type_class`) is a fixed (`fc_state` 3) point class (512) goes to the slot 0 of the end
    ///   of the t value of T, and a TANGENT B whose class of P is a line class (1025) that is fixed or has a fixed
    ///   direction class (`DCM2_type_class::type_class(1)`) goes to the slot 1.
    /// - `collect_end_from_equal_derivative(h)`: if the class C of the value of the ted star is in the state 3, or
    ///   the first member of C is a value g node (slot 281) whose verify state after slot 372 (`verify`) is 3, `h`
    ///   goes to the slot of its type (`cje_d_type`, 0xaed6b0) of the end of the t value of the t node of the star.
    ///
    /// `get_curve_join_end(V)` (0xaf0910) finds the end of the t value V, or pushes a new end with the class of the
    /// curve of V (+568).
    ///
    /// # Panics
    ///
    /// For a t node with no bond or no t value, for a bond with no type class, and for the panics of the verify.
    fn curve_end_collect_from(&mut self, class: Id<TypeClass>) -> Vec<CurveJoinEnd> {
        let mut ends: Vec<CurveJoinEnd> = Vec::new();
        let members = self.type_classes.class(class).members.clone();
        for m in members {
            if self.g_nodes[m].t_node.is_none() {
                continue;
            }
            let mut k = 0;
            loop {
                let bonds = self.active_bonds(m);
                let Some(&h) = bonds.get(k) else {
                    break;
                };
                k += 1;
                let d = self.bonds[h].d_node;
                let found = match self.d_nodes[d].kind.0 {
                    71 => self.t_value_curve_end(m),
                    73..=77 => {
                        let s = self
                            .ted_star_of(d)
                            .expect("DCM2_ted_star_d_node::ted_star of an equal derivative bond");
                        self.equal_derivative_curve_end(s)
                    }
                    _ => None,
                };
                if let Some((value, slot, bond)) = found {
                    let value = value.expect("get_curve_join_end (0xaf0910) of a t node with a t value");
                    let index = match ends.iter().position(|e| e.value == value) {
                        Some(i) => i,
                        None => {
                            let curve = self
                                .value_node(value)
                                .and_then(|data| data.curve)
                                .expect("a t value has its curve");
                            ends.push(CurveJoinEnd {
                                class: self.own_type_class(curve),
                                value,
                                bonds: [None; 9],
                            });
                            ends.len() - 1
                        }
                    };
                    ends[index].bonds[slot] = Some(bond);
                }
            }
        }
        ends
    }

    /// The test of `DCM2_curve_end_constraints::collect_end_from_t_value(T)` (0xaf0a90) of the t node `t`: the t
    /// value of `t` (`my_t_value`), the slot, and the bond of `t` if the bond gives a curve end. O(m·b) for the t
    /// value.
    ///
    /// # Panics
    ///
    /// For a t node with no bond, and for a pair bond with no type class (the original reads a null class).
    fn t_value_curve_end(&self, t: Id<GNode>) -> Option<(Option<Id<GNode>>, usize, Id<Bond>)> {
        let h = self.g_nodes[t]
            .t_node
            .as_deref()
            .and_then(|data| data.bond)
            .expect("collect_end_from_t_value (0xaf0a90) of a t node with its bond");
        let kind = self.d_nodes[self.bonds[h].d_node].kind.0;
        if kind != super::occ::COINCIDENT && kind != super::occ::TANGENT {
            return None;
        }
        let pair = self.bonds[h].pair.expect("a bond of a d node has its pair");
        let class = self.pair_bond_class(pair);
        let c = self.type_classes.class(class);
        let fixed = |s: &Self, x: Id<TypeClass>| s.type_classes.class(x).state == FcState::Fixed;
        let end = if kind == super::occ::COINCIDENT {
            c.state == FcState::Fixed && c.kind() == GComp::POSITION
        } else {
            c.kind() == GComp::LINE
                && (fixed(self, class)
                    || fixed(
                        self,
                        self.direction_class_of(class)
                            .expect("DCM2_type_class::type_class(1) of a line class"),
                    ))
        };
        let slot = usize::from(kind == super::occ::TANGENT);
        end.then(|| (self.my_t_value(t), slot, h))
    }

    /// `DCM2_curve_end_constraints::prune()` (0xaf1160) of the curve ends `ends`. The result is `true` if a d node was
    /// pruned. O(e·i) in the ends and the bond items of the classes.
    ///
    /// The walk reads the ends from the newest push (the stack +1032 grows downward). With the slots 0 (COINCIDENT),
    /// 1 (the TANGENT of a line), 4 (73), 6 (75), 7 (76), and 8 (77) of an end:
    ///
    /// - The slots 1 and 4: slot 47 of the class of the pair bond of the slot 1 (`mutual_coincident(curve class, 512,
    ///   null, true)`, [`Self::mutual_coincident_classes`]) with no class ends the work on the end. Else the argument
    ///   of the fixed direction of the line (`fixed_scalar_value(1)`) and the fixed value of the slot 4 are compared
    ///   with A in the range of ±π/2, and a match prunes the d node of the slot 1 (`prune_with_t_nodes(7, PRUNED)`)
    ///   if it has no bit 1 of +296 and is not in parallel with a dependence.
    /// - The slots 4 and 7: the fixed value of the slot 4 and the argument of the fixed vector of the slot 7, and a
    ///   match prunes the ted star of the slot 4 (`DCM2_curve_join_end::prune`, 0xaed410).
    /// - The slots 6, 7, and 8: the fixed curvature against the curvature of the two fixed vectors, and a match prunes
    ///   the ted star of the slot 6 (0xaed360).
    /// - Each other combination only writes "Missing curve_end_constraints case" to the debug stream of the system
    ///   (+2696, slot 14), which has no callback.
    ///
    /// Measured with `gdb` in the feat session of the seed 1: 24 calls, and no end with the slots 1 and 4.
    ///
    /// # Panics
    ///
    /// For an end with the slot 7 or 8 (the fixed vectors of a vector value, task N02 group 2), and for the compare of
    /// the slots 1 and 4 (`fixed_scalar_value` of the fixed classes and of the line).
    fn curve_end_prune(&self, ends: &[CurveJoinEnd]) -> bool {
        for e in ends.iter().rev() {
            if e.bonds[7].is_some() || e.bonds[8].is_some() {
                super::t_node_stop(
                    "fixed_vec_2d_value of the vector values of a curve end in DCM2_curve_end_constraints::prune",
                    0xaf_1060,
                );
            }
            let (Some(line), Some(_)) = (e.bonds[1], e.bonds[4]) else {
                continue;
            };
            let pair = self.bonds[line].pair.expect("a bond of a d node has its pair");
            let class = self.pair_bond_class(pair);
            let curve = e.class.expect("DCM2_curve_join_end of a curve with a type class");
            if self
                .mutual_coincident_classes(class, curve, GComp::POSITION, true)
                .is_empty()
            {
                continue;
            }
            super::t_node_stop(
                "the compare of the line tangent and the tangent direction of a curve end (fixed_scalar_value) in \
                 DCM2_curve_end_constraints::prune",
                0xaf_1160,
            );
        }
        false
    }

    /// `DCM2_h_node::type_class()` (0x61ef70) of the bond `h` in the active tt of its partition. O(1).
    ///
    /// # Panics
    ///
    /// For a bond with no type class.
    fn pair_bond_class(&self, h: Id<Bond>) -> Id<TypeClass> {
        let tt = self.active_tt(self.partition_of(self.bonds[h].g_node));
        self.bond_type_class(h, tt)
            .expect("DCM2_h_node::type_class of a bond of a curve end")
    }

    /// The test of `DCM2_curve_end_constraints::collect_end_from_equal_derivative(h)` (0xaf0be0) of the ted star `s`
    /// with h the bond of its curve (`h_my_parametric`, the first bond of the second star d node): the t value of
    /// the t node of `s`, the slot of the type of the d node of h (`cje_d_type`), and h, if the value of `s` gives a
    /// curve end. O(b) for the verify.
    ///
    /// # Panics
    ///
    /// For a value with no type class, and for the panics of the verify.
    fn equal_derivative_curve_end(&mut self, s: Id<GNode>) -> Option<(Option<Id<GNode>>, usize, Id<Bond>)> {
        let second = self.star_data_of(s).d_nodes[1].expect("a ted star has three star d nodes");
        let h = self.d_nodes[second].bonds[0];
        let t = self.gact_node(s);
        let value = self.my_t_value(t);
        let slot = cje_d_type(self.d_nodes[second].kind.0);
        let v = self.star_third_node(s);
        let class = self
            .own_type_class(v)
            .expect("DCM2_g_node::type_class of the value of a ted star");
        if self.type_classes.class(class).state == FcState::Fixed {
            return Some((value, slot, h));
        }
        let first = *self
            .type_classes
            .class(class)
            .members
            .first()
            .expect("a type class has its first member");
        self.value_node(first)?;
        self.verify_value_g_node(first);
        (self.value_state(first) == FIXED_END).then_some((value, slot, h))
    }

    /// `DCM2_equal_t_occ::prune_triangles(V)` (0xb0c8c0) of the t value `v`. O(b²) in the active bonds of `v`.
    ///
    /// 1. The stack: each active bond of `v` (from the head) whose other end is a t node T (slot 279) goes onto it,
    ///    but the first T that is fixed (+140 is 0), has a bond (+528), and has a t star (+536) is kept aside. That
    ///    bond goes onto the stack last, thus it is the top.
    /// 2. The walk of the stack from the top: a bond whose t node has a bond B with a d node D of slot 75
    ///    (`fixed_value`, [`Self::d_fixed_value`]) and that is active or within a set (slot 263), or has the bit 1 of
    ///    +296, or is in parallel with a dependence, starts the inner walk of the later items of the stack with the
    ///    same tests. Two d nodes that are not both in parallel with a dependence go to `prune_d_or_ep(B, B2, &h,
    ///    stack)` (0xb0a3d0).
    ///
    /// # Panics
    ///
    /// At the call of `prune_d_or_ep`: it and the prunes of its results have no port.
    fn prune_triangles(&self, v: Id<GNode>) {
        let mut stack: Vec<Id<Bond>> = Vec::new();
        let mut aside: Option<Id<Bond>> = None;
        for h in self.active_bonds(v) {
            let t = self.other_node(h);
            let Some(data) = self.g_nodes[t].t_node.as_deref() else {
                continue;
            };
            let keep = aside.is_none() && self.g_nodes[t].fixed.0 == 0 && data.bond.is_some() && data.star.is_some();
            if keep {
                aside = Some(h);
            } else {
                stack.push(h);
            }
        }
        if let Some(h) = aside {
            stack.push(h);
        }
        // The walk from the top: the item 0 is the newest push.
        let items: Vec<Id<Bond>> = stack.into_iter().rev().collect();
        let usable = |h: Id<Bond>| {
            let t = self.other_node(h);
            let b = self.g_nodes[t].t_node.as_deref()?.bond?;
            let d = self.bonds[b].d_node;
            if !self.d_fixed_value(d) {
                return None;
            }
            let [h1, h2] = self.d_nodes[d].bonds;
            let active = !self.bonds[h1].passive && !self.bonds[h2].passive;
            let joined =
                active || self.within_set(d) || self.d_nodes[d].flags & 2 != 0 || self.in_parallel_with_dependence(d);
            joined.then_some(d)
        };
        for (i, &hi) in items.iter().enumerate() {
            let Some(d) = usable(hi) else {
                continue;
            };
            for &hj in &items[i + 1..] {
                let Some(e) = usable(hj) else {
                    continue;
                };
                if self.in_parallel_with_dependence(d) && self.in_parallel_with_dependence(e) {
                    continue;
                }
                super::t_node_stop(
                    "DCM2_equal_t_occ::prune_d_or_ep of DCM2_equal_t_occ::prune_triangles",
                    0xb0_a3d0,
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::cje_d_type;
    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    #[test]
    fn the_cje_d_types_of_the_tangent_and_the_ted_star_types() {
        let slots = [6, 7, 72, 73, 74, 75, 76, 77, 78].map(cje_d_type);
        assert_eq!(slots, [0, 3, 0, 4, 5, 6, 7, 8, 0]);
    }

    #[test]
    fn the_rules_of_the_t_values_need_t_nodes() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        let p = s.partition_of(g);
        assert!(!s.prune_rigid_spline_teds(p));
        assert!(!s.prune_t_values(p), "an unknown list with no t value");
    }
}
