//! The rules of the equal derivatives with value g nodes (task N02): `DCM2_equal_t_occ::imply_from_equal_derivatives`
//! (0xb0efa0) of `DCM2_imply_more_from_t_nodes` (0xb0f300), with the slots of the value g nodes that it calls.
//!
//! # The walk of the original
//!
//! The rule walks the unknown list (+56) of the partition three times:
//!
//! 1. The list form (0xb0eef0): `merge_equal_curvatures` (0xb078d0) of each circle, and
//!    `imply_equal_direction_on_singular_tangents` (0xb0e9d0) of the class of each point.
//! 2. Each value g node (slot 281) gets slot 372 (`verify`). A node with no contradiction (the verify state +532 is not
//!    5) then gets: for a t value (slot 287), the curve joins of its class (`DCM2_curve_join_constraints`) and
//!    `merge_equal_derivatives` (0xb07650); for a scalar value of the type 73, `imply_equal_t_from_equal_derivatives`
//!    (0xb04dc0).
//! 3. Each value g node gets slot 372 again, and a node with no contradiction gets slot 374 (`imply_equivalences`).
//!
//! The second walk starts at the head and ends at the node before the head of the live list: a node that a rule puts
//! at the head (a new t value of `make_equal_t_value`) is not in it. The third walk starts at the new head.
//!
//! # The curve joins
//!
//! `DCM2_curve_join_constraints::collect_from` (0xaf0710) walks the members of the class of a t value: the COINCIDENT
//! and TANGENT bonds of each t node with a t star, and the equal derivatives of its ted stars. Each collect function
//! calls `find_curve_join` (0xaef410) for a second t value with no contradiction, and that call makes the first join,
//! thus `collect_from` gives `true`, and `DCM2_curve_join_constraints::imply` (0xaf1d70, about 3000 lines with the
//! join classes) follows. Measured with `gdb` in the feat sessions of the seeds 1, 2, 31, 75, 194, and 197:
//! `find_curve_join` is never called. Thus the port has the walks of the collect functions, and the call of
//! `find_curve_join` is a named stop.

use std::collections::HashSet;
use std::f64::consts::PI;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::system::Partition;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::type_classes::{FcState, GComp, TypeClass};
use crate::system::value_nodes::ValueKind;

/// The verify state +532 of a value g node with a contradiction (`mark_contradicted`, 0xb7b290)
const CONTRADICTED: i32 = 5;
/// The verify state +532 after a fixed end gave the fixed value (`DCM2_scalar_value_g_node::verify`, 0x953510)
const FIXED_END: i32 = 3;
/// The verify state +532 after a frozen t node gave the value
const FROZEN_END: i32 = 4;
/// The type `T_VALUE` (71) of the t star d nodes
const T_STAR_TYPE: i32 = 71;
/// The geometry type of a star g node (+24 of the geometry): `imply_equivalences` skips it
const STAR_TYPE: i32 = 15;

/// The stop of `find_curve_join` (0xaef410): the first curve join of a collect function. The join classes and
/// `DCM2_curve_join_constraints::imply` (0xaf1d70) have no port.
///
/// # Panics
///
/// Always.
fn curve_join_stop(what: &str) -> ! {
    super::t_node_stop(
        &format!(
            "DCM2_curve_join_constraints::find_curve_join and imply (0xaf1d70) of the curve joins of a t value in {what}"
        ),
        0xae_f410,
    )
}

impl<F: Application> System<F> {
    /// `DCM2_equal_t_occ::imply_from_equal_derivatives()` (0xb0efa0) of the partition `p`. The result is `true` if a
    /// rule changed the graph. O(n·b²) in the n nodes of the unknown list and the b bonds of a value.
    ///
    /// An empty unknown list gives `false`. Else the three walks of the module doc. Slot 372 (`verify`) runs inside
    /// `DCM2_temp_all_move_transforms` ("imply_from_equal_derivatives (1)" and "(2)",
    /// [`Self::temp_apply_move_transforms`]). The flagged nodes of the second walk hold the classes of the t values
    /// whose curve joins the rule collected: a class gets its collect one time.
    ///
    /// # Panics
    ///
    /// For a value g node with no type class, for the first curve join ([`curve_join_stop`]), and for the panics of
    /// the callees.
    pub(crate) fn imply_from_equal_derivatives(&mut self, p: Id<Partition>) -> bool {
        let unknown = self.partitions[p].unknown;
        let Some(head) = self.g_lists[unknown].head() else {
            return false;
        };
        let mut result = self.imply_equal_derivatives_of_list(unknown);
        let mut flagged: HashSet<Id<TypeClass>> = HashSet::new();
        let mut g = head;
        loop {
            if self.value_node(g).is_some() && self.verified_value(p, g) {
                if self.t_value_g_node(g).is_some() {
                    let class = self
                        .own_type_class(g)
                        .expect("DCM2_g_node::type_class (0xb39120) of a t value in imply_from_equal_derivatives");
                    if flagged.insert(class)
                        && !self.type_classes.class(class).includes_contradiction()
                        && self.curve_join_collect_from(class)
                    {
                        curve_join_stop("imply_from_equal_derivatives (0xb0efa0)");
                    }
                    result |= self.merge_equal_derivatives(g);
                } else if self.is_scalar_value(g)
                    && self.value_dimension_type(g) == ConstraintKind::TANGENT_DIRECTION
                    && self.imply_equal_t_from_equal_derivatives(g)
                {
                    result = true;
                }
            }
            match self.next_in_unknown(g, unknown) {
                Some(next) => g = next,
                None => break,
            }
        }
        let Some(head) = self.g_lists[unknown].head() else {
            return result;
        };
        for g in self.walk_from(head) {
            if self.value_node(g).is_some() && self.verified_value(p, g) {
                result |= self.value_imply_equivalences(g);
            }
        }
        result
    }

    /// The next node of the live unknown list `list` after `g`, or `None` at the head (the end of the walk of
    /// 0xb0efa0). O(1).
    fn next_in_unknown(&self, g: Id<GNode>, list: Id<NodeList<GNode>>) -> Option<Id<GNode>> {
        let next = self.g_nodes[g].links.next()?;
        (Some(next) != self.g_lists[list].head()).then_some(next)
    }

    /// The nodes of the list of `head` from `head` to the node before it. O(n).
    fn walk_from(&self, head: Id<GNode>) -> Vec<Id<GNode>> {
        let mut out = vec![head];
        let mut g = head;
        while let Some(next) = self.g_nodes[g].links.next() {
            if next == head {
                break;
            }
            out.push(next);
            g = next;
        }
        out
    }

    /// Slot 372 (`verify`) of the value `v` inside `DCM2_temp_all_move_transforms(system, …, false)`, then `true` if
    /// the verify state (+532) is not 5. O(b) in the bonds of `v`.
    fn verified_value(&mut self, p: Id<Partition>, v: Id<GNode>) -> bool {
        let applied = self.temp_apply_move_transforms(p);
        self.verify_value_g_node(v);
        let state = self.value_node(v).expect("a value g node has its data").state;
        self.end_temp_move_transforms(p, applied);
        state != CONTRADICTED
    }

    /// Slot 283 (`scalar_value_g_node`) of `g` is not null: a scalar value, a curvature value, or a t value. A vector
    /// value takes the base slot, which gives null. O(1).
    fn is_scalar_value(&self, g: Id<GNode>) -> bool {
        self.value_node(g).is_some_and(|v| v.kind != ValueKind::Vector)
    }

    /// The dimension type (+528) of the value `v`. O(1).
    fn value_dimension_type(&self, v: Id<GNode>) -> ConstraintKind {
        self.value_node(v).expect("a value g node has its data").dimension_type
    }

    /// `DCM2_equal_t_occ::imply_from_equal_derivatives(list)` (0xb0eef0): the walk of the nodes of `list` from the
    /// head. O(n + b) in the nodes and their bonds.
    ///
    /// - A circle (the types 2 and 12) gets `merge_equal_curvatures` (0xb078d0, [`Self::merge_equal_curvatures`]).
    /// - A point (the type 0) gets `imply_equal_direction_on_singular_tangents` (0xb0e9d0) of its class
    ///   (`DCM2_g_node::type_class`, 0xb39120), [`Self::imply_equal_direction_on_singular_tangents`].
    /// - Each other node with a member list (slot 26, a set) gets the same walk of the list.
    ///
    /// # Panics
    ///
    /// For the panics of the callees.
    pub(super) fn imply_equal_derivatives_of_list(&mut self, list: Id<NodeList<GNode>>) -> bool {
        let mut result = false;
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            match self.geometry(g).kind.0 {
                2 | 12 => result |= self.merge_equal_curvatures(g),
                0 => {
                    let class = self.own_type_class(g);
                    result |= self.imply_equal_direction_on_singular_tangents(class);
                }
                _ => {
                    if self.g_nodes[g].app_set.is_some() {
                        let members = self.set_members_list(g);
                        result |= self.imply_equal_derivatives_of_list(members);
                    }
                }
            }
        }
        result
    }

    /// `DCM2_equal_t_occ::merge_equal_curvatures(g)` (0xb078d0) of the circle `g`. The result is `true` if two values
    /// merged. O(b) in the active bonds of `g`, plus the merges.
    ///
    /// The walk of the active bonds of `g` (the first +16 bonds, from the head, the count read at each step) with a d
    /// node of the type 75 (`T_CURVATURE`): the first bond gives V, slot 283 (`scalar_value_g_node`) of the node at
    /// its other end. Each later such bond goes onto a stack, and its value W, if not V, gives slot 369 of V
    /// (`make_equal(W)`, [`Self::value_make_equal`]). Then each d node of the stack from the top gets slot 58
    /// (`prune(14)`, [`Self::prune_d_node`]).
    ///
    /// # Panics
    ///
    /// For the panics of the merge and of the prune.
    fn merge_equal_curvatures(&mut self, g: Id<GNode>) -> bool {
        let mut result = false;
        let mut first: Option<Id<GNode>> = None;
        let mut stack: Vec<Id<Bond>> = Vec::new();
        let mut index = 0;
        let mut h = self.bond_lists[self.g_nodes[g].bonds].head();
        while let Some(bond) = h {
            if index >= self.g_nodes[g].bond_counts.0[0] {
                break;
            }
            index += 1;
            // The merge moves the bonds of the values only, thus the next bond of the circle stays.
            let next = self.bonds[bond].links.next();
            if self.d_nodes[self.bonds[bond].d_node].kind == ConstraintKind::T_CURVATURE {
                let w = self.other_node(bond);
                if let Some(v) = first {
                    stack.push(bond);
                    if w != v {
                        self.value_make_equal(v, w);
                        result = true;
                    }
                } else {
                    first = Some(w);
                }
            }
            h = next;
        }
        for &bond in stack.iter().rev() {
            let d = self.bonds[bond].d_node;
            let _ = self.prune_d_node(d, crate::model::status::NodeStatus::Pruned);
        }
        result
    }

    /// `DCM2_equal_t_occ::imply_equal_direction_on_singular_tangents(class)` (0xb0e9d0) of the class `class` of a
    /// point. The result is `true` if the rule made a constraint. O(i²) in the bond items of the class.
    ///
    /// For each bond item I of the class from the head (all the items) whose d node D is a COINCIDENT with the bit 1
    /// of the flag word (+296) or `in_parallel_with_dependence(false)` (the decompiled tests of the passive bonds and
    /// of slot 263 do not change the branch): the partner item of I (+80) has the bond B and the class C (the class
    /// of the curve). With a t node T of B (+80) and its t value V (`my_t_value`), the walk of the items J of the class
    /// from the head (J is not I): a COINCIDENT with the bit 1 or in parallel with a dependence, whose partner bond has
    /// no t node, gives the class C2 of the partner. If the first member of C2 is not an alias parametric and the kind
    /// of C2 is not 514 (a circle), `DCM2_type_class::n_constraints(C, C2, TANGENT, stack, true)` (0xb349f0) follows.
    ///
    /// # Panics
    ///
    /// At the call of `n_constraints`: it and `imply_equal_tangent_direction` (0xb0e5c0) have no port. Measured with
    /// `gdb` in the feat session of the seed 1: 384 calls of the rule and no call of `n_constraints`.
    fn imply_equal_direction_on_singular_tangents(&self, class: Option<Id<TypeClass>>) -> bool {
        let Some(class) = class else {
            // The original reads the items of a null class: a point with no class has no such walk in a partition
            // with t nodes, because each g node of the partition has its type nodes.
            super::t_node_stop(
                "DCM2_equal_t_occ::imply_equal_direction_on_singular_tangents of a point with no type class",
                0xb0_e9d0,
            );
        };
        let items = self.type_classes.class(class).items.clone();
        let singular = |s: &Self, d: Id<DNode>| {
            s.d_nodes[d].kind.0 == super::occ::COINCIDENT
                && (s.d_nodes[d].flags & 2 != 0 || s.in_parallel_with_dependence(d))
        };
        for &i in &items {
            let d = self.bonds[self.type_classes.items[i].bond].d_node;
            if !singular(self, d) {
                continue;
            }
            let partner = self.type_classes.items[i]
                .partner
                .expect("a bond item of a COINCIDENT has its partner");
            let Some(t) = self.bonds[self.type_classes.items[partner].bond].t_node else {
                continue;
            };
            if self.my_t_value(t).is_none() {
                continue;
            }
            for &j in &items {
                if j == i {
                    continue;
                }
                let e = self.bonds[self.type_classes.items[j].bond].d_node;
                if !singular(self, e) {
                    continue;
                }
                let other = self.type_classes.items[j]
                    .partner
                    .expect("a bond item of a COINCIDENT has its partner");
                if self.bonds[self.type_classes.items[other].bond].t_node.is_some() {
                    continue;
                }
                let c2 = self.type_classes.items[other].class;
                let first = *self
                    .type_classes
                    .class(c2)
                    .members
                    .first()
                    .expect("a type class has its first member");
                if !self.an_alias_parametric(first) && self.type_classes.class(c2).kind() != GComp::CIRCLE {
                    super::t_node_stop(
                        "DCM2_type_class::n_constraints and imply_equal_tangent_direction (0xb0e5c0) of \
                         DCM2_equal_t_occ::imply_equal_direction_on_singular_tangents",
                        0xb3_49f0,
                    );
                }
            }
        }
        false
    }

    /// Slot 372 (`verify`) of the value g node `v`: `DCM2_t_value_g_node::verify` (0xb2faa0,
    /// [`Self::t_value_verify`]) for a t value, else `DCM2_scalar_value_g_node::verify` (0x953510,
    /// [`Self::scalar_value_verify`]). O(b) in the bonds of `v`.
    ///
    /// # Panics
    ///
    /// For the panics of the two functions.
    pub(crate) fn verify_value_g_node(&mut self, v: Id<GNode>) {
        match self.value_node(v).expect("a value g node has its data").kind {
            ValueKind::T => self.t_value_verify(v),
            ValueKind::Scalar | ValueKind::Curvature => self.scalar_value_verify(v),
            ValueKind::Vector => self.vector_value_verify(v),
        }
    }

    /// `DCM2_vec_2d_value_g_node::verify()` (0xb804c0) of the vector value `v`: the fixed vector (+536) and the verify
    /// state (+532) from its bonds. O(b) in the active bonds of `v`, plus the derivatives.
    ///
    /// A node in the state 5 does not change. A node that is not fixed (+140 is not 0) gets the state 0 and the fixed
    /// vector (0, 0). Then each active bond of `v` (the count +16 of the bond list, read at each step, from the head)
    /// with the d node X gives a vector D:
    ///
    /// - X is a ted star d node (slot 223): with T the t node of its star (`my_t_node`), a T that is not fixed (+140)
    ///   and not effectively fixed (the byte +564, 0 in the port) gives no D, and a curve of the star (`my_parametric`)
    ///   that is a regenerated parametric (`a_regenerated_parametric(false)`) gives no D. Else D is
    ///   `derivative_vec_2d(T, X)` ([`Self::derivative_vec_2d`]).
    /// - Each other d node gives D = (0, 0).
    ///
    /// Then by the state: 0 gives the state 3 and the fixed vector D, 3 compares (`D3U_vec2::length(D − fixed) <= L`,
    /// L the linear resolution, keeps it), and 4 is a contradiction. A contradiction (also a compare that fails, and a
    /// NaN) gives the state 5 and slot 29 (`DCM2_g_node::set_status(2, false)`). The vector verify does not call
    /// `force_contradicted`.
    ///
    /// # Panics
    ///
    /// For the panics of the derivatives.
    fn vector_value_verify(&mut self, v: Id<GNode>) {
        if self.value_node(v).expect("a value g node has its data").state == CONTRADICTED {
            return;
        }
        if self.g_nodes[v].fixed.0 != 0 {
            let data = self.value_data_mut(v);
            data.state = 0;
            data.fixed_vector = Vec2::ZERO;
        }
        for h in self.active_bonds(v) {
            let x = self.bonds[h].d_node;
            let d = match self.ted_star_of(x) {
                Some(star) => {
                    let t = self.gact_node(star);
                    if self.g_nodes[t].fixed.0 != 0 || self.a_regenerated_parametric(self.goth_node(star), false) {
                        continue;
                    }
                    self.derivative_vec_2d(t, x)
                }
                None => Vec2::ZERO,
            };
            let data = self.value_node(v).expect("a value g node has its data");
            match data.state {
                FIXED_END => {
                    // `comisd` with `jbe` to the end of the step: a NaN length is a contradiction.
                    let equal = (d - data.fixed_vector).length() <= self.globals.resolutions.linear;
                    if !equal {
                        self.value_data_mut(v).state = CONTRADICTED;
                        self.set_g_status(v, 2);
                    }
                }
                FROZEN_END => {
                    self.value_data_mut(v).state = CONTRADICTED;
                    self.set_g_status(v, 2);
                }
                0 => {
                    let data = self.value_data_mut(v);
                    data.state = FIXED_END;
                    data.fixed_vector = d;
                }
                _ => {}
            }
        }
    }

    /// `DCM2_t_value_g_node::verify()` (0xb2faa0) of the t value `v`. O(b) in the bonds of `v`.
    ///
    /// 1. `DCM2_scalar_value_g_node::verify` ([`Self::scalar_value_verify`]).
    /// 2. I is the identity class (+144) of `v` if `v` has a type class with no contradiction, else −1.
    /// 3. The node at the other end of each bond of `v` (all the bonds, from the head) gets the identity class I. A t
    ///    node there with a curve of a class that is not the class of the curve of `v` (+568) gives only the internal
    ///    warning "t-value to different parametrics".
    ///
    /// # Panics
    ///
    /// For the panics of the scalar verify.
    fn t_value_verify(&mut self, v: Id<GNode>) {
        self.scalar_value_verify(v);
        let identity = match self.own_type_class(v) {
            Some(c) if !self.type_classes.class(c).includes_contradiction() => self.g_nodes[v].identity_class,
            _ => -1,
        };
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[v].bonds) {
            let other = self.other_node(h);
            self.g_nodes[other].identity_class = identity;
        }
    }

    /// `DCM2_scalar_value_g_node::verify()` (0x953510) of the scalar value `v`: the fixed value (+536) and the verify
    /// state (+532) from the fixed ends of its bonds. O(b) in the active bonds of `v`, plus the derivatives.
    ///
    /// A node in the state 5 does not change. A node that is not fixed (+140 is not 0) gets the state 0 and slot 378
    /// (`set_fixed_value(0.0)`). Then each active bond of `v` (the first +16 bonds, from the head) with the d node X
    /// and the node N at its other end gives a fixed value x ([`Self::verify_end_value`]), which acts by the state:
    ///
    /// - A fixed end: the state 0 gives slot 378 (`set_fixed_value(x)`), the state 3, and slot 377 (`set_value(x)`).
    ///   The state 3 compares x with the fixed value (slot 381, `equal_values`), and the state 4 is a contradiction.
    /// - A frozen t node: the state 0 gives the state 4 and slot 377 (`set_value(x)`). The state 3 compares, and the
    ///   state 4 is a contradiction.
    ///
    /// A contradiction (also a compare that fails) gives the state 5, slot 29 (`DCM2_g_node::set_status(2, false)`),
    /// and `force_contradicted` (0xb32a30) of the type class of `v`, if it has one.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::verify_end_value`] and of the compare.
    fn scalar_value_verify(&mut self, v: Id<GNode>) {
        if self.value_node(v).expect("a value g node has its data").state == CONTRADICTED {
            return;
        }
        if self.g_nodes[v].fixed.0 != 0 {
            self.value_data_mut(v).state = 0;
            self.scalar_value_set_fixed_value(v, 0.0);
        }
        for h in self.active_bonds(v) {
            let Some((x, frozen)) = self.verify_end_value(h) else {
                continue;
            };
            let state = self.value_node(v).expect("a value g node has its data").state;
            match state {
                0 if frozen => {
                    self.value_data_mut(v).state = FROZEN_END;
                    self.scalar_value_set_value(v, x);
                }
                0 => {
                    self.scalar_value_set_fixed_value(v, x);
                    self.value_data_mut(v).state = FIXED_END;
                    self.scalar_value_set_value(v, x);
                }
                FIXED_END => {
                    let fixed = self.value_node(v).expect("a value g node has its data").fixed_value;
                    if !self.value_equal_values(v, x, fixed) {
                        self.contradict_value(v);
                    }
                }
                FROZEN_END => self.contradict_value(v),
                _ => {}
            }
        }
    }

    /// The value of the end of the bond `h` of a scalar value for its verify (0x953510), and `true` for a frozen t node,
    /// or `None` for an end that is not fixed. O(p²) in the degree of a spline. With X the d node of `h` and N the
    /// node at the other end:
    ///
    /// - X is a ted star d node (slot 223): with T the t node of its star (`my_t_node`), a T that is not fixed (+140)
    ///   and not effectively fixed (the byte +564, 0 in the port: `effectively_fix`, 0xb019d0, has no port) gives
    ///   `None`. With R the root curve (slot 127) of the curve of the star (`my_parametric`): an R that is not fixed
    ///   gives `None` for the type 73 of X, for a regenerated parametric (`a_regenerated_parametric(false)`), and for
    ///   an ellipse. Else `derivative_scalar(T, X)` (0xaf6680).
    /// - N is a t node (slot 279) with the byte +544 set (the start value is set): a fixed N gives slot 382 (`value`),
    ///   a frozen N gives slot 382 with `true`, and a free N gives `None`. A t node without the byte gives `None`.
    /// - X is a ted d node (slot 238): a fixed N gives `derivative_scalar(N, X)` (0xaf6590). Else the type 73 with a
    ///   fixed direction class of N (`fc_state` 3) reads the direction of the constrained geometry of the class, and
    ///   the type 75 gives `derivative_scalar(N, X)` for an N in a set (`my_set(false)`), 0.0 for a line, and else
    ///   `None`.
    /// - Each other d node gives `None`.
    ///
    /// # Panics
    ///
    /// For the type 73 of a ted d node at a node that is not fixed with a fixed direction class: the read of the
    /// constrained geometry and `relative_alignment_sign` (0x5f1d30) have no port here.
    fn verify_end_value(&self, h: Id<Bond>) -> Option<(f64, bool)> {
        let x = self.bonds[h].d_node;
        let n = self.other_node(h);
        if let Some(star) = self.ted_star_of(x) {
            let t = self.gact_node(star);
            if self.g_nodes[t].fixed.0 != 0 {
                return None;
            }
            let root = self.root_curve(self.goth_node(star));
            let regenerated = |s: &Self| s.a_regenerated_parametric(root, false);
            if self.g_nodes[root].fixed.0 != 0
                && (self.d_nodes[x].kind == ConstraintKind::TANGENT_DIRECTION
                    || regenerated(self)
                    || self.geometry(root).kind == GeometryKind::ELLIPSE)
            {
                return None;
            }
            return Some((self.ted_star_derivative(t, x), false));
        }
        if let Some(data) = self.g_nodes[n].t_node.as_deref() {
            if !data.value_set {
                return None;
            }
            return match self.g_nodes[n].fixed.0 {
                0 => Some((self.t_value(n), false)),
                1 => Some((self.t_value(n), true)),
                _ => None,
            };
        }
        self.d_nodes[x].ted?;
        if self.g_nodes[n].fixed.0 == 0 {
            return Some((self.ted_d_derivative(n, x), false));
        }
        match self.d_nodes[x].kind {
            ConstraintKind::TANGENT_DIRECTION => {
                let fixed = self
                    .direction_class(n)
                    .unwrap_or_else(|e| panic!("{e}"))
                    .is_some_and(|c| self.type_classes.class(c).state == FcState::Fixed);
                if fixed {
                    super::t_node_stop(
                        "the fixed direction class of a ted d node (constrained_geometry and relative_alignment_sign) \
                         in DCM2_scalar_value_g_node::verify",
                        0x95_3510,
                    );
                }
                None
            }
            ConstraintKind::T_CURVATURE => {
                if self.my_set(n).is_some() {
                    Some((self.ted_d_derivative(n, x), false))
                } else if self.geometry(n).kind == GeometryKind::LINE {
                    Some((0.0, false))
                } else {
                    None
                }
            }
            _ => None,
        }
    }

    /// The contradiction of the verify of the value `v` (0x953710): the state 5, slot 29
    /// (`DCM2_g_node::set_status(2, false)`, 0x930f20), and `force_contradicted` (0xb32a30) of its type class. O(1).
    fn contradict_value(&mut self, v: Id<GNode>) {
        self.value_data_mut(v).state = CONTRADICTED;
        self.set_g_status(v, 2);
        if let Some(class) = self.own_type_class(v) {
            self.overdefine_class(class);
        }
    }

    /// Slot 381 (`equal_values(a, b)`) of the value `v`. O(p²) in the degree of a spline.
    ///
    /// - A t value: `DCM2_t_value_g_node::equal_values` (0xb2f9e0), that is
    ///   `DCM2_geometry::safe_parameter_values_equal(a, b)` (0x7737c0) of its curve (+568): with the limits lo and hi
    ///   and the parametric accuracy c of a limited curve, a or b with `comisd` and `jbe` not more than lo − c or not
    ///   less than hi + c gives `false`. Else slot 85 (`parameter_values_equal`).
    /// - Each other value: `DCM2_scalar_value_g_node::equal_values` (0x952a50, [`Self::scalar_equal_values`]).
    ///
    /// # Panics
    ///
    /// For the panics of `parameter_values_equal`.
    fn value_equal_values(&self, v: Id<GNode>, a: f64, b: f64) -> bool {
        let data = self.value_node(v).expect("a value g node has its data");
        if data.kind != ValueKind::T {
            return self.scalar_equal_values(v, a, b);
        }
        let curve = data.curve.expect("a t value has its curve");
        let globals = self.bond_globals();
        let geometry = self.bond_geometry(curve);
        let (limits, accuracy) = crate::construct::derivative_points::curve_limits(&geometry, &globals);
        if limits.limited {
            let (low, high) = (limits.lo - accuracy, accuracy + limits.hi);
            let out = |x: f64| crate::branch::jbe(x, low) || crate::branch::jbe(high, x);
            if out(a) || out(b) {
                return false;
            }
        }
        self.parameter_values_equal(curve, a, b)
    }

    /// `DCM2_equal_t_occ::merge_equal_derivatives(V)` (0xb07650) of the t value `V`. The result is `true` if two
    /// values merged. O(b⁴) in the active bonds of `V` and of its t nodes.
    ///
    /// For each active bond i of `V` (from the head) whose other end is a t node T (slot 279): each active bond of T
    /// (from the head) whose d node is a ted star d node A (slot 223) gives the star S of A and its value W
    /// (`my_value_g_node`). Then for each later active bond j of `V` whose other end is a t node U: the bonds of U from
    /// the head, as many as the active bonds of T (the original reads the count of T, +168 → +16, and the list is
    /// circular), each with a ted star d node B of the type of A, give the star S2 of B and its value W2. The same
    /// aligned byte (+560) of S and S2 with W2 not W gives slot 369 of W (`make_equal(W2)`,
    /// [`Self::value_make_equal`]). Different aligned bytes with W2 = W give `mark_contradicted` (0xb7b290) of W.
    ///
    /// # Panics
    ///
    /// For the panics of the merge.
    fn merge_equal_derivatives(&mut self, v: Id<GNode>) -> bool {
        let mut result = false;
        let outer = self.active_bonds(v);
        for (i, &hi) in outer.iter().enumerate() {
            let Some(t) = self.t_node_at(self.other_node(hi)) else {
                continue;
            };
            for ht in self.active_bonds(t) {
                let Some(s) = self.ted_star_of(self.bonds[ht].d_node) else {
                    continue;
                };
                let a = self.bonds[ht].d_node;
                let w = self.star_third_node(s);
                let count = self.g_nodes[t].bond_counts.0[0];
                for &hj in self.active_bonds(v).iter().skip(i + 1) {
                    let Some(u) = self.t_node_at(self.other_node(hj)) else {
                        continue;
                    };
                    let all = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[u].bonds);
                    for k in 0..usize::try_from(count).unwrap_or(0) {
                        let hu = all[k % all.len()];
                        let b = self.bonds[hu].d_node;
                        let Some(s2) = self.ted_star_of(b) else {
                            continue;
                        };
                        if self.d_nodes[b].kind != self.d_nodes[a].kind {
                            continue;
                        }
                        let w2 = self.star_third_node(s2);
                        if self.star_data_of(s).aligned == self.star_data_of(s2).aligned {
                            if w != w2 {
                                self.value_make_equal(w, w2);
                                result = true;
                            }
                        } else if w == w2 {
                            self.value_data_mut(w).state = CONTRADICTED;
                        }
                    }
                }
            }
        }
        result
    }

    /// Slot 279 (`t_node`) of `g`: `g` for a t node, else `None`. O(1).
    fn t_node_at(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        self.g_nodes[g].t_node.is_some().then_some(g)
    }

    /// `DCM2_equal_t_occ::imply_equal_t_from_equal_derivatives(S)` (0xb07b60 and 0xb04dc0) of the scalar value `S` of
    /// the type 73. The result is `true` if a new `EQUAL_T` d node exists. O(b²) in the active bonds of `S`, plus the
    /// tests of the classes.
    ///
    /// For each active bond i of `S` but the last (from the head) with a ted star d node (slot 223) of the star A: the
    /// curve C of A (`my_parametric`) with `all_tangent_directions_unique` (0x591d00,
    /// [`Self::all_tangent_directions_unique`]) gives the t node T of A. Then each later active bond j with a ted
    /// star d node of the star B, the t node U, and the curve D: T and U not in the same number class
    /// ([`Self::same_number_class`]), C and D in the same type class (`same_type_class`, 0x27d6f0), the same aligned
    /// byte (+560) of A and B, and slot 36 of the class of T with the class of U (`can_be_merged`, 0xb33100) give
    /// `make_equal_t_value(T, U, null)` (0xb04690, [`Self::make_equal_t_value`]).
    ///
    /// # Panics
    ///
    /// For a t node with no type class, and for the panics of the callees.
    fn imply_equal_t_from_equal_derivatives(&mut self, s: Id<GNode>) -> bool {
        let mut result = false;
        let bonds = self.active_bonds(s);
        if bonds.len() <= 1 {
            return false;
        }
        for (i, &hi) in bonds.iter().enumerate().take(bonds.len() - 1) {
            let Some(a) = self.ted_star_of(self.bonds[hi].d_node) else {
                continue;
            };
            let c = self.goth_node(a);
            if !self.all_tangent_directions_unique(c) {
                continue;
            }
            let t = self.gact_node(a);
            for &hj in self.active_bonds(s).iter().skip(i + 1) {
                let Some(b) = self.ted_star_of(self.bonds[hj].d_node) else {
                    continue;
                };
                let u = self.gact_node(b);
                if self.same_number_class(t, u) {
                    continue;
                }
                let d = self.goth_node(b);
                if !self.same_type_class(c, d) || self.star_data_of(a).aligned != self.star_data_of(b).aligned {
                    continue;
                }
                let (x, y) = (self.t_class(t), self.t_class(u));
                let mergeable = self
                    .can_be_merged(x, y)
                    .unwrap_or_else(|e| panic!("imply_equal_t_from_equal_derivatives (0xb04dc0): {e}"));
                if mergeable {
                    result |= self.make_equal_t_value(t, u, None).is_some();
                }
            }
        }
        result
    }

    /// `DCM2_g_node::same_type_class(a1)` (0x27d6f0) of `a` and `b`: the classes of the two nodes
    /// (`DCM2_g_node::type_class`, 0xb39120) if the two have one, else the two nodes. O(1).
    fn same_type_class(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        match (self.own_type_class(a), self.own_type_class(b)) {
            (Some(x), Some(y)) => x == y,
            _ => a == b,
        }
    }

    /// `DCM2_g_node::all_tangent_directions_unique()` (0x591d00) of the curve `g`. O(p²) in the degree of a spline.
    ///
    /// The types 1, 2, 3, 6, and 12 give `true`. A parametric curve or a spline (the types 4 and 5) takes
    /// [`Self::parametric_tangents_unique`]. An offset curve (18 thru 21) gives the test of its base. The other types
    /// give `false`.
    ///
    /// # Panics
    ///
    /// For an offset curve: the partition of a t node rule with an offset stops before
    /// (`DCM2_imply_from_offset_t_nodes`). For the panics of the evaluators.
    fn all_tangent_directions_unique(&self, g: Id<GNode>) -> bool {
        match self.geometry(g).kind.0 {
            1 | 2 | 3 | 6 | 12 => true,
            4 | 5 => self.parametric_tangents_unique(g),
            18..=21 => super::t_node_stop(
                "DCM2_g_node::all_tangent_directions_unique of an offset curve",
                0x59_1d00,
            ),
            _ => false,
        }
    }

    /// The case of the types 4 and 5 of `all_tangent_directions_unique` (0x591d00) of the curve `g`: `true` if the
    /// argument of the tangent P′ (slot 61 with `transformed` false and the side 2) does not turn by a full turn over
    /// the limits of the curve. O(p²) in the degree of a spline, for 15 evaluations.
    ///
    /// 1. A node with no set (`my_set(false)`) that is `currently_regenerating` gives `false`, and so does a curve
    ///    with no limits (slot 66). With the limits lo and hi: a₀ = arg P′(lo) and a₁ = arg P′(hi).
    /// 2. Four steps from lo + (hi − lo)/100 by (hi − lo)/100: while the arguments stay near ±π (E > ||a| − π|, E the
    ///    manager globals +104), the reference a becomes the new argument. Else a change more than A (+96) from the
    ///    reference ends the steps. D is the last P′ of the steps.
    /// 3. With s = −1 and w = −2π if the cross product P′(lo) × D ≤ 0 (`comisd` with `jbe`), else s = 1 and w = 2π:
    ///    the shift is w if (a₁ − a₀) · s < 0, else 0, and the end e = a₁ + shift.
    /// 4. Nine steps from lo + (hi − lo)/10 by (hi − lo)/10: with the argument a of P′ and the argument b of the step
    ///    before (a₀ first), a sign change (b · a < 0) switches on the shift for the rest of the steps. With the
    ///    shifted value v, (v − a₀) · (e − v) < 0 gives `false`. After the nine steps the result is `true`.
    fn parametric_tangents_unique(&self, g: Id<GNode>) -> bool {
        if self.my_set(g).is_none() && self.currently_regenerating(g) {
            return false;
        }
        let b = self.bond_geometry(g);
        let globals = self.bond_globals();
        let limits = b.spline_limits();
        if !limits.limited {
            return false;
        }
        let (lo, hi) = (limits.lo, limits.hi);
        let tangent = |t: f64| -> d3u::geom::Vec2 {
            if b.kind == GeometryKind::PARAMETRIC {
                b.parametric_app_evaluator(&globals.view, t, false, 2, [false, true, false])
                    .first
            } else {
                b.spline_evaluator(&globals.view, t, false, 2).first
            }
        };
        let d0 = tangent(lo);
        let a0 = d0.argument();
        let a1 = tangent(hi).argument();
        let step = (hi - lo) / 100.0;
        let mut t = lo + step;
        let mut reference = a0;
        let mut near_pi = globals.epsilon > (a0.abs() - PI).abs();
        let mut last = d0;
        for _ in 0..4 {
            last = tangent(t);
            let a = last.argument();
            if near_pi {
                reference = a;
                near_pi = globals.epsilon > (a.abs() - PI).abs();
            } else if (reference - a).abs() > globals.angular {
                break;
            }
            t += step;
        }
        // `D3U_vec2::operator*(D3U_vec2)` (0xb5f1a0) is the cross product.
        let (sign, turn) = if crate::branch::jbe(d0.cross(last), 0.0) {
            (-1.0, -2.0 * PI)
        } else {
            (1.0, 2.0 * PI)
        };
        let shift = if (a1 - a0) * sign < 0.0 { turn } else { 0.0 };
        let end = a1 + shift;
        let step = (hi - lo) / 10.0;
        let mut t = lo + step;
        let mut before = a0;
        let mut shifted = false;
        for _ in 0..9 {
            let a = tangent(t);
            let a = a.argument();
            let mut v = a;
            if before * a < 0.0 || shifted {
                shifted = true;
                v = shift + a;
            }
            before = a;
            if (v - a0) * (end - v) < 0.0 {
                return false;
            }
            t += step;
        }
        true
    }

    /// Slot 374 (`imply_equivalences`) of the value `v`: `DCM2_t_value_g_node::imply_equivalences` (0xb2f820) gives
    /// `false`, and each other value takes `DCM2_value_g_node::imply_equivalences` (0xb7a840). O(b²) in the active
    /// bonds of `v`.
    ///
    /// For each pair of active bonds i < j of `v` (from the head; the count is read again after each new d node), with
    /// the nodes G and H at their other ends of one geometry type that is not 15 (a star):
    ///
    /// - Two lines (the type 1) with the type 73 of the d node X of i: if G and H are not in the same direction class
    ///   (`same_direction_class`, 0x27d7a0), `make_constraint(H, PARALLEL, system_dimension_list, A, true)` (0x6003f0)
    ///   on G, with A = 2, or 3 if the aligned bytes (+312, slot 238) of the ted d nodes of i and j differ.
    /// - Two circles (the type 2) with the type 75 of X: if G and H do not have an equal radius
    ///   (`DCM2_g_node::equal_radius(H, false)`, 0x48d110), `make_constraint(EQUAL_RADIUS, H, system_dimension_list,
    ///   null, null, NOT_SPECIFIED, false, true)` (0x5f12d0) on G.
    ///
    /// After each new d node, `collect_constraint_loops(0)` with `true` makes a `DCM2_constraint_loop`
    /// "DCM2_value_g_node::imply_equivalences" of the two d nodes and the new one. The result is `true` after a new d
    /// node.
    ///
    /// # Panics
    ///
    /// For the constraint loop (no port), and for the panics of the new d nodes.
    fn value_imply_equivalences(&mut self, v: Id<GNode>) -> bool {
        if self.t_value_g_node(v).is_some() {
            return false;
        }
        let p = self.partition_of(v);
        let list = self.partitions[p].system_dimensions;
        let mut result = false;
        let mut i = 0;
        loop {
            let bonds = self.active_bonds(v);
            if bonds.len() < 2 || i + 1 >= bonds.len() {
                return result;
            }
            let hi = bonds[i];
            let x = self.bonds[hi].d_node;
            let g = self.other_node(hi);
            let kind = self.geometry(g).kind.0;
            i += 1;
            if kind == STAR_TYPE {
                continue;
            }
            let mut j = i;
            loop {
                let bonds = self.active_bonds(v);
                if j >= bonds.len() {
                    break;
                }
                let hj = bonds[j];
                j += 1;
                let h = self.other_node(hj);
                if self.geometry(h).kind.0 != kind {
                    continue;
                }
                match (kind, self.d_nodes[x].kind) {
                    (1, ConstraintKind::TANGENT_DIRECTION) => {
                        if self.same_direction_class(g, h) {
                            continue;
                        }
                        let aligned = |s: &Self, d: Id<DNode>| {
                            s.d_nodes[d]
                                .ted
                                .expect("DCM2_d_node::ted_d_node (slot 238) of a line end of a scalar value")
                                .aligned
                        };
                        let alignment = 2 + i32::from(aligned(self, x) != aligned(self, self.bonds[hj].d_node));
                        let d = self.make_aligned_constraint(g, h, ConstraintKind::PARALLEL, list, alignment);
                        self.update_type_classes_of_new_d(p, d);
                    }
                    (2, ConstraintKind::T_CURVATURE) => {
                        if self.equal_radius_classes(g, h) {
                            continue;
                        }
                        // The class step of 0x5f12d0 for the type 12: the radius class (+156) on the ring of H.
                        let d = self.make_constraint(g, h, ConstraintKind::EQUAL_RADIUS, list);
                        self.update_type_classes_of_new_d(p, d);
                        let class = self.g_nodes[g].classes[2];
                        self.replace_class_on_ring(h, 2, class);
                    }
                    _ => continue,
                }
                if self.collect_constraint_loops(p, 0) {
                    super::t_node_stop(
                        "the DCM2_constraint_loop \"DCM2_value_g_node::imply_equivalences\"",
                        0xb7_a840,
                    );
                }
                result = true;
            }
        }
    }

    /// `DCM2_g_node::same_direction_class(a1)` (0x27d7a0) of `a` and `b`: two directed nodes with two direction
    /// classes compare the classes, else the two nodes. A node that is not directed gives `false`. O(1).
    ///
    /// # Panics
    ///
    /// If the make of the type classes of the partition stopped.
    fn same_direction_class(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        if !self.directed(a) || !self.directed(b) {
            return false;
        }
        let class = |g: Id<GNode>| self.direction_class(g).unwrap_or_else(|e| panic!("{e}"));
        match (class(a), class(b)) {
            (Some(x), Some(y)) => x == y,
            _ => a == b,
        }
    }

    /// `DCM2_curve_join_constraints::collect_from(class)` (0xaf0710) of the class `class` of a t value. The result is
    /// `true` if a curve join exists. O(m·b) in the members of the class and their bonds.
    ///
    /// For each member M of the class from the head that is a t node (slot 279), each active bond of M (the count read
    /// at each step): a d node of the type 71 (a t star d node) gives `collect_from_t_value(M)` (0xaf0690,
    /// [`Self::collect_from_t_value`]), and a d node of the types 73 thru 77 (a ted star d node) gives
    /// `collect_from_equal_derivative` (0xaefa70, [`Self::collect_from_equal_derivative`]) of the bond of the curve of
    /// its ted star (`h_my_parametric`: the first bond of the second star d node, +536 → +120).
    ///
    /// # Panics
    ///
    /// At the first curve join ([`curve_join_stop`]).
    pub(super) fn curve_join_collect_from(&self, class: Id<TypeClass>) -> bool {
        for &m in &self.type_classes.class(class).members {
            if self.g_nodes[m].t_node.is_none() {
                continue;
            }
            for h in self.active_bonds(m) {
                let d = self.bonds[h].d_node;
                match self.d_nodes[d].kind.0 {
                    T_STAR_TYPE => self.collect_from_t_value(m),
                    73..=77 => {
                        let s = self
                            .ted_star_of(d)
                            .expect("DCM2_ted_star_d_node::ted_star of an equal derivative bond");
                        let second = self.star_data_of(s).d_nodes[1].expect("a ted star has three star d nodes");
                        self.collect_from_equal_derivative(self.d_nodes[second].bonds[0]);
                    }
                    _ => {}
                }
            }
        }
        false
    }

    /// `DCM2_curve_join_constraints::collect_from_t_value(T)` (0xaf0690) of the t node `t` with its bond B (+528): a
    /// COINCIDENT B with a point at the other end gives `collect_from_coincident_point` (0xaf0200), and a TANGENT B
    /// gives `collect_from_tangent_line` (0xaf0430) for a line, `collect_from_tangent_circle` (0xaf0560) for a circle
    /// (the types 2 and 12), and else `collect_from_tangent_curve` (0xaef4e0). O(i) in the bond items of the class of
    /// the other end.
    ///
    /// # Panics
    ///
    /// For a t node with no bond (the original reads a null pointer), and at the first curve join.
    fn collect_from_t_value(&self, t: Id<GNode>) {
        let h = self.g_nodes[t]
            .t_node
            .as_deref()
            .and_then(|data| data.bond)
            .expect("DCM2_curve_join_constraints::collect_from_t_value (0xaf0690) of a t node with its bond");
        let other = self.other_node(h);
        match self.d_nodes[self.bonds[h].d_node].kind.0 {
            super::occ::COINCIDENT => {
                if self.geometry(other).kind == GeometryKind::POINT {
                    self.collect_from_class_items(h, self.point_class(other), super::occ::COINCIDENT, true);
                }
            }
            super::occ::TANGENT => match self.geometry(other).kind.0 {
                1 => self.collect_from_class_items(h, self.node_class(other, GComp::LINE), super::occ::TANGENT, false),
                2 | 12 => {
                    let class = self.node_class(other, GComp::CIRCLE);
                    self.collect_from_class_items(h, class, super::occ::TANGENT, false);
                }
                _ => self.collect_from_tangent_curve(h),
            },
            _ => {}
        }
    }

    /// The walk of `collect_from_coincident_point` (0xaf0200), `collect_from_tangent_line` (0xaf0430), and
    /// `collect_from_tangent_circle` (0xaf0560) for the bond `h` of a t node on the curve and the class `class` of the
    /// node at the other end. O(i) in the bond items of the class.
    ///
    /// V is the t value of the t node of `h` (`my_t_value`). Each bond item of the class from the head (all the
    /// items) whose d node D has the type `kind` and whose pair bond P (+64) is not `h`: if D has two active bonds,
    /// or is within a set (slot 263), or has the bit 1 of the flag word (+296), or is in parallel with a dependence,
    /// the t node of P with a t value W calls `find_curve_join(V, W)`. For a COINCIDENT (`classes` true) W needs a
    /// class that is not the class of V, and for a TANGENT W must not be V. W must have a class with no
    /// contradiction.
    ///
    /// # Panics
    ///
    /// At the call of `find_curve_join` ([`curve_join_stop`]).
    fn collect_from_class_items(&self, h: Id<Bond>, class: Option<Id<TypeClass>>, kind: i32, classes: bool) {
        let Some(class) = class else {
            super::t_node_stop(
                "the bond items of a null class in a collect function of DCM2_curve_join_constraints",
                0xaf_0200,
            );
        };
        let v = self.bonds[h].t_node.and_then(|t| self.my_t_value(t));
        for &item in &self.type_classes.class(class).items {
            let b = self.type_classes.items[item].bond;
            let d = self.bonds[b].d_node;
            if self.d_nodes[d].kind.0 != kind {
                continue;
            }
            let pair = self.bonds[b].pair.expect("a bond of a d node has its pair");
            if pair == h {
                continue;
            }
            let [h1, h2] = self.d_nodes[d].bonds;
            let active = !self.bonds[h1].passive && !self.bonds[h2].passive;
            if !(active || self.within_set(d) || self.d_nodes[d].flags & 2 != 0 || self.in_parallel_with_dependence(d))
            {
                continue;
            }
            let Some(w) = self.bonds[pair].t_node.and_then(|t| self.my_t_value(t)) else {
                continue;
            };
            let other = if classes {
                self.own_type_class(w) != v.and_then(|v| self.own_type_class(v))
            } else {
                Some(w) != v
            };
            if other && !self.value_class_contradicted(w) {
                curve_join_stop("a collect function of the bond items of a class (0xaf0200, 0xaf0430, 0xaf0560)");
            }
        }
    }

    /// The type class of the t value `w` includes a contradiction. The original reads the state of the class; a
    /// value with no class is a null read. O(1).
    ///
    /// # Panics
    ///
    /// For a value with no type class.
    fn value_class_contradicted(&self, w: Id<GNode>) -> bool {
        let class = self
            .own_type_class(w)
            .expect("DCM2_type_class::includes_contradiction of the class of a t value");
        self.type_classes.class(class).includes_contradiction()
    }

    /// `DCM2_curve_join_constraints::collect_from_tangent_curve(h)` (0xaef4e0) of the TANGENT bond `h` of a t node on
    /// a curve: the t node of the pair bond (+64 → +80) with a t value W with no contradiction calls
    /// `find_curve_join`. O(m·b) in the t value search.
    ///
    /// # Panics
    ///
    /// At the call of `find_curve_join` ([`curve_join_stop`]).
    fn collect_from_tangent_curve(&self, h: Id<Bond>) {
        let pair = self.bonds[h].pair.expect("a bond of a d node has its pair");
        let Some(w) = self.bonds[pair].t_node.and_then(|t| self.my_t_value(t)) else {
            return;
        };
        if !self.value_class_contradicted(w) {
            curve_join_stop("DCM2_curve_join_constraints::collect_from_tangent_curve (0xaef4e0)");
        }
    }

    /// `DCM2_curve_join_constraints::collect_from_equal_derivative(h)` (0xaefa70) of the bond `h` of the second star d
    /// node of a ted star S on its curve. O(b) in the active bonds of the value. With V the value of S
    /// (`my_value_g_node`):
    ///
    /// 1. A fixed V (+140 is 0) gives `collect_equal_fixed_values(h)` (0xaef8a0): that function walks only the curve
    ///    joins that exist (+8), and the port stops at the first join, thus it does nothing here.
    /// 2. Each active bond of V whose d node is a star d node (slot 324) of a ted star S2 that is not S gives
    ///    `collect_equal_derivative(h, h_my_parametric(S2))` (0xaef6a0): the t value of the t node of S2 with no
    ///    contradiction calls `find_curve_join`.
    ///
    /// # Panics
    ///
    /// At the call of `find_curve_join` ([`curve_join_stop`]).
    fn collect_from_equal_derivative(&self, h: Id<Bond>) {
        let s = self
            .ted_star_of(self.bonds[h].d_node)
            .expect("DCM2_ted_star_d_node::ted_star of the bond of a curve");
        let v = self.star_third_node(s);
        for b in self.active_bonds(v) {
            let d = self.bonds[b].d_node;
            if self.star_of_d(d).is_none() {
                continue;
            }
            let s2 = self
                .ted_star_of(d)
                .expect("DCM2_ted_star_d_node::ted_star of a star d node at a value");
            if s2 == s {
                continue;
            }
            let t = self.gact_node(s2);
            let Some(w) = self.my_t_value(t) else {
                continue;
            };
            if !self.value_class_contradicted(w) {
                curve_join_stop("DCM2_curve_join_constraints::collect_equal_derivative (0xaef6a0)");
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::nodes::FixedState;
    use crate::system::test_app::{Shape, TestApp};

    /// The line 1 along (1, 0), fixed if `fixed`, the ellipse 2 (the centre (0, 0), the major direction (1, 0), the
    /// radii 2 and 1), and the EQUAL_DIRECTION 9 of the two with the help parameter π/2 on the ellipse, with t nodes.
    /// The result has the system, the activated d node, and its value.
    fn fixed_line_and_ellipse(fixed: bool) -> (System<TestApp>, Id<DNode>, Id<GNode>) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 3.0], [1.0, 0.0])),
            (2, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 2.0, 1.0)),
        ]);
        app.dimensions.insert(9, (DType::EqualDirection, 0.0));
        app.help_parameters.borrow_mut().insert((9, 2), FRAC_PI_2);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a line");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("an ellipse");
        if fixed {
            s.g_nodes[g1].fixed = FixedState::FIXED;
        }
        s.globals.backdoor.create_t_nodes = true;
        let d = s.add_d(AppPtr::from_addr(9), g1, g2).expect("an EQUAL_DIRECTION");
        s.activate_t_equal_derivative(d);
        let p = s.partition_of_d(d);
        let v = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unknown)
            .into_iter()
            .find(|&g| s.value_node(g).is_some())
            .expect("the activate makes a value g node");
        (s, d, v)
    }

    #[test]
    fn the_fixed_line_gives_the_fixed_value_and_the_state_3() {
        let (mut s, _, v) = fixed_line_and_ellipse(true);
        s.verify_value_g_node(v);
        let data = s.value_node(v).expect("a value g node");
        // The ted d node of the first end is aligned: the argument of (1, 0) is 0. The free t node of the ellipse
        // gives no value.
        assert_eq!(data.state, FIXED_END);
        assert_eq!(data.fixed_value.to_bits(), 0.0_f64.to_bits());
        assert_eq!(s.scalar_value_of(v).to_bits(), 0.0_f64.to_bits());
        // A second verify of a free value starts again at the state 0 and finds the same value.
        s.verify_value_g_node(v);
        assert_eq!(s.value_node(v).expect("a value g node").state, FIXED_END);
    }

    #[test]
    fn a_value_with_no_fixed_end_keeps_the_state_0() {
        let (mut s, _, v) = fixed_line_and_ellipse(false);
        s.scalar_value_set_fixed_value(v, 1.5);
        s.verify_value_g_node(v);
        let data = s.value_node(v).expect("a value g node");
        assert_eq!(data.state, 0);
        assert_eq!(
            data.fixed_value.to_bits(),
            0.0_f64.to_bits(),
            "the verify writes 0.0 first"
        );
    }

    #[test]
    fn a_contradicted_value_does_not_change_in_the_verify() {
        let (mut s, _, v) = fixed_line_and_ellipse(true);
        s.value_data_mut(v).state = CONTRADICTED;
        s.scalar_value_set_fixed_value(v, 2.5);
        s.verify_value_g_node(v);
        let data = s.value_node(v).expect("a value g node");
        assert_eq!(
            (data.state, data.fixed_value.to_bits()),
            (CONTRADICTED, 2.5_f64.to_bits())
        );
    }

    #[test]
    fn the_analytic_curves_have_unique_tangent_directions() {
        let (s, d, _) = fixed_line_and_ellipse(false);
        let [line, llt] = s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node);
        let ellipse = s.t_parametric(llt).expect("the ellipse of the llt node");
        assert!(s.all_tangent_directions_unique(line));
        assert!(s.all_tangent_directions_unique(ellipse));
        assert!(!s.all_tangent_directions_unique(llt), "a t node is not a curve");
        assert!(s.same_type_class(line, line));
    }
}
