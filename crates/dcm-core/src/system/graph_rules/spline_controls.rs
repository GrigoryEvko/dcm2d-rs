//! `DCM2_imply_spline_control_constraints(unknown_list, system_dimension_list, a3)` (0x9ab940) with its static
//! functions `imply_spline_control_con_int` (0x9aaa70), `create_coi` (0x9a85b0), and `move_circle_tangent`
//! (0x9ab090). The static function `imply_tan` (0x9a9a00) is in the module `spline_tangents`.
//!
//! `prune_overconstrained` (0x644410) calls the rule at the decompiled line 1061 with `a3` false, in the loop of the
//! rules, and at the line 1801 with `a3` true, after the class buckets. The caller of the line 1801 does not read the
//! result.
//!
//! `gdb` measured the rule in the four scenarios with a spline. In `b3_comsol_spline` and `x2_comsol_spline`, the
//! clamped cubic spline with four control g nodes gives these calls in each prune:
//!
//! 1. Line 1061: `create_coi(1, 0)`, `imply_tan(0, 1)`, `create_coi(4, 3)`, and `imply_tan(3, 2)`, each with the
//!    result 0. `create_coi` gets to `has_fixed_parameter` of the end of the implied COINCIDENT on the spline, which
//!    is `true`. `move_circle_tangent` returns at once. The result is `false`.
//! 2. Line 1801: the same calls with `a5` true. Each `create_coi` prunes the implied COINCIDENT of its control point
//!    (`prune_without_equal_parameter(PRUNED)`), and that prune prunes its PARAMETER_VALUE d node (refer to the module
//!    `parameter_bonds`). `fixed_parameter_at` compares the parameter of the fixed p node with the knot: (0.0, 0.0) and
//!    (1.0, 1.0), with the parametric accuracy 2.2204460492503131e-15. The result is `true`.
//!
//! The second spline of `x2_comsol_spline` gives the result 0 in each `create_coi`, with no prune. `b3_spline_point`
//! (a spline in a rigid set) and `b3_comsol_replace_spline` (no spline in the partitions of the prune) do not get to
//! a change.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::model::status::NodeStatus;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, FixedState, GNode};
use crate::system::p_node::PNode;

/// The bit of d node +296 for a d node between two fixed geometries.
const D_BETWEEN_FIXED: u32 = 2;
/// The `DCM_bs_dependence` value of an interpolation spline: slot 52 of the node data
/// (`an_interp_dependent_spline`) is true for it.
const INTERP: i32 = 1;

/// A call of the knot loop of `imply_spline_control_con_int` (0x9aaa70).
#[derive(Clone, Copy, Debug, PartialEq)]
enum KnotCall {
    /// `create_coi(g, knot, index, D, a3, stack)`: the control point `index` at the knot `knot`
    Coincident {
        /// The index of the knot
        knot: usize,
        /// The index of the control point
        index: usize,
    },
    /// `imply_tan(g, first, second, t, D, a3)`: the two control points at the end of a run of knots
    Tangent {
        /// The index of the first control point
        first: i32,
        /// The index of the second control point. It can be −1 in the original.
        second: i32,
        /// The value of the knots of the run
        t: f64,
    },
}

/// The knot loop of `imply_spline_control_con_int` (0x9aaa70) for a spline that is not linear: the calls of each run
/// of `order` − 1 equal knots, in their sequence. O(k) in the k knots.
///
/// The loop reads the knots 2 thru `n` + `order` − 2. A knot is equal to the first knot of its run if `accuracy` is
/// more than the absolute difference (`comisd` with `ja` at 0x9aad55, thus a NaN starts a new run). When a run gets
/// `order` − 1 knots, the loop calls `create_coi` for the knot of the start of the run and the control point before
/// it. Then it calls `imply_tan`, with the control point after the start if `order` is more than the start index, or
/// with the control point two before the start if the knot index is `n` or more.
///
/// Assumption: the knots of the curve do not change during the loop. The calls of the loop do not write the knots,
/// thus the port first makes the list of the calls.
fn knot_calls(knots: &[f64], order: usize, n: usize, accuracy: f64) -> Vec<KnotCall> {
    let last = n + order - 1;
    let mut calls = Vec::new();
    if last <= 2 {
        return calls;
    }
    let (mut i, mut run, mut start) = (2, 1, 1);
    let mut t = knots[1];
    loop {
        if accuracy > (knots[i] - t).abs() {
            if run + 1 == order - 1 {
                calls.push(KnotCall::Coincident {
                    knot: start,
                    index: start - 1,
                });
                let index = |k: usize| i32::try_from(k).expect("a knot index fits in an i32");
                if order > i - run {
                    calls.push(KnotCall::Tangent {
                        first: index(start) - 1,
                        second: index(start),
                        t,
                    });
                } else if n <= i {
                    calls.push(KnotCall::Tangent {
                        first: index(start) - 1,
                        second: index(start) - 2,
                        t,
                    });
                }
            }
            run += 1;
        } else {
            t = knots[i];
            start = i;
            run = 1;
        }
        i += 1;
        if i == last {
            return calls;
        }
    }
}

impl<F: Application> System<F> {
    /// `DCM2_imply_spline_control_constraints(list, D, a3)` (0x9ab940): the rule on each spline of the g node list
    /// `list`, from the head, with the d node list `D`. O(s (n + k + b)) for s splines with n control points, k knots,
    /// and b bonds each.
    ///
    /// For each spline, the result gets `imply_spline_control_con_int(g, D, a3)` (refer to
    /// [`Self::imply_spline_control_con_int`]) with an or. Then `move_circle_tangent(g, list, D, a3)`
    /// ([`Self::move_circle_tangent`]) runs, and its result replaces the result only if the result is `false`.
    ///
    /// A node with a member list (a set, slot 26) gets the rule on its member list instead, and the result gets that
    /// result with an or.
    ///
    /// # Panics
    ///
    /// For the panics of the called functions.
    pub(crate) fn imply_spline_control_constraints(
        &mut self,
        list: Id<NodeList<GNode>>,
        d: Id<NodeList<DNode>>,
        a3: bool,
    ) -> bool {
        let mut result = false;
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            // A prune with t nodes erases the t star of a bond (`prune_t_star`), and the star is a node of the list.
            // The walk of the original follows the links of the list, thus it does not visit an erased node.
            if !self.g_nodes.contains(g) {
                continue;
            }
            if let Some(data) = self.g_nodes[g].app_set.as_deref() {
                let members = data.members;
                result |= self.imply_spline_control_constraints(members, d, a3);
                continue;
            }
            let geometry = self.geometry(g);
            if geometry.kind != GeometryKind::SPLINE {
                continue;
            }
            result |= self.imply_spline_control_con_int(g, d, a3);
            let moved = self.move_circle_tangent(g, a3);
            if !result {
                result = moved;
            }
        }
        result
    }

    /// `imply_spline_control_con_int(g, D, a3)` (0x9aaa70) of the spline `g`. O(n + k + b) for n control points, k
    /// knots, and b bonds.
    ///
    /// 1. A spline with no limits (slot 70, `has_limits`) gives `false`. The port reads the limits of the spline.
    /// 2. The order (slot 140, `spline_order(false)`: the degree plus 1) and `n_control_points`.
    /// 3. `store_all_active(g, COINCIDENT)` puts the COINCIDENT bonds of the spline on a stack. A `DCM2_flag` marks
    ///    each control point that is not null. The bonds to a node with no flag go on a second stack, which
    ///    `create_coi` reads from its top, thus in the sequence of the bond list.
    /// 4. The knot loop of [`knot_calls`], with the parametric accuracy (slot 187) of the spline, and the result of
    ///    each call with an or.
    ///
    /// # Panics
    ///
    /// For a linear spline (the order 2): the loop over the control points comes with task B.3.
    fn imply_spline_control_con_int(&mut self, g: Id<GNode>, d: Id<NodeList<DNode>>, a3: bool) -> bool {
        let spline = self.spline(g);
        if !spline.limits.limited {
            return false;
        }
        let order = spline.curve.degree + 1;
        let n = spline.control_nodes.len();
        let accuracy = spline.limits.accuracy(self.globals.resolutions.relative);
        let knots = spline.curve.knots.clone();
        let controls: Vec<Id<GNode>> = (0..n).filter_map(|i| self.control_point(g, i)).collect();
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut bonds);
        let others: Vec<Id<Bond>> = bonds
            .into_iter()
            .filter(|&h| !controls.contains(&self.other_node(h)))
            .collect();
        assert!(
            order != 2,
            "the linear spline of imply_spline_control_con_int (0x9aaa70) comes with task B.3"
        );
        let mut result = false;
        for call in knot_calls(&knots, order, n, accuracy) {
            result |= match call {
                KnotCall::Coincident { knot, index } => self.create_coi(g, knot, index, d, a3, &others),
                KnotCall::Tangent { first, second, t } => self.imply_tan(g, (first, second), t, d, a3),
            };
        }
        result
    }

    /// `DCM2_spline_g_node_data::control_point(i)` (slot 33) for an index of `imply_tan`, which can be −1. O(1).
    ///
    /// # Panics
    ///
    /// For an index out of the control points: the original reads outside of the array.
    pub(super) fn control_point_at(&self, g: Id<GNode>, i: i32) -> Option<Id<GNode>> {
        let n = self.spline(g).control_nodes.len();
        let index = usize::try_from(i).ok().filter(|&k| k < n);
        let Some(index) = index else {
            panic!("control_point (0x987ec0) with the index {i} of {n} control points in imply_tan (0x9a9a00)")
        };
        self.control_point(g, index)
    }

    /// `create_coi(g, knot, index, list, D, a5, stack)` (0x9a85b0) of the spline `g`: the control point `index` at the
    /// knot `knot`. O(b) in the bonds of the control point and of the spline.
    ///
    /// A null control point gives `false`. A spline in a set (`my_set`) gives `false` for an interpolation spline
    /// (slot 52 of the node data, `an_interp_dependent_spline`) or a rigid set (the type 10), else the result of
    /// [`Self::create_coi_in_set`]. Then, for a spline in no set:
    ///
    /// - With `a5`: [`Self::prune_control_point_coincidents`].
    /// - Without `a5`: [`Self::guard_points_at_the_knot`] on the stack of the bonds to the other nodes. Then the
    ///   COINCIDENT bonds of the control point (`store_all_active`, from the top of the stack) give the bond on a node
    ///   of the identity class of the spline (+144, more than 0). A second such bond replaces the first only if it
    ///   has a fixed parameter and the first does not, and the walk stops. A bond with a fixed parameter, or with a d
    ///   node between fixed geometries, gives `false`. With no such bond, a control point in the identity class of the
    ///   spline, or coincident to the spline, gives `false`.
    ///
    /// # Panics
    ///
    /// For an interpolation spline, for the new COINCIDENT with a help point (`LABEL_54`, task B.5), and for
    /// `DCM2_g_node::allowed_implication` (0x5e6f50, task B.5). With t nodes, the two prunes are
    /// `prune_with_t_nodes` (the reasons 2 and 8), and the tests of the new COINCIDENT that read `use_t_nodes` (the
    /// decompiled lines 465 and 477) are behind the stop of task B.5.
    fn create_coi(
        &mut self,
        g: Id<GNode>,
        knot: usize,
        index: usize,
        d: Id<NodeList<DNode>>,
        a5: bool,
        others: &[Id<Bond>],
    ) -> bool {
        let Some(cp) = self.control_point(g, index) else {
            return false;
        };
        // A spline in a set (`my_set`, decompiled lines 135 and 558 thru 564): slot 52 of the node data gives the result
        // 0 at once if it is `true`. A rigid set (the type 10) also gives 0.
        let t = self.spline(g).curve.knots[knot];
        if let Some(set) = self.my_set(g) {
            if self.spline(g).dependence == INTERP || self.geometry(set).kind.0 == 10 {
                return false;
            }
            return self.create_coi_in_set(g, cp, t, d, a5);
        }
        assert!(
            self.spline(g).dependence != INTERP,
            "the interpolation conditions of create_coi (0x9a85b0) come with task B.3"
        );
        if a5 {
            return self.prune_control_point_coincidents(g, cp, t);
        }
        self.guard_points_at_the_knot(g, cp, t, others);
        let class = self.g_nodes[g].identity_class;
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(cp, ConstraintKind::COINCIDENT, None, &mut bonds);
        let mut end: Option<Id<Bond>> = None;
        for &h in bonds.iter().rev() {
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let other = self.g_nodes[self.bonds[pair].g_node].identity_class;
            if other <= 0 || other != class {
                continue;
            }
            match end {
                None => end = Some(pair),
                Some(first) if !self.has_fixed_parameter(first) && self.has_fixed_parameter(pair) => {
                    end = Some(pair);
                    break;
                }
                Some(_) => {}
            }
        }
        match end {
            Some(end) => {
                let between_fixed = self.d_nodes[self.bonds[end].d_node].flags & D_BETWEEN_FIXED != 0;
                assert!(
                    self.has_fixed_parameter(end) || between_fixed,
                    "the new COINCIDENT with a help point of create_coi (0x9a85b0) comes with task B.5"
                );
            }
            None => {
                assert!(
                    self.g_nodes[cp].identity_class == class || self.coincident_to(cp, g),
                    "DCM2_g_node::allowed_implication (0x5e6f50) in create_coi (0x9a85b0) comes with task B.5"
                );
            }
        }
        false
    }

    /// The branch of `create_coi` (0x9a85b0, decompiled lines 558 thru 643) for a spline `g` in a set that is not rigid
    /// (not the type 10), with the control point `cp` at the knot value `t`. O(b) in the bonds of `g`.
    ///
    /// `store_all_active(g, COINCIDENT)` gives the bonds, from the top of the stack. Each bond on `g` whose d node is
    /// not between fixed geometries (bit 1 of +296), with a point at the other end, acts if the identity class of the
    /// point is the class of `cp` (more than 0) with `a5`, or another class without `a5`, and if the bond has a fixed
    /// parameter at `t` ([`Self::fixed_parameter_at`]):
    ///
    /// - With `a5`: `prune_with_t_nodes(8, PRUNED)` of the d node. A d node that the prune changes makes the result
    ///   `true`.
    /// - Without `a5`: if `cp` and the point are not in one set, have different classes (+144), are not coincident
    ///   (`coincident_to`), and `allowed_implication(cp, point)` is `true`, and if one of them is free (+140 is not
    ///   0) or their COINCIDENT measure (`DCM2_dm_measure_dimension(cp, point, COINCIDENT)`) is less than L: the
    ///   IDENTICAL of `cp` and the point (`make_constraint(8)`, 0x5f12d0) at the head of `d`, and the result `true`.
    fn create_coi_in_set(&mut self, g: Id<GNode>, cp: Id<GNode>, t: f64, d: Id<NodeList<DNode>>, a5: bool) -> bool {
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut bonds);
        let mut result = false;
        for &h in bonds.iter().rev() {
            let node = self.bonds[h].d_node;
            if self.bonds[h].g_node != g || self.d_nodes[node].flags & D_BETWEEN_FIXED != 0 {
                continue;
            }
            let point = self.other_node(h);
            if self.geometry(point).kind != GeometryKind::POINT {
                continue;
            }
            let (class, other) = (self.g_nodes[cp].identity_class, self.g_nodes[point].identity_class);
            let same_class = other > 0 && class == other;
            if a5 != same_class || !self.fixed_parameter_at(h, t) {
                continue;
            }
            if a5 {
                // `prune_with_t_nodes(8, PRUNED)` (0x407d90).
                if self.prune_with_t_nodes(node, NodeStatus::Pruned) {
                    result = true;
                }
                continue;
            }
            let set = self.my_set(cp);
            let one_set = set.is_some() && set == self.my_set(point);
            if one_set || class == other || self.coincident_to(cp, point) || !self.allowed_implication(cp, point) {
                continue;
            }
            let free = |x: Id<GNode>| self.g_nodes[x].fixed.0 != 0;
            let near = free(cp) || free(point) || {
                let globals = self.bond_globals();
                let m = crate::measure::dimension_points::dm_measure_dimension(
                    &self.bond_geometry(cp),
                    &self.bond_geometry(point),
                    ConstraintKind::COINCIDENT.0,
                    &globals,
                );
                self.globals.resolutions.linear > m
            };
            if near {
                let p = self.partition_of(g);
                self.make_identical(p, cp, point, d);
                result = true;
            }
        }
        result
    }

    /// The branch of `create_coi` (0x9a85b0) with `a5`: each active COINCIDENT bond of the control point `cp`
    /// (`store_all_active`, from the top of the stack) whose pair is on the spline `g`. If the pair has a fixed
    /// parameter at `t` ([`Self::fixed_parameter_at`]), the d node gets `prune_with_t_nodes(2, PRUNED)`
    /// ([`Self::prune_with_t_nodes`]) with `use_t_nodes` of the d node (slot 28), else
    /// `prune_without_equal_parameter(PRUNED)` ([`Self::prune_without_equal_parameter`]). The result becomes `true`
    /// (the result of `fixed_parameter_at`). O(b) in the bonds of `cp`.
    fn prune_control_point_coincidents(&mut self, g: Id<GNode>, cp: Id<GNode>, t: f64) -> bool {
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(cp, ConstraintKind::COINCIDENT, None, &mut bonds);
        let mut result = false;
        for &h in bonds.iter().rev() {
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            if self.bonds[pair].g_node != g || !self.fixed_parameter_at(pair, t) {
                continue;
            }
            let d = self.bonds[h].d_node;
            if self.use_t_nodes(self.partition_of_d(d)) {
                let _ = self.prune_with_t_nodes(d, NodeStatus::Pruned);
            } else {
                self.prune_without_equal_parameter(d, NodeStatus::Pruned);
            }
            result = true;
        }
        result
    }

    /// The loop of `create_coi` (0x9a85b0) without `a5` over the stack `others` of the COINCIDENT bonds of the spline
    /// `g` to nodes that are not control points. O(b) in the bonds of the stack.
    ///
    /// A bond on `g` to a point with a fixed parameter at `t` ([`Self::fixed_parameter_at`]), not in the identity
    /// class of the control point `cp`, and not coincident to `cp`, goes to `allowed_implication`. Then the original
    /// can make an IDENTICAL between `cp` and the point.
    ///
    /// # Panics
    ///
    /// For such a bond: `allowed_implication` (0x5e6f50) and the IDENTICAL come with task B.5.
    fn guard_points_at_the_knot(&self, g: Id<GNode>, cp: Id<GNode>, t: f64, others: &[Id<Bond>]) {
        let class = self.g_nodes[cp].identity_class;
        for &h in others {
            if self.bonds[h].g_node != g {
                continue;
            }
            let point = self.other_node(h);
            let other = self.g_nodes[point].identity_class;
            let same_class = other > 0 && other == class;
            if self.geometry(point).kind != GeometryKind::POINT || same_class || !self.fixed_parameter_at(h, t) {
                continue;
            }
            assert!(
                other == class || self.coincident_to(cp, point),
                "DCM2_g_node::allowed_implication (0x5e6f50) and the IDENTICAL of a point at a knot in create_coi \
                 (0x9a85b0) come with task B.5"
            );
        }
    }

    /// `move_circle_tangent(g, list, D, a4)` (0x9ab090) of the spline `g`. O(b (b + k)) in the bonds of `g` and of
    /// its circles, and the k knots.
    ///
    /// With `a4`, or for a spline with no limits (slot 70), the result is `false`. Else `store_all_active(g, TANGENT)`
    /// gives the bonds, from the top of the stack. Each bond to a circle (the types 2 and 12) does these steps:
    ///
    /// 1. A d node with a specified alignment (the flag 0x40 of its dimension data, slot 40) does nothing.
    /// 2. The end of the spline: with a fixed parameter (`has_fixed_parameter`), the parameter at the lower limit
    ///    (`parameter_at`) gives the start, else at the upper limit the end. Else the COINCIDENT bonds of the circle
    ///    (`store_all_active`, from the top of the stack): the first point that is the control point 0
    ///    (`is_a_control_point(point, false, &i)`, 0x989ab0) gives the start, and the first point that is the last
    ///    control point gives the end. With no end, the bond does nothing.
    /// 3. The `order` knots at the end (from the knot 0 for the start, else from the knot n) must be equal (slot 85
    ///    with the first of them). Else the bond does nothing.
    /// 4. The two control points at the end (0 and 1, or n − 1 and n − 2). If the two are not null and the second is
    ///    dragged directly (`being_dragged_directly(false)`), the original makes a line through the two points (or a new
    ///    line with two COINCIDENT bonds), a TANGENT to the circle, and a COINCIDENT of the first point and the
    ///    circle. Then the result is `true`.
    ///
    /// The result is `false` in each other case.
    ///
    /// # Panics
    ///
    /// For the new line and its constraints of step 4: task B.5.
    fn move_circle_tangent(&self, g: Id<GNode>, a4: bool) -> bool {
        if a4 || !self.spline(g).limits.limited {
            return false;
        }
        let mut tangents = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::TANGENT, None, &mut tangents);
        for &h in tangents.iter().rev() {
            let circle = self.other_node(h);
            if !matches!(
                self.geometry(circle).kind,
                GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE
            ) {
                continue;
            }
            if self.d_nodes[self.bonds[h].d_node].data.flags & crate::model::dimension::flags::ALIGNMENT_SPECIFIED != 0
            {
                continue;
            }
            let Some(start) = self.circle_tangent_end(g, h, circle) else {
                continue;
            };
            let spline = self.spline(g);
            let order = spline.curve.degree + 1;
            let n = spline.control_nodes.len();
            let first = if start { 0 } else { n };
            let knots = &spline.curve.knots;
            let t = knots[first];
            if !(first + 1..first + order).all(|i| self.parameter_values_equal(g, t, knots[i])) {
                continue;
            }
            let (p, q) = if start {
                (self.control_point(g, 0), self.control_point(g, 1))
            } else {
                (self.control_point(g, n - 1), self.control_point(g, n - 2))
            };
            if let (Some(_), Some(q)) = (p, q) {
                assert!(
                    !self.being_dragged_directly(q, false),
                    "the new TANGENT line of move_circle_tangent (0x9ab090) of a dragged control point comes with task \
                     B.5"
                );
            }
        }
        false
    }

    /// Step 2 of [`Self::move_circle_tangent`]: `Some(true)` for the start of the spline `g`, `Some(false)` for its
    /// end, or `None`, for the TANGENT bond `h` of `g` to `circle`. O(b n) in the COINCIDENT bonds of the circle and the
    /// n control points.
    fn circle_tangent_end(&self, g: Id<GNode>, h: Id<Bond>, circle: Id<GNode>) -> Option<bool> {
        let limits = self.spline(g).limits;
        if self.has_fixed_parameter(h) {
            if self.parameter_at(h, limits.lo) {
                return Some(true);
            }
            if self.parameter_at(h, limits.hi) {
                return Some(false);
            }
        }
        let n = self.spline(g).control_nodes.len();
        let mut coincidents = Vec::new();
        self.store_active_bonds_of_kind(circle, ConstraintKind::COINCIDENT, None, &mut coincidents);
        for &c in coincidents.iter().rev() {
            let point = self.other_node(c);
            if self.geometry(point).kind != GeometryKind::POINT {
                continue;
            }
            // `is_a_control_point(point, false, &i)` (0x989ab0): the first index of the point in the control points.
            match (0..n).find(|&i| self.control_point(g, i) == Some(point)) {
                Some(0) => return Some(true),
                Some(i) if i + 1 == n => return Some(false),
                _ => {}
            }
        }
        None
    }

    /// `DCM2_h_node::fixed_parameter_at(t)` (0x85a250) of the bond `h`. O(1), and O(p²) in the degree of a spline with
    /// t nodes.
    ///
    /// With `use_t_nodes` (of the partition of the node of `h`): the fixed value v of `fixed_t_value`
    /// ([`Self::fixed_t_value`]), and with a value, `DCM2_geometry::parameters_within_resolution` (0x77ce30,
    /// [`Self::parameters_within_resolution`]) of the curve of the t node (slot 377) with (v, the side 2) first and
    /// (t, the side 2) second. No value gives `false`.
    ///
    /// Else `true` if the bond has a fixed p node (+248 is 0) whose parameter is equal to `t`. The decompiled text
    /// loses an argument of the last call. The disassembly (0x85a33f thru 0x85a35b) gives slot 85 of the geometry of
    /// the bond with `xmm0` the result of `DCM2_p_node::parameter_value` and `xmm1` the argument `t`:
    /// [`Self::parameter_values_equal`].
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::fixed_t_value`] and of the called functions.
    pub(crate) fn fixed_parameter_at(&self, h: Id<Bond>, t: f64) -> bool {
        let g = self.bonds[h].g_node;
        if self.use_t_nodes(self.partition_of(g)) {
            let Some(v) = self.fixed_t_value(h) else {
                return false;
            };
            let node = self.bonds[h].t_node.expect("a fixed t value comes from a t node");
            let curve = self.t_parametric(node).expect("a t node has its curve");
            return self.parameters_within_resolution(curve, (v, 2), (t, 2));
        }
        let Some(&p) = self.p_nodes.by_bond.get(&h) else {
            return false;
        };
        if self.p_nodes.nodes[p].fixed != FixedState::FIXED {
            return false;
        }
        let value = self.p_node_parameter_value(p);
        self.parameter_values_equal(g, value, t)
    }

    /// `DCM2_h_node::fixed_t_value(&v)` (0x859e00) of the bond `h`: the value of a fixed t parameter, or `None`. O(1).
    ///
    /// 1. No t node (+80) gives `None`.
    /// 2. A fixed t node (+140 is 0) gives its value (slot 382, `DCM2_t_node::value`, in the present apply state).
    /// 3. Else a t node whose scalar class has the state 3 (`fc_state`, fixed) gives `DCM2_constrained_value::value(0)`
    ///    of the class.
    /// 4. Each other case reads the t value g node (`my_t_value`): with the state 3 (+532) of that node, its value.
    ///    The port makes no t value g node (`my_t_value` gives null), thus the result is `None`.
    ///
    /// # Panics
    ///
    /// For step 3: the constrained value of a scalar class has no port here (task C.1ml).
    pub(crate) fn fixed_t_value(&self, h: Id<Bond>) -> Option<f64> {
        let t = self.bonds[h].t_node?;
        if self.g_nodes[t].fixed == FixedState::FIXED {
            let data = self.g_nodes[t].t_node.as_deref().expect("a t node has its data");
            return Some(crate::model::scalar_freedom::value(
                data.start,
                &data.transforms,
                self.globals.apply_state,
            ));
        }
        if self
            .own_type_class(t)
            .is_some_and(|c| self.type_classes.class(c).state == crate::system::type_classes::FcState::Fixed)
        {
            crate::system::t_nodes::t_node_stop(
                "DCM2_constrained_value::value of the fixed scalar class in DCM2_h_node::fixed_t_value",
                0x85_9e00,
            );
        }
        None
    }

    /// `DCM2_p_node::parameter_value()` (0x853440) of the p node `p`: `parameter(true)` (slot 4) of the help point of
    /// the end of the bond of `p` (+112), in the apply state. The original reads the help point with
    /// `enquire_help_point` (single-geometry data) or with slot 16 of the dimension data. The port keeps the help
    /// parameter of each end in the d node. O(1).
    ///
    /// # Panics
    ///
    /// For an end with no help parameter: the original calls slot 4 of a null help object.
    pub(crate) fn p_node_parameter_value(&self, p: Id<PNode>) -> f64 {
        let h = self.p_nodes.nodes[p].bond;
        let node = &self.d_nodes[self.bonds[h].d_node];
        let i = usize::from(node.bonds[1] == h);
        let Some(end) = node.data.parameters[i] else {
            panic!("DCM2_p_node::parameter_value (0x853440) of an end with no help parameter")
        };
        end.help.parameter(self.globals.apply_state, true)
    }

    /// `DCM2_ellipse::parameter_values_equal(a, b)` (slot 85, 0x43ff60) of the ellipse `g`: `true` if E (manager
    /// globals +104) is more than |a − b|, else if L (manager globals +88) is more than the distance of the two
    /// points (`DCM2_ellipse_point`, 0x43fde0). O(1).
    ///
    /// # Panics
    ///
    /// For a copy of an ellipse (slot 85 of `DCM2_copy_geometry`, task C.1gc).
    fn ellipse_parameter_values_equal(&self, g: Id<GNode>, a: f64, b: f64) -> bool {
        let r = &self.globals.resolutions;
        if r.relative > (a - b).abs() {
            return true;
        }
        let geometry = self.bond_geometry(g);
        assert!(
            !geometry.copy,
            "slot 85 (parameter_values_equal) of a copy of an ellipse comes with task C.1gc"
        );
        let view = self.bond_globals().view;
        let pa = crate::construct::ellipse::ellipse_point(&geometry, a, &view);
        let pb = crate::construct::ellipse::ellipse_point(&geometry, b, &view);
        r.linear > (pa - pb).length()
    }

    /// `DCM2_geometry::parameter_values_equal(a, b)` (slot 85, 0x76dee0) of the geometry of `g`. O(1).
    ///
    /// The function first snaps the two values (slot 227, `DCM2_parametric::snapped_parameter`, 0x307ba0). The byte
    /// +48 of the discontinuity map of the measured spline is 0, thus the values do not change (measured in
    /// `b3_comsol_spline`). The port keeps no discontinuity map. A spline with limits (slot 66) and the alias 3 gives
    /// `true` if the parametric accuracy (slot 187) is more than |a − b| (`comisd` with `ja` at 0x76df93).
    ///
    /// Else the evaluation branch: slot 61 (`transformed`, the side 2) gives P(a), P′(a), P(b), and P′(b). If L
    /// (manager globals +88) is not more than |P(a) − P(b)|, the result is `false`. The mean speed s = (|P′(b)| +
    /// |P′(a)|) · 0.5: s ≤ Lg (g2 globals +88, `jbe`, also for a NaN) gives `true`. Else the result is L / s > |a − b|
    /// (`setnbe`).
    ///
    /// A spline with no limits first maps a and b into the period (`map_to_period` with E) and tests the two wrapped
    /// differences |((a + hi) − lo) − b| and |(a − (hi − lo)) − b| against the accuracy, as
    /// `app_parametric_values_equal` does. Its result is also `true` if L / s is more than one of the two.
    ///
    /// # Panics
    ///
    /// For a geometry that is not a spline or a conic: task B.3. A conic has the limits 1 and 0 (0x305a80), the alias 3
    /// (`DCM2_parametric::alias`, 0x76d270), and no discontinuity, and its slot 61 is the conic evaluator.
    pub(crate) fn parameter_values_equal(&self, g: Id<GNode>, a: f64, b: f64) -> bool {
        let kind = self.geometry(g).kind;
        if kind == GeometryKind::ELLIPSE {
            return self.ellipse_parameter_values_equal(g, a, b);
        }
        if kind == GeometryKind::PARAMETRIC {
            return self.app_parametric_values_equal(g, a, b);
        }
        assert!(
            matches!(kind, GeometryKind::SPLINE | GeometryKind::CONIC),
            "DCM2_geometry::parameter_values_equal (0x76dee0) of the geometry type {} comes with task B.3",
            kind.0
        );
        let limits = if kind == GeometryKind::CONIC {
            crate::model::help_parameter::ParametricLimits {
                limited: true,
                hi: 1.0,
                lo: 0.0,
            }
        } else {
            self.spline(g).limits
        };
        let relative = self.globals.resolutions.relative;
        let accuracy = limits.accuracy(relative);
        let wrapped = |a: f64, b: f64| {
            (
                ((a + limits.hi) - limits.lo - b).abs(),
                (a - (limits.hi - limits.lo) - b).abs(),
            )
        };
        let (mut a, mut b) = (a, b);
        if !limits.limited {
            // A periodic spline maps a and b into the period first.
            a = crate::model::help_parameter::map_to_period(a, relative, limits.hi, limits.lo);
            b = crate::model::help_parameter::map_to_period(b, relative, limits.hi, limits.lo);
            let (w1, w2) = wrapped(a, b);
            if accuracy > w1 || accuracy > w2 {
                return true;
            }
        }
        let difference = (a - b).abs();
        if accuracy > difference {
            return true;
        }
        let view = self.bond_globals().view;
        let geometry = self.bond_geometry(g);
        let (e1, e2) = if kind == GeometryKind::CONIC {
            (
                geometry.conic_evaluator(&view, a, true),
                geometry.conic_evaluator(&view, b, true),
            )
        } else {
            (
                geometry.spline_evaluator(&view, a, true, 2),
                geometry.spline_evaluator(&view, b, true, 2),
            )
        };
        let linear = self.globals.resolutions.linear;
        if crate::branch::jbe(linear, (e1.point - e2.point).length()) {
            return false;
        }
        let speed = (e2.first.length() + e1.first.length()) * 0.5;
        if crate::branch::jbe(speed, self.globals.linear_accuracy) {
            return true;
        }
        let ratio = linear / speed;
        let result = ratio > difference;
        if limits.limited {
            return result;
        }
        let (w1, w2) = wrapped(a, b);
        ratio > w1 || ratio > w2 || result
    }

    /// `DCM2_geometry::parameter_values_equal(a, b)` (slot 85, 0x76dee0) of a parametric curve of the application (the
    /// type 4, the alias 3 of `DCM2_parametric::alias`, 0x76d270). O(1), plus two callbacks at most.
    ///
    /// 1. a and b become the snapped parameters of the discontinuity map (slot 227). The accuracy is slot 187, and the
    ///    limits (hi, lo) are slot 66 (with the parameters of an active extension).
    /// 2. A curve with no limits maps a and b into the period (`DCM2_g_misc::map_to_period` with E, the manager
    ///    globals +104). If the accuracy is more than |((a + hi) − lo) − b| or |(a − (hi − lo)) − b|, the result is
    ///    `true`.
    /// 3. The accuracy more than |a − b| gives `true`.
    /// 4. Slot 61 (`transformed`, the side 2) gives P and P′ at a and at b. L (manager globals +88) not more than
    ///    |P(a) − P(b)| gives `false`. The mean speed s = (|P′(b)| + |P′(a)|) · 0.5 with s ≤ Lg (g2 globals +88, `jbe`)
    ///    gives `true`. The result is L / s > |a − b|. A curve with no limits also gives `true` if L / s is more than
    ///    one of the two differences of step 2.
    fn app_parametric_values_equal(&self, g: Id<GNode>, a: f64, b: f64) -> bool {
        let curve = self.parametric_curve(g);
        let mut a = curve.discontinuities.snapped_parameter(a);
        let mut b = curve.discontinuities.snapped_parameter(b);
        let accuracy = curve.accuracy;
        let limits = curve.limits();
        let wrapped = |a: f64, b: f64| {
            (
                ((a + limits.hi) - limits.lo - b).abs(),
                (a - (limits.hi - limits.lo) - b).abs(),
            )
        };
        if !limits.limited {
            let relative = self.globals.resolutions.relative;
            a = crate::model::help_parameter::map_to_period(a, relative, limits.hi, limits.lo);
            b = crate::model::help_parameter::map_to_period(b, relative, limits.hi, limits.lo);
            let (w1, w2) = wrapped(a, b);
            if accuracy > w1 || accuracy > w2 {
                return true;
            }
        }
        let difference = (a - b).abs();
        if accuracy > difference {
            return true;
        }
        let view = self.bond_globals().view;
        let geometry = self.bond_geometry(g);
        let wanted = crate::construct::parametric::POINT_AND_TANGENT;
        let e1 = geometry.parametric_app_evaluator(&view, a, true, 2, wanted);
        let e2 = geometry.parametric_app_evaluator(&view, b, true, 2, wanted);
        let linear = self.globals.resolutions.linear;
        if crate::branch::jbe(linear, (e1.point - e2.point).length()) {
            return false;
        }
        let speed = (e2.first.length() + e1.first.length()) * 0.5;
        if crate::branch::jbe(speed, self.globals.linear_accuracy) {
            return true;
        }
        let ratio = linear / speed;
        let result = ratio > difference;
        if limits.limited {
            return result;
        }
        let (w1, w2) = wrapped(a, b);
        ratio > w1 || ratio > w2 || result
    }
}

#[cfg(test)]
pub(super) mod tests {
    use dcm_types::AppPtr;

    use super::{KnotCall, knot_calls};
    use crate::model::arena::Id;
    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use crate::model::list::nodes_of;
    use crate::model::status::NodeStatus;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::spline::SplineInput;
    use crate::system::spline::bits::{CP_G_NODES, KNOT_VECTOR};
    use crate::system::test_app::{Shape, TestApp};
    use crate::system::{Partition, System};

    /// The cubic knots of `b3_comsol_spline`: the two ends are clamped.
    const CLAMPED: [f64; 8] = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
    /// The parametric accuracy that `gdb` measured for the spline of `b3_comsol_spline` (2.2204460492503131e-15): the
    /// relative resolution times the span 1 of the knots.
    const ACCURACY: f64 = 10.0 * f64::EPSILON;

    /// The model of `b3_comsol_spline` after `process_spline_g_nodes`, with the identity classes 1 to 4 on the points
    /// and 5 on the spline. Return the system, the partition, the spline, and the four points.
    pub(in crate::system::graph_rules) fn comsol() -> (System<TestApp>, Id<Partition>, Id<GNode>, Vec<Id<GNode>>) {
        let mut app = TestApp::default();
        for (i, p) in [[0.0, 0.0], [1.0, 2.0], [3.0, 2.0], [4.0, 0.0]].iter().enumerate() {
            app.shapes.insert(i + 1, Shape::Point(*p));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let points: Vec<_> = (1..=4)
            .map(|i| s.add_g(AppPtr::from_addr(i)).expect("a point"))
            .collect();
        s.fix(points[0]);
        s.fix(points[3]);
        let cp: Vec<_> = points.iter().copied().map(Some).collect();
        let data = SplineInput {
            mask: 0x3c7,
            given: KNOT_VECTOR | CP_G_NODES,
            rigidity: 3,
            degree: 3,
            cp_n: 4,
            knots: &CLAMPED,
            cp_g_nodes: &cp,
            ..SplineInput::default()
        };
        let g = s.add_spline_g(AppPtr::from_addr(5), &data).node.expect("a spline");
        assert!(s.partition());
        let p = s.partition_of(g);
        s.partitions[p].global_data.count_geometry(GeometryKind::SPLINE);
        assert!(s.process_spline_g_nodes(p));
        for (class, &point) in (1..).zip(&points) {
            s.g_nodes[point].identity_class = class;
        }
        s.g_nodes[g].identity_class = 5;
        s.app.take_log();
        (s, p, g, points)
    }

    /// The d nodes of the system dimension list of `p` with their type and their status, from the head.
    pub(in crate::system::graph_rules) fn nodes(s: &System<TestApp>, p: Id<Partition>) -> Vec<(Id<DNode>, i32, i32)> {
        nodes_of(&s.d_nodes, &s.d_lists, s.partitions[p].system_dimensions)
            .into_iter()
            .map(|d| (d, s.d_nodes[d].kind.0, s.d_status(d)))
            .collect()
    }

    #[test]
    fn the_knots_of_the_clamped_cubic_give_the_measured_calls() {
        // Measured with gdb in b3_comsol_spline: create_coi(1, 0), imply_tan(0, 1), create_coi(4, 3), imply_tan(3, 2).
        let calls = knot_calls(&CLAMPED, 4, 4, ACCURACY);
        assert_eq!(
            calls,
            [
                KnotCall::Coincident { knot: 1, index: 0 },
                KnotCall::Tangent {
                    first: 0,
                    second: 1,
                    t: 0.0
                },
                KnotCall::Coincident { knot: 4, index: 3 },
                KnotCall::Tangent {
                    first: 3,
                    second: 2,
                    t: 1.0
                },
            ]
        );
    }

    #[test]
    fn an_inner_run_of_knots_gives_a_coincident_with_no_tangent() {
        // The start index 4 of the inner run is not less than the order, and the knot index 6 is less than n.
        let knots = [0.0, 0.0, 0.0, 0.0, 0.5, 0.5, 0.5, 1.0, 1.0, 1.0, 1.0];
        let calls = knot_calls(&knots, 4, 7, ACCURACY);
        assert_eq!(
            &calls[2..],
            [
                KnotCall::Coincident { knot: 4, index: 3 },
                KnotCall::Coincident { knot: 7, index: 6 },
                KnotCall::Tangent {
                    first: 6,
                    second: 5,
                    t: 1.0
                },
            ]
        );
        // A NaN knot starts a new run, and a spline with three knot indices or less gives no call.
        assert!(knot_calls(&[0.0, 0.0, f64::NAN, 0.0, 1.0], 2, 2, ACCURACY).is_empty());
        assert!(knot_calls(&[0.0, 0.0, 1.0], 1, 2, ACCURACY).is_empty());
    }

    #[test]
    fn without_a3_the_rule_changes_nothing() {
        let (mut s, p, _, _) = comsol();
        let before = nodes(&s, p);
        let (unknown, system) = (s.partitions[p].unknown, s.partitions[p].system_dimensions);
        assert!(!s.imply_spline_control_constraints(unknown, system, false));
        assert_eq!(nodes(&s, p), before);
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn with_a3_the_rule_prunes_the_two_implied_coincidents_and_their_parameter_values() {
        // Measured with gdb in b3_comsol_spline: the prunes of the COINCIDENT and then of its PARAMETER_VALUE, first
        // for the point 1 and then for the point 4. The four DEPENDENCE nodes stay active.
        let (mut s, p, g, points) = comsol();
        let (unknown, system) = (s.partitions[p].unknown, s.partitions[p].system_dimensions);
        assert!(s.imply_spline_control_constraints(unknown, system, true));
        let after = nodes(&s, p);
        let pruned = NodeStatus::Pruned as i32;
        let kinds: Vec<_> = after.iter().map(|&(_, kind, status)| (kind, status)).collect();
        assert_eq!(&kinds[..4], &[(46, pruned), (6, pruned), (46, pruned), (6, pruned)]);
        for &(d, kind, status) in &after {
            let passive = s.d_nodes[d].bonds.map(|h| s.bonds[h].passive);
            assert_eq!(passive, [status == pruned; 2]);
            assert_eq!(status == pruned, kind != ConstraintKind::DEPENDENCE.0);
        }
        // The bonds of the spline go to the tail of its list in the sequence of the prunes.
        let [value4, coincident4, value1, coincident1] = [0, 1, 2, 3].map(|i| after[i].0);
        let tail: Vec<_> = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g].bonds)
            .into_iter()
            .rev()
            .take(4)
            .collect();
        let first = |d: Id<DNode>| s.d_nodes[d].bonds[0];
        assert_eq!(
            tail,
            [first(coincident4), first(value4), first(coincident1), first(value1)]
        );
        assert_eq!(s.bonds[first(coincident1)].g_node, g);
        assert_eq!(s.bonds[s.d_nodes[coincident1].bonds[1]].g_node, points[0]);
        assert_eq!(s.bonds[s.d_nodes[coincident4].bonds[1]].g_node, points[3]);
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn a_fixed_parameter_needs_the_value_of_the_knot() {
        let (s, p, _, _) = comsol();
        let coincident = nodes(&s, p)[3].0;
        let h = s.d_nodes[coincident].bonds[0];
        assert!(s.fixed_parameter_at(h, 0.0));
        assert!(s.fixed_parameter_at(h, 1.0e-15));
        let point_end = s.d_nodes[coincident].bonds[1];
        assert!(
            !s.fixed_parameter_at(point_end, 0.0),
            "the end on the point has no p node"
        );
    }

    #[test]
    fn a_parameter_far_from_the_knot_compares_the_points() {
        let (s, p, g, _) = comsol();
        let coincident = nodes(&s, p)[3].0;
        // The two points are far apart, thus the values are not equal.
        assert!(!s.fixed_parameter_at(s.d_nodes[coincident].bonds[0], 0.5));
        // Two values whose points are nearer than L, with a speed of the order of 1, are equal if the difference is
        // less than L / s.
        assert!(s.parameter_values_equal(g, 0.5, 0.5 + 1.0e-12));
        assert!(!s.parameter_values_equal(g, 0.5, 0.5 + 1.0e-6));
    }
}
