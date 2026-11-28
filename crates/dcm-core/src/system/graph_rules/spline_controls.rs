//! `DCM2_imply_spline_control_constraints(unknown_list, system_dimension_list, a3)` (0x9ab940) with its static
//! functions `imply_spline_control_con_int` (0x9aaa70), `create_coi` (0x9a85b0), `imply_tan` (0x9a9a00), and
//! `move_circle_tangent` (0x9ab090).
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

/// The type bits of a set geometry (0x4000380): a node with a member list (slot 26).
const SET_TYPE_BITS: u32 = 0x400_0380;
/// The bit of d node +296 for a d node between two fixed geometries.
const D_BETWEEN_FIXED: u32 = 2;
/// The bit of d node +296 for an identity (a COINCIDENT of two geometries of one class).
const D_IDENTITY: u32 = 1;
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
    /// # Panics
    ///
    /// For a node with a member list (a set, slot 26): the original calls the rule on the members (task B.5). Also
    /// for the panics of the called functions.
    pub(crate) fn imply_spline_control_constraints(
        &mut self,
        list: Id<NodeList<GNode>>,
        d: Id<NodeList<DNode>>,
        a3: bool,
    ) -> bool {
        let mut result = false;
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            let geometry = self.geometry(g);
            assert!(
                geometry.type_bit & SET_TYPE_BITS == 0,
                "the members of a set in DCM2_imply_spline_control_constraints (0x9ab940) come with task B.5"
            );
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
                KnotCall::Tangent { first, second, .. } => self.imply_tan(g, first, second),
            };
        }
        result
    }

    /// `DCM2_spline_g_node_data::control_point(i)` (slot 33) for an index of `imply_tan`, which can be −1. O(1).
    ///
    /// # Panics
    ///
    /// For an index out of the control points: the original reads outside of the array.
    fn control_point_at(&self, g: Id<GNode>, i: i32) -> Option<Id<GNode>> {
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
    /// A null control point gives `false`. The port has no set, thus `my_set(g)` is null. Slot 52 of the node data
    /// (`an_interp_dependent_spline`) is false for a spline that is not an interpolation spline. Then:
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
    /// For an interpolation spline, for t nodes, for the new COINCIDENT with a help point (`LABEL_54`, task B.5), and
    /// for `DCM2_g_node::allowed_implication` (0x5e6f50, task B.5).
    fn create_coi(
        &mut self,
        g: Id<GNode>,
        knot: usize,
        index: usize,
        _d: Id<NodeList<DNode>>,
        a5: bool,
        others: &[Id<Bond>],
    ) -> bool {
        let Some(cp) = self.control_point(g, index) else {
            return false;
        };
        assert!(
            self.spline(g).dependence != INTERP,
            "the interpolation conditions of create_coi (0x9a85b0) come with task B.3"
        );
        assert!(
            !self.use_t_nodes(self.partition_of(g)),
            "create_coi (0x9a85b0) with t nodes comes with task B.3"
        );
        let t = self.spline(g).curve.knots[knot];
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

    /// The branch of `create_coi` (0x9a85b0) with `a5`: each active COINCIDENT bond of the control point `cp`
    /// (`store_all_active`, from the top of the stack) whose pair is on the spline `g`. If the pair has a fixed
    /// parameter at `t` ([`Self::fixed_parameter_at`]), the d node gets `prune_without_equal_parameter(PRUNED)`
    /// ([`Self::prune_without_equal_parameter`]), and the result becomes `true`. O(b) in the bonds of `cp`.
    fn prune_control_point_coincidents(&mut self, g: Id<GNode>, cp: Id<GNode>, t: f64) -> bool {
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(cp, ConstraintKind::COINCIDENT, None, &mut bonds);
        let mut result = false;
        for &h in bonds.iter().rev() {
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            if self.bonds[pair].g_node != g || !self.fixed_parameter_at(pair, t) {
                continue;
            }
            self.prune_without_equal_parameter(self.bonds[h].d_node, NodeStatus::Pruned);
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

    /// `imply_tan(g, first, second, t, D, a6)` (0x9a9a00) of the spline `g` with no t node. O(b) in the bonds of `g`.
    ///
    /// The port has no set, thus `my_set(g)` is null (slot 52 of an interpolation spline skips that test). Two null
    /// control points, or a null second control point, give `false`. The control points of an interpolation spline
    /// are null (its `process_spline` makes no DEPENDENCE of a control point), thus it gives `false` here. For a
    /// spline that is not an interpolation spline, slot 52 of the node data is false, thus the function goes to
    /// `LABEL_29`. Then `store_all_active(g, TANGENT)`: only a bond to a line (the type 1) can act. With no such bond,
    /// the result is `false`.
    ///
    /// The interpolation spline arm is from reading (0x9a9a00 thru the label 27).
    ///
    /// # Panics
    ///
    /// For a null first and a second control point (`get_interpolation_point`, task B.3), for an interpolation spline
    /// with two control points (the loop over its control points, task B.3), and for an active TANGENT from the spline
    /// to a line (task B.5).
    fn imply_tan(&self, g: Id<GNode>, first: i32, second: i32) -> bool {
        assert!(
            !self.use_t_nodes(self.partition_of(g)),
            "imply_tan (0x9a9a00) with t nodes comes with task B.3"
        );
        let a = self.control_point_at(g, first);
        let b = self.control_point_at(g, second);
        assert!(
            a.is_some() || b.is_none(),
            "get_interpolation_point in imply_tan (0x9a9a00) comes with task B.3"
        );
        if a.is_none() || b.is_none() {
            return false;
        }
        assert!(
            self.spline(g).dependence != INTERP,
            "the control point loop of an interpolation spline in imply_tan (0x9a9a00) comes with task B.3"
        );
        let mut tangents = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::TANGENT, None, &mut tangents);
        let line = tangents
            .iter()
            .any(|&h| self.geometry(self.other_node(h)).kind == GeometryKind::LINE);
        assert!(
            !line,
            "imply_tan (0x9a9a00) of a spline with a TANGENT to a line comes with task B.5"
        );
        false
    }

    /// `move_circle_tangent(g, list, D, a4)` (0x9ab090) of the spline `g`. O(b) in the bonds of `g`.
    ///
    /// With `a4`, or for a spline with no limits (slot 70), the result is `false`. Else `store_all_active(g,
    /// TANGENT)`: only a bond to a circle (the types 2 and 12) can act. With no such bond, the result is `a4`, thus
    /// `false`.
    ///
    /// # Panics
    ///
    /// For an active TANGENT from the spline to a circle: the new line and its constraints come with task B.5.
    fn move_circle_tangent(&self, g: Id<GNode>, a4: bool) -> bool {
        if a4 || !self.spline(g).limits.limited {
            return false;
        }
        let mut tangents = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::TANGENT, None, &mut tangents);
        let circle = tangents.iter().any(|&h| {
            matches!(
                self.geometry(self.other_node(h)).kind,
                GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE
            )
        });
        assert!(
            !circle,
            "move_circle_tangent (0x9ab090) of a spline with a TANGENT to a circle comes with task B.5"
        );
        false
    }

    /// The guard of `DCM2_some_preprocessing::prune_between_parametric_bonds(list)` (0x6332a0), which
    /// `prune_overconstrained` calls on the dimension list (+104, decompiled line 2071) and on the system dimension list
    /// (+144, line 2075). The port has no body of the rule: the guard stops where the body can change a node. O(d b) in
    /// the d nodes of the list and the bonds of their nodes.
    ///
    /// The rule walks the list from the head and skips a d node with a passive first bond (+52 is 1). Then:
    ///
    /// - An identity (the bit 0 of +296) acts only if its two g nodes are regenerated parametrics
    ///   ([`Self::regenerated_parametric`]): `valid_parametric_identity` (0x40be10).
    /// - The types 41, 42 (with a pattern, the types 16 and 17, at the first bond), and 65 act only if a geometry of
    ///   their star is a regenerated parametric: the symmetry of two splines or two conics, and `prune_parametric_pin`
    ///   (0x62d8b0).
    /// - The types 15 and 24 (a DEPENDENCE) go to `p_node_prune_in_parallel_with_dependence` (0x632fa0). It acts on each
    ///   d node of `DCM2_d_node::parallel_constraints` (0x409190, refer to [`Self::parallel_dependence_constraints`])
    ///   that is not pruned (the status 14), has no bit 0x20 of +296, and is not an internal equal PARAMETER_VALUE
    ///   (+288 with the type 46): a satisfied d node is pruned (`prune(14)`, with the COINCIDENT of the p node of a
    ///   PARAMETER_VALUE), and each other d node gets slot 29 (`set_status(2)`).
    ///
    /// `gdb` measured the prune of the `InterpolationCurve` of `x2_comsol_spline` (the first `re_evaluate`):
    /// `p_node_prune_in_parallel_with_dependence` calls `satisfied` (slot 107) on the PARAMETER_VALUE of the last
    /// condition, the COINCIDENT nodes of the conditions 2 and 1 (with `DCM2_gm_turning_point` in
    /// `DCM2_get_dimension_points`), and the PARAMETER_VALUE of the condition 0. Then `passify_unusable_dimensions`
    /// with `a3` gets only the four DEPENDENCE nodes. Interpretation: the rule pruned the COINCIDENT and
    /// PARAMETER_VALUE nodes of the conditions.
    ///
    /// # Panics
    ///
    /// Where the body of the rule can change a node (task B.3).
    pub(crate) fn guard_prune_between_parametric_bonds(&self, list: Id<NodeList<DNode>>) {
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            let node = &self.d_nodes[d];
            let [h1, h2] = node.bonds;
            if self.bonds[h1].passive {
                continue;
            }
            let [g1, g2] = [h1, h2].map(|h| self.bonds[h].g_node);
            if node.flags & D_IDENTITY != 0 {
                assert!(
                    !(self.regenerated_parametric(g1) && self.regenerated_parametric(g2)),
                    "valid_parametric_identity (0x40be10) in prune_between_parametric_bonds (0x6332a0) comes with task \
                     B.3"
                );
                continue;
            }
            match node.kind.0 {
                41 | 42 | 65 => {
                    if node.kind.0 == 42 && !matches!(self.geometry(g1).kind.0, 16 | 17) {
                        continue;
                    }
                    let nodes = self.star_of_d(d).map_or_else(
                        || vec![g1, g2],
                        |star| vec![self.gact_node(star), self.goth_node(star), self.star_third_node(star)],
                    );
                    assert!(
                        !nodes.iter().any(|&g| self.regenerated_parametric(g)),
                        "the parametric symmetry or pin of the type {} in prune_between_parametric_bonds (0x6332a0) \
                         comes with task B.3",
                        node.kind.0
                    );
                }
                15 | 24 => {
                    let acts = self.parallel_dependence_constraints(d).into_iter().any(|e| {
                        let other = &self.d_nodes[e];
                        self.d_status(e) != 14
                            && other.flags & 0x20 == 0
                            && !(other.equal.is_some() && other.kind.0 == 46)
                    });
                    assert!(
                        !acts,
                        "p_node_prune_in_parallel_with_dependence (0x632fa0) of prune_between_parametric_bonds \
                         (0x6332a0) comes with task B.3"
                    );
                }
                _ => {}
            }
        }
    }

    /// The d nodes of `DCM2_d_node::parallel_constraints(stack)` (0x409190) of the DEPENDENCE `d`, in the sequence of the
    /// pops of the stack. O(b) in the bonds of the dependee.
    ///
    /// The active bonds of the dependee (the g node of the second bond, `store_all_active(stack, null)`, 0x5e85d0) whose
    /// pair is on the dependent (the g node of the first bond) give their d node, unless it is `d`, its type is 15, 24,
    /// or 55 (the clear bits of the mask 0xFF7FFFFFFEFF7FFF for the types 0 thru 55), or it is a dimension
    /// (`DCM2_v_node::a_dimension`, 0xb86360). The g node of each such bond is the dependee, thus the test of the
    /// parameters of the spline (the flag v5 of the decompiled text) has no effect.
    fn parallel_dependence_constraints(&self, d: Id<DNode>) -> Vec<Id<DNode>> {
        let [h1, h2] = self.d_nodes[d].bonds;
        let (dependent, dependee) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let mut bonds = Vec::new();
        self.store_active_bonds(dependee, None, &mut bonds);
        bonds
            .into_iter()
            .rev()
            .filter_map(|h| {
                let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
                let e = self.bonds[h].d_node;
                let kind = self.d_nodes[e].kind;
                let excluded =
                    u32::try_from(kind.0).is_ok_and(|k| k <= 0x37 && (0xFF7F_FFFF_FEFF_7FFF_u64 >> k) & 1 == 0);
                let keep = self.bonds[pair].g_node == dependent
                    && e != d
                    && !excluded
                    && !crate::numeric::cache::a_dimension(kind);
                keep.then_some(e)
            })
            .collect()
    }

    /// `DCM2_g_node::a_regenerated_parametric(false)` (0x7953c0) of `g`, for the guard of the parametric bonds. O(b) in
    /// the bonds of `g`.
    ///
    /// Only the types 4, 5, and 6 can give `true`. The port has no scalable set. A spline or a conic that is its own
    /// original with no split child gives `true` if it is not rigid (slot 24 of the node data, the rigidity `RIGID`) and
    /// not fixed (+140), because the port has no set. Each other node of these types gives `true` if a bond of `g` has a
    /// DEPENDENCE (the types 15 and 24) that is not pruned, with its first bond on `g`. The guard takes a conic as not
    /// rigid.
    ///
    /// # Panics
    ///
    /// For a split spline or conic (the branch of the rigid set, task B.3).
    fn regenerated_parametric(&self, g: Id<GNode>) -> bool {
        let kind = self.geometry(g).kind;
        if !matches!(kind.0, 4..=6) {
            return false;
        }
        if matches!(kind.0, 5 | 6) {
            assert!(
                !self.split_nodes.parent.contains_key(&g) && !self.split_nodes.parent.values().any(|&p| p == g),
                "a_regenerated_parametric (0x7953c0) of a split spline or conic comes with task B.3"
            );
            let rigid = kind == GeometryKind::SPLINE && self.spline(g).rigidity == 0;
            return !rigid && self.g_nodes[g].fixed != FixedState::FIXED;
        }
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .any(|h| {
                let e = self.bonds[h].d_node;
                matches!(self.d_nodes[e].kind.0, 15 | 24)
                    && self.d_status(e) != 14
                    && self.bonds[self.d_nodes[e].bonds[0]].g_node == g
            })
    }

    /// `DCM2_h_node::fixed_parameter_at(t)` (0x85a250) of the bond `h` with no t node: `true` if the bond has a fixed
    /// p node (+248 is 0) whose parameter is equal to `t`. O(1).
    ///
    /// The decompiled text loses an argument of the last call. The disassembly (0x85a33f thru 0x85a35b) gives slot 85
    /// of the geometry of the bond with `xmm0` the result of `DCM2_p_node::parameter_value` and `xmm1` the argument
    /// `t`: [`Self::parameter_values_equal`].
    ///
    /// # Panics
    ///
    /// For t nodes (`fixed_t_value`, task B.3), and for the panics of the called functions.
    pub(crate) fn fixed_parameter_at(&self, h: Id<Bond>, t: f64) -> bool {
        let g = self.bonds[h].g_node;
        assert!(
            !self.use_t_nodes(self.partition_of(g)),
            "DCM2_h_node::fixed_parameter_at (0x85a250) with t nodes comes with task B.3"
        );
        let Some(&p) = self.p_nodes.by_bond.get(&h) else {
            return false;
        };
        if self.p_nodes.nodes[p].fixed != FixedState::FIXED {
            return false;
        }
        let value = self.p_node_parameter_value(p);
        self.parameter_values_equal(g, value, t)
    }

    /// `DCM2_p_node::parameter_value()` (0x853440) of the p node `p`: `parameter(true)` (slot 4) of the help point of
    /// the end of the bond of `p` (+112), in the apply state. The original reads the help point with
    /// `enquire_help_point` (single-geometry data) or with slot 16 of the dimension data. The port keeps the help
    /// parameter of each end in the d node. O(1).
    ///
    /// # Panics
    ///
    /// For an end with no help parameter: the original calls slot 4 of a null help object.
    fn p_node_parameter_value(&self, p: Id<PNode>) -> f64 {
        let h = self.p_nodes.nodes[p].bond;
        let node = &self.d_nodes[self.bonds[h].d_node];
        let i = usize::from(node.bonds[1] == h);
        let Some(end) = node.data.parameters[i] else {
            panic!("DCM2_p_node::parameter_value (0x853440) of an end with no help parameter")
        };
        end.help.parameter(self.globals.apply_state, true)
    }

    /// `DCM2_geometry::parameter_values_equal(a, b)` (slot 85, 0x76dee0) of the geometry of `g`. O(1).
    ///
    /// The function first snaps the two values (slot 227, `DCM2_parametric::snapped_parameter`, 0x307ba0). The byte
    /// +48 of the discontinuity map of the measured spline is 0, thus the values do not change (measured in
    /// `b3_comsol_spline`). The port keeps no discontinuity map. A spline with limits (slot 66) and the alias 3 gives
    /// `true` if the parametric accuracy (slot 187) is more than |a − b| (`comisd` with `ja` at 0x76df93).
    ///
    /// # Panics
    ///
    /// For a geometry that is not a spline, for a spline with no limits (the branch of `map_to_period`), and for |a −
    /// b| not less than the accuracy (the branch of the evaluation, slot 61): task B.3.
    fn parameter_values_equal(&self, g: Id<GNode>, a: f64, b: f64) -> bool {
        let kind = self.geometry(g).kind;
        assert!(
            kind == GeometryKind::SPLINE,
            "DCM2_geometry::parameter_values_equal (0x76dee0) of the geometry type {} comes with task B.3",
            kind.0
        );
        let limits = self.spline(g).limits;
        assert!(
            limits.limited,
            "the periodic branch of DCM2_geometry::parameter_values_equal (0x76dee0) comes with task B.3"
        );
        let accuracy = limits.accuracy(self.globals.resolutions.relative);
        assert!(
            accuracy > (a - b).abs(),
            "the evaluation branch of DCM2_geometry::parameter_values_equal (0x76dee0) comes with task B.3"
        );
        true
    }
}

#[cfg(test)]
mod tests {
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
    fn comsol() -> (System<TestApp>, Id<Partition>, Id<GNode>, Vec<Id<GNode>>) {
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
    fn nodes(s: &System<TestApp>, p: Id<Partition>) -> Vec<(Id<DNode>, i32, i32)> {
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
    #[should_panic(expected = "the evaluation branch of DCM2_geometry::parameter_values_equal (0x76dee0)")]
    fn a_parameter_far_from_the_knot_stops() {
        let (s, p, _, _) = comsol();
        let coincident = nodes(&s, p)[3].0;
        let _ = s.fixed_parameter_at(s.d_nodes[coincident].bonds[0], 0.5);
    }

    #[test]
    #[should_panic(expected = "imply_tan (0x9a9a00) of a spline with a TANGENT to a line")]
    fn a_tangent_from_the_spline_to_a_line_stops() {
        let (mut s, p, g, _) = comsol();
        s.app.shapes.insert(6, Shape::Line([0.0, -1.0], [1.0, 0.0]));
        let line = s.add_g(AppPtr::from_addr(6)).expect("a line");
        let system = s.partitions[p].system_dimensions;
        let tangent = s.construct_plain_d_node(g, line, ConstraintKind::TANGENT, system);
        s.just_constructed(tangent);
        let unknown = s.partitions[p].unknown;
        let _ = s.imply_spline_control_constraints(unknown, system, false);
    }
}
