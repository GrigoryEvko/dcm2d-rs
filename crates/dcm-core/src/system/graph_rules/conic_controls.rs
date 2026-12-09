//! `DCM2_imply_and_prune_conic_control_constraints(unknown_list, system_dimension_list)` (0x3146b0, decompiled lines
//! 1434 and 1802 of `prune_overconstrained`, 0x644410): the COINCIDENT constraints that the control points of a Bezier
//! conic imply, and the prunes of the TANGENT constraints that they make redundant.
//!
//! A Bezier conic has three control points. The conic goes through the first control point at the low limit (0) and
//! through the last control point at the high limit (1), and there it is tangent to the line through that control
//! point and the middle control point. Thus a TANGENT of the conic to a line L at an end, with the middle control
//! point on L, implies that the end control point is on L, and the reverse. The four static functions of the rule:
//!
//! - `imply_point_control_point_coincident` (0x312710): a point on the conic at an end is the end control point.
//! - `process_tangent_lines` (0x313220): the TANGENT lines at the ends (the makes at 0x313825 and 0x313abd, and the
//!   prunes with `DCM2_prune_repeated_constraint` at 0x313977 and 0x313a5d).
//! - `conic_apex_coincidence` (0x3129d0): two TANGENT lines at the two ends meet at the middle control point.
//! - `process_circular_conic` (0x314390) with `process_tangent_line` (0x313d10): the TANGENT lines of a circular
//!   conic.
//!
//! Measured with `callgrind` on the `matrix` scenarios of the seeds 0 thru 149 (task C.1mf): the acts of
//! `process_tangent_lines` run in the seeds 36, 41, 42, and 136. Checked with `gdb` in the seed 136: with the list, a
//! TANGENT at the high limit (p = 1) with the COINCIDENT of the middle control point and no COINCIDENT of the two end
//! control points makes the COINCIDENT of the last control point (the end i = 1). With no list, the TANGENT at p = 1
//! and at p = 0 prunes the COINCIDENT of the middle control point with the COINCIDENT of the end as the second argument
//! of `DCM2_prune_repeated_constraint`. In the seed 42, the call with no list prunes the TANGENT (the end i = 0, no
//! fixed parameter).
//!
//! The port has no t node, thus the paths of the t node of a bond (+80) do not occur, and no TED star d node (the type
//! 73) exists. The limits of a conic with no extension (`DCM2_disable_parametric_extensions`) are 1 and 0 (slot 66,
//! 0x305a80).

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::model::status::NodeStatus;
use crate::system::nodes::{Bond, DNode, GNode, VNode};
use crate::system::type_classes::GComp;
use crate::system::{Partition, System};

/// The high limit of a conic (the first value of slot 66)
const HI: f64 = 1.0;
/// The low limit of a conic (the second value of slot 66)
const LO: f64 = 0.0;
/// The type 73: a star d node of a TED star (`DCM2_ted_star_d_node`)
const TED_STAR_D: i32 = 73;

impl<F: Application> System<F> {
    /// `DCM2_imply_and_prune_conic_control_constraints(unknown_list, D)` (0x3146b0) of the partition `p`, with the
    /// system dimension list D (line 1434) or with no list (line 1802). The result is `true` if a function makes or
    /// prunes a d node. O(n · s · b) for n nodes, s stacks, and b bonds of the walks.
    ///
    /// The rule returns `false` for an empty unknown list or a count of the conics (global data +32) of 0. Each conic
    /// (the type 6) of the unknown list from the head gets, with D: [`Self::imply_point_control_point_coincident`],
    /// [`Self::process_tangent_lines`], [`Self::conic_apex_coincidence`], and [`Self::process_circular_conic`]. With no
    /// list: `process_tangent_lines` (and `conic_apex_coincidence`, which gives `false` at once with no list). The
    /// result is the OR of the results.
    ///
    /// # Panics
    ///
    /// As the four functions.
    pub(crate) fn imply_and_prune_conic_control_constraints(
        &mut self,
        p: Id<Partition>,
        list: Option<Id<NodeList<DNode>>>,
    ) -> bool {
        let unknown = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        if unknown.is_empty() || self.partitions[p].global_data.conics == 0 {
            return false;
        }
        let mut result = false;
        for g in unknown {
            if self.geometry(g).kind != GeometryKind::CONIC {
                continue;
            }
            if let Some(d) = list {
                result |= self.imply_point_control_point_coincident(g, d);
                result |= self.process_tangent_lines(g, Some(d));
                result |= self.conic_apex_coincidence(g, d);
                result |= self.process_circular_conic(g, d);
            } else {
                result |= self.process_tangent_lines(g, None);
            }
        }
        result
    }

    /// `true` for a Bezier conic: slot 152 of the geometry (`DCM2_conic::bezier_conic`, the byte "bezier" of the
    /// `DCM2_con_2d` at +544). O(1).
    fn bezier_conic(&self, g: Id<GNode>) -> bool {
        self.conic(g).app.curve.bezier
    }

    /// The control point `i` of the conic `g` (slot 33 of the node data, `control_point(i)`), or `None`. O(1).
    pub(super) fn conic_control_point(&self, g: Id<GNode>, i: usize) -> Option<Id<GNode>> {
        self.conic(g).control_nodes.get(i).copied().flatten()
    }

    /// `DCM2_dim_end::parameter_value()` (0x389830) of `DCM2_h_node::dim_end()` (0x61dc40) of the bond `h`: the
    /// parameter of the help object of the end of the bond (slot 4 with `true`), in the apply state. O(1).
    ///
    /// # Panics
    ///
    /// For an end with no help object: the original calls slot 4 of a null help object.
    fn bond_end_parameter(&self, h: Id<Bond>) -> f64 {
        let node = &self.d_nodes[self.bonds[h].d_node];
        let end = node.data.parameters[usize::from(node.bonds[1] == h)].unwrap_or_else(|| {
            panic!("DCM2_dim_end::parameter_value (0x389830) of the bond {h:?} with no help object")
        });
        end.help.parameter(self.globals.apply_state, true)
    }

    /// `make_constraint(a, b, COINCIDENT, D, null, true, null, true, NOT_SPECIFIED, 3, false)` (0x5f0ff0) with the
    /// type classes of slot 51. O(b) plus the type classes.
    fn make_control_coincident(&mut self, a: Id<GNode>, b: Id<GNode>, list: Id<NodeList<DNode>>) -> Id<DNode> {
        let p = self.partition_of(a);
        let d = self.make_constraint(a, b, ConstraintKind::COINCIDENT, list);
        self.update_type_classes_of_new_d(p, d);
        d
    }

    /// The static `imply_point_control_point_coincident(conic, D)` (0x312710). The result is `true` if the function
    /// makes a COINCIDENT. O(s) in the COINCIDENT bonds of the conic.
    ///
    /// For a Bezier conic, with the control points C0 and C2: each point P of the stack of `store_all_active(6)` of
    /// the conic (from the top) whose identity class (+144, more than 0) is not the class of C0 or of C2, whose bond h
    /// has a p node with the fixed state 0 (`DCM2_g_node::parameter_node(h)` and +248), and whose end parameter t
    /// ([`Self::bond_end_parameter`]) is equal to the low limit (slot 85, [`Self::parameter_values_equal`]): the
    /// COINCIDENT of P and C0. Else with t equal to the high limit: the COINCIDENT of P and C2.
    ///
    /// # Panics
    ///
    /// For a null C0 or C2 with such a point (the original reads +144 of a null node), and as the makes.
    fn imply_point_control_point_coincident(&mut self, g: Id<GNode>, list: Id<NodeList<DNode>>) -> bool {
        if !self.bezier_conic(g) {
            return false;
        }
        let first = self.conic_control_point(g, 0);
        let last = self.conic_control_point(g, 2);
        let mut result = false;
        for h in self.active_stack(g, ConstraintKind::COINCIDENT) {
            let point = self.other_node(h);
            if self.geometry(point).kind != GeometryKind::POINT {
                continue;
            }
            let (c0, c2) = (
                first.expect("imply_point_control_point_coincident (0x312710) reads the control point 0"),
                last.expect("imply_point_control_point_coincident (0x312710) reads the control point 2"),
            );
            let class = self.g_nodes[point].identity_class;
            if class > 0 && (class == self.g_nodes[c0].identity_class || class == self.g_nodes[c2].identity_class) {
                continue;
            }
            if !self.has_fixed_parameter(h) {
                continue;
            }
            let t = self.bond_end_parameter(h);
            if self.parameter_values_equal(g, t, LO) {
                self.make_control_coincident(point, c0, list);
                result = true;
            } else if self.parameter_values_equal(g, t, HI) {
                self.make_control_coincident(point, c2, list);
                result = true;
            }
        }
        result
    }

    /// The static `process_tangent_lines(conic, D)` (0x313220). The result is `true` if the function makes a
    /// COINCIDENT or prunes a d node. O(s · b) in the TANGENT bonds of the conic and the bonds of the control points.
    ///
    /// For a Bezier conic with the three control points C0, C1, and C2: each line L of the stack of
    /// `store_all_active(TANGENT)` of the conic (from the top), with the bond h and the TANGENT T:
    ///
    /// 1. d1 is the COINCIDENT of C1 and L (`coincident_to`). With no list, d1 must exist.
    /// 2. For the end i = 0 (the low limit and C0) and then i = 1 (the high limit and C2), with the COINCIDENT d of
    ///    the control point of the end and L, the COINCIDENT o of the other end control point and L, and the end
    ///    parameter p of h:
    ///    - With no fixed parameter of h (`has_fixed_parameter`): |p − limit| must be 0.5 or less. With D: if d1 does
    ///      not exist, d must exist, and the COINCIDENT of C1 and L is d1. Then with no d and no o, the COINCIDENT of
    ///      the control point of the end and L. With no list: d must exist, then the prune of step 3 with the flag set.
    ///    - With a fixed parameter: `parameter_at(limit)` must be `true`. With D and no d1: the COINCIDENT of C1 and
    ///      L. With no list: the prune of step 3 with the flag clear.
    /// 3. The prune: for a fixed parameter, and for a T with an application pointer (dimension data +24) whose tangent
    ///    alignment is not 3, slot 58 (`prune(14)`) of d1 and `DCM2_prune_repeated_constraint(d1, d, null, false,
    ///    false)`. Else slot 58 of T and `DCM2_prune_repeated_constraint(T, null, null, false, false)`.
    ///
    /// With no result `true`, the type classes (`use_type_classes`) and no list: the TED star d nodes (the type 73) of
    /// the bond items of the type class of the conic.
    ///
    /// # Panics
    ///
    /// For an active TED star d node in the bond items of the type class of the conic, and for a conic with no type
    /// class there: the port has no TED star (task B.4). As the makes and the prunes.
    fn process_tangent_lines(&mut self, g: Id<GNode>, list: Option<Id<NodeList<DNode>>>) -> bool {
        if !self.bezier_conic(g) {
            return false;
        }
        let (Some(c0), Some(c1), Some(c2)) = (
            self.conic_control_point(g, 0),
            self.conic_control_point(g, 1),
            self.conic_control_point(g, 2),
        ) else {
            return false;
        };
        let mut result = false;
        for h in self.active_stack(g, ConstraintKind::TANGENT) {
            let line = self.other_node(h);
            if self.geometry(line).kind != GeometryKind::LINE {
                continue;
            }
            let mut d1 = self.coincident_d_node(c1, line);
            if list.is_none() && d1.is_none() {
                continue;
            }
            let limits = [LO, HI];
            let ends = [c0, c2];
            let d0 = self.coincident_d_node(c0, line);
            let d2 = self.coincident_d_node(c2, line);
            for i in 0..2 {
                let tangent = self.bonds[h].d_node;
                let p = self.bond_end_parameter(h);
                let (other, this) = if i == 0 { (d2, d0) } else { (d0, d2) };
                let fixed = self.has_fixed_parameter(h);
                let t = limits[i];
                let prune_flag = if fixed {
                    if !self.parameter_at(h, t) {
                        continue;
                    }
                    match list {
                        Some(d) => {
                            if d1.is_none() {
                                d1 = Some(self.make_control_coincident(c1, line, d));
                                result = true;
                            }
                            continue;
                        }
                        None => false,
                    }
                } else {
                    // `comisd` of |p − t| and 0.5 with `ja` (0x31373b): a NaN does not skip the end.
                    if (p - t).abs() > 0.5 {
                        continue;
                    }
                    match list {
                        Some(d) => {
                            if d1.is_none() {
                                if this.is_none() {
                                    continue;
                                }
                                d1 = Some(self.make_control_coincident(c1, line, d));
                                result = true;
                            } else if other.is_none() && this.is_none() {
                                self.make_control_coincident(ends[i], line, d);
                                result = true;
                            }
                            continue;
                        }
                        None => {
                            if this.is_none() {
                                continue;
                            }
                            true
                        }
                    }
                };
                result |= self.prune_tangent_or_coincident(tangent, d1, this, fixed, prune_flag);
            }
        }
        if result {
            return true;
        }
        if self.use_type_classes() && list.is_none() {
            self.guard_ted_stars_of_conic(g);
        }
        false
    }

    /// Step 3 of [`Self::process_tangent_lines`] with no list. The result is the result of slot 58. O(L) for the
    /// ladder of `DCM2_prune_repeated_constraint`.
    ///
    /// # Panics
    ///
    /// For a missing d1 (the caller makes sure that it exists), and as the prunes.
    fn prune_tangent_or_coincident(
        &mut self,
        tangent: Id<DNode>,
        d1: Option<Id<DNode>>,
        this: Option<Id<DNode>>,
        fixed: bool,
        flag: bool,
    ) -> bool {
        let data = &self.d_nodes[tangent].data;
        let prune_tangent = !fixed && (!data.has_app || (data.tan_alignment() == 3 && flag));
        if prune_tangent {
            let pruned = self.prune_d_node(tangent, NodeStatus::Pruned);
            let _ = self.prune_repeated_constraint_with(tangent, None, false, false);
            return pruned;
        }
        let d1 = d1.expect("process_tangent_lines (0x313220) prunes the COINCIDENT of the middle control point");
        let pruned = self.prune_d_node(d1, NodeStatus::Pruned);
        let _ = self.prune_repeated_constraint_with(d1, this, false, false);
        pruned
    }

    /// The walk of the TED star d nodes of `process_tangent_lines` with no list (0x3133f9 thru 0x3135b0): the bond
    /// items of the type class of the conic (`DCM2_g_node::type_class()`, the list +104) from the head. An item whose
    /// bond (+64) is active (+52 is 0) and has a TED star d node (the type 73) reads its TED star and its t node. O(i)
    /// in the items.
    ///
    /// # Panics
    ///
    /// For such an item, and for a conic with no type class: the port has no TED star and no t node (task B.4).
    fn guard_ted_stars_of_conic(&self, g: Id<GNode>) {
        let tt = self.active_tt(self.partition_of(g));
        let class = self
            .type_classes
            .type_class_unchecked(g, GComp::of_kind(self.geometry(g).kind), tt)
            .unwrap_or_else(|| {
                panic!("process_tangent_lines (0x313220) reads the type class of the conic {g:?}, which has none")
            });
        // The port makes no TED star, thus the items of the tables can have none, also if the make of the classes
        // stopped at a case that the port does not have: the walk reads the items with no check of the tables.
        for &i in &self.type_classes.classes[class].items {
            let Some(item) = self.type_classes.items.get(i) else {
                continue;
            };
            let d = self.bonds[item.bond].d_node;
            assert!(
                self.d_nodes[d].kind.0 != TED_STAR_D || self.bonds[item.bond].passive,
                "the TED star d node {d:?} of process_tangent_lines (0x313220) comes with task B.4"
            );
        }
    }

    /// The static `conic_apex_coincidence(conic, D)` (0x3129d0). The result is `true` if the function makes a
    /// COINCIDENT. O(s · b) in the TANGENT bonds of the conic and the COINCIDENT bonds of the two lines.
    ///
    /// For a Bezier conic with a middle control point C1, the walk of the lines L of the stack of
    /// `store_all_active(TANGENT)` of the conic (from the top, each line one time, the flagged nodes) finds the line A
    /// at the low limit and the line B at the high limit. With the bond h of L, the end parameter p of h, and a p node
    /// of h with the fixed state 0, L is at a limit if p is equal to the limit (slot 85). Else |p − limit| must be 0.5
    /// or less and the control point of the end (C0 or C2) must be coincident to L (`coincident_to`).
    ///
    /// 1. With no A, L is the test for A (the low limit). A success gives A = L and the TANGENT dA, and then L gets
    ///    the test for B also. A failure with a B goes to the next line. A failure with no B gives the test for B.
    /// 2. With A and B the walk stops. Else the test for B (the high limit): a success with A gives B = L and stops
    ///    the walk, a success with no A gives B = L, and a failure gives no B. Then the next line.
    /// 3. With A and B: A and B must not be in one positive identity class (+144), and must not be parallel (the class
    ///    +148). For each point P of `store_all_active(6)` of A (from the top) and each node Q of
    ///    `store_all_active(6)` of B (from the top), with the class c of P: c must be more than 0 (else the walk of P
    ///    stops), Q must have the class c, and C1 must not have it. Then with `collect_constraint_loops(2)` a
    ///    `DCM2_constraint_loop` "conic_apex_coincidence" with the two COINCIDENT d nodes, dA, dB, `add_path(P, Q,
    ///    512)`, and the new d node, and the COINCIDENT of P and C1.
    ///
    /// # Panics
    ///
    /// As the makes.
    fn conic_apex_coincidence(&mut self, g: Id<GNode>, list: Id<NodeList<DNode>>) -> bool {
        if !self.bezier_conic(g) {
            return false;
        }
        let c0 = self.conic_control_point(g, 0);
        let Some(c1) = self.conic_control_point(g, 1) else {
            return false;
        };
        let c2 = self.conic_control_point(g, 2);
        let mut flagged = std::collections::HashSet::new();
        let mut a: Option<(Id<GNode>, Id<DNode>)> = None;
        let mut b: Option<(Id<GNode>, Id<DNode>)> = None;
        for h in self.active_stack(g, ConstraintKind::TANGENT) {
            let line = self.other_node(h);
            if self.geometry(line).kind != GeometryKind::LINE || !flagged.insert(line) {
                continue;
            }
            let tangent = self.bonds[h].d_node;
            if a.is_none() {
                if self.apex_at_limit(g, h, line, LO, c0) {
                    a = Some((line, tangent));
                } else if b.is_some() {
                    continue;
                }
            }
            if b.is_some() {
                break;
            }
            if self.apex_at_limit(g, h, line, HI, c2) {
                b = Some((line, tangent));
                if a.is_some() {
                    break;
                }
            } else {
                b = None;
            }
        }
        let (Some((la, da)), Some((lb, db))) = (a, b) else {
            return false;
        };
        let class = self.g_nodes[la].identity_class;
        if (class > 0 && class == self.g_nodes[lb].identity_class) || self.g_parallel(la, lb) {
            return false;
        }
        let first = self.active_stack(la, ConstraintKind::COINCIDENT);
        if first.is_empty() {
            return false;
        }
        let second = self.active_stack(lb, ConstraintKind::COINCIDENT);
        if second.is_empty() {
            return false;
        }
        let p = self.partition_of(g);
        let mut result = false;
        for &h1 in &first {
            let point = self.other_node(h1);
            if self.geometry(point).kind != GeometryKind::POINT {
                continue;
            }
            for &h2 in &second {
                let c = self.g_nodes[point].identity_class;
                if c <= 0 {
                    break;
                }
                let q = self.other_node(h2);
                if c != self.g_nodes[q].identity_class || c == self.g_nodes[c1].identity_class {
                    continue;
                }
                let looped = self.collect_constraint_loops(p, 2).then(|| {
                    let mut members = vec![
                        VNode::D(self.bonds[h1].d_node),
                        VNode::D(self.bonds[h2].d_node),
                        VNode::D(da),
                        VNode::D(db),
                    ];
                    members.extend(
                        self.equivalence_path(point, q, GComp::POSITION)
                            .into_iter()
                            .map(VNode::D),
                    );
                    members
                });
                let made = self.make_control_coincident(point, c1, list);
                if let Some(mut members) = looped {
                    members.push(VNode::D(made));
                    self.partitions[p].plan.conic_control_loops.push(members);
                }
                result = true;
            }
        }
        result
    }

    /// The test of `conic_apex_coincidence` that the TANGENT bond `h` of the line `line` is at the limit `t`, with the
    /// control point `cp` of that end. O(b) in the COINCIDENT bonds of `cp`.
    ///
    /// With a p node of `h` with the fixed state 0 (`parameter_node` and +248): slot 85 of the conic with the end
    /// parameter p of `h` and `t`. Else |p − t| must be 0.5 or less (`comisd` with `ja`, a NaN passes), and `cp` must
    /// exist and be coincident to `line`.
    fn apex_at_limit(&self, g: Id<GNode>, h: Id<Bond>, line: Id<GNode>, t: f64, cp: Option<Id<GNode>>) -> bool {
        let p = self.bond_end_parameter(h);
        if self.has_fixed_parameter(h) {
            return self.parameter_values_equal(g, p, t);
        }
        if (p - t).abs() > 0.5 {
            return false;
        }
        cp.is_some_and(|cp| self.coincident_to(cp, line))
    }

    /// The static `process_circular_conic(conic, D)` (0x314390). The result is `true` if a call of
    /// [`Self::process_tangent_line`] makes a d node. O(s · b).
    ///
    /// For a Bezier conic (`DCM2_conic_g_node_data::a_bezier_conic`) that is circular
    /// (`DCM2_conic_g_node_data::circular`, the byte +585 of the conic) with the three control points C0, C1, and C2,
    /// C0 and C2 not in one positive identity class (+144): for each TANGENT bond h of the stack of
    /// `store_all_active(TANGENT)` of the conic (from the top) to a line, `process_tangent_line(D, h, C0, C1, C2, lo,
    /// hi)` and then `process_tangent_line(D, h, C2, C1, C0, hi, lo)`.
    ///
    /// # Panics
    ///
    /// As [`Self::process_tangent_line`].
    fn process_circular_conic(&mut self, g: Id<GNode>, list: Id<NodeList<DNode>>) -> bool {
        if !self.bezier_conic(g) || !self.conic(g).app.curve.circular {
            return false;
        }
        let (Some(c0), Some(c1), Some(c2)) = (
            self.conic_control_point(g, 0),
            self.conic_control_point(g, 1),
            self.conic_control_point(g, 2),
        ) else {
            return false;
        };
        let class = self.g_nodes[c0].identity_class;
        if class > 0 && class == self.g_nodes[c2].identity_class {
            return false;
        }
        let mut result = false;
        for h in self.active_stack(g, ConstraintKind::TANGENT) {
            if self.geometry(self.other_node(h)).kind != GeometryKind::LINE {
                continue;
            }
            result |= self.process_tangent_line(list, h, [c0, c1, c2], (LO, HI));
            result |= self.process_tangent_line(list, h, [c2, c1, c0], (HI, LO));
        }
        result
    }

    /// The static `process_tangent_line(D, h, A3, A4, A5, a6, a7)` (0x313d10) with a list (the only caller,
    /// [`Self::process_circular_conic`], has one). The result is `true` if the function makes a COINCIDENT. O(b) in
    /// the COINCIDENT bonds of the line.
    ///
    /// A passive h gives `false`. With the line G of h and the COINCIDENT tests c1, c2, and c3 of G to A3, A4, and A5
    /// (`coincident_to`): all three give `false`. With s = |a7 − a6|:
    ///
    /// - With a fixed parameter of h and `parameter_at(a6)`: the COINCIDENT of A4 and G with no c2, then of A3 and G
    ///   with no c1. The result is `true` for a make.
    /// - With a fixed parameter and `parameter_at(a7)`: `false`.
    /// - With a fixed parameter at neither: `false` if no test is true. Else the COINCIDENT of A3 and G with no c1,
    ///   of A4 and G with no c2, and of A5 and G with no c3. The result is `true` for a make.
    /// - With no fixed parameter and the end parameter p of h: if s / 3 > |a6 − p| (`comisd` with `jbe`): with c1,
    ///   the COINCIDENT of A4 and G with no c2; with no c1 and c2, the COINCIDENT of A3 and G. Else `false`.
    ///
    /// # Panics
    ///
    /// As the makes.
    fn process_tangent_line(
        &mut self,
        list: Id<NodeList<DNode>>,
        h: Id<Bond>,
        [a3, a4, a5]: [Id<GNode>; 3],
        (a6, a7): (f64, f64),
    ) -> bool {
        if self.bonds[h].passive {
            return false;
        }
        let line = self.other_node(h);
        let c1 = self.coincident_to(line, a3);
        let c2 = self.coincident_to(line, a4);
        let c3 = self.coincident_to(line, a5);
        if c1 && c2 && c3 {
            return false;
        }
        let span = (a7 - a6).abs();
        if self.has_fixed_parameter(h) {
            if self.parameter_at(h, a6) {
                if !c2 {
                    self.make_control_coincident(a4, line, list);
                }
                if !c1 {
                    self.make_control_coincident(a3, line, list);
                }
                return !c1 || !c2;
            }
            if self.parameter_at(h, a7) || (!c1 && !c2 && !c3) {
                return false;
            }
            for (made, cp) in [(c1, a3), (c2, a4), (c3, a5)] {
                if !made {
                    self.make_control_coincident(cp, line, list);
                }
            }
            return true;
        }
        let p = self.bond_end_parameter(h);
        if crate::branch::jbe(span / 3.0, (a6 - p).abs()) {
            return false;
        }
        if c1 {
            if c2 {
                return false;
            }
            self.make_control_coincident(a4, line, list);
            return true;
        }
        if !c2 {
            return false;
        }
        self.make_control_coincident(a3, line, list);
        true
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    #[test]
    fn a_partition_with_no_conic_gives_false_with_and_without_a_list() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        for a in 1..=2 {
            s.add_g(AppPtr::from_addr(a)).expect("a geometry");
        }
        let main = s.main;
        let list = s.partitions[main].system_dimensions;
        assert_eq!(s.partitions[main].global_data.conics, 0);
        assert!(!s.imply_and_prune_conic_control_constraints(main, Some(list)));
        assert!(!s.imply_and_prune_conic_control_constraints(main, None));
    }
}
