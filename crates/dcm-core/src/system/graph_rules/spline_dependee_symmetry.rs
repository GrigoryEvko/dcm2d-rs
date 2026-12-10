//! `imply_symmetries_on_dependencies_from_splines(star, list)` (0xa5aff0), the spline rule of the loop of the type 41
//! d nodes of `DCM2_constraint_implied_by_symmetry` (0xa7ca30, decompiled line 876): two symmetric splines imply the
//! symmetry of their dependees (the control points, or the g nodes of the interpolation conditions). Also the reverse
//! rule `imply_symmetric_splines_from_deps` (0xa5a100, line 1043) with `dependent_splines_symmetric` (0xa484b0) and
//! `interp_dependent_splines_symmetric` (0xa56e20): symmetric dependees imply the symmetry of two splines.
//!
//! The helpers of the rule are here too: `DCM2_spline_g_node_data::same_attributes` (0x995e40), `n_spline_dependees`
//! (0x995d40), `spline_dependee` (0x995ae0), `DCM2_spline::spline_same_attributes` (slot 149, 0x5db1d0) with its
//! flag, `DCM2_ic_node::make_symmetric` (0x623cc0), and `process_symmetric_offsets` (0xa5aae0).
//!
//! The port has no `DCM2_cp_dependence_d_node` (`create_cp_dependence_bonds`, 0x99ff70, stops before it makes one),
//! no t node of a condition (+184, refer to `set_ic_node_statuses`), and no rigid condition (the byte +217: only the
//! type 3 of `process_interp_dependent` and `process_cp_dependent` set it, and the port stops on them).

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::system::nodes::{DNode, GNode};
use crate::system::spline_interp::InterpCondition;
use crate::system::{Partition, System};

/// The `DCM_bs_dependence` `INTERP` (node data +40): `an_interp_dependent_spline` (slot 52) is true
const INTERP: i32 = 1;

/// `DCM2_ic_node::effective_type()` (0x620d50) of the `DCM_bs_itype` `kind` (+64): 1 gives 0. O(1).
const fn ic_effective_type(kind: i32) -> i32 {
    if kind == 1 { 0 } else { kind }
}

impl<A: Application> System<A> {
    /// `imply_symmetries_on_dependencies_from_splines(star, list)` (0xa5aff0) of the symmetry star `star` of the two
    /// splines A (gact) and O (goth), with the axis X (the end of the third star d node). The result is `true` if the
    /// rule made a d node, or the result of `process_symmetric_offsets`. O(n·b) for n dependees with b bonds each.
    ///
    /// 1. If A and O are not regenerated parametrics (`a_regenerated_parametric(false)`), the result is `false`.
    /// 2. If the node data of A and O do not have the same attributes ([`Self::spline_data_same_attributes`]), A and
    ///    O get the status 2 (slot 29), and the result is `false`.
    /// 3. [`Self::process_symmetric_offsets`] of A, O, and X gives the first result.
    /// 4. With `collect_constraint_loops(2)`, a `DCM2_constraint_loop` gets the SYMMETRIC d node of the star (+560)
    ///    and each d node of the step 5. `loop_complete` follows the step 5.
    /// 5. For each index i less than `n_spline_dependees(A, O)`, the dependees Ai (of A) and Oi (of O) and their
    ///    conditions ([`Self::spline_dependee`]):
    ///    - Two conditions: with the same effective type, `DCM2_ic_node::make_symmetric` ([`Self::ic_make_symmetric`]).
    ///      With two effective types, A and O get the status 2.
    ///    - Else, two dependees Ai and Oi of one identity class (+144, more than 0): if Ai is not coincident to X and
    ///      `allowed_implication(Ai, X)`, the COINCIDENT of Ai and X (`make_constraint(Ai, X, COINCIDENT, list,
    ///      null, true, null, true, NOT_SPECIFIED, 3, false)`, 0x5f0ff0).
    ///    - Else, two dependees: if Ai is not symmetric with Oi about X and `allowed_implication(Ai, Oi, X,
    ///      SYMMETRIC)`, the SYMMETRIC of Ai and Oi about X.
    /// 6. Each active `CP_DEPENDENCE` bond of A (`store_all_active(55)`) with the control point C: refer to the
    ///    panics.
    ///
    /// # Panics
    ///
    /// For an active `CP_DEPENDENCE` bond of A: the port makes no `DCM2_cp_dependence_d_node` (task B.3). Also as
    /// the helpers.
    pub(super) fn imply_symmetries_on_dependencies_from_splines(
        &mut self,
        p: Id<Partition>,
        star: Id<GNode>,
        list: Id<NodeList<DNode>>,
    ) -> bool {
        let axis = self.star_third_node(star);
        let (a, o) = (self.gact_node(star), self.goth_node(star));
        if !self.a_regenerated_parametric(a, false) && !self.a_regenerated_parametric(o, false) {
            return false;
        }
        if !self.spline_data_same_attributes(a, o) {
            self.set_node_status(a, 2);
            self.set_node_status(o, 2);
            return false;
        }
        let mut result = self.process_symmetric_offsets(a, o, axis);
        let mut constraint_loop = self.collect_constraint_loops(p, 2).then(|| {
            vec![
                self.g_nodes[star]
                    .star
                    .as_ref()
                    .expect("a symmetry star has its data")
                    .origin,
            ]
        });
        for i in 0..self.n_spline_dependees(a, o) {
            let (ga, ca) = self.spline_dependee(a, i, o);
            let (go, co) = self.spline_dependee(o, i, a);
            if let (Some(ca), Some(co)) = (ca, co) {
                if ic_effective_type(ca.kind) == ic_effective_type(co.kind) {
                    let mut made = Vec::new();
                    if self.ic_make_symmetric(p, (ca, co), axis, list, &mut made) {
                        if let Some(members) = constraint_loop.as_mut() {
                            members.extend(made);
                        }
                        result = true;
                    }
                } else {
                    self.set_node_status(a, 2);
                    self.set_node_status(o, 2);
                }
                continue;
            }
            let (Some(ga), Some(go)) = (ga, go) else {
                continue;
            };
            let class = self.g_nodes[ga].identity_class;
            let new = if class > 0 && class == self.g_nodes[go].identity_class {
                if self.coincident_to(ga, axis) || !self.allowed_implication(ga, axis) {
                    continue;
                }
                let new = self.make_constraint(ga, axis, ConstraintKind::COINCIDENT, list);
                self.update_type_classes_of_new_d(p, new);
                new
            } else {
                if self.symmetric_with(ga, go, axis)
                    || !self.allowed_implication_about(ga, go, axis, ConstraintKind::SYMMETRIC)
                {
                    continue;
                }
                self.make_symmetric_constraint(ga, go, axis, list)
            };
            result = true;
            if let Some(members) = constraint_loop.as_mut() {
                members.push(new);
            }
        }
        if let Some(members) = constraint_loop {
            self.partitions[p].plan.symmetry_star_loops.push(members);
        }
        assert!(
            self.active_stack(a, ConstraintKind::CP_DEPENDENCE).is_empty(),
            "the CP_DEPENDENCE bonds (DCM2_cp_dependence_d_node::cp_index, 0x31e880) of a spline in \
             imply_symmetries_on_dependencies_from_splines (0xa5aff0) come with task B.3"
        );
        result
    }

    /// `imply_symmetric_splines_from_deps(unknown_list, list, global data)` (0xa5a100, decompiled line 1043 of
    /// 0xa7ca30) of the partition `p`. The result is `true` if a SYMMETRIC d node of two splines was made. O(s·b²·n)
    /// for s splines, b bonds, and n control points.
    ///
    /// The rule pushes the splines (the type 5) of `unknown_list` onto a stack, and reads them from the top: thus from
    /// the tail of the list. Each spline S gets a new flag F when the walk gets to it. The dependee N of S is
    /// ([`Self::spline_symmetry_dependee`]):
    ///
    /// - For an interpolation dependent spline: the `depg` of `ic_node(0, false)` if that condition has the type 1.
    ///   Else S has no N.
    /// - Else the control point 0 (`control_point(0)`).
    ///
    /// For each active SYMMETRY bond of N (`store_all_active(40)`, from the top) with the star partner P, each active
    /// DEPENDENCE bond of P (`store_all_active(15)`, from the top) gives S2, the other g node of the bond. S2 is a
    /// candidate if it is a spline with no F, not in the identity class of S (+144, more than 0), and with the same
    /// attributes as S ([`Self::spline_data_same_attributes`]). Then:
    ///
    /// 1. Two interpolation dependent splines: [`Self::interp_dependent_splines_symmetric`].
    /// 2. Else, with n control points of S (slot 23): n = 0 gives nothing. If n is not the count of the conditions of
    ///    S, or a control point i of S or S2 is not a system node (slot 55, `system(false)`), the control points of S
    ///    and of S2 (`control_point(i)`, slot 33) go to [`Self::dependent_splines_symmetric`]. If a control point of S
    ///    or S2 is null before that test fails, or each control point is a system node:
    ///    [`Self::interp_dependent_splines_symmetric`].
    ///
    /// # Panics
    ///
    /// As the helpers, and for a SYMMETRY bond with no star partner.
    pub(super) fn imply_symmetric_splines_from_deps(&mut self, p: Id<Partition>) -> bool {
        let list = self.partitions[p].system_dimensions;
        let splines: Vec<Id<GNode>> = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown)
            .into_iter()
            .filter(|&s| self.geometry(s).kind == GeometryKind::SPLINE)
            .collect();
        let mut result = false;
        for k in (0..splines.len()).rev() {
            let s = splines[k];
            let Some(n) = self.spline_symmetry_dependee(s) else {
                continue;
            };
            for h in self.active_stack(n, ConstraintKind::SYMMETRY) {
                let partner = self.star_partner(h);
                for m in self.active_stack(partner, ConstraintKind::DEPENDENCE) {
                    let s2 = self.other_node(m);
                    // The flag F: S and the splines before it in the walk (the splines after it in the list).
                    let class = self.g_nodes[s].identity_class;
                    if self.geometry(s2).kind != GeometryKind::SPLINE
                        || splines[k..].contains(&s2)
                        || (class > 0 && class == self.g_nodes[s2].identity_class)
                        || !self.spline_data_same_attributes(s, s2)
                    {
                        continue;
                    }
                    result |= self.splines_symmetric_from_deps(s, s2, list);
                }
            }
        }
        result
    }

    /// The choice of `imply_symmetric_splines_from_deps` (0xa5a100) between `dependent_splines_symmetric` and
    /// `interp_dependent_splines_symmetric` for the two splines `s` and `s2`: refer to
    /// [`Self::imply_symmetric_splines_from_deps`]. O(n) in the control points, plus the called function.
    fn splines_symmetric_from_deps(&mut self, s: Id<GNode>, s2: Id<GNode>, list: Id<NodeList<DNode>>) -> bool {
        if self.both_interp_dependent(s, s2) {
            return self.interp_dependent_splines_symmetric(s, s2, list);
        }
        let n = self.spline(s).control_nodes.len();
        if n == 0 {
            return false;
        }
        if n == self.spline_n_interp_conditions(s) {
            let mut system = true;
            for i in 0..n {
                let (Some(c1), Some(c2)) = (self.control_point(s, i), self.control_point(s2, i)) else {
                    return self.interp_dependent_splines_symmetric(s, s2, list);
                };
                if !self.system_node(c1) || !self.system_node(c2) {
                    system = false;
                }
            }
            if system {
                return self.interp_dependent_splines_symmetric(s, s2, list);
            }
        }
        let a: Vec<Option<Id<GNode>>> = (0..n).map(|i| self.control_point(s, i)).collect();
        let b: Vec<Option<Id<GNode>>> = (0..n).map(|i| self.control_point(s2, i)).collect();
        self.dependent_splines_symmetric(s, s2, &a, &b, list)
    }

    /// The dependee N of the spline `s` in `imply_symmetric_splines_from_deps` (0xa5a100): the `depg` of
    /// `ic_node(0, false)` (slot 55) of an interpolation dependent spline if that condition has the type 1 (+64), else
    /// the control point 0 (slot 33). O(m) in the m conditions.
    ///
    /// # Panics
    ///
    /// For an interpolation dependent spline that is a split child (`DCM2_split_child_data::ic_node`, task B.3).
    fn spline_symmetry_dependee(&self, s: Id<GNode>) -> Option<Id<GNode>> {
        let data = self.spline(s);
        if data.dependence != INTERP {
            return match data.control_bonds.first().copied().flatten() {
                Some(_) => self.control_point(s, 0),
                None => data.control_nodes.first().copied().flatten(),
            };
        }
        assert!(
            !self.split_nodes.parent.contains_key(&s),
            "DCM2_split_child_data::ic_node in imply_symmetric_splines_from_deps (0xa5a100) comes with task B.3"
        );
        let condition = data.conditions.iter().find(|c| c.index == 0)?;
        if condition.kind != 1 {
            return None;
        }
        condition.dependence.map(|h| self.other_node(h))
    }

    /// `dependent_splines_symmetric(s, s2, A, B, list)` (0xa484b0) with the dependees A of `s` and B of `s2` in the
    /// sequence of their pushes (the last item is the top of the stack). The result is `true` if the function made a
    /// SYMMETRIC d node. O(b·n·m) for b bonds, n dependees, and m identicals.
    ///
    /// 1. An empty A, or a count of B that is not the count n of A, gives `false`.
    /// 2. The two tops A₀ and B₀ come off the stacks. For each active SYMMETRY bond of A₀ (`store_all_active(40)`,
    ///    from the top) whose star partner has the identity class of B₀ (+144, more than 0), with the axis X of its
    ///    d node (slot 287, `symmetry_axis`): if `s` is not symmetric with `s2` about X, the remaining dependees are
    ///    read from the top. For each pair (Aᵢ, Bᵢ), `symmetric_to(Aᵢ, X, true, null, false, false)` must give a node
    ///    with the identity class of Bᵢ (more than 0). If all n − 1 pairs pass, the SYMMETRIC of `s` and `s2` about X
    ///    (`make_constraint(s2, SYMMETRIC, list, X, true, null, true, NOT_SPECIFIED, 3, false)`, 0x5f0ff0).
    ///
    /// # Panics
    ///
    /// For a null dependee that the function reads (the original reads null), and as the make.
    fn dependent_splines_symmetric(
        &mut self,
        s: Id<GNode>,
        s2: Id<GNode>,
        a: &[Option<Id<GNode>>],
        b: &[Option<Id<GNode>>],
        list: Id<NodeList<DNode>>,
    ) -> bool {
        let n = a.len();
        if n == 0 || b.len() != n {
            return false;
        }
        let dependee = |x: Option<Id<GNode>>| x.expect("dependent_splines_symmetric (0xa484b0) reads a dependee");
        let (a0, b0) = (dependee(a[n - 1]), dependee(b[n - 1]));
        let mut result = false;
        for h in self.active_stack(a0, ConstraintKind::SYMMETRY) {
            let class = self.g_nodes[self.star_partner(h)].identity_class;
            if class <= 0 || class != self.g_nodes[b0].identity_class {
                continue;
            }
            let axis = self.star_axis(self.bonds[h].d_node);
            if self.symmetric_with(s, s2, axis) {
                continue;
            }
            let pairs = (0..n - 1).rev().all(|i| {
                let (ai, bi) = (dependee(a[i]), dependee(b[i]));
                self.symmetric_to_through_all(ai, axis).is_some_and(|image| {
                    let c = self.g_nodes[image].identity_class;
                    c > 0 && c == self.g_nodes[bi].identity_class
                })
            });
            if pairs {
                self.make_symmetric_constraint(s, s2, axis, list);
                result = true;
            }
        }
        result
    }

    /// `interp_dependent_splines_symmetric(s, s2, list)` (0xa56e20). The result is the result of
    /// [`Self::dependent_splines_symmetric`]. O(m) in the m conditions, plus that function.
    ///
    /// No condition of `s` (slot 54) gives `false`. Each condition i of `s` and of `s2` (`ic_node(i, false)`) must
    /// have the type 1 (`G_COI`), else the result is `false`. The dependees are the `depg` of each condition, else its
    /// g node (+104), in the sequence of the indices.
    ///
    /// # Panics
    ///
    /// As [`Self::spline_n_interp_conditions`], for an index with no condition of `s2`, and as
    /// [`Self::dependent_splines_symmetric`].
    fn interp_dependent_splines_symmetric(&mut self, s: Id<GNode>, s2: Id<GNode>, list: Id<NodeList<DNode>>) -> bool {
        let n = self.spline_n_interp_conditions(s);
        if n == 0 {
            return false;
        }
        for i in 0..n {
            if self.ic_node(s, i).kind != 1 || self.ic_node(s2, i).kind != 1 {
                return false;
            }
        }
        let dependee = |c: &InterpCondition| c.dependence.map(|h| self.other_node(h)).or(c.g_node);
        let a: Vec<Option<Id<GNode>>> = (0..n).map(|i| dependee(self.ic_node(s, i))).collect();
        let b: Vec<Option<Id<GNode>>> = (0..n).map(|i| dependee(self.ic_node(s2, i))).collect();
        self.dependent_splines_symmetric(s, s2, &a, &b, list)
    }

    /// `n_interp_conditions()` (slot 54, 0x988d30) of the node data of the spline `s`: the count +336. O(1).
    ///
    /// # Panics
    ///
    /// For a split child (`DCM2_split_child_data::n_interp_conditions`, task B.3).
    fn spline_n_interp_conditions(&self, s: Id<GNode>) -> usize {
        assert!(
            !self.split_nodes.parent.contains_key(&s),
            "DCM2_split_child_data::n_interp_conditions of a split spline in \
             imply_symmetries_on_dependencies_from_splines (0xa5aff0) comes with task B.3"
        );
        self.spline(s).conditions.len()
    }

    /// `DCM2_spline_g_node_data::ic_node(i, true)` (slot 55, 0x988d60) of the spline `s`: the condition at the
    /// position i of the array +360 (the order of `order_interpolation_conditions`), else of the array +352. O(m) in
    /// the m conditions.
    ///
    /// # Panics
    ///
    /// For a split child (`DCM2_split_child_data::ic_node`, task B.3).
    fn ic_node_in_order(&self, s: Id<GNode>, i: usize) -> InterpCondition {
        assert!(
            !self.split_nodes.parent.contains_key(&s),
            "DCM2_split_child_data::ic_node of a split spline in imply_symmetries_on_dependencies_from_splines \
             (0xa5aff0) comes with task B.3"
        );
        let spline = self.spline(s);
        match spline.condition_order.get(i) {
            Some(&k) => spline.conditions[k],
            None if spline.condition_order.is_empty() => *self.ic_node(s, i),
            None => panic!("the array +360 of a spline holds a position for each condition"),
        }
    }

    /// `true` if the two splines `s` and `other` are interpolation dependent (slot 52, the dependence +40 is 1).
    fn both_interp_dependent(&self, s: Id<GNode>, other: Id<GNode>) -> bool {
        self.spline(s).dependence == INTERP && self.spline(other).dependence == INTERP
    }

    /// `DCM2_spline_g_node_data::n_spline_dependees(other)` (0x995d40) of the spline `s`: the count of the conditions
    /// if `s` and `other` are interpolation dependent, else the count of the control points (+328). O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::spline_n_interp_conditions`].
    fn n_spline_dependees(&self, s: Id<GNode>, other: Id<GNode>) -> usize {
        if self.both_interp_dependent(s, other) {
            self.spline_n_interp_conditions(s)
        } else {
            self.spline(s).control_nodes.len()
        }
    }

    /// `DCM2_spline_g_node_data::spline_dependee(i, &ic, other, true, false)` (0x995ae0) of the spline `s`: the
    /// dependee i and its condition. O(m) in the m conditions.
    ///
    /// If `s` and `other` are interpolation dependent, the condition is `ic_node(i, true)`
    /// ([`Self::ic_node_in_order`]) for i less than the count of the conditions, and the dependee is its `depg` (the
    /// other g node of the DEPENDENCE +152). Else there is no condition, and the dependee is `control_point(i)` for i
    /// less than the count of the control points (+328).
    ///
    /// # Panics
    ///
    /// As [`Self::ic_node_in_order`].
    fn spline_dependee(
        &self,
        s: Id<GNode>,
        i: usize,
        other: Id<GNode>,
    ) -> (Option<Id<GNode>>, Option<InterpCondition>) {
        if self.both_interp_dependent(s, other) {
            if i >= self.spline_n_interp_conditions(s) {
                return (None, None);
            }
            let condition = self.ic_node_in_order(s, i);
            (condition.dependence.map(|h| self.other_node(h)), Some(condition))
        } else if i < self.spline(s).control_nodes.len() {
            (self.control_point(s, i), None)
        } else {
            (None, None)
        }
    }

    /// `DCM2_spline_g_node_data::same_attributes(other)` (0x995e40) of the spline `s`. O(n + m) in the control points
    /// and the conditions.
    ///
    /// 1. One g node gives `true`.
    /// 2. The flag F of the knots is `true`, unless `s` is interpolation dependent and one of the two splines is a
    ///    regenerated parametric (`a_regenerated_parametric(false)`).
    /// 3. `n_spline_dependees` of the two splines (`other` first) must be equal, and the counts of their conditions
    ///    must be equal.
    /// 4. The conditions i (`ic_node(i, true)`) must have the same effective types and the same byte +217 (`rigid`,
    ///    0 in the port).
    /// 5. The result is `spline_same_attributes(other, F)` of the curves ([`Self::spline_curve_same_attributes`]).
    ///
    /// # Panics
    ///
    /// As [`Self::spline_n_interp_conditions`] and [`Self::spline_curve_same_attributes`].
    fn spline_data_same_attributes(&self, s: Id<GNode>, other: Id<GNode>) -> bool {
        if s == other {
            return true;
        }
        let knots = self.spline(s).dependence != INTERP
            || !(self.a_regenerated_parametric(s, false) || self.a_regenerated_parametric(other, false));
        let n = self.spline_n_interp_conditions(s);
        if self.n_spline_dependees(other, s) != self.n_spline_dependees(s, other) {
            return false;
        }
        if n != self.spline_n_interp_conditions(other) {
            return false;
        }
        for i in 0..n {
            let (c1, c2) = (self.ic_node_in_order(s, i), self.ic_node_in_order(other, i));
            if ic_effective_type(c1.kind) != ic_effective_type(c2.kind) {
                return false;
            }
        }
        self.spline_curve_same_attributes(s, other, knots)
    }

    /// `DCM2_spline::spline_same_attributes(g2, knots)` (slot 149, 0x5db1d0) of the curve of the spline `s`. O(n) in
    /// the control points and the knots.
    ///
    /// The two curves must have the same order (the degree +664 plus 1) and the same count of control points
    /// (+912). If one of the two splines is rational (slot 139, the byte +737), each weight difference |w1 − w2| must
    /// not be more than the angular resolution A (manager globals +96). With `knots`, each knot k (the order plus the
    /// count) must give `parameter_values_equal(k1, k2)` (slot 85, 0x76dee0) on the geometry of `s`.
    ///
    /// # Panics
    ///
    /// As [`Self::parameter_values_equal`].
    fn spline_curve_same_attributes(&self, s: Id<GNode>, other: Id<GNode>, knots: bool) -> bool {
        let (s1, s2) = (self.spline(s), self.spline(other));
        let (c1, c2) = (&s1.curve, &s2.curve);
        if c1.degree != c2.degree || c1.points.len() != c2.points.len() {
            return false;
        }
        let angular = self.globals.resolutions.angular;
        if (s1.rational || s2.rational)
            && c1
                .points
                .iter()
                .zip(&c2.points)
                .any(|(p1, p2)| (p1[2] - p2[2]).abs() > angular)
        {
            return false;
        }
        if !knots {
            return true;
        }
        let count = c1.degree + 1 + c1.points.len();
        (0..count).all(|k| {
            let (k1, k2) = (self.spline(s).curve.knots[k], self.spline(other).curve.knots[k]);
            self.parameter_values_equal(s, k1, k2)
        })
    }

    /// `DCM2_ic_node::make_symmetric(other, axis, stack)` (0x623cc0) of the two conditions `ca` and `co`. The result
    /// is `true` if the function made a d node, and `made` gets the d node. O(b) in the bonds of the dependees.
    ///
    /// 1. Two different effective types give `false`.
    /// 2. With no t node and two rigid conditions with the duration 1 or 3, the result is `false`. The port has no
    ///    rigid condition.
    /// 3. Two t nodes (+184) that are not `t_identical`: `make_equal_t_value`. The port has no t node of a condition.
    /// 4. The dependees D1 and D2: the g node of the condition (+104), else its `depg`. No D1 gives `false`.
    /// 5. A point D1 (the type 0): D1 and D2 of one identity class give the COINCIDENT of D1 and X if D1 is not
    ///    coincident to X and `allowed_implication(D1, X)` (`make_constraint(COINCIDENT, X, list, null, null,
    ///    NOT_SPECIFIED, false, true)`, 0x5f12d0). Else the SYMMETRIC of D1 and D2 about X with the component 3 if D1
    ///    is not symmetric with D2 and `allowed_implication(D1, D2, X, SYMMETRIC)`.
    /// 6. A line D1 (the type 1): the SYMMETRIC with the component 2. Each other type gives `false`.
    ///
    /// # Panics
    ///
    /// With `use_t_nodes` (the t nodes of the conditions, task C.1ns), and for a line D1 (the SYMMETRIC with the
    /// component 2, task B.3).
    fn ic_make_symmetric(
        &mut self,
        p: Id<Partition>,
        (ca, co): (InterpCondition, InterpCondition),
        axis: Id<GNode>,
        list: Id<NodeList<DNode>>,
        made: &mut Vec<Id<DNode>>,
    ) -> bool {
        if ic_effective_type(ca.kind) != ic_effective_type(co.kind) {
            return false;
        }
        assert!(
            !self.use_t_nodes(p),
            "the t nodes (+184) of the conditions in DCM2_ic_node::make_symmetric (0x623cc0) come with task C.1ns"
        );
        let dependee = |s: &Self, c: &InterpCondition| c.g_node.or_else(|| c.dependence.map(|h| s.other_node(h)));
        let Some(d1) = dependee(self, &ca) else {
            return false;
        };
        let d2 = dependee(self, &co).expect("a condition of the other spline has its dependee");
        match self.geometry(d1).kind {
            GeometryKind::POINT => {
                let class = self.g_nodes[d1].identity_class;
                if class > 0 && class == self.g_nodes[d2].identity_class {
                    if self.coincident_to(d1, axis) || !self.allowed_implication(d1, axis) {
                        return false;
                    }
                    let new = self.make_constraint(d1, axis, ConstraintKind::COINCIDENT, list);
                    self.update_type_classes_of_new_d(p, new);
                    made.push(new);
                    return true;
                }
                if self.symmetric_with(d1, d2, axis)
                    || !self.allowed_implication_about(d1, d2, axis, ConstraintKind::SYMMETRIC)
                {
                    return false;
                }
                made.push(self.make_symmetric_constraint(d1, d2, axis, list));
                true
            }
            GeometryKind::LINE => panic!(
                "the SYMMETRIC with the component 2 of two line dependees in DCM2_ic_node::make_symmetric (0x623cc0) \
                 comes with task B.3"
            ),
            _ => false,
        }
    }

    /// `process_symmetric_offsets(a, o, axis, list, null)` (0xa5aae0) with a list. The result is `true` if the function made a
    /// SYMMETRIC d node. O(t²·b) for t nodes in the two offset trees.
    ///
    /// The offset trees of `a` and `o` (`gather_offset_tree(stack, true, false)`, 0x76aa90: the trees of the
    /// offsets, then the node) are read from the top of their stacks. For each node V of the tree of `a` that is not
    /// `a`, and each node W of the tree of `o` that is not `o`: if W is not symmetric with V about the axis, and
    /// `equal_distance_with(W, o, V, a)`, `parametric_offsets_symmetric(a, V, o, W, axis)` (0x609600) decides the
    /// SYMMETRIC of V and W.
    ///
    /// # Panics
    ///
    /// For two offsets that pass the tests before `parametric_offsets_symmetric` (task B.3).
    fn process_symmetric_offsets(&self, a: Id<GNode>, o: Id<GNode>, axis: Id<GNode>) -> bool {
        let (mut ta, mut to) = (Vec::new(), Vec::new());
        self.gather_whole_offset_tree(a, &mut ta);
        self.gather_whole_offset_tree(o, &mut to);
        for &v in ta.iter().rev() {
            if v == a {
                continue;
            }
            for &w in to.iter().rev() {
                if w == o || self.symmetric_with(w, v, axis) || !self.equal_distance_with(w, o, v, a) {
                    continue;
                }
                panic!(
                    "parametric_offsets_symmetric (0x609600) of two offsets in process_symmetric_offsets (0xa5aae0) \
                     comes with task B.3"
                );
            }
        }
        false
    }

    /// `DCM2_g_node::gather_offset_tree(stack, true, false)` (0x76aa90): the trees of the offsets of the list +192
    /// first, then the node. `tree` holds the pushes in their sequence. O(n) in the tree.
    fn gather_whole_offset_tree(&self, g: Id<GNode>, tree: &mut Vec<Id<GNode>>) {
        for &x in &self.g_nodes[g].offsets {
            self.gather_whole_offset_tree(x, tree);
        }
        tree.push(g);
    }
}
