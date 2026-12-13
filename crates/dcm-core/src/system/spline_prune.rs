//! `DCM2_some_preprocessing::prune_between_parametric_bonds(list)` (0x6332a0) with
//! `p_node_prune_in_parallel_with_dependence` (0x632fa0), `DCM2_d_node::parallel_constraints` (0x409190), and
//! `DCM2_d_node::interp_parameter_bond` (0x408d10).
//!
//! `prune_overconstrained` (0x644410) calls the rule on the dimension list (+104, decompiled line 2071) and on the system
//! dimension list (+144, line 2075), and it does not read the result.
//!
//! `gdb` measured the 28 calls and the 48 calls of `p_node_prune_in_parallel_with_dependence` in `x2_comsol_spline`. Each
//! list has only COINCIDENT, DEPENDENCE, and PARAMETER_VALUE d nodes, and identities of two points. For a DEPENDENCE of
//! the `InterpolationCurve` (the dependence `INTERP`), the parallel constraints are the PARAMETER_VALUE and then the
//! COINCIDENT of an end condition, or the COINCIDENT of a middle condition. `satisfied` gives `true` for each of them,
//! thus the rule prunes the COINCIDENT and PARAMETER_VALUE nodes of the conditions (refer to [`System::
//! p_node_prune_in_parallel_with_dependence`]). The DEPENDENCE nodes of the `CubicBezier` (the dependence `CP`) have no
//! parallel constraint: `DCM2_imply_spline_control_constraints` pruned their COINCIDENT nodes before.

use dcm_frustum::app::Application;

use super::nodes::{Bond, DNode, GNode};
use super::p_node::PNode;
use super::{System, spline_interp};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::model::status::NodeStatus;

/// The bit of d node +296 for an identity (a COINCIDENT of two geometries of one class).
const D_IDENTITY: u32 = 1;
/// The bit of d node +296 that `p_node_prune_in_parallel_with_dependence` sets after the prune of a parallel d node.
/// It is the same bit as the d node between two fixed geometries (`DCM2_between_fixed::make_bond`, 0x258c20).
const D_PARALLEL_PRUNED: u32 = 2;
/// The bit of d node +296 of the d node of a fixed p node (`initialise_before_preprocess`, 0x858500): the rule skips
/// such a d node, and the prune of its PARAMETER_VALUE prunes it.
const D_PARAMETER_BOND: u32 = 0x20;
/// The `DCM_bs_dependence` value of an interpolation spline: slot 52 of the node data
/// (`an_interp_dependent_spline`, 0x987ed0) is true for it.
const INTERP: i32 = 1;

impl<F: Application> System<F> {
    /// `DCM2_some_preprocessing::prune_between_parametric_bonds(list)` (0x6332a0): the rule on each d node of `list`,
    /// from the head. The result is the or of the results of `p_node_prune_in_parallel_with_dependence`. O(d b) in the
    /// d nodes of the list and the bonds of their dependees.
    ///
    /// The original walks the list with the next pointer (+16) and reads the head again after each d node, except
    /// after a passive one. The rule moves bonds, not d nodes, thus the port walks a copy of the list.
    ///
    /// - A d node with a passive first bond (+52 is 1) does not change.
    /// - An identity (the bit 0 of +296) acts only if its two g nodes are regenerated parametrics
    ///   ([`Self::a_regenerated_parametric`] with `false`): `valid_parametric_identity` (0x40be10).
    /// - The types 41, 42 (only with a pattern, the types 16 and 17, at the first bond), and 65 act only if a geometry
    ///   of their star is a regenerated parametric: the symmetry of two splines or two conics, and
    ///   `prune_parametric_pin` (0x62d8b0).
    /// - Then each d node of the type 15 or 24 (a DEPENDENCE) goes to
    ///   [`Self::p_node_prune_in_parallel_with_dependence`], or with `use_t_nodes` (0xaf7ca0) to
    ///   [`Self::t_node_prune_in_parallel_with_dependence`].
    ///
    /// # Panics
    ///
    /// For an identity, a symmetry, or a pin where the rule can act: task B.3. Also for the panics of the two prunes
    /// in parallel with a DEPENDENCE.
    pub(crate) fn prune_between_parametric_bonds(&mut self, list: Id<NodeList<DNode>>) -> bool {
        let mut result = false;
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            let node = &self.d_nodes[d];
            let [h1, h2] = node.bonds;
            if self.bonds[h1].passive {
                continue;
            }
            let kind = node.kind;
            let [g1, g2] = [h1, h2].map(|h| self.bonds[h].g_node);
            if node.flags & D_IDENTITY != 0 {
                assert!(
                    !(self.a_regenerated_parametric(g1, false) && self.a_regenerated_parametric(g2, false)),
                    "valid_parametric_identity (0x40be10) in prune_between_parametric_bonds (0x6332a0) comes with task \
                     B.3"
                );
            } else if matches!(kind.0, 41 | 42 | 65) {
                if kind.0 == 42 && !matches!(self.geometry(g1).kind.0, 16 | 17) {
                    continue;
                }
                let nodes = self.star_of_d(d).map_or_else(
                    || vec![g1, g2],
                    |star| vec![self.gact_node(star), self.goth_node(star), self.star_third_node(star)],
                );
                assert!(
                    !nodes.iter().any(|&g| self.a_regenerated_parametric(g, false)),
                    "the parametric symmetry or pin of the type {} in prune_between_parametric_bonds (0x6332a0) comes \
                     with task B.3",
                    kind.0
                );
            }
            if matches!(kind, ConstraintKind::DEPENDENCE | ConstraintKind::SIMPLE_DEPENDENCE) {
                result |= if self.use_t_nodes(self.partition_of(g1)) {
                    self.t_node_prune_in_parallel_with_dependence(d)
                } else {
                    self.p_node_prune_in_parallel_with_dependence(d)
                };
            }
        }
        result
    }

    /// `DCM2_some_preprocessing::p_node_prune_in_parallel_with_dependence(d)` (0x632fa0) of the DEPENDENCE `d`. The
    /// result is `true` if the function pruned a d node. O(b) in the bonds of the dependee.
    ///
    /// With no parallel constraint ([`Self::parallel_dependence_constraints`]), the result is `false`. Else, in the
    /// apply state 0 (`DCM2_apply_transforms(0, globals, 1)`), each parallel d node e, in the sequence of the pops:
    ///
    /// 1. e with the status 14, with the bit 0x20 of +296, or that is an internal equal PARAMETER_VALUE
    ///    (`an_internal_equal_parameter_value`, 0x40caa0: +288 is not null and the type is 46) does not change.
    /// 2. For a PARAMETER_VALUE: slot 78 (`var_para_d_node`) is the base function (the port stops for a
    ///    `DCM2_var_para_d_node`), thus [`Self::interp_parameter_bond`] runs. Then c is the d node of the bond of the p
    ///    node of e ([`Self::parameter_node_of_value`]), the COINCIDENT of the fixed parameter.
    /// 3. `DCM2_satisfied_in_parallel_with_dependence::find(e)` (0x8bdfa0) is false (refer to
    ///    [`Self::satisfied_in_parallel_found`]). Then slot 107 (`satisfied(0, 0, 0)`, [`Self::d_node_satisfied`]).
    /// 4. A satisfied e with no bit 2 of +296 gets slot 58 (`DCM2_d_node::prune(14)`, 0x4145f0) and then the bit 2.
    ///    Then c gets slot 58 and the bit 2, with no test of the bit. Each prune makes the result `true`. An e that is
    ///    not satisfied gets slot 29 (`set_status(2, false)`), and c does not change.
    ///
    /// `gdb` measured the 48 calls of `x2_comsol_spline`: slot 58 is 0x4145f0 for each d node, `interp_parameter_bond`
    /// gives 0, `find` gives 0, and each `satisfied` gives 1.
    ///
    /// # Panics
    ///
    /// For `interp_parameter_bond` with the result 1 and a
    /// p node (the prune of the COINCIDENT and slot 203), and for a slot 58 with a helper object (+288): task B.3. Also
    /// for the panics of the called functions.
    pub(crate) fn p_node_prune_in_parallel_with_dependence(&mut self, d: Id<DNode>) -> bool {
        let parallel = self.parallel_dependence_constraints(d);
        if parallel.is_empty() {
            return false;
        }
        let state = std::mem::take(&mut self.globals.apply_state);
        let mut result = false;
        for e in parallel {
            let node = &self.d_nodes[e];
            let internal_equal = node.equal.is_some() && node.kind == ConstraintKind::PARAMETER_VALUE;
            if self.d_status(e) == NodeStatus::Pruned as i32 || node.flags & D_PARAMETER_BOND != 0 || internal_equal {
                continue;
            }
            let mut coincident = None;
            if node.kind == ConstraintKind::PARAMETER_VALUE {
                self.stop_at_var_para(e, "p_node_prune_in_parallel_with_dependence", 0x63_2fa0);
                assert!(
                    !(self.interp_parameter_bond(e) && self.parameter_node_of_value(e).is_some()),
                    "the prune of the COINCIDENT of an interpolation parameter bond and slot 203 in \
                     p_node_prune_in_parallel_with_dependence (0x632fa0) come with task B.3"
                );
                coincident = self
                    .parameter_node_of_value(e)
                    .map(|p| self.bonds[self.p_nodes.nodes[p].bond].d_node);
            }
            let satisfied = self.satisfied_in_parallel_found(e) || self.d_node_satisfied(e);
            if !satisfied {
                // Slot 29 (`DCM2_d_node::set_status(2, false)`, 0x4132e0) in the apply state 0, then the next pop.
                self.set_d_status(e, 2);
                continue;
            }
            if self.d_nodes[e].flags & D_PARALLEL_PRUNED == 0 {
                self.prune_parallel_constraint(e);
                result = true;
            }
            if let Some(c) = coincident {
                self.prune_parallel_constraint(c);
                result = true;
            }
        }
        self.globals.apply_state = state;
        result
    }

    /// Slot 58 of a parallel constraint in `p_node_prune_in_parallel_with_dependence` (0x632fa0, at 0x633145 and
    /// 0x633167): `DCM2_d_node::prune(14)` (0x4145f0), then the bit 2 of +296. With no helper object (+288) and no t
    /// node at the bonds, the prune is [`Self::prune_without_t_nodes`]. O(1), plus the moves of the bonds.
    ///
    /// # Panics
    ///
    /// For a d node with a helper object (+288, slot 13 of the helper): task B.3.
    fn prune_parallel_constraint(&mut self, d: Id<DNode>) {
        assert!(
            self.d_nodes[d].equal.is_none(),
            "DCM2_d_node::prune (0x4145f0) of a parallel constraint with a helper object (+288) in \
             p_node_prune_in_parallel_with_dependence (0x632fa0) comes with task B.3"
        );
        self.prune_without_t_nodes(d, NodeStatus::Pruned);
        self.d_nodes[d].flags |= D_PARALLEL_PRUNED;
    }

    /// `DCM2_satisfied_in_parallel_with_dependence::find(e)` (0x8bdfa0) of the object +16 of the prune: `false` if the
    /// object has no flagged nodes (+16), else `true` if `e` has the flag of the flagged nodes. Only `collect_from`
    /// (0x8bdd10) makes them, and `collect` (0x8bdf80) calls it only with the parametric count (+20) of the global
    /// data (refer to `System::collect_satisfied_in_parallel`). O(k) in the flagged nodes.
    pub(crate) fn satisfied_in_parallel_found(&self, e: Id<DNode>) -> bool {
        let g = self.bonds[self.d_nodes[e].bonds[0]].g_node;
        self.partitions[self.partition_of(g)]
            .satisfied_in_parallel
            .as_ref()
            .is_some_and(|flagged| flagged.contains(&e))
    }

    /// The d nodes of `DCM2_d_node::parallel_constraints(stack)` (0x409190) of the DEPENDENCE `d`, in the sequence of
    /// the pops of the caller. O(b) in the bonds of the dependee.
    ///
    /// `store_all_active(stack, null)` (0x5e85d0, [`Self::store_active_bonds`]) pushes the active bonds of the dependee
    /// (the g node of the second bond). The function pops them, and pushes the d node of each bond whose pair is on the
    /// dependent (the g node of the first bond), unless it is `d`, its type is 15, 24, or 55 (the clear bits of the mask
    /// 0xFF7FFFFFFEFF7FFF for the types 0 thru 55), or it is a dimension (`DCM2_v_node::a_dimension`, 0xb86360). The
    /// caller pops the d nodes again, thus their sequence is the sequence of the bond list of the dependee.
    ///
    /// For a spline dependent, the function first finds the knot of the dependee at an end, or the interpolation
    /// condition of the dependee ([`Self::dependence_end_parameter`], the flag v5 and the parameter v46 of the decompiled
    /// text). The flag acts only on a bond of a node that is not the dependee (`store_all_active` goes on through the
    /// identity bonds):
    ///
    /// - A PARAMETER_VALUE (46): the p node of the d node on the dependent (`DCM2_g_node::parameter_node(d)`,
    ///   0x854dc0). A fixed p node (+248 is 0) whose `parameter_value` is not equal to v46 (slot 85 of the dependent,
    ///   [`Self::parameter_values_equal`]) does not count.
    /// - Another type: a pair bond with a fixed parameter (`has_fixed_parameter`) that is not at v46
    ///   (`fixed_parameter_at`) does not count.
    ///
    /// `gdb` measured `x2_comsol_spline`: the PARAMETER_VALUE (the creation number 20) and then the COINCIDENT (19) of
    /// an end condition. The bond list of the point puts the newest bond at the head.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::dependence_end_parameter`] and of the parameter tests.
    pub(crate) fn parallel_dependence_constraints(&self, d: Id<DNode>) -> Vec<Id<DNode>> {
        let [h1, h2] = self.d_nodes[d].bonds;
        let (dependent, dependee) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let (v5, v46) = if self.geometry(dependent).kind == GeometryKind::SPLINE {
            self.dependence_end_parameter(dependent, dependee)
        } else {
            (false, 0.0)
        };
        let mut bonds = Vec::new();
        self.store_active_bonds(dependee, None, &mut bonds);
        bonds
            .into_iter()
            .filter_map(|h: Id<Bond>| {
                let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
                let e = self.bonds[h].d_node;
                let kind = self.d_nodes[e].kind;
                let excluded =
                    u32::try_from(kind.0).is_ok_and(|k| k <= 0x37 && (0xFF7F_FFFF_FEFF_7FFF_u64 >> k) & 1 == 0);
                let keep = self.bonds[pair].g_node == dependent
                    && e != d
                    && !excluded
                    && !crate::numeric::cache::a_dimension(kind);
                if !keep {
                    return None;
                }
                if v5 && self.bonds[h].g_node != dependee {
                    let counts = if kind == ConstraintKind::PARAMETER_VALUE {
                        self.existing_p_node(dependent, e).is_none_or(|p| {
                            self.p_nodes.nodes[p].fixed != super::nodes::FixedState::FIXED
                                || self.parameter_values_equal(dependent, self.p_node_parameter_value(p), v46)
                        })
                    } else {
                        !self.has_fixed_parameter(pair) || self.fixed_parameter_at(pair, v46)
                    };
                    if !counts {
                        return None;
                    }
                }
                Some(e)
            })
            .collect()
    }

    /// The flag v5 and the parameter v46 of `DCM2_d_node::parallel_constraints` (0x409190, decompiled lines 23 thru
    /// 135) for the spline `spline` and its dependee `dependee`. O(o + n + m) for the order o, n control points, and m
    /// interpolation conditions, with the cost of slot 85 ([`Self::parameter_values_equal`]) for each compare.
    ///
    /// The order o is slot 140 (`spline_order(false)`, the degree + 1), the knots are slot 144 (`spline_knot(i,
    /// false)`), and the control points are slot 33 of the node data ([`Self::control_point`]) with n
    /// (`n_control_points`) of them.
    ///
    /// 1. The dependee is the control point 0: t is the knot 0. With o ≤ 1, or if each knot 1 thru o − 1 is equal to
    ///    t, the result is (`true`, t) (LABEL_46: slot 66 gives the flag, and with no limits the flag is 1 also).
    ///    Else T = t.
    /// 2. Else the dependee is the control point n − 1: t is the knot o + n − 1. With o + n − 1 ≤ n, or if each knot
    ///    n thru o + n − 2 is equal to t, the result is (`true`, t). Else T = t.
    /// 3. Else T = 0. Then (LABEL_28) a spline with no limits (slot 66) gives (`false`, T). With the limits (hi, lo)
    ///    and m conditions (slot 54) more than 0: from the condition 0 up (slot 55), while its parameter t is equal to
    ///    lo, a condition whose g node (`DCM2_ic_node::gnode`, +104) is the dependee gives (`true`, t). Then from the
    ///    condition m − 1 down: a parameter t that is not equal to hi gives (`false`, T), and a condition of the
    ///    dependee gives (`true`, t). The end gives (`false`, T).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::parameter_values_equal`], [`Self::control_point`], and [`Self::ic_node`].
    fn dependence_end_parameter(&self, spline: Id<GNode>, dependee: Id<GNode>) -> (bool, f64) {
        let data = self.spline(spline);
        let order = data.curve.degree + 1;
        let knot = |i: usize| self.spline(spline).curve.knots[i];
        let n = data.control_bonds.len();
        let equal = |a: f64, b: f64| self.parameter_values_equal(spline, a, b);
        let mut end = 0.0;
        if self.control_point(spline, 0) == Some(dependee) {
            let t = knot(0);
            if order <= 1 || (1..order).all(|i| equal(t, knot(i))) {
                return (true, t);
            }
            end = t;
        } else if n > 0 && self.control_point(spline, n - 1) == Some(dependee) {
            let last = order + n - 1;
            let t = knot(last);
            if last <= n || (n..last).all(|k| equal(t, knot(k))) {
                return (true, t);
            }
            end = t;
        }
        let limits = data.limits;
        if !limits.limited {
            return (false, end);
        }
        let m = data.conditions.len();
        for i in 0..m {
            let c = self.ic_node(spline, i);
            if !equal(limits.lo, c.parameter) {
                break;
            }
            if c.g_node == Some(dependee) {
                return (true, c.parameter);
            }
        }
        for j in (0..m).rev() {
            let c = self.ic_node(spline, j);
            if !equal(limits.hi, c.parameter) {
                return (false, end);
            }
            if c.g_node == Some(dependee) {
                return (true, c.parameter);
            }
        }
        (false, end)
    }

    /// `DCM2_d_node::interp_parameter_bond()` (0x408d10) of the d node `d`. O(m) in the m conditions of the spline.
    ///
    /// The spline is the g node of a bond whose slot 52 of the node data (`an_interp_dependent_spline`) is true: first
    /// the g node of the first bond, else the g node of the second bond. With no such spline, the result is `false`.
    /// Else the function walks the conditions (slot 55): a condition whose `depg` (0x622cc0, the g node of the other bond
    /// of its DEPENDENCE) is in the identity class (+144, more than 0) of the other g node acts only if the spline has
    /// no limits (slot 66), or if its parameter is not near an end (more than 10 times the parametric accuracy, slot
    /// 187, from each limit). Thus a condition at an end of the spline gives no change, and the result is `false`.
    ///
    /// `gdb` measured the 16 calls of `x2_comsol_spline`: each PARAMETER_VALUE is at an end condition (0.0 or 1.0),
    /// and the result is 0.
    ///
    /// # Panics
    ///
    /// For a spline with no limits, and for a condition of the class that is not near an end (the compares of the
    /// other conditions with slot 85): task B.3.
    pub(crate) fn interp_parameter_bond(&self, d: Id<DNode>) -> bool {
        let interp =
            |g: Id<GNode>| self.geometry(g).kind == GeometryKind::SPLINE && self.spline(g).dependence == INTERP;
        let [g1, g2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let (spline, other) = if interp(g1) { (g1, g2) } else { (g2, g1) };
        if !interp(spline) {
            return false;
        }
        let class = self.g_nodes[other].identity_class;
        let data = self.spline(spline);
        let limits = data.limits;
        let margin = limits.accuracy(self.globals.resolutions.relative) * 10.0;
        for c in &data.conditions {
            let Some(point) = self.condition_dependee(c) else {
                continue;
            };
            let k = self.g_nodes[point].identity_class;
            if k <= 0 || k != class {
                continue;
            }
            assert!(
                limits.limited,
                "interp_parameter_bond (0x408d10) of a spline with no limits comes with task B.3"
            );
            let t = c.parameter;
            assert!(
                !(limits.lo + margin <= t && t <= limits.hi - margin),
                "interp_parameter_bond (0x408d10) of a condition that is not at an end of the spline comes with task \
                 B.3"
            );
        }
        false
    }

    /// `DCM2_ic_node::depg()` (0x622cc0) of the condition `c`: the g node of the other bond of its DEPENDENCE (+152),
    /// or `None`. O(1).
    fn condition_dependee(&self, c: &spline_interp::InterpCondition) -> Option<Id<GNode>> {
        c.dependence.map(|h| self.other_node(h))
    }

    /// `DCM2_g_node::parameter_node(d)` (0x854dc0, [`Self::g_parameter_node`]) of the g node of the first bond of the
    /// PARAMETER_VALUE `d`: the first p node of the p node list (+184) of the original of the g node (slot 63) whose
    /// parameter bond (+120) is a bond of `d`, or `None`. O(n) in the p nodes of the g node.
    ///
    /// # Panics
    ///
    /// For a d node that is not a PARAMETER_VALUE, and for an internal equal PARAMETER_VALUE (`equal_para_pnode`):
    /// task B.3.
    pub(crate) fn parameter_node_of_value(&self, d: Id<DNode>) -> Option<Id<PNode>> {
        let node = &self.d_nodes[d];
        assert!(
            node.kind == ConstraintKind::PARAMETER_VALUE && node.equal.is_none(),
            "DCM2_g_node::parameter_node (0x854dc0) of the d node type {} with the helper object {} comes with task B.3",
            node.kind.0,
            node.equal.is_some()
        );
        self.g_parameter_node(self.bonds[node.bonds[0]].g_node, d)
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use crate::model::arena::Id;
    use crate::model::help_parameter::ParameterEnd;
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

    /// The model of `b3_comsol_spline` after `process_spline_g_nodes`: the clamped cubic spline of the four control
    /// points, with a COINCIDENT and a PARAMETER_VALUE of the fixed parameter at each end. Return the system, the
    /// partition, the spline, and the four points.
    fn comsol() -> (System<TestApp>, Id<Partition>, Id<GNode>, Vec<Id<GNode>>) {
        let mut app = TestApp::default();
        for (i, p) in [[0.0, 0.0], [1.0, 2.0], [3.0, 2.0], [4.0, 0.0]].iter().enumerate() {
            app.shapes.insert(i + 1, Shape::Point(*p));
        }
        app.shapes.insert(6, Shape::Point([2.0, 1.5]));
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
        s.app.take_log();
        (s, p, g, points)
    }

    /// The d nodes of the system dimension list of `p`, from the head.
    fn system_nodes(s: &System<TestApp>, p: Id<Partition>) -> Vec<Id<DNode>> {
        nodes_of(&s.d_nodes, &s.d_lists, s.partitions[p].system_dimensions)
    }

    /// The d node of the type `kind` between the spline `g` and the point `point`.
    fn node_of(
        s: &System<TestApp>,
        p: Id<Partition>,
        kind: ConstraintKind,
        g: Id<GNode>,
        point: Id<GNode>,
    ) -> Id<DNode> {
        system_nodes(s, p)
            .into_iter()
            .find(|&d| s.d_nodes[d].kind == kind && s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node) == [g, point])
            .expect("the d node of the spline and the point")
    }

    #[test]
    fn the_parallel_constraints_of_a_fixed_end_come_in_the_sequence_of_the_bond_list() {
        // Measured with gdb in x2_comsol_spline: the PARAMETER_VALUE (creation 20) and then the COINCIDENT (19).
        let (s, p, g, points) = comsol();
        let dependence = node_of(&s, p, ConstraintKind::DEPENDENCE, g, points[0]);
        let value = node_of(&s, p, ConstraintKind::PARAMETER_VALUE, g, points[0]);
        let coincident = node_of(&s, p, ConstraintKind::COINCIDENT, g, points[0]);
        assert_eq!(s.parallel_dependence_constraints(dependence), [value, coincident]);
        let middle = node_of(&s, p, ConstraintKind::DEPENDENCE, g, points[1]);
        assert!(s.parallel_dependence_constraints(middle).is_empty());
    }

    #[test]
    fn the_rule_prunes_the_parameter_value_and_the_coincident_of_each_fixed_end() {
        // The end state that gdb measured for the end conditions of x2_comsol_spline: the status 14 in the slot of the
        // state 0, the bit 2 of +296, the passive bonds at the tail of the bond list of the point, and the DEPENDENCE
        // nodes with no change.
        let (mut s, p, g, points) = comsol();
        let list = s.partitions[p].system_dimensions;
        assert!(s.prune_between_parametric_bonds(list));
        let pruned = NodeStatus::Pruned as i32;
        for &point in [points[0], points[3]].iter() {
            let value = node_of(&s, p, ConstraintKind::PARAMETER_VALUE, g, point);
            let coincident = node_of(&s, p, ConstraintKind::COINCIDENT, g, point);
            let dependence = node_of(&s, p, ConstraintKind::DEPENDENCE, g, point);
            assert_eq!(
                (s.d_nodes[value].flags, s.d_nodes[value].s_status),
                (0x2, [pruned, 1, 1])
            );
            assert_eq!(
                (s.d_nodes[coincident].flags, s.d_nodes[coincident].s_status),
                (0x32, [pruned, 1, 1])
            );
            assert_eq!(
                (s.d_nodes[dependence].flags, s.d_nodes[dependence].s_status),
                (0, [1, 1, 1])
            );
            let bonds: Vec<_> = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[point].bonds)
                .into_iter()
                .map(|h| (s.bonds[h].d_node, s.bonds[h].passive))
                .collect();
            assert_eq!(bonds, [(dependence, false), (value, true), (coincident, true)]);
        }
        assert!(s.app.take_log().is_empty());
        assert!(
            !s.prune_between_parametric_bonds(list),
            "the second walk finds no active parallel constraint"
        );
    }

    #[test]
    fn a_point_on_the_spline_at_its_parameter_satisfies_its_coincident() {
        // The clamped cubic gives (2.0, 1.5) at t = 0.5. The help parameter has no bit 0 of +36, as the middle
        // conditions of x2_comsol_spline, thus the measure goes through the label 42 of DCM2_get_dimension_points.
        let (mut s, p, g, _) = comsol();
        let point = s.add_g(AppPtr::from_addr(6)).expect("a point");
        let list = s.partitions[p].system_dimensions;
        let node = s.construct_plain_d_node(g, point, ConstraintKind::COINCIDENT, list);
        s.just_constructed(node);
        let limits = s.spline(g).limits;
        let mut end = ParameterEnd::new(false);
        end.help.new_parameter(0.4, limits, s.globals.resolutions.relative);
        s.d_nodes[node].data.parameters[0] = Some(end);
        s.d_nodes[node].data.help_points[0] = true;
        s.app.take_log();
        assert!(s.d_node_satisfied(node));
        assert!(s.app.take_log().is_empty());
    }
}
