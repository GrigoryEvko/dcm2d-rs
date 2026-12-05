//! The tests after the gates of `DCM2_subdiagram::possible_end_tangent_row(first, d, list, row)` (0x457bb0, task N.3,
//! part s): the dimension points of the alias parametric ends (`DCM2_dim_end::dm_parametric_dimension_point`,
//! 0x395140), the static `find_common_coi` (0x456e20), and the static `end_tangent` (0x4576e0).
//!
//! The gates of [`System::possible_end_tangent_row`] come first. The port has no t node, thus
//! `branch_find_common_coi` (the path with `use_t_nodes`) does not occur, and the out byte of the row stays 1.
//!
//! Measured with `gdb` in the wide models of the seeds 11681, 12073, 10084, and 15084: each call of `find_common_coi`
//! from `possible_end_tangent_row` gives 0, thus `end_tangent` does not run and `possible_end_tangent_row` gives 0.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use crate::branch;
use crate::construct::spline_root::{PN_DEFAULT, curve_point, parametric_point};
use crate::measure::derivative::normalise;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::view::ApplyState;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, FixedState, GNode};

/// Stop at a path that has no port.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// The name of the caller for the panics of the limits.
const READER: &str = "possible_end_tangent_row (0x457bb0)";

/// The type 15 (OFFSET) of the dependence bonds of `find_common_coi` (`store_all_active(15)`).
const DEPENDENCE: ConstraintKind = ConstraintKind(15);

impl<F: Application> System<F> {
    /// The body of `possible_end_tangent_row` (0x457bb0) after its gates, for the TANGENT `d` with the alias flags
    /// `alias` of its two ends (the g node of the first bond +120, then the g node of its pair). The result is the
    /// result of the original with no row out: `true` if `find_common_coi` and `end_tangent` give `true`. O(b²) in the
    /// bonds of the ends and their identicals.
    ///
    /// 1. Each alias end i gets the limits (hi, lo) of slot 66 and its dimension point t
    ///    ([`Self::end_dimension_point`]). The parametric end of i is 2 if |t − lo| > |t − hi| (the upper limit), else
    ///    1. An end that is not an alias gets 0.
    /// 2. `find_common_coi(g1, g2, e1, e2)` ([`Self::find_common_coi`]) must give `true`.
    /// 3. Each end i with e ≠ 0 must give `end_tangent(i, other, t, limit)` ([`Self::end_tangent`]), with the limit
    ///    lo for e = 1 and hi for e = 2.
    ///
    /// # Panics
    ///
    /// For the panics of the steps.
    pub(crate) fn end_tangent_tests(&self, d: Id<DNode>, ends: [Id<GNode>; 2], alias: [bool; 2]) -> bool {
        let mut sides = [0_i32; 2];
        let mut values = [0.0_f64; 2];
        let mut limits = [(0.0_f64, 0.0_f64); 2];
        for i in 0..2 {
            if !alias[i] {
                continue;
            }
            let l = self.help_parameter_limits(ends[i], READER);
            let t = self.end_dimension_point(d, i);
            limits[i] = (l.hi, l.lo);
            values[i] = t;
            sides[i] = i32::from((t - l.lo).abs() > (t - l.hi).abs()) + 1;
        }
        if !self.find_common_coi(ends[0], ends[1], sides[0], sides[1]) {
            return false;
        }
        for i in 0..2 {
            if sides[i] == 0 {
                continue;
            }
            let (hi, lo) = limits[i];
            let limit = if sides[i] == 1 { lo } else { hi };
            if !self.end_tangent(ends[i], ends[1 - i], values[i], limit) {
                return false;
            }
        }
        true
    }

    /// `DCM2_dim_end::dm_parametric_dimension_point(&t, curve, other)` (0x395140) of the end `i` of `d` (0 for the
    /// first bond +120, 1 for its pair), in the apply state 0 of the `DCM2_apply_transforms` of the caller. O(1).
    ///
    /// An end with a help object (+24) gives `snapped_parameter` (slot 227) of `parameter(true)` (slot 4 of the help
    /// object). The discontinuity map of an ellipse and of a spline has no discontinuity, thus slot 227 gives the value
    /// with no change.
    ///
    /// # Panics
    ///
    /// For an end with no help parameter (`dm_get_parameters` or `DCM2_ellipse_near_point`), and for a curve other
    /// than an ellipse or a spline (slot 227).
    fn end_dimension_point(&self, d: Id<DNode>, i: usize) -> f64 {
        let node = &self.d_nodes[d];
        let g = self.bonds[node.bonds[i]].g_node;
        assert!(
            matches!(self.geometry(g).kind, GeometryKind::ELLIPSE | GeometryKind::SPLINE),
            "snapped_parameter (slot 227) of dm_parametric_dimension_point (0x395140) of the geometry type {} comes \
             with task N.3",
            self.geometry(g).kind.0
        );
        let Some(end) = node.data.parameters[i] else {
            not_ported(
                "dm_get_parameters and DCM2_ellipse_near_point of dm_parametric_dimension_point (0x395140) of an end \
                 with no help parameter in possible_end_tangent_row",
                0x39_5140,
                "N.3 (part s)",
            )
        };
        end.help.parameter(ApplyState(0), true)
    }

    /// The static `find_common_coi(g1, g2, e1, e2)` (0x456e20, checked with the disassembly): `true` if a point P
    /// with a COINCIDENT to the curve B is also at the end of the curve A. O(b²) in the bonds of B and the identicals.
    ///
    /// A is `g1` if it has a fixed set (`fixed_set(null, null)`) or a set (`my_set(false)`), else `g2`. B is the other
    /// node, and the two parametric ends change places with the nodes. For an alias parametric node, its end value is
    /// the limit of slot 66 of its end (1 is the lower limit, 2 the upper limit), else 0.0. Then each COINCIDENT bond h
    /// of B (`store_all_bonds(6)`, from the top of the stack):
    ///
    /// 1. With an alias B, h must have a fixed parameter (`DCM2_h_node::has_fixed_parameter`).
    /// 2. The other node P of h must be a point.
    /// 3. A passive d node of h (slot 106) needs an active OFFSET bond of B (`store_all_active(15)`, from the top)
    ///    whose dependee has the identity class (+144, more than 0) of P.
    /// 4. With an alias B, `fixed_parameter_value(h)` must give a value v, and slot 85 of B
    ///    (`parameter_values_equal`) must give `true` for v and the end value of B.
    /// 5. [`Self::common_coi_of_point`] gives the result for P, or the loop goes to the next bond.
    ///
    /// The result is `false` if no bond gives `true`.
    ///
    /// # Panics
    ///
    /// For the panics of the steps.
    fn find_common_coi(&self, g1: Id<GNode>, g2: Id<GNode>, e1: i32, e2: i32) -> bool {
        let ((a, ea), (b, eb)) = if self.fixed_set_node(g1, None).is_none() && self.my_set(g1).is_none() {
            ((g2, e2), (g1, e1))
        } else {
            ((g1, e1), (g2, e2))
        };
        let end_value = |g: Id<GNode>, e: i32| {
            if !self.an_alias_parametric(g) {
                return 0.0;
            }
            let l = self.help_parameter_limits(g, READER);
            if e == 2 { l.hi } else { l.lo }
        };
        let limit_b = end_value(b, eb);
        let limit_a = end_value(a, ea);
        let alias_b = self.an_alias_parametric(b);
        let mut stack = Vec::new();
        self.store_all_bonds_of_kind(b, ConstraintKind::COINCIDENT, None, &mut stack);
        for &h in stack.iter().rev() {
            if alias_b && !self.has_fixed_parameter(h) {
                continue;
            }
            let p = self.other_node(h);
            if self.geometry(p).kind != GeometryKind::POINT {
                continue;
            }
            let d = self.bonds[h].d_node;
            if self.d_two_bonds_passive(d) && !self.offset_dependee_in_class(b, p) {
                continue;
            }
            if alias_b {
                let Some(v) = self.fixed_parameter_value(h) else {
                    continue;
                };
                if !self.parameter_values_equal(b, v, limit_b) {
                    continue;
                }
            }
            if self.common_coi_of_point(a, p, limit_a) {
                return true;
            }
        }
        false
    }

    /// Slot 106 of the d node `d` of a COINCIDENT (`DCM2_d_node::passive`, 0x281430): `true` if its two bonds are
    /// passive (+52 is 1). O(1).
    fn d_two_bonds_passive(&self, d: Id<DNode>) -> bool {
        let [h1, h2] = self.d_nodes[d].bonds;
        self.bonds[h1].passive && self.bonds[h2].passive
    }

    /// `LABEL_46` of `find_common_coi` (0x457330 thru 0x4573c7): `true` if an active OFFSET bond of `b`
    /// (`store_all_active(15)`, from the top of the stack) has a dependee (`DCM2_d_node::dependee`) with the identity
    /// class (+144, more than 0) of `p`. O(b).
    fn offset_dependee_in_class(&self, b: Id<GNode>, p: Id<GNode>) -> bool {
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(b, DEPENDENCE, None, &mut stack);
        let class = self.g_nodes[p].identity_class;
        stack.iter().rev().any(|&h| {
            self.d_dependee(self.bonds[h].d_node).is_some_and(|dependee| {
                let c = self.g_nodes[dependee].identity_class;
                c > 0 && c == class
            })
        })
    }

    /// `DCM2_h_node::fixed_parameter_value(&v)` (0x85a8f0) of the bond `h` with no t node: the p node of the g node of
    /// `h` for its d node (`DCM2_g_node::parameter_node(d)`) must be fixed (+248 is 0). Then the value is slot 197 of
    /// the d node (`enquire_help_parameter(g)`). O(1).
    fn fixed_parameter_value(&self, h: Id<Bond>) -> Option<f64> {
        let g = self.bonds[h].g_node;
        let d = self.bonds[h].d_node;
        let p = self.existing_p_node(g, d)?;
        if self.p_nodes.nodes[p].fixed != FixedState::FIXED {
            return None;
        }
        Some(self.enquire_help_parameter(d, g))
    }

    /// The point part of `find_common_coi` (0x45706c thru 0x4576be) for the point `p` and the curve `a` with the end
    /// value `t`. O(b + n) in the bonds of `p` and of `a`, and the identicals of `p`.
    ///
    /// With A(t) the point of slot 61 of `a` at t (P only, `transformed`, the side 2), and L the linear resolution
    /// (manager globals +88):
    ///
    /// 1. `all_coincident_to(p, a, &d, &hc, null)` gives a bond hc ([`Self::all_coincident_bond`]): a node `a` that is
    ///    not an alias parametric gives `true`. The t node of the pair of hc (+64, then +80) is null in the port. Then a
    ///    fixed p node of `a` for the d node of hc (`parameter_node(d)`, +248 is 0) gives the result of slot 85 of `a`
    ///    for its parameter value (`DCM2_p_node::parameter_value`) and t. Else each active bond of `a` (the list +168,
    ///    as many as the count +16, from the head) with the type 24 or 15 whose other node has the identity class of
    ///    `p` gives `true` if slot 85 of `a` gives `true` for the parameter value of the end of the pair of hc
    ///    (`DCM2_dim_end::parameter_value`) and t. After the loop, a node `a` that is fixed (+140 is 0) with a fixed set
    ///    F of `p` (`fixed_set(null, null)`) and an alias `a` gives `true` if L > |F − A(t)| (`comisd` with `ja`).
    /// 2. Else a fixed `a` with a fixed set F of `p` gives `false` for an `a` that is not an alias, else `true` if
    ///    |F − A(t)| ≤ L (`comisd` with `jbe`, a NaN gives `true`).
    /// 3. Else `a` must have a set (`my_set(false)`) and be an alias. Each identical I of `p` (`stack_identicals`, from
    ///    the top) with the set of `a` gives `true` if L > |I − A(t)| (`comisd` with `jbe` to the next one).
    fn common_coi_of_point(&self, a: Id<GNode>, p: Id<GNode>, t: f64) -> bool {
        let linear = self.globals.resolutions.linear;
        let ctx = self.bond_globals().view;
        let alias_a = self.an_alias_parametric(a);
        let curve_at = || curve_point(&self.bond_geometry(a), &ctx, t, PN_DEFAULT);
        let a_fixed = self.g_nodes[a].fixed == FixedState::FIXED;
        if let Some(hc) = self.all_coincident_bond(p, a) {
            if !alias_a {
                return true;
            }
            let d = self.bonds[hc].d_node;
            if let Some(q) = self.existing_p_node(a, d)
                && self.p_nodes.nodes[q].fixed == FixedState::FIXED
            {
                return self.parameter_values_equal(a, self.p_node_parameter_value(q), t);
            }
            let class = self.g_nodes[p].identity_class;
            let pair = self.bonds[hc].pair.expect("a bond of a d node has a pair");
            let pair_end = usize::from(self.d_nodes[d].bonds[1] == pair);
            for h in self.active_bonds(a) {
                let kind = self.d_nodes[self.bonds[h].d_node].kind.0;
                if !matches!(kind, 24 | 15) {
                    continue;
                }
                let c = self.g_nodes[self.other_node(h)].identity_class;
                if c > 0 && c == class {
                    let value = self.equal_derivative_end_parameter(d, pair_end).0;
                    if self.parameter_values_equal(a, value, t) {
                        return true;
                    }
                }
            }
            if !a_fixed {
                return false;
            }
            let Some(f) = self.fixed_set_node(p, None) else {
                return false;
            };
            let fixed_point = self.bond_geometry(f).value(&ctx);
            if !alias_a {
                return false;
            }
            return linear > (fixed_point - curve_at()).length();
        }
        if a_fixed && let Some(f) = self.fixed_set_node(p, None) {
            let fixed_point = self.bond_geometry(f).value(&ctx);
            if !alias_a {
                return false;
            }
            return branch::jbe((fixed_point - curve_at()).length(), linear);
        }
        let Some(set) = self.my_set(a) else {
            return false;
        };
        if !alias_a {
            return false;
        }
        self.stack_identicals(p).into_iter().rev().any(|i| {
            if self.my_set(i) != Some(set) {
                return false;
            }
            let point = self.bond_geometry(i).value(&ctx);
            !branch::jbe(linear, (point - curve_at()).length())
        })
    }

    /// The static `end_tangent(curve, other, t, limit)` (0x4576e0): `true` if the TANGENT of the curve `a` with
    /// `other` can sit at the end `limit` of the curve, with t the dimension point of the end. O(1) for a circle, and 11
    /// evaluations of slot 61 for a curve.
    ///
    /// 1. Slot 85 of `a` (`parameter_values_equal(t, limit)`) gives `true` at once.
    /// 2. A circle `other` (the types 2 and 12): with P(t) and P(limit) of slot 61 of `a` and the centre C of `other`
    ///    (slot 169), `true` if `D3U_normalise(C − P(t)) % D3U_normalise(C − P(limit)) > 0.9`.
    /// 3. A curve `other` (the types 3 to 6 and 18 to 21): with the first derivative D(x) of slot 61 of `a`, `false` if
    ///    `D(limit) % D(limit + (t − limit)·f) < 0` for one of f = 0.1, 0.2, …, 1.0 (the sum of 0.1 in each step), else
    ///    `true`.
    /// 4. Each other type gives `false`.
    ///
    /// A line `other` gives [`Self::end_tangent_line`].
    ///
    /// # Panics
    ///
    /// For the panics of the evaluators and of [`Self::end_tangent_line`].
    fn end_tangent(&self, a: Id<GNode>, other: Id<GNode>, t: f64, limit: f64) -> bool {
        if self.parameter_values_equal(a, t, limit) {
            return true;
        }
        let ctx = self.bond_globals().view;
        let curve = self.bond_geometry(a);
        match self.geometry(other).kind.0 {
            1 => self.end_tangent_line(&curve, other, t, limit),
            2 | 12 => {
                let at_t = curve_point(&curve, &ctx, t, PN_DEFAULT);
                let at_limit = curve_point(&curve, &ctx, limit, PN_DEFAULT);
                let centre = self.bond_geometry(other).value(&ctx);
                let u = normalise(centre - at_limit);
                let v = normalise(centre - at_t);
                v.dot(u) > 0.9
            }
            3..=6 | 18..=21 => {
                let derivative = |x: f64| -> Vec2 { parametric_point(&curve, &ctx, x, PN_DEFAULT).1 };
                let start = derivative(limit);
                let step = t - limit;
                let mut f = 0.1;
                for _ in 0..10 {
                    if start.dot(derivative(step * f + limit)) < 0.0 {
                        return false;
                    }
                    f += 0.1;
                }
                true
            }
            _ => false,
        }
    }

    /// The line case of `end_tangent(curve, line, t, limit)` (0x4576e0) for the curve `curve` (an ellipse or a
    /// spline) and the line `line`. O(k) in the iterations of the solves.
    ///
    /// 1. A new help parameter h of the curve gets `new_parameter(t)`, and a new `nr_info` has the solving mode 0.
    /// 2. `DCM2_gm_turning_point(curve, h, line)` gives the turning help parameter h′. A spline solves the tangent
    ///    point in the direction of the line ([`parametric_line_turning_point`]), which copies the `nr_info` of its
    ///    solve. An ellipse with no extension has a turning point of its own, which does not write the `nr_info`.
    /// 3. A failed turning point: h′ = `new_parameter(lo)` of the limits (slot 69, which is slot 66 for these curves)
    ///    if `DCM2_nr_info::hit_minimum` (0x74c4a0), or `new_parameter(hi)` if `hit_maximum` (0x74c620). Else the
    ///    result is `false`.
    /// 4. The turning bounds (lo, hi) of h′ with the line ([`parametric_turning_bounds`]). With a success and the
    ///    parametric accuracy a: the result is `true` unless lo − a > `limit` (`comisd` with `ja`) or `limit` > a + hi
    ///    (`cmovbe`, thus a NaN gives `true`).
    ///
    /// # Panics
    ///
    /// For a curve that is not an ellipse or a spline, and for the panics of the turning point and the turning bounds.
    ///
    /// [`parametric_line_turning_point`]: crate::construct::spline_root::parametric_line_turning_point
    fn end_tangent_line(
        &self,
        curve: &crate::construct::geometry::BondGeometry,
        other: Id<GNode>,
        t: f64,
        limit: f64,
    ) -> bool {
        use crate::construct::turning_bounds::{parametric_accuracy, parametric_turning_bounds};
        use crate::model::help_parameter::{HelpParameter, ParametricLimits};
        use crate::numeric::fixed_hp::NrInfo;
        let globals = self.bond_globals();
        let line = self.bond_geometry(other);
        let limits = match curve.kind {
            GeometryKind::ELLIPSE => ParametricLimits::ELLIPSE,
            GeometryKind::SPLINE => curve.spline_limits(),
            kind => not_ported(
                &format!(
                    "the turning point of end_tangent of the geometry type {} and a line",
                    kind.0
                ),
                0x45_76e0,
                "B.3",
            ),
        };
        let mut h = HelpParameter::new(false);
        h.new_parameter(t, limits, globals.epsilon);
        let (turning, info) = if curve.kind == GeometryKind::ELLIPSE {
            let mut out = HelpParameter::new(false);
            let mut hl = crate::measure::dimension_points::HelpVector::default();
            let ok =
                crate::construct::ellipse::ellipse_line_turning_point(curve, &h, &line, &mut out, &mut hl, &globals);
            (ok.then_some(out), None)
        } else {
            let (out, info) =
                crate::construct::spline_root::line_turning_point_with_info(curve, &h, &line, &globals, 0);
            (out.map(|(o, _)| o), Some(NrInfo::of_solve(info)))
        };
        let accuracy = parametric_accuracy(curve, &globals);
        let turning = match turning {
            Some(out) => out,
            None => {
                let info = info.unwrap_or(NrInfo {
                    kind: 0,
                    status: 0,
                    result: 0.0,
                });
                let at = if info.hit_minimum(limits, accuracy) {
                    limits.lo
                } else if info.hit_maximum(limits, accuracy) {
                    limits.hi
                } else {
                    return false;
                };
                let mut out = HelpParameter::new(false);
                out.new_parameter(at, limits, globals.epsilon);
                out
            }
        };
        let (ok, lo, hi) = parametric_turning_bounds(curve, &turning, &line, None, &globals);
        ok && branch::jbe(lo - accuracy, limit) && branch::jbe(limit, accuracy + hi)
    }
}
