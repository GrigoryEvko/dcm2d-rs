//! The `zero_diamond_misc_case` functions of `DCM2_zero_diamonds::analyse_diamond` (0x378ce0, `LABEL_289`,
//! decompiled lines 1144 thru 1288) and their static helpers (task G.7).
//!
//! Each case reads its bond stacks from the top (the last push first), as the original reads a stack from the index
//! 0. [`System::top_first`] gives such a stack.
//!
//! Measured with `gdb` (a census of the calls inside `analyse_diamond`) in 14 generated COMSOL models of the 1306 that
//! stopped at `get_angle_path`: each of the 106 calls of the cases 1 thru 4 gives 0, the 92 calls of the cases 6, 7,
//! 10, and 12 give 0, the 184 calls of the cases 8 and 9 give 0, and 7 of the 192 calls of the case 5 give 1.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::zero_diamond_analysis::DiamondState;
use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::e_node::EType;
use crate::system::nodes::{Bond, DNode, GNode};

/// `DCM_ZD_DEFAULT`: the library decides
const ZD_DEFAULT: i32 = 0;
/// The constraint types of the stacks of the cases
const COINCIDENT: ConstraintKind = ConstraintKind::COINCIDENT;
/// The DISTANCE type (0)
const DISTANCE: ConstraintKind = ConstraintKind::DISTANCE;
/// The TANGENT type (7)
const TANGENT: ConstraintKind = ConstraintKind::TANGENT;
/// The SYMMETRY type (40) of the star bonds of a symmetry
const SYMMETRY: ConstraintKind = ConstraintKind::SYMMETRY;

/// A misc case of two lines, as the last chain of [`System::zero_diamond_misc_cases`] calls it
type MiscCase<F> = fn(&System<F>, Id<GNode>, Id<GNode>) -> bool;

/// Panic with the name and the address of a function of this module that is not ported.
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) comes with task G.7")
}

impl<F: Application> System<F> {
    /// `LABEL_289` of `analyse_diamond` (decompiled lines 1144 thru 1288) for the lines `a5` and `a7`, the start
    /// `a6`, and the end `a8`. The cases write `v215`, `v206`, `v48`, and `*a12` ([`DiamondState::excited`]). O(b⁵)
    /// in the bonds of the nodes near the diamond.
    ///
    /// 1. If the start and the end are not both points: with `v19`, `LABEL_297` ([`Self::misc_label_297`]). Else
    ///    the last chain follows.
    /// 2. Two points with `v19`: the cases 2 of (`a5`, `a7`) and of (`a7`, `a5`), then the case 5 (with `a3` true) of
    ///    the two orders. A result `true` ends the steps (`v206` false for all but the first). Else `LABEL_297`.
    /// 3. Two points without `v19`: the cases 1 thru 9 of the two orders (the case 5 with `a3` false). The first
    ///    result `true` ends the steps with `v206` false and `v215` true. Else the last chain follows.
    /// 4. The last chain: the case 5 (with `a3` false) of the two orders, then the cases 8, 9, 10, and 12. A case of
    ///    (`a5`, `a7`) with the result `true` gives `v215` true and `v206` false. A case of (`a7`, `a5`) with the
    ///    result `true` ends the steps with `v215` true. The case 12 of (`a7`, `a5`) gives `v215`.
    pub(super) fn zero_diamond_misc_cases(&self, st: &mut DiamondState, [a5, a6, a7, a8]: [Id<GNode>; 4]) {
        let a6_point = self.geometry(a6).kind == GeometryKind::POINT;
        if a6_point {
            st.v48 = self.geometry(a8).kind.0;
        }
        if !(a6_point && st.v48 == ZD_DEFAULT) {
            if st.v19 {
                self.misc_label_297(st, a5, a7);
                return;
            }
        } else if st.v19 {
            let mut excited = st.excited;
            st.v215 = self.zero_diamond_misc_case_2(a5, a7, a6, a8, &mut excited);
            if !st.v215 {
                let found = self.zero_diamond_misc_case_2(a7, a5, a8, a6, &mut excited)
                    || self.zero_diamond_misc_case_5(a5, a7, true, &mut excited);
                if found {
                    st.v206 = false;
                    st.v215 = true;
                } else {
                    st.v215 = self.zero_diamond_misc_case_5(a7, a5, true, &mut excited);
                    if st.v215 {
                        st.v206 = false;
                    }
                }
            }
            st.excited = excited;
            if !st.v215 {
                self.misc_label_297(st, a5, a7);
            }
            return;
        } else if self.misc_cases_of_two_points(st, [a5, a6, a7, a8]) {
            st.v206 = false;
            st.v215 = true;
            return;
        }
        self.misc_last_chain(st, a5, a7);
    }

    /// `LABEL_297` of `analyse_diamond` (decompiled lines 1167 thru 1177): the case 5 (with `a3` true) of (`a5`,
    /// `a7`) gives `v215` and the type `DCM_ZD_DEFAULT`. With `false`, `v215` is the case 5 of (`a7`, `a5`), and
    /// `v206` is `false`. O(b²).
    fn misc_label_297(&self, st: &mut DiamondState, a5: Id<GNode>, a7: Id<GNode>) {
        let mut excited = st.excited;
        st.v215 = self.zero_diamond_misc_case_5(a5, a7, true, &mut excited);
        st.v48 = ZD_DEFAULT;
        if !st.v215 {
            st.v215 = self.zero_diamond_misc_case_5(a7, a5, true, &mut excited);
            st.v206 = false;
        }
        st.excited = excited;
    }

    /// The cases 1 thru 9 of step 3 of [`Self::zero_diamond_misc_cases`] (decompiled lines 1190 thru 1243), each of
    /// (`a5`, `a7`) and then of (`a7`, `a5`). The result is `true` at the first case with the result `true`. O(b⁵).
    fn misc_cases_of_two_points(&self, st: &mut DiamondState, [a5, a6, a7, a8]: [Id<GNode>; 4]) -> bool {
        let mut excited = st.excited;
        let found = self.zero_diamond_misc_case_1(a5, a7, a6, a8)
            || self.zero_diamond_misc_case_1(a7, a5, a8, a6)
            || self.zero_diamond_misc_case_2(a5, a7, a6, a8, &mut excited)
            || self.zero_diamond_misc_case_2(a7, a5, a8, a6, &mut excited)
            || self.zero_diamond_misc_case_3(a5, a7, a6, a8)
            || self.zero_diamond_misc_case_3(a7, a5, a8, a6)
            || self.zero_diamond_misc_case_4(a5, a7, a6, a8)
            || self.zero_diamond_misc_case_4(a7, a5, a8, a6)
            || self.zero_diamond_misc_case_5(a5, a7, false, &mut excited)
            || self.zero_diamond_misc_case_5(a7, a5, false, &mut excited)
            || self.zero_diamond_misc_case_6(a5, a7, a6, a8)
            || self.zero_diamond_misc_case_6(a7, a5, a8, a6)
            || self.zero_diamond_misc_case_7(a5, a7, a6, a8)
            || self.zero_diamond_misc_case_7(a7, a5, a8, a6)
            || self.zero_diamond_misc_case_8(a5, a7)
            || self.zero_diamond_misc_case_8(a7, a5)
            || self.zero_diamond_misc_case_9(a5, a7)
            || self.zero_diamond_misc_case_9(a7, a5);
        st.excited = excited;
        found
    }

    /// The last chain of step 4 of [`Self::zero_diamond_misc_cases`] (decompiled lines 1245 thru 1288). O(b⁵).
    fn misc_last_chain(&self, st: &mut DiamondState, a5: Id<GNode>, a7: Id<GNode>) {
        let mut excited = st.excited;
        st.v215 = self.zero_diamond_misc_case_5(a5, a7, false, &mut excited);
        st.v48 = ZD_DEFAULT;
        if !st.v215 && self.zero_diamond_misc_case_5(a7, a5, false, &mut excited) {
            st.v206 = false;
            st.v215 = true;
        }
        st.excited = excited;
        if st.v215 {
            return;
        }
        let cases: [MiscCase<F>; 4] = [
            Self::zero_diamond_misc_case_8,
            Self::zero_diamond_misc_case_9,
            Self::zero_diamond_misc_case_10,
            Self::zero_diamond_misc_case_12,
        ];
        for (k, case) in cases.into_iter().enumerate() {
            st.v206 = case(self, a5, a7);
            if st.v206 {
                st.v215 = true;
                st.v206 = false;
                st.v48 = ZD_DEFAULT;
                return;
            }
            st.v215 = case(self, a7, a5);
            if st.v215 || k == 3 {
                return;
            }
        }
    }

    /// The active bonds of `g` of the type `kind` (`store_all_active(kind)`, 0x5ea880), from the top of the stack.
    /// O(n + b) in the identicals of `g`.
    pub(super) fn top_first(&self, g: Id<GNode>, kind: ConstraintKind) -> Vec<Id<Bond>> {
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(g, kind, None, &mut stack);
        stack.reverse();
        stack
    }

    /// `DCM2_g_node::store_all_active(kind, geometry_type, stack, null)` (0x5eab30): the bonds of
    /// `store_all_active(kind)` to a node of the geometry type `geometry`, from the top of the stack. O(n + b).
    fn top_first_to(&self, g: Id<GNode>, kind: ConstraintKind, geometry: GeometryKind) -> Vec<Id<Bond>> {
        let mut stack = self.top_first(g, kind);
        stack.retain(|&h| self.geometry(self.other_node(h)).kind == geometry);
        stack
    }

    /// `zero_diamond_misc_case_1(a1, a2, a3, a4)` (0x3636c0, static): a symmetry axis parallel to `a2` with a star
    /// partner P, whose COINCIDENT points give a line parallel to the axis that has a DISTANCE to a line that meets
    /// P. O(b⁵).
    ///
    /// The result is `false` if `a2` has no DISTANCE, if `a1` has one COINCIDENT or none, or if `a1` has no SYMMETRY
    /// bond. Else for each SYMMETRY bond of `a1` with an axis A (slot 287) parallel to `a2` and its star partner P,
    /// each DISTANCE of `a2` (not an internal equal distance) to a line M with an intersection point of P and M
    /// (`DCM2_g_node::intersection_point`), and each COINCIDENT of `a1` to a point Q that is not identical to `a3`
    /// or `a4`: each COINCIDENT of Q to a line L parallel to A, not identical to `a1`, `a2`, M, or A, with a DISTANCE
    /// (not an internal equal distance) to a line N with an intersection point of P and N, gives `true`.
    fn zero_diamond_misc_case_1(&self, a1: Id<GNode>, a2: Id<GNode>, a3: Id<GNode>, a4: Id<GNode>) -> bool {
        let distances = self.top_first(a2, DISTANCE);
        if distances.is_empty() {
            return false;
        }
        let coincidents = self.top_first(a1, COINCIDENT);
        if coincidents.len() <= 1 {
            return false;
        }
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let line = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::LINE;
        let distance_line = |h: Id<Bond>| {
            let m = self.other_node(h);
            (!self.an_internal_equal_distance(self.bonds[h].d_node) && line(m)).then_some(m)
        };
        for h7 in self.top_first(a1, SYMMETRY) {
            let axis = self
                .symmetry_axis(self.bonds[h7].d_node)
                .expect("a SYMMETRY d node has an axis (slot 287)");
            if !self.g_parallel(axis, a2) {
                continue;
            }
            let partner = self.star_partner(h7);
            for &h0 in &distances {
                let Some(m) = distance_line(h0) else {
                    continue;
                };
                if self.intersection_point(partner, m).is_none() {
                    continue;
                }
                for &h1 in &coincidents {
                    let q = self.other_node(h1);
                    let c = class(q);
                    if self.geometry(q).kind != GeometryKind::POINT || !(c <= 0 || (c != class(a3) && c != class(a4))) {
                        continue;
                    }
                    for h3 in self.top_first(q, COINCIDENT) {
                        let l = self.other_node(h3);
                        let c = class(l);
                        let identical = c > 0 && [a1, a2, m, axis].into_iter().any(|g| class(g) == c);
                        if !line(l) || identical || !self.g_parallel(l, axis) {
                            continue;
                        }
                        let found = self
                            .top_first(l, DISTANCE)
                            .into_iter()
                            .filter_map(distance_line)
                            .any(|n| self.intersection_point(partner, n).is_some());
                        if found {
                            return true;
                        }
                    }
                }
            }
        }
        false
    }

    /// `zero_diamond_misc_case_2(a1, a2, a3, a4, &a5)` (0x363e10, static): a line `a1` with a fixed direction u
    /// (`DCM2_g_node::fixed_direction`), and two COINCIDENT points of `a2` that each have a DISTANCE to a fixed line
    /// parallel to u ([`Self::distance_to_fixed_line`]). O(b³).
    ///
    /// The result is `false` with no direction or with one COINCIDENT of `a2` or none. Else for each pair of points
    /// P (first) and Q (later) on the stack of `a2` with such distances, where one of the two distances can give the
    /// excitation: the pair gives `true` and `a5` true, unless P and Q are identical to `a3` and `a4` (refer to
    /// [`Self::misc_case_2_identical_ends`]).
    fn zero_diamond_misc_case_2(
        &self,
        a1: Id<GNode>,
        a2: Id<GNode>,
        a3: Id<GNode>,
        a4: Id<GNode>,
        a5: &mut bool,
    ) -> bool {
        let Some(u) = self.fixed_direction(a1) else {
            return false;
        };
        let stack = self.top_first(a2, COINCIDENT);
        if stack.len() <= 1 {
            return false;
        }
        let point = |h: Id<Bond>| {
            let g = self.other_node(h);
            (self.geometry(g).kind == GeometryKind::POINT).then_some(g)
        };
        for (i, &hp) in stack.iter().enumerate() {
            let Some(p) = point(hp) else {
                continue;
            };
            let Some(first) = self.distance_to_fixed_line(p, u) else {
                continue;
            };
            for &hq in &stack[i + 1..] {
                let Some(q) = point(hq) else {
                    continue;
                };
                let Some(second) = self.distance_to_fixed_line(q, u) else {
                    continue;
                };
                if (first || second) && !self.misc_case_2_identical_ends(p, q, a3, a4) {
                    *a5 = true;
                    return true;
                }
            }
        }
        false
    }

    /// The class test of `zero_diamond_misc_case_2` (decompiled lines 92 thru 120) for the points `p` and `q`: `true`
    /// if the pair does not give the result, with the identity classes (+144) of P, Q, `a3`, and `a4`. O(1).
    fn misc_case_2_identical_ends(&self, p: Id<GNode>, q: Id<GNode>, a3: Id<GNode>, a4: Id<GNode>) -> bool {
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let (v14, v15, v16) = (class(p), class(a3), class(a4));
        if v14 <= 0 {
            return false;
        }
        let v17 = class(q);
        if v14 != v15 {
            return v14 == v16 && v17 > 0 && v15 == v17;
        }
        if v17 <= 0 {
            return false;
        }
        v17 == v16 || (v15 == v16 && v15 == v17)
    }

    /// `distance_to_fixed(a1, u, &excited)` (0x363c80, static): the first active DISTANCE of the point `a1` from the
    /// top that is not a system d node (slot 129), to a line with a fixed set whose direction w (slot 52) has `|u ×
    /// w|` not more than the angular resolution (`comisd` with `ja`, thus a NaN also). The result is `None` with no
    /// such DISTANCE. Else `excited` is `true` for a DISTANCE that is not an internal equal distance, whose value can
    /// not be zero, and that is not rigid (bit 0 of +232). O(b).
    fn distance_to_fixed_line(&self, a1: Id<GNode>, u: Vec2) -> Option<bool> {
        let view = self.bond_globals().view;
        let angular = self.globals.resolutions.angular;
        let d = self.top_first(a1, DISTANCE).into_iter().find_map(|h| {
            let d = self.bonds[h].d_node;
            let line = self.other_node(h);
            if self.d_system(d) || self.geometry(line).kind != GeometryKind::LINE {
                return None;
            }
            let set = self.fixed_set_node(line, None)?;
            let w = self.bond_geometry(set).line_direction(&view, true, true);
            jbe(u.cross(w).abs(), angular).then_some(d)
        })?;
        let excited =
            !self.an_internal_equal_distance(d) && !self.distance_value_can_be_zero(d) && !self.d_nodes[d].rigid;
        Some(excited)
    }

    /// `DCM2_d_node_util::distance_value_can_be_zero(d)` (0x418a50). O(n) in the g nodes, and O(t) in the cf nodes.
    ///
    /// A d node with no variable (+128, `DCM2_v_node::variable_g`) gives `false`. Else, with L the linear resolution
    /// (manager globals +88), the active cf nodes of the cf list (+344) of the variable V, from the head:
    ///
    /// - A cf node whose node is not an e node (slot 4, `an_e_node`: the cf node of the d node) is skipped.
    /// - The e node gives `inequality` (slot 160) 0, thus a node that is not a linear expression (slot 155) gives
    ///   `false`, and an e node with no rigid flag (+232 bit 0) gives `false`.
    /// - A rigid e node gives `false` if |r| is more than L (`comisd` with `ja`), with r the required value of V
    ///   (slot 94, 0.0 before the call, and the result of the call is not read).
    ///
    /// With a rigid e node and no `false`, the result is `true`. With no e node,
    /// `DCM2_variable_g_node::bounds()` (0xb7e4e0) gives the bounds: a lower bound more than L gives `false` (`jbe`,
    /// thus a NaN continues), then no upper bound gives `true`, and an upper bound u gives −L ≤ u (`setbe`, thus a NaN
    /// gives `true`).
    ///
    /// The port has no inequality e node (`add_e` stops at the types 2 and 4), thus `inequality_variable` (0xb7e380)
    /// is `false` and the bounds have no lower bound and no upper bound. The rigid flag of an e node is
    /// `i_am_rigid` (0x45a820) of `DCM2_e_node::initialise` and `update_cache`: the port has no rigid e node (the type
    /// 3 stops in `add_e`), but a `DCM_RIGID_LINEAR_EQUATION` gets the flag here, as in
    /// [`Self::rigid_equation_variable`]. The variable of a chain has no term of an e node.
    fn distance_value_can_be_zero(&self, d: Id<DNode>) -> bool {
        let Some(v) = self.v_variable_g(crate::system::nodes::VNode::D(d)) else {
            return false;
        };
        let linear = self.globals.resolutions.linear;
        let cfs = if self.is_public_variable(v) {
            self.active_cfs(v)
        } else {
            Vec::new()
        };
        let mut rigid = false;
        for cf in cfs {
            let crate::system::variable_solve::Cf::Equation(e) = cf else {
                continue;
            };
            let kind = self.e_nodes[e].equation.kind;
            if kind == EType::NON_LINEAR {
                return false;
            }
            rigid = kind == EType::RIGID_LINEAR;
            if !rigid {
                return false;
            }
            let r = self.linear_required_value(e, v).unwrap_or(0.0);
            if r.abs() > linear {
                return false;
            }
        }
        if rigid {
            return true;
        }
        // `bounds()` (0xb7e4e0) reads only the inequality e nodes of the variable: the port has none.
        let (lower, upper): (Option<f64>, Option<f64>) = (None, None);
        if lower.is_some_and(|l| !jbe(l, linear)) {
            return false;
        }
        upper.is_none_or(|u| jbe(-linear, u))
    }

    /// `zero_diamond_misc_case_3(a1, a2, a3, a4)` (0x364270, static): a symmetry of `a3` with an axis A parallel to
    /// one of the two lines, which gives two definitely non-zero distances. O(b⁶).
    ///
    /// For each SYMMETRY bond of `a3` (from the top) with the axis A (slot 287) parallel to `a1` (then L = `a1` and
    /// M = `a2`) or to `a2` (L = `a2`, M = `a1`), and a definitely non-zero DISTANCE D1 of L to the star partner
    /// ([`Self::definitely_non_zero_distance_bond_between`]): an empty COINCIDENT stack of M gives `false`. Else each
    /// point P of M that is not identical to `a3` or `a4`, with two COINCIDENT bonds or more, and each line N of P
    /// parallel to A and not identical to L, gives `true` if:
    ///
    /// - A point R of N has a SYMMETRY bond with an axis of the class of A whose star partner has a line parallel to N
    ///   with a DISTANCE to a line coincident to R.
    /// - Or N has a SYMMETRY bond with an axis of the class of A with a definitely non-zero DISTANCE D2 of N to its
    ///   star partner, and D2 is not D1.
    fn zero_diamond_misc_case_3(&self, a1: Id<GNode>, a2: Id<GNode>, a3: Id<GNode>, a4: Id<GNode>) -> bool {
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let axis_of = |h: Id<Bond>| {
            self.symmetry_axis(self.bonds[h].d_node)
                .expect("a SYMMETRY d node has an axis (slot 287)")
        };
        for h6 in self.top_first(a3, SYMMETRY) {
            let axis = axis_of(h6);
            let (l, m) = if self.g_parallel(a1, axis) {
                (a1, a2)
            } else if self.g_parallel(a2, axis) {
                (a2, a1)
            } else {
                continue;
            };
            let Some(d1) = self.definitely_non_zero_distance_bond_between(l, self.star_partner(h6)) else {
                continue;
            };
            let points = self.top_first(m, COINCIDENT);
            if points.is_empty() {
                return false;
            }
            for hp in points {
                let p = self.other_node(hp);
                let c = class(p);
                if c > 0 && (class(a3) == c || c == class(a4)) {
                    continue;
                }
                let lines = self.top_first(p, COINCIDENT);
                if lines.len() <= 1 {
                    continue;
                }
                for hn in lines {
                    let n = self.other_node(hn);
                    let c = class(n);
                    let parallel_line = self.geometry(n).kind == GeometryKind::LINE
                        && !(c > 0 && c == class(l))
                        && self.g_parallel(n, axis);
                    if parallel_line && self.misc_case_3_line(n, axis, d1) {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// The tests of one line N of `zero_diamond_misc_case_3` (decompiled lines 168 thru 330). O(b⁴).
    fn misc_case_3_line(&self, n: Id<GNode>, axis: Id<GNode>, d1: Id<DNode>) -> bool {
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let same_axis = |h: Id<Bond>| {
            let c = self.symmetry_axis(self.bonds[h].d_node).map_or(0, class);
            c > 0 && c == class(axis)
        };
        for hr in self.top_first(n, COINCIDENT) {
            let r = self.other_node(hr);
            if self.geometry(r).kind != GeometryKind::POINT {
                continue;
            }
            for hs in self.top_first(r, SYMMETRY) {
                let partner = self.star_partner(hs);
                if !same_axis(hs) {
                    continue;
                }
                for hk in self.top_first(partner, COINCIDENT) {
                    let k = self.other_node(hk);
                    if self.geometry(k).kind != GeometryKind::LINE || !self.g_parallel(k, n) {
                        continue;
                    }
                    let found = self.top_first(k, DISTANCE).into_iter().any(|hd| {
                        let x = self.other_node(hd);
                        self.geometry(x).kind == GeometryKind::LINE && self.coincident_to(x, r)
                    });
                    if found {
                        return true;
                    }
                }
            }
        }
        self.top_first(n, SYMMETRY).into_iter().any(|hs| {
            same_axis(hs)
                && self
                    .definitely_non_zero_distance_bond_between(n, self.star_partner(hs))
                    .is_some_and(|d2| d2 != d1)
        })
    }

    /// `definitely_non_zero_distance_bond_between(a1, a2)` (0x364180, static): the d node of the first DISTANCE of
    /// `a1` from the top to a node of the identity class of `a2` (more than 0) that is definitely not zero
    /// ([`Self::diamond_test_definitely_non_zero_distance`]). O(b).
    pub(super) fn definitely_non_zero_distance_bond_between(&self, a1: Id<GNode>, a2: Id<GNode>) -> Option<Id<DNode>> {
        let class = self.g_nodes[a2].identity_class;
        self.top_first(a1, DISTANCE).into_iter().find_map(|h| {
            let c = self.g_nodes[self.other_node(h)].identity_class;
            let d = self.bonds[h].d_node;
            (c > 0 && class == c && self.diamond_test_definitely_non_zero_distance(d)).then_some(d)
        })
    }

    /// `diamond_test_definitely_non_zero_distance(d)` (0x364050, static). O(n) in the g nodes, and O(h) more for
    /// each level of an internal equal distance with h hes nodes.
    ///
    /// An internal equal distance: the equal size E (slot 274) and `DCM2_equal_size_util(E)` (0x486770). Each hes node
    /// of E (`get_next_hes_all`, 0x488e20: all the hes nodes of the list +528 from the head, active or passive) with a
    /// DISTANCE in parallel to its d node (`DCM2_g_node_util::distance_in_parallel`,
    /// [`Self::distance_in_parallel`]) for which this test is `true` gives `true`. Else the result is `false`.
    ///
    /// Else a renormalised d node (slot 82) gives `false`, and a rigid d node (bit 0 of +232) with a value (slot 95,
    /// `solved_value`) less than the linear resolution in magnitude (`comisd` with `ja`) gives `false`. Else the
    /// result is `true` if the value can not be zero ([`Self::distance_value_can_be_zero`]).
    ///
    /// # Panics
    ///
    /// For an equal size with an identity bond: the util also walks the equal sizes of the identicals
    /// (`stack_all_identicals`).
    pub(super) fn diamond_test_definitely_non_zero_distance(&self, d: Id<DNode>) -> bool {
        if self.an_internal_equal_distance(d) {
            let size = self
                .equal_size_of_d(d)
                .expect("an internal equal distance has an equal size (slot 274)");
            let identity = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[size].bonds)
                .into_iter()
                .any(|h| self.d_nodes[self.bonds[h].d_node].flags & 1 != 0);
            if identity {
                not_ported(
                    "DCM2_equal_size_util of an equal size with identicals in diamond_test_definitely_non_zero_distance",
                    0x48_6770,
                );
            }
            return self.equal_size(size).hes.iter().any(|&x| {
                self.distance_in_parallel(x)
                    .is_some_and(|y| self.diamond_test_definitely_non_zero_distance(y))
            });
        }
        if self.d_directed(d) {
            return false;
        }
        if self.d_nodes[d].rigid && self.globals.resolutions.linear > self.solved_value(d).abs() {
            return false;
        }
        !self.distance_value_can_be_zero(d)
    }

    /// `zero_diamond_misc_case_4(a1, a2, a3, a4)` (0x362fa0, static): a point P of `a2`, not identical to `a3` or
    /// `a4`, on a line L parallel to `a1` (not identical to `a1` or `a2`), with a point Q of L (not identical to P)
    /// that has a DISTANCE to a node of the class of `a1`. Each stack is read from the top. O(b⁴).
    fn zero_diamond_misc_case_4(&self, a1: Id<GNode>, a2: Id<GNode>, a3: Id<GNode>, a4: Id<GNode>) -> bool {
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let kind = |g: Id<GNode>| self.geometry(g).kind;
        for hp in self.top_first(a2, COINCIDENT) {
            let p = self.other_node(hp);
            let c = class(p);
            if kind(p) != GeometryKind::POINT || !(c <= 0 || (class(a3) != c && class(a4) != c)) {
                continue;
            }
            for hl in self.top_first(p, COINCIDENT) {
                let l = self.other_node(hl);
                let c = class(l);
                if kind(l) != GeometryKind::LINE || (c > 0 && (c == class(a1) || c == class(a2))) {
                    continue;
                }
                if !self.g_parallel(l, a1) {
                    continue;
                }
                for hq in self.top_first(l, COINCIDENT) {
                    let q = self.other_node(hq);
                    let c = class(q);
                    if kind(q) != GeometryKind::POINT || (c > 0 && c == class(p)) {
                        continue;
                    }
                    let found = self.top_first(q, DISTANCE).into_iter().any(|h| {
                        let c = class(self.other_node(h));
                        c > 0 && c == class(a1)
                    });
                    if found {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// `zero_diamond_misc_case_5(a1, a2, a3, &a4)` (0x364be0, static): a COINCIDENT point P of `a2` (from the top)
    /// with a definitely non-zero DISTANCE to a node of the identity class of `a1`. O(b²).
    ///
    /// For each point P, with `a3` the first such DISTANCE that is not rigid (bit 0 of +232) gives `true` and `a4`
    /// true. Without `a3`, the first such DISTANCE gives `true`, and `a4` true if it is not rigid.
    fn zero_diamond_misc_case_5(&self, a1: Id<GNode>, a2: Id<GNode>, a3: bool, a4: &mut bool) -> bool {
        let class = self.g_nodes[a1].identity_class;
        for hp in self.top_first(a2, COINCIDENT) {
            let p = self.other_node(hp);
            if self.geometry(p).kind != GeometryKind::POINT {
                continue;
            }
            for h in self.top_first(p, DISTANCE) {
                let d = self.bonds[h].d_node;
                if !self.diamond_test_definitely_non_zero_distance(d) {
                    continue;
                }
                let rigid = self.d_nodes[d].rigid;
                if a3 && rigid {
                    continue;
                }
                let c = self.g_nodes[self.other_node(h)].identity_class;
                if c > 0 && c == class {
                    if !rigid {
                        *a4 = true;
                    }
                    return true;
                }
            }
        }
        false
    }

    /// `zero_diamond_misc_case_6(a1, a2, a3, a4)` (0x364e40, static): a point P of `a1` with a definitely non-zero
    /// DISTANCE to a point Q, where the line through P and Q is perpendicular to `a1`, and Q is on a line parallel to
    /// `a1` with a point coincident to `a2`. O(b⁴).
    ///
    /// `a1` must have three COINCIDENT bonds or more. P and Q are not identical to `a3` or `a4`, the line N through
    /// them is `line_through_points(P, Q, true)`, Q has two COINCIDENT bonds or more, the line K of Q is not identical
    /// to `a1`, `a2`, or N and has two COINCIDENT bonds or more, and the point R of K is not identical to `a3`, `a4`,
    /// P, or Q.
    fn zero_diamond_misc_case_6(&self, a1: Id<GNode>, a2: Id<GNode>, a3: Id<GNode>, a4: Id<GNode>) -> bool {
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let kind = |g: Id<GNode>| self.geometry(g).kind;
        let free_end = |g: Id<GNode>| {
            let c = class(g);
            c <= 0 || (class(a3) != c && class(a4) != c)
        };
        let points = self.top_first(a1, COINCIDENT);
        if points.len() <= 2 {
            return false;
        }
        for hp in points {
            let p = self.other_node(hp);
            if kind(p) != GeometryKind::POINT || !free_end(p) {
                continue;
            }
            for hd in self.top_first(p, DISTANCE) {
                if !self.diamond_test_definitely_non_zero_distance(self.bonds[hd].d_node) {
                    continue;
                }
                let q = self.other_node(hd);
                if kind(q) != GeometryKind::POINT || !free_end(q) {
                    continue;
                }
                let Some(n) = self.line_through_points(p, q) else {
                    continue;
                };
                if !self.perpendicular(n, a1) {
                    continue;
                }
                let lines = self.top_first(q, COINCIDENT);
                if lines.len() <= 1 {
                    continue;
                }
                for hk in lines {
                    let k = self.other_node(hk);
                    let c = class(k);
                    let identical = c > 0 && [a1, a2, n].into_iter().any(|g| class(g) == c);
                    if kind(k) != GeometryKind::LINE || !self.g_parallel(k, a1) || identical {
                        continue;
                    }
                    let ends = self.top_first(k, COINCIDENT);
                    if ends.len() <= 1 {
                        continue;
                    }
                    let found = ends.into_iter().any(|hr| {
                        let r = self.other_node(hr);
                        let c = class(r);
                        let identical = c > 0 && [a3, a4, p, q].into_iter().any(|g| class(g) == c);
                        kind(r) == GeometryKind::POINT && !identical && self.coincident_to(r, a2)
                    });
                    if found {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// `zero_diamond_misc_case_7(a1, a2, a3, a4)` (0x3653b0, static): a rectangle of points and lines from `a2`: a
    /// point P of `a2`, a line L of P parallel to `a1`, a point Q of L, a line K of Q perpendicular to `a1`, and a
    /// point R of K coincident to `a2` and distanced from Q (`DCM2_g_node_util::distanced`). O(b⁵).
    ///
    /// `a2` must have four COINCIDENT bonds or more, and each of P, L, Q, and K two or more. P is not identical to
    /// `a3` or `a4`; L is not identical to `a1` or `a2`; Q is not identical to `a3`, `a4`, or P; K is not identical
    /// to `a1`, `a2`, or L; R is not identical to `a3`, `a4`, L, or Q.
    fn zero_diamond_misc_case_7(&self, a1: Id<GNode>, a2: Id<GNode>, a3: Id<GNode>, a4: Id<GNode>) -> bool {
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let kind = |g: Id<GNode>| self.geometry(g).kind;
        let identical = |g: Id<GNode>, others: &[Id<GNode>]| {
            let c = class(g);
            c > 0 && others.iter().any(|&x| class(x) == c)
        };
        let stack = |g: Id<GNode>, minimum: usize| {
            let s = self.top_first(g, COINCIDENT);
            if s.len() > minimum { s } else { Vec::new() }
        };
        for hp in stack(a2, 3) {
            let p = self.other_node(hp);
            if kind(p) != GeometryKind::POINT || identical(p, &[a3, a4]) {
                continue;
            }
            for hl in stack(p, 1) {
                let l = self.other_node(hl);
                if kind(l) != GeometryKind::LINE || !self.g_parallel(l, a1) || identical(l, &[a1, a2]) {
                    continue;
                }
                for hq in stack(l, 1) {
                    let q = self.other_node(hq);
                    if kind(q) != GeometryKind::POINT || identical(q, &[a3, a4, p]) {
                        continue;
                    }
                    for hk in stack(q, 1) {
                        let k = self.other_node(hk);
                        if kind(k) != GeometryKind::LINE || !self.perpendicular(k, a1) || identical(k, &[a1, a2, l]) {
                            continue;
                        }
                        let found = stack(k, 1).into_iter().any(|hr| {
                            let r = self.other_node(hr);
                            kind(r) == GeometryKind::POINT
                                && !identical(r, &[a3, a4, l, q])
                                && self.coincident_to(r, a2)
                                && self.g_node_util_distanced(r, q)
                        });
                        if found {
                            return true;
                        }
                    }
                }
            }
        }
        false
    }

    /// `DCM2_g_node_util::distanced(a1, a2)` (0x603cf0). O(b²).
    ///
    /// Two nodes that are not points, or two identical nodes, give `false`. A DISTANCE of `a1` to `a2`
    /// (`constrained_directly_to`) gives `true`. Else, for each COINCIDENT line l1 of `a1` and each COINCIDENT line l2
    /// of `a2` (the two stacks of `store_all_active` from the top), with l1 and l2 not identical: the result is `true`
    /// if `DCM2_g_node::distanced_from(l1, l2, null)` (0x5e8a80) gives `true`, or if the two lines have the fixed
    /// state 0 (+140) and `DCM2_g_node::parallel(l2, l1)` (0x48d0b0) gives `true`. Last, `my_set(true)` is `None` in
    /// the port, thus the result is `false`.
    pub(super) fn g_node_util_distanced(&self, a1: Id<GNode>, a2: Id<GNode>) -> bool {
        let kind = |g: Id<GNode>| self.geometry(g).kind;
        if kind(a1) != GeometryKind::POINT && kind(a2) != GeometryKind::POINT {
            return false;
        }
        let c = self.g_nodes[a1].identity_class;
        if c > 0 && self.g_nodes[a2].identity_class == c {
            return false;
        }
        if self.constrained_directly_to(a1, DISTANCE, a2, false).is_some() {
            return true;
        }
        let first = self.top_first(a1, COINCIDENT);
        let second = self.top_first(a2, COINCIDENT);
        if !first.is_empty() && !second.is_empty() {
            for h1 in first {
                let l1 = self.other_node(h1);
                if kind(l1) != GeometryKind::LINE {
                    continue;
                }
                for &h2 in &second {
                    let l2 = self.other_node(h2);
                    let c = self.g_nodes[l1].identity_class;
                    if kind(l2) != GeometryKind::LINE || (c > 0 && c == self.g_nodes[l2].identity_class) {
                        continue;
                    }
                    let fixed = |g: Id<GNode>| self.g_nodes[g].fixed.0 == 0;
                    if self.distanced_from(l1, l2, None) || (fixed(l1) && fixed(l2) && self.same_parallel_class(l2, l1))
                    {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// `zero_diamond_misc_case_8(a1, a2)` (0x368430, static): two lines, and a TANGENT circle C of `a1` with a non-zero
    /// radius ([`Self::implied_non_zero_radius`]) whose centre point P (`concentric_point`) is coincident to `a2`,
    /// or has a DISTANCE to `a2` that is not rigid, or that is rigid with a radius bond of C that is not rigid or has
    /// another value (more than the linear resolution, `comisd` with `ja`). O(b²).
    fn zero_diamond_misc_case_8(&self, a1: Id<GNode>, a2: Id<GNode>) -> bool {
        let line = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::LINE;
        if !line(a1) || !line(a2) {
            return false;
        }
        let linear = self.globals.resolutions.linear;
        for h in self.top_first(a1, TANGENT) {
            let c = self.other_node(h);
            if !matches!(self.geometry(c).kind.0, 2 | 12) || !self.implied_non_zero_radius(c) {
                continue;
            }
            let Some(p) = self.concentric_point(c, false) else {
                continue;
            };
            if self.coincident_to(p, a2) {
                return true;
            }
            let Some(d) = self.constrained_directly_to(p, DISTANCE, a2, false) else {
                continue;
            };
            if !self.d_nodes[d].rigid {
                return true;
            }
            let node = &self.g_nodes[c];
            let Some(list) = node.radius_bonds else {
                continue;
            };
            let count = usize::try_from(node.radius_bond_counts.0[0]).unwrap_or(0);
            let differs = nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
                .into_iter()
                .take(count)
                .any(|hr| {
                    let r = self.radius_bonds[hr].r_node;
                    !self.r_nodes[r].rigid || (self.r_solved_value(r) - self.solved_value(d)).abs() > linear
                });
            if differs {
                return true;
            }
        }
        false
    }

    /// `implied_non_zero_radius(a1)` (0x368190, static): `true` if the radius of `a1` can not be zero. O(n + b) in the
    /// identicals and the COINCIDENT bonds of `a1`.
    ///
    /// 1. An ellipse (the type 3) gives `true`. A type other than 2 and 12 gives `false`.
    /// 2. A circle that can not have the radius zero (geometry slot 472, `allow_zero_radius`, which asks the frustum)
    ///    gives `true`.
    /// 3. A rigid radius r ([`Self::rigid_radius`]) gives `L <= |r|` (`comisd` with `setbe` at 0x368225), with L the
    ///    linear resolution.
    /// 4. An active radius of the circle or of an identical ([`Self::has_active_radius`]) gives `true`.
    /// 5. A fixed set F that is a circle gives `|R| > L` (`setnbe` at 0x3683cc), with R slot 54 of F
    ///    (`circle_radius(true)`).
    /// 6. C is `concentric_point(false)`. Each point P of the active COINCIDENT bonds of `a1` (from the top) with a
    ///    fixed set: with a fixed C, a P that is not identical to C gives `true`. The first such P is X. Each later P
    ///    with an identity class (+144) that is not more than 0 (only with no fixed C) or that is not the class of X
    ///    gives `true`.
    /// 7. Else `false`.
    pub(super) fn implied_non_zero_radius(&self, a1: Id<GNode>) -> bool {
        match self.geometry(a1).kind.0 {
            3 => return true,
            2 | 12 => {}
            _ => return false,
        }
        if !self.allow_zero_radius(a1) {
            return true;
        }
        let linear = self.globals.resolutions.linear;
        if let Some(r) = self.rigid_radius(a1) {
            return jbe(linear, r.abs());
        }
        if self.has_active_radius(a1, None) {
            return true;
        }
        if let Some(f) = self.fixed_set_node(a1, None)
            && matches!(self.geometry(f).kind.0, 2 | 12)
        {
            let view = self.bond_globals().view;
            return self.bond_geometry(f).radius(&view).abs() > linear;
        }
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let centre = self
            .concentric_point(a1, false)
            .filter(|&c| self.fixed_set_node(c, None).is_some());
        let mut first: Option<Id<GNode>> = None;
        for h in self.top_first(a1, COINCIDENT) {
            let p = self.other_node(h);
            if self.geometry(p).kind != GeometryKind::POINT || self.fixed_set_node(p, None).is_none() {
                continue;
            }
            let c = class(p);
            if let Some(centre) = centre
                && (c <= 0 || c != class(centre))
            {
                return true;
            }
            let Some(x) = first else {
                first = Some(p);
                continue;
            };
            if (centre.is_none() && c <= 0) || c != class(x) {
                return true;
            }
        }
        false
    }

    /// `DCM2_g_node_util::rigid_radius(g, &r, -1, null)` (0x605ac0) with `rigid_radius_dfs` (0x602a50): the radius of
    /// the first circle of the walk that is fixed or that has a rigid radius, or `None`. O(n + b) in the walk.
    ///
    /// The walk has a flag (`DCM2_flagged_g_nodes`). A node that is not a circle (the type 2 or 12) or that has the
    /// flag gives `None`. A fixed node (+140 is 0, or a set `my_set(true)`) gives its radius (slot 54,
    /// `circle_radius(true)`). Else the radius bonds of the list +176 from the head, up to the first passive bond:
    /// the first rigid r node (bit 0 of +232) gives its value (slot 95, `solved_value`). Else the walk goes through
    /// each active bond of an identity d node (bit 0 of +296) or of an EQUAL_RADIUS (the type 12) to the other node.
    /// The limit −1 gives no limit of the depth.
    pub(super) fn rigid_radius(&self, g: Id<GNode>) -> Option<f64> {
        fn dfs<F: Application>(
            s: &System<F>,
            g: Id<GNode>,
            flagged: &mut std::collections::HashSet<Id<GNode>>,
        ) -> Option<f64> {
            if !matches!(s.geometry(g).kind.0, 2 | 12) || !flagged.insert(g) {
                return None;
            }
            if s.g_nodes[g].fixed.0 == 0 || s.my_set(g).is_some() {
                let view = s.bond_globals().view;
                return Some(s.bond_geometry(g).radius(&view));
            }
            if let Some(list) = s.g_nodes[g].radius_bonds {
                let rigid = nodes_of(&s.radius_bonds, &s.radius_bond_lists, list)
                    .into_iter()
                    .take_while(|&hr| !s.radius_bonds[hr].passive)
                    .map(|hr| s.radius_bonds[hr].r_node)
                    .find(|&r| s.r_nodes[r].rigid);
                if let Some(r) = rigid {
                    return Some(s.r_solved_value(r));
                }
            }
            s.active_bonds(g).into_iter().find_map(|h| {
                let d = &s.d_nodes[s.bonds[h].d_node];
                (d.flags & 1 != 0 || d.kind == ConstraintKind::EQUAL_RADIUS)
                    .then(|| dfs(s, s.other_node(h), flagged))
                    .flatten()
            })
        }
        dfs(self, g, &mut std::collections::HashSet::new())
    }

    /// `has_active_radius(g +168, g +176, from)` (0x367b50, static): `true` if `g` has an active radius bond (the
    /// count +16 of the list +176 is more than 0), or if an active bond of an identity d node other than `from` goes
    /// to a node for which this test is `true` (with that d node as `from`). O(n + b) in the identicals.
    fn has_active_radius(&self, g: Id<GNode>, from: Option<Id<DNode>>) -> bool {
        let node = &self.g_nodes[g];
        if node.radius_bonds.is_some() && node.radius_bond_counts.0[0] > 0 {
            return true;
        }
        self.active_bonds(g).into_iter().any(|h| {
            let d = self.bonds[h].d_node;
            Some(d) != from && self.d_nodes[d].flags & 1 != 0 && self.has_active_radius(self.other_node(h), Some(d))
        })
    }

    /// `zero_diamond_misc_case_9(a1, a2)` (0x374d40, static). O(n·b⁴) in the nodes of the walk.
    ///
    /// 1. A walk from `a1` with a flag (`DCM2_auto_reset_flag`): each node from the top of the walk stack that has no
    ///    flag gets the flag on its identicals (`set_flag_on_identicals`) and goes onto the stack S, and the lines
    ///    with no flag at the other ends of its equal distance bonds (`store_all_active_equal_dist`, from the top) go
    ///    onto the walk stack.
    /// 2. S must have two nodes or more. Each node L from the top of S that is not identical to `a1` or `a2`, with two
    ///    COINCIDENT bonds or more: each point P of L with a definitely non-zero DISTANCE to a point Q, the line N
    ///    through P and Q with a DISTANCE (`store_all_active(0)` not empty), and each line K of Q parallel to `a2` with
    ///    a common coincident point X of L and K: a DISTANCE of N to a node of the class of X that is definitely
    ///    non-zero gives `true`.
    fn zero_diamond_misc_case_9(&self, a1: Id<GNode>, a2: Id<GNode>) -> bool {
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let kind = |g: Id<GNode>| self.geometry(g).kind;
        let mut flagged = std::collections::HashSet::new();
        let mut walk = vec![a1];
        let mut visited = Vec::new();
        while let Some(g) = walk.pop() {
            if flagged.contains(&g) {
                continue;
            }
            self.flag_active_identicals(g, &mut flagged);
            visited.push(g);
            let mut bonds = Vec::new();
            self.store_all_active_equal_dist(g, None, &mut bonds);
            for &h in bonds.iter().rev() {
                let other = self.other_node(h);
                if kind(other) == GeometryKind::LINE && !flagged.contains(&other) {
                    walk.push(other);
                }
            }
        }
        if visited.len() <= 1 {
            return false;
        }
        while let Some(l) = visited.pop() {
            let c = class(l);
            if !(c <= 0 || (class(a1) != c && class(a2) != c)) {
                continue;
            }
            let points = self.top_first(l, COINCIDENT);
            if points.len() <= 1 {
                continue;
            }
            for hp in points {
                let p = self.other_node(hp);
                if kind(p) != GeometryKind::POINT {
                    continue;
                }
                for hd in self.top_first(p, DISTANCE) {
                    let q = self.other_node(hd);
                    if kind(q) != GeometryKind::POINT
                        || !self.diamond_test_definitely_non_zero_distance(self.bonds[hd].d_node)
                    {
                        continue;
                    }
                    let Some(n) = self.line_through_points(p, q) else {
                        continue;
                    };
                    if self.misc_case_9_line(l, n, q, a2) {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// The tests of one line N of step 2 of `zero_diamond_misc_case_9` (decompiled lines 239 thru 352). O(b³).
    fn misc_case_9_line(&self, l: Id<GNode>, n: Id<GNode>, q: Id<GNode>, a2: Id<GNode>) -> bool {
        let distances = self.top_first(n, DISTANCE);
        if distances.is_empty() {
            return false;
        }
        for hk in self.top_first(q, COINCIDENT) {
            let k = self.other_node(hk);
            if self.geometry(k).kind != GeometryKind::LINE || !self.g_parallel(k, a2) {
                continue;
            }
            let Some(x) = self.common_coincident_point(l, k) else {
                continue;
            };
            let found = distances.iter().any(|&h| {
                let c = self.g_nodes[self.other_node(h)].identity_class;
                c > 0
                    && c == self.g_nodes[x].identity_class
                    && self.diamond_test_definitely_non_zero_distance(self.bonds[h].d_node)
            });
            if found {
                return true;
            }
        }
        false
    }

    /// `DCM2_g_node_util::common_coincident_point(a1, a2, null, null, null)` (0x606a80): the first COINCIDENT point
    /// of `a1` from the top that is coincident to `a2` ([`Self::coincident_to`]), or `None` if `a2` has no
    /// COINCIDENT. O(b²).
    fn common_coincident_point(&self, a1: Id<GNode>, a2: Id<GNode>) -> Option<Id<GNode>> {
        if self.top_first(a2, COINCIDENT).is_empty() {
            return None;
        }
        self.top_first(a1, COINCIDENT)
            .into_iter()
            .map(|h| self.other_node(h))
            .find(|&p| self.geometry(p).kind == GeometryKind::POINT && self.coincident_to(a2, p))
    }

    /// `zero_diamond_misc_case_10(a1, a2)` (0x365a80, static): a point P of `a1`, a line L of P perpendicular to
    /// `a1`, and a point Q of L, not identical to P and coincident to `a2`, with a definitely non-zero DISTANCE of P
    /// to Q (`DCM2_g_node::distance_to`). The stacks are `store_all_active(6, type)` with the geometry type of the
    /// other node, from the top. O(b³).
    fn zero_diamond_misc_case_10(&self, a1: Id<GNode>, a2: Id<GNode>) -> bool {
        for hp in self.top_first_to(a1, COINCIDENT, GeometryKind::POINT) {
            let p = self.other_node(hp);
            for hl in self.top_first_to(p, COINCIDENT, GeometryKind::LINE) {
                let l = self.other_node(hl);
                if !self.perpendicular(l, a1) {
                    continue;
                }
                for hq in self.top_first_to(l, COINCIDENT, GeometryKind::POINT) {
                    let q = self.other_node(hq);
                    let c = self.g_nodes[p].identity_class;
                    if c > 0 && c == self.g_nodes[q].identity_class {
                        continue;
                    }
                    if self.coincident_to(q, a2)
                        && self
                            .distance_to(p, q)
                            .is_some_and(|d| self.diamond_test_definitely_non_zero_distance(d))
                    {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// `DCM2_g_node::distance_to(a1)` (0x5eaa60) of `g`: the d node of the first DISTANCE of `g` from the top to a
    /// node of the identity class of `a1`, or `None` for a class that is not more than 0. O(b).
    fn distance_to(&self, g: Id<GNode>, a1: Id<GNode>) -> Option<Id<DNode>> {
        let class = self.g_nodes[a1].identity_class;
        if class <= 0 {
            return None;
        }
        self.top_first(g, DISTANCE)
            .into_iter()
            .find(|&h| self.g_nodes[self.other_node(h)].identity_class == class)
            .map(|h| self.bonds[h].d_node)
    }

    /// `zero_diamond_misc_case_12(a1, a2)` (0x365da0, static): a TANGENT circle C (the type 2) of `a1` with a
    /// TANGENT line L, not identical to `a1` or `a2`, with a definitely non-zero DISTANCE to `a2`; then
    /// `DCM2_st_zero_tangent_triangle` of the bond data of the two TANGENT bonds of C. O(b²).
    ///
    /// # Panics
    ///
    /// At `DCM2_st_zero_tangent_triangle` (0xa84bc0) with the bond data and the help points of the two bonds.
    fn zero_diamond_misc_case_12(&self, a1: Id<GNode>, a2: Id<GNode>) -> bool {
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        for h in self.top_first(a1, TANGENT) {
            let c = self.other_node(h);
            if self.geometry(c).kind.0 != 2 {
                continue;
            }
            for hl in self.top_first(c, TANGENT) {
                let l = self.other_node(hl);
                let k = class(l);
                if self.geometry(l).kind != GeometryKind::LINE || (k > 0 && (k == class(a1) || k == class(a2))) {
                    continue;
                }
                if self
                    .distance_to(l, a2)
                    .is_some_and(|d| self.diamond_test_definitely_non_zero_distance(d))
                {
                    not_ported("DCM2_st_zero_tangent_triangle of zero_diamond_misc_case_12", 0xa8_4bc0);
                }
            }
        }
        false
    }
}
