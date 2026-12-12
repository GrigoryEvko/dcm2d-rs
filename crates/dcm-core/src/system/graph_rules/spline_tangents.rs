//! `imply_tan` (0x9a9a00, static) of `DCM2_imply_spline_control_constraints` (refer to the module `spline_controls`)
//! with its static helper `effectively_coi` (0x9a9420), and the parameter queries of a bond:
//! `DCM2_h_node::has_parameter` (0x859d40) and `DCM2_h_node::parameter_at` (0x85a170).
//!
//! A clamped spline is tangent at its end knot to the line through its first two control points. Thus a TANGENT of
//! the spline to a line L at that knot, with the end control point on L, implies that the next control point is on L
//! also. Without `a6`, `imply_tan` makes that COINCIDENT. With `a6`, it prunes the TANGENT that the two COINCIDENT
//! d nodes of the control points imply.
//!
//! `gdb` measured `imply_tan` in 60 generated `wide` models with a line and a spline (9,164 calls). Three paths
//! occur:
//!
//! 1. Without `a6`: `effectively_coi` of the second control point and L gives 0, the TANGENT has a parameter, and
//!    `parameter_at(t)` gives 0 (2,818 calls). With `a6`: `effectively_coi` gives 0 (2,236 calls).
//! 2. The model of the seed 124: without `a6`, `parameter_at(t)` gives 1, slot 85 of the help parameter of the
//!    TANGENT and the knot gives 1, `allowed_implication` gives 1, and the COINCIDENT of the second control point and
//!    L is made (result 1). Then with `a6`, `effectively_coi` gives 1, `parameter_at` gives 1, one
//!    `DCM2_st_same_point_tangent` gives 1 with no IDENTICAL, and the TANGENT is pruned.
//! 3. No TANGENT of the spline to a line, or a null control point (3,999 calls with the result 0).
//!
//! No measured call reaches `DCM2_parametric_turning_bounds` (0x780820), which stays a named stop.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::measure::dimension_points::dm_measure_dimension;
use crate::model::arena::Id;
use crate::model::dimension::flags::ALIGNMENT_SPECIFIED;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::NodeList;
use crate::model::status::NodeStatus;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::pattern_star::PATTERN_STAR_D;
use crate::system::type_classes::{GComp, TypeClass};

/// The `DCM_bs_dependence` value of an interpolation spline: slot 52 of the node data
/// (`an_interp_dependent_spline`) is true for it.
const INTERP: i32 = 1;
/// The bits 0x20 and 0x40 of d +296: a d node with parameter bonds or equal parameter bonds.
const PARAMETER_BITS: u32 = 0x60;

impl<F: Application> System<F> {
    /// `imply_tan(g, first, second, t, D, a6)` (0x9a9a00) of the spline `g` with no t node: the control points
    /// `first` (A) and `second` (B) at the end knot `t`. The result is `true` if the function made a COINCIDENT. O(b²)
    /// in the bonds of `g`, plus the callees.
    ///
    /// The steps without t nodes:
    ///
    /// 1. A spline that is not an interpolation spline (slot 52 of the node data) and that has a set (`my_set`)
    ///    gives `false`. A null A or B gives `false`.
    /// 2. Each active TANGENT bond h of `g` (`store_all_active`, from the top of the stack) to a line L, with no
    ///    specified alignment (the flag 0x40 of the dimension data +120 of the d node T of h):
    ///    - `effectively_coi(B, L)` must be `a6`.
    ///    - A must be on L at `t`: `parameter_at(t)` of h if h has a parameter, else `effectively_coi(A, L)`.
    ///    - The help parameter of the end of h on `g` must be at `t`: refer to [`Self::tangent_at_knot`].
    /// 3. Without `a6`: the COINCIDENT of B and L ([`Self::implied_line_coincident`]).
    /// 4. With `a6`: refer to [`Self::prune_implied_tangent`].
    ///
    /// # Panics
    ///
    /// For a null A and a B (`get_interpolation_point`, task B.3), for an interpolation spline (the loop over its
    /// control points, task B.3), and for the panics of the callees.
    pub(super) fn imply_tan(
        &mut self,
        g: Id<GNode>,
        (first, second): (i32, i32),
        t: f64,
        list: Id<NodeList<DNode>>,
        a6: bool,
    ) -> bool {
        let interp = self.spline(g).dependence == INTERP;
        if !interp && self.my_set(g).is_some() {
            return false;
        }
        if self.use_t_nodes(self.partition_of(g)) {
            return self.imply_tan_with_t_nodes(g, (first, second), t, a6);
        }
        let a = self.control_point_at(g, first);
        let b = self.control_point_at(g, second);
        assert!(
            a.is_some() || b.is_none(),
            "get_interpolation_point in imply_tan (0x9a9a00) comes with task B.3"
        );
        let (Some(a), Some(b)) = (a, b) else {
            return false;
        };
        assert!(
            !interp,
            "the control point loop of an interpolation spline in imply_tan (0x9a9a00) comes with task B.3"
        );
        let mut tangents = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::TANGENT, None, &mut tangents);
        let mut result = false;
        for &h in tangents.iter().rev() {
            let line = self.other_node(h);
            let tangent = self.bonds[h].d_node;
            if self.geometry(line).kind != GeometryKind::LINE
                || self.d_nodes[tangent].data.flags & ALIGNMENT_SPECIFIED != 0
                || self.effectively_coi(b, line) != a6
            {
                continue;
            }
            let on_line = if self.has_parameter(h) {
                self.parameter_at(h, t)
            } else {
                self.effectively_coi(a, line)
            };
            if !on_line || !self.tangent_at_knot(g, h, t) {
                continue;
            }
            if a6 {
                result |= self.prune_implied_tangent(g, h, (a, b), list);
            } else if self.implied_line_coincident(b, line, list, false) {
                result = true;
            }
        }
        result
    }

    /// The branch of `imply_tan` (0x9a9a00, the decompiled lines 120 thru 299) with `use_t_nodes`, for the spline `g`
    /// with the control points `first` (A) and `second` (B) at the end knot `t`. The result is `true` if the function
    /// made a COINCIDENT. O(b·i) in the bonds of `g` and the bond items of the line classes, plus the callees.
    ///
    /// 1. A null A or B gives `false` (a null A with a B reads `get_interpolation_point`, task B.3). CA and CB are the
    ///    point classes of A and B (`DCM2_g_node::point_class`, 0xb37380).
    /// 2. Each active TANGENT bond h of `g` (`store_all_active`, from the top of the stack) to a line L, with the d
    ///    node T of h and the line class LC of L (`DCM2_g_node::line_class`, 0xb373e0):
    ///    - With `a6`: if `LC.coincident(CB, true, &D, null)` (slot 256, `DCM2_pos_type_class::coincident`,
    ///      0xb30240, [`Self::class_coincident`]) gives `true`: T gets `prune_with_t_nodes(1, PRUNED)` if
    ///      `LC.coincident(CA, true)` is also `true` and T has no specified alignment (the flag 0x40 of its
    ///      dimension data, slot 40). Else, if h has a fixed parameter and `LC.coincident(CA, false)` is `true`, D
    ///      gets slot 58 (`prune`) with the status 14.
    ///    - Without `a6`: `effectively_coi(A, L)` must be `true`. With a parameter of h (`has_parameter`),
    ///      `parameter_at(h, t)` must be `true`. Without one, the help parameter of the end of h on `g` must be at
    ///      `t` ([`Self::tangent_at_knot`]). Then (`LABEL_77`) the COINCIDENT of B and L
    ///      ([`Self::implied_line_coincident`]) in the system dimension list of the partition of L (the list argument
    ///      of `make_constraint` is null). A new COINCIDENT gives the result `true`.
    ///
    /// # Panics
    ///
    /// For a line with no line class (the original calls slot 256 of a null pointer), for the loop
    /// "imply_from_tangent" of `collect_constraint_loops(2)`, and for the panics of the callees.
    fn imply_tan_with_t_nodes(&mut self, g: Id<GNode>, (first, second): (i32, i32), t: f64, a6: bool) -> bool {
        let a = self.control_point_at(g, first);
        let b = self.control_point_at(g, second);
        assert!(
            a.is_some() || b.is_none(),
            "get_interpolation_point in imply_tan (0x9a9a00) with t nodes comes with task B.3"
        );
        let (Some(a), Some(b)) = (a, b) else {
            return false;
        };
        let (class_a, class_b) = (self.point_class(a), self.point_class(b));
        let mut tangents = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::TANGENT, None, &mut tangents);
        let mut result = false;
        for &h in tangents.iter().rev() {
            let line = self.other_node(h);
            if self.geometry(line).kind != GeometryKind::LINE {
                continue;
            }
            let tangent = self.bonds[h].d_node;
            let line_class = self.node_class(line, GComp::LINE).expect(
                "the line of a TANGENT in imply_tan (0x9a9a00) has a line class: the original calls its slot 256",
            );
            if a6 {
                let Some(found) = self.class_coincident(line_class, class_b, true) else {
                    continue;
                };
                let aligned = self.d_nodes[tangent].data.flags & ALIGNMENT_SPECIFIED != 0;
                if self.class_coincident(line_class, class_a, true).is_some() && !aligned {
                    let _ = self.prune_with_t_nodes(tangent, NodeStatus::Pruned);
                } else if self.has_fixed_parameter(h) && self.class_coincident(line_class, class_a, false).is_some() {
                    let _ = self.prune_d_node(found, NodeStatus::Pruned);
                }
                continue;
            }
            if !self.effectively_coi(a, line) {
                continue;
            }
            let at_knot = if self.has_parameter(h) {
                self.parameter_at(h, t)
            } else {
                self.tangent_at_knot(g, h, t)
            };
            if !at_knot {
                continue;
            }
            let list = self.partitions[self.partition_of(line)].system_dimensions;
            if self.implied_line_coincident(b, line, list, false) {
                assert!(
                    !self.collect_constraint_loops(self.partition_of(line), 2),
                    "the DCM2_constraint_loop \"imply_from_tangent\" of imply_tan (0x9a9a00) comes with task {}",
                    crate::system::value_nodes::TASK
                );
                result = true;
            }
        }
        result
    }

    /// `DCM2_pos_type_class::coincident(other, active, &d, null)` (slot 256, 0xb30240) of the class `class`: the d node
    /// of the first bond item of `class` (the list +104, from the head) whose other item (+80) is in the class
    /// `other` and whose bond (+64) has a COINCIDENT d node. With `active`, the walk stops at the first passive item
    /// (+52 is 1) with no result. `None` for no such item, also for a null `other`. O(i) for i items of the class.
    ///
    /// Each class of the kinds other than the direction (1) is a `DCM2_pos_type_class`
    /// (`make_new_type_class`, 0x614a70). The base `DCM2_type_class::coincident` (0xb301e0) gives 0.
    fn class_coincident(&self, class: Id<TypeClass>, other: Option<Id<TypeClass>>, active: bool) -> Option<Id<DNode>> {
        let tc = &self.type_classes;
        if tc.class(class).kind() == GComp::DIRECTION {
            return None;
        }
        for &t in &tc.class(class).items {
            let item = tc
                .item(t)
                .expect("an item of the list +104 of a type class is not erased");
            if active && item.passive {
                return None;
            }
            let partner = item.partner.and_then(|p| tc.item(p)).map(|p| p.class);
            let d = self.bonds[item.bond].d_node;
            if partner.is_some() && partner == other && self.d_nodes[d].kind == ConstraintKind::COINCIDENT {
                return Some(d);
            }
        }
        None
    }

    /// The test of `imply_tan` (0x9a9a00) that the TANGENT bond `h` of the spline `g` touches `g` at the knot `t`.
    /// O(1).
    ///
    /// The help parameter of the end of `h` on `g` (`DCM2_dim_end::dm_help_point`, 0x38c340, refer to
    /// [`Self::curve_end_help_parameter`]) gives p = `parameter(true)`. If slot 85 of `g`
    /// (`parameter_values_equal(p, t)`, [`Self::parameter_values_equal`]) gives `true`, the result is `true`. Else
    /// the original reads `DCM2_parametric_turning_bounds` of the bond data of `h`.
    ///
    /// # Panics
    ///
    /// For an end with no help object, and for a p that is not equal to `t`: `DCM2_parametric_turning_bounds`
    /// (0x780820) comes with task B.5.
    fn tangent_at_knot(&self, g: Id<GNode>, h: Id<Bond>, t: f64) -> bool {
        let Some((help, _)) = self.curve_end_help_parameter(h) else {
            panic!("dm_help_point of a TANGENT end with no help object in imply_tan (0x9a9a00) comes with task B.5")
        };
        let p = help.parameter(self.globals.apply_state, true);
        assert!(
            self.parameter_values_equal(g, p, t),
            "DCM2_parametric_turning_bounds (0x780820) of a TANGENT in imply_tan (0x9a9a00) comes with task B.5"
        );
        true
    }

    /// The branch of `imply_tan` (0x9a9a00) with `a6` for the TANGENT bond `h` of the spline `g` to the line L, with
    /// the control points A and B. The result is `true` if the function made a COINCIDENT. O(b²) in the bonds of the
    /// spline and of the points, plus the callees.
    ///
    /// 1. Each active COINCIDENT bond k of the spline (`store_all_active`, from the top of the stack) to a point P
    ///    whose identity class (+144) is 0 or less, or is not the class of A or of B: P must be on L
    ///    (`coincident_to(P, L, &c)`), and `DCM2_st_same_point_tangent` of the bond data of k and of `h` must give
    ///    `true` ([`Self::st_same_point_tangent`]). If the other bond of k has no fixed parameter, the d node K of k
    ///    has no bit 0x60 of +296, and K has no `var_para_pnode` (slot 182, null in the port), the original makes an
    ///    IDENTICAL of P and A (`make_constraint(8)`, [`Self::make_identical`]), and K and c get slot 58 (`prune`)
    ///    with the status 14.
    /// 2. The TANGENT gets `prune_with_t_nodes(1, PRUNED)`.
    /// 3. If `h` has a fixed parameter: the COINCIDENT of A and L, if A and L are not effectively coincident
    ///    ([`Self::implied_line_coincident`]).
    fn prune_implied_tangent(
        &mut self,
        g: Id<GNode>,
        h: Id<Bond>,
        (a, b): (Id<GNode>, Id<GNode>),
        list: Id<NodeList<DNode>>,
    ) -> bool {
        let line = self.other_node(h);
        let mut coincidents = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut coincidents);
        let classes = (self.g_nodes[a].identity_class, self.g_nodes[b].identity_class);
        for &k in coincidents.iter().rev() {
            let point = self.other_node(k);
            let class = self.g_nodes[point].identity_class;
            if self.geometry(point).kind != GeometryKind::POINT
                || (class > 0 && (class == classes.0 || class == classes.1))
            {
                continue;
            }
            let Some(on_line) = self.coincident_d_node(point, line) else {
                continue;
            };
            if !self.st_same_point_tangent(k, h) {
                continue;
            }
            let pair = self.bonds[k].pair.expect("a bond of a d node has a pair");
            let own = self.bonds[k].d_node;
            if self.has_fixed_parameter(pair) || self.d_nodes[own].flags & PARAMETER_BITS != 0 {
                continue;
            }
            let p = self.partition_of(point);
            self.make_identical(p, point, a, list);
            self.prune_without_t_nodes(own, NodeStatus::Pruned);
            self.prune_without_t_nodes(on_line, NodeStatus::Pruned);
        }
        self.prune_with_t_nodes(self.bonds[h].d_node, NodeStatus::Pruned);
        self.has_fixed_parameter(h) && self.implied_line_coincident(a, line, list, true)
    }

    /// The implied COINCIDENT of the control point `cp` and the line `line` in `imply_tan` (0x9a9a00). The result is
    /// `true` if the function made it. O(b) in the bonds of `cp`, plus the callees.
    ///
    /// The identity class (+144) of `cp` must not be the class of `line`, `cp` must not be coincident to `line`
    /// (`coincident_to`), and `allowed_implication(cp, line)` must be `true`. Then `cp` or `line` must be free (+140
    /// is not 0), or L (manager globals +88) must be more than `DCM2_dm_measure_dimension(cp, line, COINCIDENT, null)`
    /// (`comisd` with `ja`, thus a NaN gives no COINCIDENT). With `effective`, `effectively_coi(cp, line)` must also be
    /// `false`. Then `make_constraint(cp, line, COINCIDENT, D, null, true, null, true, NOT_SPECIFIED, 3, false)`
    /// (0x5f0ff0, [`Self::make_constraint`]) with the type classes of slot 51.
    fn implied_line_coincident(
        &mut self,
        cp: Id<GNode>,
        line: Id<GNode>,
        list: Id<NodeList<DNode>>,
        effective: bool,
    ) -> bool {
        if self.g_nodes[cp].identity_class == self.g_nodes[line].identity_class
            || self.coincident_to(cp, line)
            || !self.allowed_implication(cp, line)
        {
            return false;
        }
        let near = self.g_nodes[cp].fixed.0 != 0 || self.g_nodes[line].fixed.0 != 0 || {
            let globals = self.bond_globals();
            let m = dm_measure_dimension(
                &self.bond_geometry(cp),
                &self.bond_geometry(line),
                ConstraintKind::COINCIDENT.0,
                &globals,
            );
            self.globals.resolutions.linear > m
        };
        if !near || (effective && self.effectively_coi(cp, line)) {
            return false;
        }
        let p = self.partition_of(cp);
        let d = self.make_constraint(cp, line, ConstraintKind::COINCIDENT, list);
        self.update_type_classes_of_new_d(p, d);
        true
    }

    /// `effectively_coi(a, b, null)` (0x9a9420): `true` if `a` is coincident to `b`, also through a symmetry or a
    /// linear pattern. O(s·b + p·(n + b)) for the s symmetry bonds and the p pattern bonds of `a`, the n nodes of a
    /// patterned set, and the b bonds of the nodes.
    ///
    /// 1. `coincident_to(a, b, d)` ([`Self::coincident_to`]).
    /// 2. Each active SYMMETRY bond s of `a` (the type 40, `store_all_active`, from the top of the stack), with the
    ///    axis X (slot 287 of the d node) and the star partner Q (`DCM2_h_node::star_partner`): if X is perpendicular
    ///    to `b` (`DCM2_g_node::perpendicular`), Q must be coincident to `b`. Else, with the node S that is symmetric
    ///    to `b` about X (`symmetric_to(X, false, null, false, false)`), Q must be coincident to S.
    /// 3. Each active pattern star bond of `a` (the type 42, from the top), with a linear pattern node N (slot 290,
    ///    the type 16) that has no flag: refer to [`Self::patterned_coi`].
    ///
    /// The original writes the d node of the first two steps into the third argument, which is null in the calls of
    /// the port.
    pub(super) fn effectively_coi(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        if self.coincident_to(a, b) {
            return true;
        }
        let mut symmetries = Vec::new();
        self.store_active_bonds_of_kind(a, ConstraintKind::SYMMETRY, None, &mut symmetries);
        for &s in symmetries.iter().rev() {
            let axis = self.star_axis(self.bonds[s].d_node);
            let target = if self.perpendicular(axis, b) {
                Some(b)
            } else {
                self.symmetric_to(b, axis).map(|(node, _)| node)
            };
            if target.is_some_and(|target| self.coincident_to(self.star_partner(s), target)) {
                return true;
            }
        }
        let mut stars = Vec::new();
        self.store_active_bonds_of_kind(a, PATTERN_STAR_D, None, &mut stars);
        let mut flagged = HashSet::new();
        for &s in stars.iter().rev() {
            let pattern = self
                .bond_pattern_node(s)
                .expect("a bond of store_all_active(42) has a pattern node");
            if self.geometry(pattern).kind != GeometryKind::LINEAR_PATTERN || !flagged.insert(pattern) {
                continue;
            }
            if self.patterned_coi(a, b, pattern) {
                return true;
            }
        }
        false
    }

    /// The pattern step of `effectively_coi(a, b, null)` (0x9a9420) with the linear pattern node `pattern`: `true` if
    /// a node of the patterned set of `a` is coincident to a line of the identity class of the image of `b`. O(n·b)
    /// for the n nodes of the set and their b bonds, plus the pattern searches.
    ///
    /// The set is `collect_patterned_set(a, stack, pattern, flag, 3, 0, null)` (0x7c0db0,
    /// [`Self::collect_patterned_set_with_multipliers`]). For each node M of the set (from the top of the stack) whose
    /// identity class (+144) is 0 or less, or is not the class of `a`: M must have an active COINCIDENT bond
    /// (`store_all_active`), and `DCM2_g_node::patterned_to(b, pattern, m)` (0x7bf040,
    /// [`Self::patterned_to_node`]) with the multiplier m of M gives the image I. Then a COINCIDENT bond of M (from
    /// the top) to a line with the identity class of I, more than 0, gives `true`.
    fn patterned_coi(&self, a: Id<GNode>, b: Id<GNode>, pattern: Id<GNode>) -> bool {
        let mut members = Vec::new();
        self.collect_patterned_set_with_multipliers(a, pattern, 0, &mut HashSet::new(), &mut members);
        let own = self.g_nodes[a].identity_class;
        for &(member, m) in members.iter().rev() {
            let class = self.g_nodes[member].identity_class;
            if class > 0 && class == own {
                continue;
            }
            let mut coincidents = Vec::new();
            self.store_active_bonds_of_kind(member, ConstraintKind::COINCIDENT, None, &mut coincidents);
            if coincidents.is_empty() {
                continue;
            }
            let Some(image) = self.patterned_to_node(b, pattern, m) else {
                continue;
            };
            let target = self.g_nodes[image].identity_class;
            let found = coincidents.iter().rev().any(|&k| {
                let other = self.other_node(k);
                let class = self.g_nodes[other].identity_class;
                self.geometry(other).kind == GeometryKind::LINE && class > 0 && class == target
            });
            if found {
                return true;
            }
        }
        false
    }

    /// `DCM2_h_node::has_parameter()` (0x859d40) of the bond `h`: with `use_t_nodes` (of the partition of the node of
    /// `h`), `true` if `h` has a t node (+80). Else `true` if the node of `h` has a p node for `h`
    /// (`DCM2_g_node::parameter_node`). O(1).
    pub(crate) fn has_parameter(&self, h: Id<Bond>) -> bool {
        if self.use_t_nodes(self.partition_of(self.bonds[h].g_node)) {
            return self.bonds[h].t_node.is_some();
        }
        self.p_nodes.by_bond.contains_key(&h)
    }

    /// `DCM2_h_node::parameter_at(t)` (0x85a170) of the bond `h`. O(1), and O(p²) in the degree of a spline with t
    /// nodes.
    ///
    /// With `use_t_nodes` (of the partition of the node of `h`): `false` with no t node (+80), else
    /// `DCM2_t_node::value_equal_to(DCM2_parameter(2, t))` (0xb00850, [`Self::t_value_equal_to_value`]).
    ///
    /// Else `true` if `h` has a p node whose parameter is equal to `t`. The disassembly (0x85a228) gives slot 85 of
    /// the geometry of the node of `h` with `xmm0` the result of `DCM2_p_node::parameter_value` and `xmm1` the
    /// argument `t`: [`Self::parameter_values_equal`].
    pub(crate) fn parameter_at(&self, h: Id<Bond>, t: f64) -> bool {
        if self.use_t_nodes(self.partition_of(self.bonds[h].g_node)) {
            return self.bonds[h].t_node.is_some_and(|x| self.t_value_equal_to_value(x, t));
        }
        let Some(&p) = self.p_nodes.by_bond.get(&h) else {
            return false;
        };
        let value = self.p_node_parameter_value(p);
        self.parameter_values_equal(self.bonds[h].g_node, value, t)
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::super::spline_controls::tests::{comsol, nodes};
    use crate::model::arena::Id;
    use crate::model::help_parameter::ParameterEnd;
    use crate::model::kinds::ConstraintKind;
    use crate::model::status::NodeStatus;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};
    use crate::system::{Partition, System};

    /// The model of [`tangent_line`].
    struct TangentLine {
        /// The system
        s: System<TestApp>,
        /// The partition of the spline
        p: Id<Partition>,
        /// The line L
        line: Id<GNode>,
        /// The TANGENT of the spline and L
        tangent: Id<DNode>,
        /// The four control points
        points: Vec<Id<GNode>>,
    }

    /// The model of `comsol` with a line L (the identity class 6) through the first control point P1 in the direction
    /// of the second control point P2, a TANGENT of the spline and L with the help parameter `t` on the spline, and a
    /// COINCIDENT of P1 and L.
    fn tangent_line(t: f64) -> TangentLine {
        let (mut s, p, g, points) = comsol();
        s.app.shapes.insert(6, Shape::Line([0.0, 0.0], [1.0, 2.0]));
        let line = s.add_g(AppPtr::from_addr(6)).expect("a line");
        s.g_nodes[line].identity_class = 6;
        let system = s.partitions[p].system_dimensions;
        let tangent = s.construct_plain_d_node(g, line, ConstraintKind::TANGENT, system);
        s.just_constructed(tangent);
        let limits = s.spline(g).limits;
        let mut end = ParameterEnd::new(false);
        end.help.new_parameter(t, limits, s.globals.resolutions.relative);
        s.d_nodes[tangent].data.parameters[0] = Some(end);
        s.d_nodes[tangent].data.help_points[0] = true;
        s.initialise_new_d_node(tangent);
        s.make_unpruned_constraint(points[0], line, ConstraintKind::COINCIDENT, system);
        TangentLine {
            s,
            p,
            line,
            tangent,
            points,
        }
    }

    #[test]
    fn a_tangent_at_the_knot_implies_the_coincident_of_the_second_control_point() {
        let TangentLine {
            mut s,
            p,
            line,
            tangent,
            points,
        } = tangent_line(0.0);
        let before = nodes(&s, p).len();
        let (unknown, system) = (s.partitions[p].unknown, s.partitions[p].system_dimensions);
        assert!(s.imply_spline_control_constraints(unknown, system, false));
        let after = nodes(&s, p);
        assert_eq!(after.len(), before + 1, "one new d node");
        let (made, kind, _) = after[0];
        assert_eq!(kind, ConstraintKind::COINCIDENT.0);
        let ends = s.d_nodes[made].bonds.map(|h| s.bonds[h].g_node);
        assert_eq!(ends, [points[1], line]);
        assert!(s.effectively_coi(points[1], line));
        // With a6, the two control points are on L, thus the TANGENT is pruned. It has no fixed parameter, thus no
        // other COINCIDENT is made.
        let _ = s.imply_spline_control_constraints(unknown, system, true);
        assert_eq!(s.d_status(tangent), NodeStatus::Pruned as i32);
        assert_eq!(nodes(&s, p).len(), before + 1);
    }

    #[test]
    fn a_control_point_off_the_line_implies_nothing() {
        let TangentLine {
            mut s,
            p,
            line,
            tangent,
            points,
        } = tangent_line(0.0);
        let coincident = nodes(&s, p)[0].0;
        s.prune_without_t_nodes(coincident, NodeStatus::Pruned);
        assert!(!s.effectively_coi(points[0], line));
        let before = nodes(&s, p).len();
        let (unknown, system) = (s.partitions[p].unknown, s.partitions[p].system_dimensions);
        assert!(!s.imply_spline_control_constraints(unknown, system, false));
        assert_eq!(nodes(&s, p).len(), before);
        assert_ne!(s.d_status(tangent), NodeStatus::Pruned as i32);
    }

    #[test]
    #[should_panic(expected = "DCM2_parametric_turning_bounds (0x780820) of a TANGENT in imply_tan")]
    fn a_tangent_away_from_the_knot_needs_the_turning_bounds() {
        let TangentLine { mut s, p, .. } = tangent_line(0.5);
        let (unknown, system) = (s.partitions[p].unknown, s.partitions[p].system_dimensions);
        let _ = s.imply_spline_control_constraints(unknown, system, false);
    }

    #[test]
    fn a_bond_with_no_p_node_has_no_parameter() {
        let TangentLine { s, tangent, .. } = tangent_line(0.0);
        let h = s.d_nodes[tangent].bonds[0];
        assert!(!s.has_parameter(h));
        assert!(!s.parameter_at(h, 0.0));
    }

    #[test]
    fn the_implied_coincident_of_the_first_control_point_has_its_parameter_at_the_knot() {
        // The fourth d node of the list is the implied COINCIDENT of the first point, with a fixed p node at 0.0.
        let (s, p, _, _) = comsol();
        let implied = nodes(&s, p)[3].0;
        let [curve_end, point_end] = s.d_nodes[implied].bonds;
        assert!(s.has_parameter(curve_end));
        assert!(s.parameter_at(curve_end, 0.0));
        assert!(!s.parameter_at(curve_end, 0.5));
        assert!(!s.has_parameter(point_end));
    }
}
