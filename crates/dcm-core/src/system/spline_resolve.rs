//! The resolve tests of a parametric curve: `DCM2_g_node::parametric_resolvable` (0x909f40), its test
//! `all_fixed_shapes_resolved` (0x796550), and `DCM2_g_node::a_regenerated_parametric` (0x7953c0).
//!
//! `gdb` measured the first `re_evaluate` of `x2_comsol_spline` (step 49): the CubicBezier (app 0xdc000f0) and the
//! `InterpolationCurve` (app 0xdc000a0) each reach `count_active` (0x923070) five times with four active DEPENDENCE
//! bonds and the counts dof = 3, D = 0, Ac = 0, and Dep = 4. Each call of `parametric_resolvable` gives 24. The fixed
//! state (+140) of the two splines is 2, the radius list (+176) is null, and slot 24 of the node data (g node +120) is
//! `DCM2_spline_g_node_data::rigid` (0x2951c0).

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{FixedState, GNode};
use super::resolve::{RESOLVED, ResolvingUtil};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, nodes_of};

/// The status 14 of a d node that `a_regenerated_parametric` (0x7953c0) skips in its walk of the bonds.
const STATUS_14: i32 = 14;

/// The code 24 of `parametric_resolvable` (0x909f40): a curve that only its dependees define.
pub const DEPENDENT_CURVE: i32 = 24;

/// The internal status `UNDER_DEF`: `add_dependent_parametrics_to_stack` (0xb47ab0) pushes only a node with it.
const UNDER_DEF: i32 = 13;

/// The start value of the partner type of a `PARAMETER_VALUE` (+1156) in the constructor 0x9226d0
const PV_PARTNER_START: i32 = 23;

/// The `DCM_bs_rigidity` value `RIGID`: `DCM2_spline_g_node_data::rigid()` (0x2951c0) tests the node data +36 for 0.
const RIGID: i32 = 0;

impl<F: Application> System<F> {
    /// `DCM2_g_node::a_regenerated_parametric(a1)` (0x7953c0) of `g`: `true` if the curve gets its shape again from
    /// its dependees. O(b) in the bonds of `g`.
    ///
    /// 1. A type outside 4 to 6 gives `false`.
    /// 2. A spline or a conic in a scalable set (`in_scalable_set`, 0x5f3d60: the set of its list, [`Self::my_set`],
    ///    is not of the type 10) gives `true` if its original (slot 63) is not fixed (+140 is not 0) and not rigid.
    /// 3. A spline (the types 5 and 6) that is its own original (slot 63) and has no split child gives `true` if
    ///    it is not rigid (slot 24 of the node data, `rigid`), not fixed (+140 is not 0), and not in a set
    ///    (`my_set(false)`). Else a spline in a rigid set (`in_rigid_set`, 0x5f3d20: a set of the type 10) or a rigid
    ///    spline gives `false`. `gdb` measured the `wide` model of the seed 16369: `DCM2_set_g_node::reshape_parametrics`
    ///    of a set of the type 10 does not call `regenerate_during_compute` of its spline member.
    /// 4. With `a1` false, the walk of all bonds of `g` (the list +168, from the head): the first bond whose d node
    ///    has a status that is not 14, has the type 15 or 24, and has `g` at its first bond (the dependent), gives
    ///    `true`. Else the result is `false`.
    ///
    /// # Panics
    ///
    /// For `a1` true (the flag walk of slot 16 of the node data, 0x795528, task B.3).
    #[must_use]
    pub fn a_regenerated_parametric(&self, g: Id<GNode>, a1: bool) -> bool {
        let t = self.geometry(g).kind.0;
        if !(4..=6).contains(&t) {
            return false;
        }
        // Slot 24 of the node data: `DCM2_spline_g_node_data::rigid` (0x2951c0) and `DCM2_conic_g_node_data::rigid`,
        // the rigidity +36 is 0 for the two.
        let rigid = |x: Id<GNode>| {
            if t == 5 {
                self.spline(x).rigidity == RIGID
            } else {
                self.conic(x).rigidity == RIGID
            }
        };
        // `in_scalable_set` (0x5f3d60) and `in_rigid_set` (0x5f3d20): the set of the list of the node, of a type that
        // is not 10 or of the type 10.
        let set_type = self.my_set(g).map(|s| self.geometry(s).kind.0);
        if set_type.is_some_and(|k| k != 10) {
            assert!(
                t == 5 || t == 6,
                "slot 304 of a parametric curve in a scalable set in a_regenerated_parametric (0x7953c0) comes with \
                 task B.3"
            );
            let original = self.split_original(g);
            return self.g_nodes[original].fixed != FixedState::FIXED && !rigid(original);
        }
        if t == 5 || t == 6 {
            if self.split_original(g) == g && self.split_child(g).is_none() {
                return !rigid(g) && self.g_nodes[g].fixed != FixedState::FIXED && set_type.is_none();
            }
            if set_type == Some(10) || rigid(g) {
                return false;
            }
        }
        assert!(
            !a1,
            "a_regenerated_parametric (0x7953c0) with the argument true comes with task B.3"
        );
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .any(|h| {
                let d = self.bonds[h].d_node;
                let node = &self.d_nodes[d];
                self.d_status(d) != STATUS_14 && matches!(node.kind.0, 15 | 24) && self.bonds[node.bonds[0]].g_node == g
            })
    }

    /// `DCM2_spline_g_node_data::stack_all_defining_dependees(stack, flag, true)` (slot 16 of the node data,
    /// 0xb4aa20) of the spline `g`: the dependees that define the curve. O(n²) in the n control points (the flag test
    /// is a search of the result).
    ///
    /// With the argument `true`, the function calls itself with `false` on the node data of the root curve (slot 5,
    /// `DCM2_g_node_data::root_curve`, 0x5df4d0: the curve itself if slot 62 gives the curve). The dependence 0 (the
    /// node data +40) then pushes the g node of each control point `i` (slot 33, [`Self::control_point`]), from 0,
    /// that does not have the flag. A dependence that is not 0 takes the base function
    /// `DCM2_g_node_data::stack_all_defining_dependees(stack, flag, false)` (0xb4a8a0): `stack_children` (0x607c40)
    /// gives the curve and its split children, the curve comes off that stack, and
    /// `DCM2_g_node::stack_all_unmarked_dependees(stack, flag, true)` (0x5f6380) walks the bonds of the curve (the
    /// list +168, from the head). Each d node of the type 15 or 24 gives its dependee (`DCM2_d_node::dependee`,
    /// 0x7952b0: the g node of the other bond of its first bond). A dependee that is not the curve and does not have
    /// the flag gets the flag and goes onto the stack. Then each split child, from the top of the stack of
    /// `stack_children`, gets slot 16 of its node data with `false` (the private `base_defining_dependees`). The
    /// result is in the sequence of the pushes.
    ///
    /// `gdb` did not measure the base function. The INTERP spline of `x2_comsol_spline` has four DEPENDENCE bonds to
    /// the points of its conditions (refer to `process_interp_dependent`, 0x627ab0).
    ///
    /// For a conic, `DCM2_conic_g_node_data::stack_all_defining_dependees` (0xb4ac60) takes the same root curve with
    /// the argument `true`. Then the variable g node of the rho (node data +40) goes onto the stack first if it is not
    /// fixed (+140 is not 0) and does not have the flag. Each control g node `i` (slot 33, the array +48) that is not
    /// null and does not have the flag follows, for `i` from 0 to `conic_n_points` (slot 158 of the conic). Only a
    /// count that is not 3 then also takes the base function.
    ///
    /// A parametric curve of the application (the type 4) has the base node data, thus it takes the base function
    /// on its root curve.
    ///
    /// # Panics
    ///
    /// For a geometry that is not a spline, a conic, or a parametric curve (slot 16 of the other node data), and for a
    /// curve that is not its own root curve: task B.3.
    #[must_use]
    pub fn stack_all_defining_dependees(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let kind = self.geometry(g).kind;
        assert!(
            kind == GeometryKind::SPLINE || kind == GeometryKind::CONIC || kind == GeometryKind::PARAMETRIC,
            "stack_all_defining_dependees (slot 16 of the node data) of the geometry type {} comes with task B.3",
            kind.0
        );
        assert!(
            self.offset_base(g) == g,
            "DCM2_g_node_data::root_curve (0x5df4d0) of an offset curve in stack_all_defining_dependees comes with \
             task B.3"
        );
        let mut stack = Vec::new();
        self.curve_defining_dependees(g, &mut stack);
        stack
    }

    /// Slot 16 of the node data of the curve `g` with the argument `false` (refer to
    /// [`Self::stack_all_defining_dependees`]): the pushes go onto `stack`, and a node that is on `stack` has the flag.
    /// O(n·b·s) in the split family, its bonds, and the nodes of the stack.
    ///
    /// # Panics
    ///
    /// For a geometry that is not a spline, a conic, or a parametric curve.
    fn curve_defining_dependees(&self, g: Id<GNode>, stack: &mut Vec<Id<GNode>>) {
        let kind = self.geometry(g).kind;
        assert!(
            kind == GeometryKind::SPLINE || kind == GeometryKind::CONIC || kind == GeometryKind::PARAMETRIC,
            "stack_all_defining_dependees (slot 16 of the node data) of the geometry type {} comes with task B.3",
            kind.0
        );
        if kind == GeometryKind::CONIC {
            let conic = self.conic(g);
            if let Some(v) = conic.rho_variable
                && self.g_nodes[v].fixed != FixedState::FIXED
                && !stack.contains(&v)
            {
                stack.push(v);
            }
            let n = conic.n_points();
            for i in 0..n {
                if let Some(cp) = conic.control_nodes.get(i).copied().flatten()
                    && !stack.contains(&cp)
                {
                    stack.push(cp);
                }
            }
            if n != 3 {
                self.base_defining_dependees(g, stack);
            }
            return;
        }
        if kind == GeometryKind::PARAMETRIC || self.spline(g).dependence != 0 {
            self.base_defining_dependees(g, stack);
            return;
        }
        let spline = self.spline(g);
        for i in 0..spline.control_nodes.len() {
            if let Some(cp) = self.control_point(g, i)
                && !stack.contains(&cp)
            {
                stack.push(cp);
            }
        }
    }

    /// The base arm of [`Self::stack_all_defining_dependees`] (0xb4a8a0 with `false`, and 0x5f6380) for the curve
    /// `g`: the pushes go onto `stack`, and a node that is on `stack` has the flag. O(n·b·s) in the split family, its
    /// bonds, and the s nodes of the stack (the flag test is a search of the stack).
    ///
    /// `stack_children` (0x607c40, [`Self::stack_children`]) gives the split family with `g` at its top. `g` comes off
    /// that stack, and `stack_all_unmarked_dependees(stack, flag, true)` of `g` follows. Then each other node of the
    /// family, from the top, gets slot 16 of its node data with `false` ([`Self::curve_defining_dependees`]).
    fn base_defining_dependees(&self, g: Id<GNode>, stack: &mut Vec<Id<GNode>>) {
        let mut family = self.stack_children(g);
        family.pop();
        self.stack_all_unmarked_dependees(g, stack, true);
        for &child in family.iter().rev() {
            self.curve_defining_dependees(child, stack);
        }
    }

    /// `DCM2_g_node::stack_all_unmarked_dependees(stack, flag, all)` (0x5f6380) of `g`: the bonds of the list +168
    /// from the head, all of them (`node_count`) with `all`, else the active count (+16). Each d node of the type 15
    /// or 24 gives its dependee (`DCM2_d_node::dependee`, 0x7952b0). A dependee that is not `g` and does not have the
    /// flag gets the flag and goes onto the stack. A dependee of the type 4 then gets the same function with `all`
    /// false. O(b·s) in the b bonds and the s nodes of the stack.
    pub(crate) fn stack_all_unmarked_dependees(&self, g: Id<GNode>, stack: &mut Vec<Id<GNode>>, all: bool) {
        let bonds = if all {
            nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
        } else {
            self.active_bonds(g)
        };
        for h in bonds {
            let node = &self.d_nodes[self.bonds[h].d_node];
            if !matches!(node.kind.0, 15 | 24) {
                continue;
            }
            let dependee = self.other_node(node.bonds[0]);
            if dependee == g || stack.contains(&dependee) {
                continue;
            }
            stack.push(dependee);
            if self.geometry(dependee).kind == GeometryKind::PARAMETRIC {
                self.stack_all_unmarked_dependees(dependee, stack, false);
            }
        }
    }

    /// `add_dependent_parametrics_to_stack(g, stack)` (0xb47ab0) in `set_solved_statuses`: a node that is not on the
    /// stack gets [`Self::stack_all_defining_dependees`]. The dependees come off that stack from its top (the last
    /// push first), and a regenerated parametric of them first adds its own dependents. Then `g` goes onto `stack` if
    /// its internal status is 13. O(n²) in the n nodes of the stack.
    ///
    /// The stack of the port keeps the sequence of the pushes. The original then calls slot 102 on the stack from its
    /// bottom, thus in the same sequence.
    ///
    /// # Panics
    ///
    /// For a regenerated parametric dependee (the recursion, task B.3), and for the panics of
    /// [`Self::stack_all_defining_dependees`].
    pub fn add_dependent_parametrics_to_stack(&self, g: Id<GNode>, stack: &mut Vec<Id<GNode>>) {
        if stack.contains(&g) {
            return;
        }
        for &dependee in self.stack_all_defining_dependees(g).iter().rev() {
            assert!(
                !self.a_regenerated_parametric(dependee, false),
                "add_dependent_parametrics_to_stack (0xb47ab0) of a regenerated parametric dependee comes with task \
                 B.3"
            );
        }
        if self.g_status(g) == UNDER_DEF {
            stack.push(g);
        }
    }

    /// `set_dependent_statuses(list)` (0xb46ce0) in `set_solved_statuses`: each node of `list` from the head. O(b·n) in
    /// the n nodes and their b bonds.
    ///
    /// Slot 111 (`a_non_rigid_set`) gives `true` only for a `DCM2_non_rigid_set`, which the port does not make. Thus
    /// only a regenerated parametric ([`Self::a_regenerated_parametric`] with `false`) with the internal status 12 or
    /// 13 acts.
    ///
    /// Such a node with the fixed state 0 (+140) gets slot 29 `set_status(12)` (0xb46d6d), for the status 12 and for
    /// the status 13. Each other such node starts a walk at itself: `n_offsets` (0x76a1f0, the count of the object
    /// +192) is 0 because the port has no offset geometry, and slot 48 (`DCM2_g_node::parent`, 0x269a90) gives the
    /// split parent. With no parent the walk stops, and the node does not change. `gdb` measured this path for each
    /// regenerated spline of `b3_comsol_spline` and `x2_comsol_spline` (the status 13 and the fixed state 2). The
    /// status 12 takes the same path (0xb46d53, not measured). Each split parent of the walk with the status 12 or 13
    /// gets the status and the under-defined bits (+508) of the node (0xb46d98), and the walk continues from it.
    /// Measured with `gdb` in the CAD model of the seed 6870: the split child of the spline app#17.
    pub fn set_dependent_statuses(&mut self, list: Id<NodeList<GNode>>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if !self.a_regenerated_parametric(g, false) || !matches!(self.g_status(g), 12 | 13) {
                continue;
            }
            if self.g_nodes[g].fixed == FixedState::FIXED {
                self.set_g_status(g, 12);
                continue;
            }
            // The walk of the split parents (slot 48) from `g` (0xb46d98): each parent with the status 12 or 13 gets
            // the status of `g` (slot 29) and the under-defined bits of `g` (+508), and the walk continues from it.
            let mut node = g;
            while let Some(parent) = self.split_parent(node) {
                node = parent;
                if node == g {
                    break;
                }
                if matches!(self.g_status(node), 12 | 13) {
                    let status = self.g_status(g);
                    self.set_g_status(node, status);
                    self.g_nodes[node].underdefined = self.g_nodes[g].underdefined;
                }
            }
        }
    }

    /// `DCM2_g_node::all_fixed_shapes_resolved()` (0x796550) of `g`: the original of `g` (slot 62) and each of its
    /// split children are regenerated parametrics ([`Self::a_regenerated_parametric`]) or resolved (status 11). The
    /// walk of the descendants is `all_fixed_shape_children_resolved` (0x796250): each child (`child(k)` from the
    /// index 0) is tested, then its own children, before the next child. O(n·b) in the descendants and their bonds.
    #[must_use]
    pub fn all_fixed_shapes_resolved(&self, g: Id<GNode>) -> bool {
        let original = self.split_original(g);
        self.fixed_shape_resolved(original) && self.all_fixed_shape_children_resolved(original)
    }

    /// The test of each node of [`Self::all_fixed_shapes_resolved`]: a regenerated parametric, or the status 11. O(b).
    fn fixed_shape_resolved(&self, g: Id<GNode>) -> bool {
        self.a_regenerated_parametric(g, false) || self.g_status(g) == RESOLVED
    }

    /// `DCM2_g_node::all_fixed_shape_children_resolved()` (0x796250): [`Self::fixed_shape_resolved`] of each
    /// descendant of `g`, in pre-order. O(n·b) in the descendants and their bonds.
    fn all_fixed_shape_children_resolved(&self, g: Id<GNode>) -> bool {
        self.split_nodes
            .children
            .get(&g)
            .into_iter()
            .flatten()
            .all(|&c| self.fixed_shape_resolved(c) && self.all_fixed_shape_children_resolved(c))
    }

    /// `DCM2_g_node::parametric_resolvable(alt, u)` (0x909f40) of the curve `g` with the counts `u` of
    /// `count_active`. O(b) in the bonds of `g`.
    ///
    /// 1. A radius list (+176) with an active count of 1 or more gives 0.
    /// 2. With Dep (+1116) of 1 or more: `false` from [`Self::all_fixed_shapes_resolved`] gives 0. Else the result is
    ///    24 if c7x + p2 + p1 + D + Ac is 0, and 0 if not.
    /// 3. With Dep = 0 ([`Self::parametric_resolvable_free`]): the tests of the position and angle counts.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::parametric_resolvable_free`].
    pub fn parametric_resolvable(&self, g: Id<GNode>, u: &ResolvingUtil) -> i32 {
        let node = &self.g_nodes[g];
        if node.radius_bonds.is_some() && node.radius_bond_counts.0[0] > 0 {
            return 0;
        }
        if u.dep <= 0 {
            return self.parametric_resolvable_free(g, u);
        }
        if !self.all_fixed_shapes_resolved(g) {
            return 0;
        }
        if u.c7x + u.p2 + u.p1 + u.d + u.ac != 0 {
            return 0;
        }
        DEPENDENT_CURVE
    }

    /// The part of `parametric_resolvable` (0x909f40) for Dep = 0: a curve with no dependence bond. O(b) in the bonds
    /// of `g`, and the cost of `locally_resolvable`.
    ///
    /// "Local" is `locally_resolvable(alt, V)` (0x9095e0) if V (+1108) is more than 0, else 0 (the
    /// decompiled label 9). P is `true` if the partner type (+1156) of a `PARAMETER_VALUE` is 1 (a line).
    ///
    /// 1. c7x more than 0 gives 0, unless the curve is a regenerated parametric.
    /// 2. p1 or p2 more than 1 gives 0.
    /// 3. Ac more than ang: 1 if D is 1 and (p1 is 0 or not P), else "local".
    /// 4. p1 = p2 = 1: "local" if not (D = 1 and Ac = 0), else 4. The original reads D (+1096) and Ac (+1100) as one
    ///    qword, and compares it with 1.
    /// 5. p1 = 1 and D = 1: "local" if Ac is not 0 and (Ac is not 1 or P), else 4.
    /// 6. D more than 1: `locally_resolvable` (with no test of V), unless D is 3, the active bonds (+16 of the list
    ///    +168) minus c66 (+1124) are 1, and the curve is not a regenerated parametric. Those give 4.
    /// 7. Else 4.
    ///
    /// `gdb` measured the CAD seeds 2932 and 13271: a spline with c7x = p1 = p2 = Ac = V = 0, ang 1, and D 4 takes
    /// step 6, and `locally_numerical_resolvable(0)` gives 0.
    ///
    /// # Panics
    ///
    /// For the panics of `locally_resolvable` and of [`Self::a_regenerated_parametric`].
    #[must_use]
    pub fn parametric_resolvable_free(&self, g: Id<GNode>, u: &ResolvingUtil) -> i32 {
        if u.c7x > 0 && !self.a_regenerated_parametric(g, false) {
            return 0;
        }
        if u.p1 > 1 || u.p2 > 1 {
            return 0;
        }
        let line_partner = u.pv_partner_type.unwrap_or(PV_PARTNER_START) == 1;
        let local = || if u.v > 0 { self.locally_resolvable(g, u) } else { 0 };
        if u.ac > u.ang {
            return if u.d == 1 && (u.p1 == 0 || !line_partner) {
                1
            } else {
                local()
            };
        }
        if u.p2 == 1 && u.p1 == 1 {
            return if u.d == 1 && u.ac == 0 { 4 } else { local() };
        }
        if u.p1 == 1 && u.d == 1 {
            return if u.ac != 0 && (u.ac != 1 || line_partner) {
                local()
            } else {
                4
            };
        }
        if u.d > 1 {
            let active = self.g_nodes[g].bond_counts.0[0];
            if u.d != 3 || active - u.c66 != 1 || self.a_regenerated_parametric(g, false) {
                return self.locally_resolvable(g, u);
            }
        }
        4
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::*;
    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use crate::system::Partition;
    use crate::system::spline::SplineInput;
    use crate::system::spline::bits::{CP_G_NODES, KNOT_VECTOR};
    use crate::system::test_app::{Shape, TestApp};

    /// Uniform cubic knots: no end is clamped, thus the spline gets only the four DEPENDENCE bonds.
    const UNIFORM: [f64; 8] = [0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0];

    /// A spline of four point g nodes (the COMSOL form 0x3c7) with the rigidity `rigidity`, after
    /// `process_spline_g_nodes`. The first and the last point are fixed. Return the system, the partition, the
    /// spline, and the points.
    fn processed(rigidity: i32) -> (System<TestApp>, Id<Partition>, Id<GNode>, Vec<Id<GNode>>) {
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
            rigidity,
            degree: 3,
            cp_n: 4,
            knots: &UNIFORM,
            cp_g_nodes: &cp,
            ..SplineInput::default()
        };
        let g = s.add_spline_g(AppPtr::from_addr(5), &data).node.expect("a spline");
        assert!(s.partition());
        let p = s.partition_of(g);
        s.partitions[p].global_data.count_geometry(GeometryKind::SPLINE);
        if rigidity != RIGID {
            assert!(s.process_spline_g_nodes(p));
        }
        (s, p, g, points)
    }

    /// `regenerate_for_check` (0x2dad10) of a regenerated spline: the curve gets the "computed" copy of the apply
    /// state, and the slot of the state becomes the identity. A point does not change.
    #[test]
    fn the_regenerate_for_check_of_a_spline_restores_the_computed_curve() {
        use crate::model::view::ApplyState;
        let (mut s, _, g, points) = processed(3);
        assert!(s.a_regenerated_parametric(g, false));
        s.globals.apply_state = ApplyState(6);
        let index = crate::system::spline_regenerate::computed_index(s.globals.apply_state);
        let computed = s.spline(g).computed[index].clone();
        s.spline_mut(g).curve.points[1] = [7.0, 8.0, 1.0];
        assert_ne!(s.spline(g).curve, computed);
        let slot = s.globals.apply_state.slot();
        s.geometry_mut(g).slots.slots[slot] = crate::system::spline_shape::tests::translation(0.5, 0.0);
        s.regenerate_for_check(Some(points[1]));
        assert_ne!(s.spline(g).curve, computed);
        s.regenerate_for_check(Some(g));
        assert_eq!(s.spline(g).curve, computed);
        assert_eq!(
            s.geometry(g).slots.slots[slot],
            crate::model::transform::Transform2d::IDENTITY
        );
    }

    #[test]
    fn a_free_spline_with_four_dependence_bonds_gives_the_measured_counts_and_the_code_24() {
        let (mut s, _, g, _) = processed(3);
        let u = s.resolving_util(g);
        assert_eq!(u.bonds.len(), 4);
        assert_eq!((u.dof, u.d, u.ac, u.dep, u.c7x, u.p1, u.p2), (3, 0, 0, 4, 0, 0, 0));
        assert!(s.a_regenerated_parametric(g, false));
        assert!(s.all_fixed_shapes_resolved(g));
        assert_eq!(s.parametric_resolvable(g, &u), DEPENDENT_CURVE);
        assert_eq!(s.resolvable(g, true, false).0, DEPENDENT_CURVE);
    }

    #[test]
    fn a_position_constraint_of_the_curve_gives_the_code_0() {
        let (mut s, _, g, _) = processed(3);
        let first = s.active_bonds(g)[0];
        let d = s.bonds[first].d_node;
        s.d_nodes[d].kind = ConstraintKind(0);
        let u = s.resolving_util(g);
        assert_eq!((u.d, u.dep), (1, 3));
        assert_eq!(s.parametric_resolvable(g, &u), 0);
    }

    #[test]
    fn the_loop_of_a_curve_stops_when_d_is_more_than_the_freedoms() {
        let (mut s, _, g, _) = processed(3);
        let bonds = s.active_bonds(g);
        // The loop starts at the top of the stack of `stack_active` (0x922ab0): the last active bond of the list.
        let last = *bonds.last().expect("the active bonds of the curve");
        let d = s.bonds[last].d_node;
        s.d_nodes[d].kind = ConstraintKind(0);
        s.g_nodes[g].freedoms = 0;
        let u = s.resolving_util(g);
        assert_eq!(
            (u.d, u.dep),
            (1, 0),
            "the loop stops after the first bond that it reads"
        );
        let first = s.bonds[bonds[0]].d_node;
        s.d_nodes[d].kind = s.d_nodes[first].kind;
        s.d_nodes[first].kind = ConstraintKind(0);
        let u = s.resolving_util(g);
        let n = i32::try_from(bonds.len()).expect("a small count");
        assert_eq!(
            (u.d, u.dep),
            (1, n - 1),
            "the head of the list is the last bond of the loop"
        );
    }

    #[test]
    fn a_fixed_spline_is_not_a_regenerated_parametric() {
        let (mut s, _, g, _) = processed(3);
        assert!(s.a_regenerated_parametric(g, false));
        s.fix(g);
        assert!(!s.a_regenerated_parametric(g, false));
        // The status 11 of the original also passes the test of the fixed shapes.
        assert!(!s.all_fixed_shapes_resolved(g));
        s.set_node_status(g, RESOLVED);
        assert!(s.all_fixed_shapes_resolved(g));
    }

    #[test]
    fn an_under_defined_free_spline_goes_onto_the_stack_after_its_control_points() {
        let (mut s, p, g, points) = processed(3);
        assert_eq!(s.stack_all_defining_dependees(g), points, "the control points from 0");
        let mut stack = Vec::new();
        s.set_node_status(g, 12);
        s.add_dependent_parametrics_to_stack(g, &mut stack);
        assert!(stack.is_empty(), "the status 12 does not go onto the stack");
        s.set_node_status(g, UNDER_DEF);
        s.add_dependent_parametrics_to_stack(g, &mut stack);
        s.add_dependent_parametrics_to_stack(g, &mut stack);
        assert_eq!(stack, vec![g], "a node goes onto the stack one time");
        // The resolved spline with the status 11 does not act in set_dependent_statuses.
        s.set_node_status(g, RESOLVED);
        s.set_dependent_statuses(s.partitions[p].unknown);
    }

    #[test]
    fn set_dependent_statuses_of_an_under_defined_spline_with_no_parent_changes_nothing() {
        let (mut s, p, g, points) = processed(3);
        s.set_node_status(g, UNDER_DEF);
        s.g_nodes[g].underdefined = 0x2000;
        let before: Vec<_> = points.iter().map(|&cp| s.g_status(cp)).collect();
        s.set_dependent_statuses(s.partitions[p].unknown);
        assert_eq!((s.g_status(g), s.g_nodes[g].underdefined), (UNDER_DEF, 0x2000));
        let after: Vec<_> = points.iter().map(|&cp| s.g_status(cp)).collect();
        assert_eq!(before, after);
    }

    #[test]
    fn set_dependent_statuses_of_a_spline_with_the_status_12_and_no_parent_changes_nothing() {
        let (mut s, p, g, _) = processed(3);
        s.set_node_status(g, 12);
        s.set_dependent_statuses(s.partitions[p].unknown);
        assert_eq!(s.g_status(g), 12);
        // A fixed plain spline is not a regenerated parametric, thus it does not act.
        s.g_nodes[g].fixed = FixedState::FIXED;
        s.set_node_status(g, UNDER_DEF);
        s.set_dependent_statuses(s.partitions[p].unknown);
        assert_eq!(s.g_status(g), UNDER_DEF);
    }

    #[test]
    fn a_rigid_spline_and_a_point_are_not_regenerated_parametrics() {
        let (s, _, g, points) = processed(RIGID);
        assert!(!s.a_regenerated_parametric(g, false));
        assert!(!s.a_regenerated_parametric(points[1], false));
    }

    #[test]
    fn a_control_point_is_the_dependee_and_is_not_resolvable() {
        let (mut s, _, _, points) = processed(3);
        // A free point with one DEPENDENCE gives 4 without the test of the dependee (Dep = 1 and one active bond).
        let u = s.resolving_util(points[1]);
        assert_eq!((u.dep, u.bonds.len()), (1, 1));
        assert_eq!(s.resolvable(points[1], true, false).0, 0);
    }
}
