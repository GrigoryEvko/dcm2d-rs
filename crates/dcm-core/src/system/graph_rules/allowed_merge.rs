//! `DCM2_g_node_util::allowed_merge(a1, a2, a3, a4)` (0x60b9d0) with its helpers `DCM2_g_node_util::distanced`
//! (0x603cf0), the static `line_fixed_by_constraints` (0x602890), `DCM2_g_node::angle_bond_to` (0x5e7bf0), and the
//! static `stack_concentric` (0x602eb0) with active bonds.
//!
//! The function decides if two points a1 and a2 can become one point (an IDENTICAL) without a contradiction that the
//! graph shows: a distance between them, two lines at an angle through them with a common point on a circle centre,
//! two concentric circles with fixed radii, a symmetry axis with a measured parallel line, or two parallel lines
//! that are fixed by constraints.
//!
//! Measured with `gdb` (task C.1iz): in the COMSOL models 30233 and 34545, each call from the circle loop of
//! `DCM2_strip_zero_diamonds` (0x37e4fb) gives 1.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::nodes::GNode;

/// The d node type 40: a bond of a symmetry star.
const SYMMETRY: ConstraintKind = ConstraintKind(40);
/// The geometry type 10: a set (`my_set(true)` gives only such a set).
const SET: i32 = 10;

/// `true` for the circle types 2 and 12.
const fn is_circle(kind: GeometryKind) -> bool {
    matches!(kind.0, 2 | 12)
}

impl<F: Application> System<F> {
    /// `DCM2_g_node_util::allowed_merge(a1, a2, a3, a4)` (0x60b9d0) for the two points `a1` and `a2` and the two
    /// circles `a3` and `a4`. O(b⁴) for b bonds of a node, plus the walks.
    ///
    /// The result is `false` if `allowed_implication(a1, a2)` is `false` or if [`Self::util_distanced`] is `true`.
    /// Then each step can give `false` ([`Self::merge_lines_at_angle`], [`Self::merge_fixed_concentric_radii`], and
    /// [`Self::merge_symmetry_axis`]). Last, the result of [`Self::merge_fixed_parallel_lines`].
    pub(crate) fn allowed_merge(&self, a1: Id<GNode>, a2: Id<GNode>, a3: Id<GNode>, a4: Id<GNode>) -> bool {
        if !self.allowed_implication(a1, a2) || self.util_distanced(a1, a2) {
            return false;
        }
        if self.merge_lines_at_angle(a1, a2, [a3, a4]) {
            return false;
        }
        if self.merge_fixed_concentric_radii(a1, a2) {
            return false;
        }
        if self.merge_symmetry_axis(a1, a2) {
            return false;
        }
        self.merge_fixed_parallel_lines(a1, a2)
    }

    /// The first step of [`Self::allowed_merge`] (decompiled lines 126 to 212). The result is `true` for a
    /// contradiction. O(b³).
    ///
    /// For each line L1 of `store_all_active(a1, COINCIDENT)` (from the top), and each line L2 of
    /// `store_all_active(a2, COINCIDENT)` that is not `parallel` to L1 and has an angle bond to L1
    /// ([`Self::angle_bond_to`]): a point Q of `store_all_active(L1, COINCIDENT)` that is `coincident_to` L2 and
    /// `concentric` with a circle of `circles` gives `true`.
    fn merge_lines_at_angle(&self, a1: Id<GNode>, a2: Id<GNode>, circles: [Id<GNode>; 2]) -> bool {
        for h in self.active_stack(a1, ConstraintKind::COINCIDENT) {
            let l1 = self.other_node(h);
            if self.geometry(l1).kind != GeometryKind::LINE {
                continue;
            }
            for k in self.active_stack(a2, ConstraintKind::COINCIDENT) {
                let l2 = self.other_node(k);
                if self.geometry(l2).kind != GeometryKind::LINE
                    || self.g_parallel(l2, l1)
                    || !self.angle_bond_to(l2, l1)
                {
                    continue;
                }
                let found = self.active_stack(l1, ConstraintKind::COINCIDENT).into_iter().any(|m| {
                    let q = self.other_node(m);
                    self.geometry(q).kind == GeometryKind::POINT
                        && self.coincident_to(q, l2)
                        && circles.iter().any(|&c| self.concentric(q, c))
                });
                if found {
                    return true;
                }
            }
        }
        false
    }

    /// The second step of [`Self::allowed_merge`] (decompiled lines 213 to 296). The result is `true` for a
    /// contradiction. O(b²).
    ///
    /// With a COINCIDENT bond of `a2`: a circle C of `store_all_active(a1, COINCIDENT)` (from the top) with
    /// `effectively_fixed_radius(C, false)`, and a circle E of `store_all_active(a2, COINCIDENT)` that is
    /// `concentric(E, C)`, in a different identity class (+144, the class of C 0 or less, or not the class of E), with
    /// `effectively_fixed_radius(E, false)`, give `true`.
    fn merge_fixed_concentric_radii(&self, a1: Id<GNode>, a2: Id<GNode>) -> bool {
        let second = self.active_stack(a2, ConstraintKind::COINCIDENT);
        if second.is_empty() {
            return false;
        }
        for h in self.active_stack(a1, ConstraintKind::COINCIDENT) {
            let c = self.other_node(h);
            if !is_circle(self.geometry(c).kind) || !self.effectively_fixed_radius(c, false) {
                continue;
            }
            for &k in &second {
                let e = self.other_node(k);
                if !is_circle(self.geometry(e).kind) || !self.concentric(e, c) {
                    continue;
                }
                let class = self.g_nodes[c].identity_class;
                if (class <= 0 || class != self.g_nodes[e].identity_class) && self.effectively_fixed_radius(e, false) {
                    return true;
                }
            }
        }
        false
    }

    /// The third step of [`Self::allowed_merge`] (decompiled lines 297 to 305 and 508 to 674). The result is `true`
    /// for a contradiction. O(b⁴) plus the walks.
    ///
    /// For each bond h of `store_all_active(a1, SYMMETRY)` (from the top) whose star partner
    /// (`DCM2_h_node::star_partner`) has the identity class (+144, more than 0) of `a2`, with a line X as the axis
    /// of the star (slot 287 of the d node): each point Q of `store_all_active(X, COINCIDENT)`, whose identity class
    /// is 0 or less or is not the class of `a1` or of `a2`, gives the stack of the nodes concentric to Q
    /// ([`Self::stack_concentric_active`], from the top). Each circle N of that stack with a radius bond whose r node
    /// gives `false` for slot 129 (`system(false)`, among the first bonds of the list +176, the count +16), and each
    /// line L of `store_all_active(N, TANGENT)` that is `parallel` to X: a DISTANCE of `store_all_active(L,
    /// DISTANCE)` that is not an internal equal distance, not renormalised (slot 82), with no variable (+128), to a
    /// line M `parallel` to X that is `coincident_to` `a1` or `a2`, gives `true`.
    fn merge_symmetry_axis(&self, a1: Id<GNode>, a2: Id<GNode>) -> bool {
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        for h in self.active_stack(a1, SYMMETRY) {
            let partner = class(self.star_partner(h));
            if !(partner > 0 && partner == class(a2)) {
                continue;
            }
            let axis = self.star_axis(self.bonds[h].d_node);
            if self.geometry(axis).kind != GeometryKind::LINE {
                continue;
            }
            for t in self.active_stack(axis, ConstraintKind::COINCIDENT) {
                let q = self.other_node(t);
                let q_class = class(q);
                if self.geometry(q).kind != GeometryKind::POINT
                    || (q_class > 0 && (q_class == class(a1) || q_class == class(a2)))
                {
                    continue;
                }
                for n in self.stack_concentric_active(q).into_iter().rev() {
                    if self.circle_with_fixed_radius_bond(n) && self.measured_tangent_line(n, axis, [a1, a2]) {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// The test of a circle N of [`Self::merge_symmetry_axis`] (decompiled lines 580 to 605): N is a circle with a
    /// radius bond among the first bonds of its list +176 (the count +16, more than 0) whose r node gives `false` for
    /// slot 129 (`system(false)`, [`Self::r_system`]). O(r).
    fn circle_with_fixed_radius_bond(&self, n: Id<GNode>) -> bool {
        if !is_circle(self.geometry(n).kind) {
            return false;
        }
        let node = &self.g_nodes[n];
        let Some(list) = node.radius_bonds else {
            return false;
        };
        let count = usize::try_from(node.radius_bond_counts.0[0]).unwrap_or(0);
        nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
            .into_iter()
            .take(count)
            .any(|hr| !self.r_system(self.radius_bonds[hr].r_node))
    }

    /// The walk of the TANGENT lines of a circle N of [`Self::merge_symmetry_axis`] (decompiled lines 606 to 663).
    /// O(b²).
    fn measured_tangent_line(&self, n: Id<GNode>, axis: Id<GNode>, points: [Id<GNode>; 2]) -> bool {
        for u in self.active_stack(n, ConstraintKind::TANGENT) {
            let l = self.other_node(u);
            if self.geometry(l).kind != GeometryKind::LINE || !self.g_parallel(l, axis) {
                continue;
            }
            for v in self.active_stack(l, ConstraintKind::DISTANCE) {
                let d = self.bonds[v].d_node;
                if self.an_internal_equal_distance(d)
                    || self.d_directed(d)
                    || self.v_variable_g(crate::system::nodes::VNode::D(d)).is_some()
                {
                    continue;
                }
                let m = self.other_node(v);
                if self.geometry(m).kind == GeometryKind::LINE
                    && self.g_parallel(m, axis)
                    && points.iter().any(|&a| self.coincident_to(m, a))
                {
                    return true;
                }
            }
        }
        false
    }

    /// The last step of [`Self::allowed_merge`] (decompiled lines 307 to 499). The result of `allowed_merge`. O(b²)
    /// plus the walks.
    ///
    /// F1 gets each line of `store_all_active(a1, DISTANCE, COINCIDENT)` (from the top) with no flag and with
    /// [`Self::line_fixed_by_constraints`]. Each line in F1 gets the flag on its identicals
    /// (`set_flag_on_identicals`). With F1 empty, the result is `true`. Else F2 gets the lines of `a2` in the same
    /// way, with the same flag. The result is `false` if a line of F1 is `parallel` to a line of F2, else `true`.
    fn merge_fixed_parallel_lines(&self, a1: Id<GNode>, a2: Id<GNode>) -> bool {
        let mut flagged = HashSet::new();
        let first = self.fixed_lines_of(a1, &mut flagged);
        if first.is_empty() {
            return true;
        }
        let second = self.fixed_lines_of(a2, &mut flagged);
        !first.iter().any(|&f1| second.iter().any(|&f2| self.g_parallel(f1, f2)))
    }

    /// The lines of `store_all_active(g, DISTANCE, COINCIDENT)` (0x5eaf30, from the top) with no flag of `flagged`
    /// and with [`Self::line_fixed_by_constraints`], in the read order of the stack of the original. Each such line
    /// flags its identicals. O(n + b).
    fn fixed_lines_of(&self, g: Id<GNode>, flagged: &mut HashSet<Id<GNode>>) -> Vec<Id<GNode>> {
        let mut stack = Vec::new();
        self.store_active_of_two_kinds(
            g,
            [ConstraintKind::DISTANCE, ConstraintKind::COINCIDENT],
            None,
            &mut stack,
        );
        let mut lines = Vec::new();
        for h in stack.into_iter().rev() {
            let n = self.other_node(h);
            if flagged.contains(&n) || self.geometry(n).kind != GeometryKind::LINE || !self.line_fixed_by_constraints(n)
            {
                continue;
            }
            lines.push(n);
            self.flag_active_identicals(n, flagged);
        }
        // The pushes go onto the top of the stack, and the original reads it from the top.
        lines.reverse();
        lines
    }

    /// The static `line_fixed_by_constraints(L)` (0x602890). O(n + b).
    ///
    /// `true` for a fixed line (+140 is 0) and for [`Self::identical_or_line_positioned_to_fixed`]. Else, with S the
    /// stack of `store_all_active(L, COINCIDENT)` (from the top): an empty S gives `false`. With a fixed direction
    /// (`fixed_direction`), a fixed point or line of S gives `true`. Else a fixed line of S gives `true`, and two
    /// fixed points of S in two identity classes (the class of the first 0 or less, or not the class of the second)
    /// give `true`.
    fn line_fixed_by_constraints(&self, l: Id<GNode>) -> bool {
        if self.g_nodes[l].fixed.0 == 0 || self.identical_or_line_positioned_to_fixed(l) {
            return true;
        }
        let direction = self.fixed_direction(l).is_some();
        let stack = self.active_stack(l, ConstraintKind::COINCIDENT);
        if direction {
            return stack.into_iter().any(|h| {
                let n = self.other_node(h);
                self.g_nodes[n].fixed.0 == 0 && self.geometry(n).kind.0 < 2
            });
        }
        let mut point: Option<Id<GNode>> = None;
        for h in stack {
            let n = self.other_node(h);
            if self.g_nodes[n].fixed.0 != 0 {
                continue;
            }
            match self.geometry(n).kind.0 {
                0 => {}
                1 => return true,
                _ => continue,
            }
            if let Some(first) = point {
                let class = self.g_nodes[first].identity_class;
                if class <= 0 || self.g_nodes[n].identity_class != class {
                    return true;
                }
            }
            point = Some(n);
        }
        false
    }

    /// `DCM2_g_node::angle_bond_to(a1, null)` (0x5e7bf0) of `g`: a bond of the first bonds of the list +168 (the
    /// count +16) whose d node gives slot 204 (`angle(false)`) and whose other node is `a1`. O(b).
    fn angle_bond_to(&self, g: Id<GNode>, a1: Id<GNode>) -> bool {
        self.active_bonds(g)
            .into_iter()
            .any(|h| self.slot_204_angle(self.bonds[h].d_node) && self.other_node(h) == a1)
    }

    /// `DCM2_g_node_util::distanced(a1, a2)` (0x603cf0). O(b²) plus the walks of `distanced_from`.
    ///
    /// 1. `false` if the two nodes are not points, or if they have one identity class (+144, more than 0).
    /// 2. `true` if `a1` has a DISTANCE to `a2` (`constrained_directly_to(DISTANCE, a2, false)`).
    /// 3. With COINCIDENT bonds of the two: for each line L1 of `store_all_active(a1, COINCIDENT)` and each line L2 of
    ///    `store_all_active(a2, COINCIDENT)` (from the top) in a different identity class: `true` if
    ///    `distanced_from(L1, L2)`, or if the two are fixed (+140 is 0) and `parallel`.
    /// 4. If the two have one set of the type 10 (`my_set(true)`), `true` if the length of the difference of their
    ///    positions (slot 169) is more than the linear resolution (`comisd` with `ja`). Else `false`.
    pub(crate) fn util_distanced(&self, a1: Id<GNode>, a2: Id<GNode>) -> bool {
        if self.geometry(a1).kind.0 != 0 && self.geometry(a2).kind.0 != 0 {
            return false;
        }
        let class = self.g_nodes[a1].identity_class;
        if class > 0 && self.g_nodes[a2].identity_class == class {
            return false;
        }
        if self
            .constrained_directly_to(a1, ConstraintKind::DISTANCE, a2, false)
            .is_some()
        {
            return true;
        }
        let first = self.active_stack(a1, ConstraintKind::COINCIDENT);
        if !first.is_empty() {
            let second = self.active_stack(a2, ConstraintKind::COINCIDENT);
            for &h in &first {
                let l1 = self.other_node(h);
                if self.geometry(l1).kind != GeometryKind::LINE {
                    continue;
                }
                for &k in &second {
                    let l2 = self.other_node(k);
                    if self.geometry(l2).kind != GeometryKind::LINE {
                        continue;
                    }
                    let c1 = self.g_nodes[l1].identity_class;
                    if c1 > 0 && c1 == self.g_nodes[l2].identity_class {
                        continue;
                    }
                    if self.distanced_from(l1, l2, None)
                        || (self.g_nodes[l1].fixed.0 == 0 && self.g_nodes[l2].fixed.0 == 0 && self.g_parallel(l2, l1))
                    {
                        return true;
                    }
                }
            }
        }
        let set_of = |g: Id<GNode>| self.my_set(g).filter(|&s| self.geometry(s).kind.0 == SET);
        let set = set_of(a1);
        if set.is_none() || set != set_of(a2) {
            return false;
        }
        let view = self.bond_globals().view;
        let difference = self.bond_geometry(a2).value(&view) - self.bond_geometry(a1).value(&view);
        difference.length().abs() > self.globals.resolutions.linear
    }

    /// `DCM2_g_node_util::stack_concentric` (the static 0x602eb0 with the third argument `true`): the nodes that a
    /// chain of active CONCENTRIC bonds connects to `g`, in the push sequence (`g` is at the bottom). Each step flags
    /// its node and the identicals of the node, and pushes the node. Then the bonds of `store_all_active(node,
    /// CONCENTRIC)` are popped one at a time from the top: the other node of each bond gets the same step if it has
    /// no flag at the pop. O(n·b).
    pub(in crate::system) fn stack_concentric_active(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let mut flag = HashSet::new();
        let mut out = Vec::new();
        self.stack_concentric_active_step(g, &mut flag, &mut out);
        out
    }

    /// One step of [`Self::stack_concentric_active`]. O(n·b).
    fn stack_concentric_active_step(&self, g: Id<GNode>, flag: &mut HashSet<Id<GNode>>, out: &mut Vec<Id<GNode>>) {
        self.flag_active_identicals(g, flag);
        out.push(g);
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::CONCENTRIC, None, &mut bonds);
        while let Some(h) = bonds.pop() {
            let other = self.other_node(h);
            if !flag.contains(&other) {
                self.stack_concentric_active_step(other, flag, out);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};

    /// The points 1 and 2 and the circles 3 and 4, with no constraint. Return the system and the four nodes.
    fn figure() -> (System<TestApp>, [Id<GNode>; 4]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        app.shapes.insert(3, Shape::Circle([0.0, 0.0], 1.0));
        app.shapes.insert(4, Shape::Circle([1.0, 0.0], 1.0));
        app.dimensions.insert(10, (DType::Distance, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let nodes = [1, 2, 3, 4].map(|id| s.add_g(AppPtr::from_addr(id)).expect("a geometry"));
        (s, nodes)
    }

    /// Two free points with no constraint can merge.
    #[test]
    fn two_free_points_can_merge() {
        let (s, [a, b, c, w]) = figure();
        assert!(s.allowed_merge(a, b, c, w));
        assert!(!s.util_distanced(a, b));
    }

    /// A DISTANCE between the two points forbids the merge.
    #[test]
    fn a_distance_between_the_points_forbids_the_merge() {
        let (mut s, [a, b, c, w]) = figure();
        let d = s.add_d(AppPtr::from_addr(10), a, b).expect("a DISTANCE");
        s.activate(d);
        assert!(s.util_distanced(a, b));
        assert!(!s.allowed_merge(a, b, c, w));
    }
}
