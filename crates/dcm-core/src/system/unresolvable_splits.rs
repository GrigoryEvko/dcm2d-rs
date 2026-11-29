//! `DCM2_mark_unresolvable_splits(unknown_list)` (0x6b1e30, decompiled line 1652 of `prune_overconstrained`): the
//! marks of the nodes that a fixed line or a fixed circle splits in a way that no resolve can solve.
//!
//! The walk goes from the head of the list and acts only on fixed nodes: a circle (the types 2 and 12) gets
//! `mark_unresolvable_splits_case_1` (0x6afd70), and a line gets `mark_unresolvable_splits_case_2` (0x6b0200). A mark
//! is slot 29 (`set_status(2, false)`) of a node.
//!
//! The case 2 reads the lines through `DCM2_geometries_parallel` and `DCM2_geometry::identical`, thus a part child
//! with no cache calls the application. Measured with `gdb` in the generated models of the seeds 309, 375, 399, 696,
//! and 902 (the profile `cad`): the first read of `prune_overconstrained` (0x646492) that the port did not make was the
//! direction of a fixed line in `DCM2_geometries_parallel` (0x5c0112 and 0x5c012c) of the case 2.

use dcm_frustum::app::Application;

use super::nodes::{FixedState, GNode};
use super::{Partition, System};
use crate::construct::identical::identical;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::failure::rig::geometries_parallel;

/// The status of a mark: the argument of slot 29 (`set_status(2, false)`)
const UNRESOLVABLE_SPLIT: i32 = 2;

impl<F: Application> System<F> {
    /// `DCM2_mark_unresolvable_splits(L)` (0x6b1e30) on the unknown list of `p`. O(n · b²).
    ///
    /// # Panics
    ///
    /// For a mark of the case 1: the marks of the d node stack of `angle_to_fixed` are not ported (task K.3).
    pub fn mark_unresolvable_splits(&mut self, p: Id<Partition>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if self.g_nodes[g].fixed != FixedState::FIXED {
                continue;
            }
            match self.geometry(g).kind {
                GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => self.mark_unresolvable_splits_case_1(g),
                GeometryKind::LINE => self.mark_unresolvable_splits_case_2(g),
                _ => {}
            }
        }
    }

    /// `mark_unresolvable_splits_case_1(C)` (0x6afd70) for a fixed circle C. O(b²).
    ///
    /// With an active TANGENT of C, each active COINCIDENT of C to a point P with a fixed set F
    /// ([`Self::fixed_set_node`]) at a distance L or more from the centre (u = F − c) tests each line T of a TANGENT
    /// of C that is not fixed: T must be coincident to F (`coincident_to`), and `angle_to_fixed(T)` must give a line A
    /// that is parallel or perpendicular to T (the parallel classes). Then the function reads the direction d of A
    /// (slot 172 with `(true, true)`). A parallel with |u · d| < L, or a perpendicular with |u × d| < L, gives no mark.
    ///
    /// # Panics
    ///
    /// For a mark: the marks go to T and to each d node of the walk of `angle_to_fixed` (its d node stack), which the
    /// port does not keep (task K.3).
    fn mark_unresolvable_splits_case_1(&self, c: Id<GNode>) {
        let tangents = self.active_stack(c, ConstraintKind::TANGENT);
        if tangents.is_empty() {
            return;
        }
        let view = self.bond_globals().view;
        let linear = self.globals.resolutions.linear;
        for h in self.active_stack(c, ConstraintKind::COINCIDENT) {
            let point = self.other_node(h);
            if self.geometry(point).kind != GeometryKind::POINT {
                continue;
            }
            let Some(fixed) = self.fixed_set_node(point, None) else {
                continue;
            };
            let position = self.bond_geometry(fixed).value(&view);
            let Some(GeometryValue::Circle { centre, .. }) = self.read_value(c) else {
                unreachable!("a circle has the value of a circle")
            };
            let u = position - centre;
            if linear > u.length() {
                continue;
            }
            for &t in &tangents {
                let line = self.other_node(t);
                if self.geometry(line).kind != GeometryKind::LINE
                    || self.g_nodes[line].fixed == FixedState::FIXED
                    || !self.coincident_to(line, fixed)
                {
                    continue;
                }
                let Some(angle) = self.angle_to_fixed(line) else {
                    continue;
                };
                let parallel = self.same_parallel_class(angle, line);
                if !parallel && !self.perpendicular(angle, line) {
                    continue;
                }
                let d = self.bond_geometry(angle).direction(&view);
                let near = if parallel { u.dot(d) } else { u.cross(d) };
                if linear > near.abs() {
                    continue;
                }
                panic!(
                    "the marks of mark_unresolvable_splits_case_1 (0x6afd70) on the d node stack of \
                     DCM2_g_node::angle_to_fixed are not ported: task K.3"
                );
            }
        }
    }

    /// `mark_unresolvable_splits_case_2(L)` (0x6b0200) for a fixed line L. O(b²).
    ///
    /// For each active COINCIDENT h of L (`store_all_active(6)`, from the top of the stack) to a point P that is not
    /// fixed, and each active COINCIDENT k of P to a line M that is not in the identity class of L (+144 more than 0)
    /// and has a fixed set F: if `DCM2_geometries_parallel(L, F)` (the direction of F, then the direction of L) and
    /// not `DCM2_geometry::identical(L, F, false)`, then P, the d node of h, and the d node of k get the mark.
    fn mark_unresolvable_splits_case_2(&mut self, l: Id<GNode>) {
        let view = self.bond_globals().view;
        let (linear, angular) = (self.globals.resolutions.linear, self.globals.resolutions.angular);
        let class = self.g_nodes[l].identity_class;
        let mut marks = Vec::new();
        for h in self.active_stack(l, ConstraintKind::COINCIDENT) {
            let point = self.other_node(h);
            if self.geometry(point).kind != GeometryKind::POINT || self.g_nodes[point].fixed == FixedState::FIXED {
                continue;
            }
            for k in self.active_stack(point, ConstraintKind::COINCIDENT) {
                let m = self.other_node(k);
                if self.geometry(m).kind != GeometryKind::LINE
                    || (self.g_nodes[m].identity_class > 0 && self.g_nodes[m].identity_class == class)
                {
                    continue;
                }
                let Some(fixed) = self.fixed_set_node(m, None) else {
                    continue;
                };
                let (gl, gf) = (self.bond_geometry(l), self.bond_geometry(fixed));
                if geometries_parallel(&gl, &gf, angular, &view) && !identical(&gl, &gf, linear, angular, false, &view)
                {
                    marks.push((point, self.bonds[h].d_node, self.bonds[k].d_node));
                }
            }
        }
        for (point, d1, d2) in marks {
            self.set_node_status(point, UNRESOLVABLE_SPLIT);
            self.set_d_status(d1, UNRESOLVABLE_SPLIT);
            self.set_d_status(d2, UNRESOLVABLE_SPLIT);
        }
    }
}
