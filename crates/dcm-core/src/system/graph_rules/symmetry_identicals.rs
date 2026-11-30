//! The rules of a symmetry star d node (the type 40) in the static `strip_zero_triangles` (0xa288e0) of
//! `DCM2_strip_zero_triangles` (0xa3dc60, decompiled line 969 of `prune_overconstrained`):
//! `DCM2_imply_symmetry_identicals` (0xa63980) and `DCM2_symmetry_triangle` (0xa63fd0).
//!
//! # The measured paths (`gdb` in 172 generated CAD models with SYMMETRIC constraints)
//!
//! No rule acts in the 48 models that agree. In 21 of the 44 models that differ, and in most models of the stops
//! of the prune of a symmetric repeat and of the symmetry stars, a rule acts:
//!
//! - `DCM2_self_symmetry_identical::process` (0xa637e0) for a geometry that is symmetric to itself about the axis
//!   (11 models): the IDENTICAL of the two ends, then the prune of the whole star (`DCM2_rigid_star_node::prune_whole`,
//!   0x931c50) with the status 15. Nearly each call goes to `DCM2_self_symmetry_alignment::alignment` (0xa635d0),
//!   which has no port.
//! - The PARALLEL of an end and the axis (9 models), then `DCM2_imply_symmetry_identicals_alignments` (0x267810).
//!   In the measured calls the SYMMETRIC d node has no specified alignment, thus that function returns 0.
//! - `DCM2_symmetry_triangle` (one model, the seed 2426): an IDENTICAL of two lines perpendicular to the axis.
//!
//! In the CAD model of the seed 18310, the PARALLEL of the line 50 and the axis 44 puts the line 50 into the parallel
//! class of the linear pattern. Thus the pin prune flags the line as self patterned, the keys of the heap of
//! `DCM2_prune_simple_constraints` (0x7e9c80) change, and the prune of a symmetric repeat prunes the COINCIDENT d
//! nodes of the application 52 and 53, and not 6 and 8.

use dcm_frustum::app::Application;

use crate::model::NodeStatus;
use crate::model::arena::Id;
use crate::model::dimension::flags::ALIGNMENT_SPECIFIED;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::NodeList;
use crate::system::nodes::{DNode, GNode};
use crate::system::type_classes::GComp;
use crate::system::{Partition, System};

/// The type 40: a star d node of a symmetry star.
const SYMMETRY_STAR_D: ConstraintKind = ConstraintKind(40);

impl<F: Application> System<F> {
    /// The case 40 of `strip_zero_triangles` (0xa288e0, decompiled lines 62 to 67) for the symmetry star d node `d`
    /// with an active first bond: `DCM2_imply_symmetry_identicals(d, g, partner, system_dimension_list)` with g the
    /// node of the first bond and partner its star partner (slot 277), then `DCM2_symmetry_triangle` if the first bond
    /// is still active. The result is the count that the rules add. O(b) for the bonds of the ends.
    ///
    /// # Panics
    ///
    /// As [`Self::imply_symmetry_identicals`] and [`Self::guard_symmetry_triangle`].
    pub(crate) fn symmetry_star_zero_triangles(&mut self, d: Id<DNode>, system: Id<NodeList<DNode>>) -> i32 {
        debug_assert_eq!(self.d_nodes[d].kind, SYMMETRY_STAR_D);
        let h1 = self.d_nodes[d].bonds[0];
        let g = self.bonds[h1].g_node;
        let partner = self.star_partner(h1);
        let mut count = i32::from(self.imply_symmetry_identicals(d, g, partner, system));
        if !self.bonds[h1].passive {
            count += self.guard_symmetry_triangle(d);
        }
        count
    }

    /// `DCM2_imply_symmetry_identicals(d, a2, a3, list)` (0xa63980): `a2` and `a3` are the two ends of the symmetry
    /// star of `d`, and A is its axis (slot 287). O(b) for the bonds of the ends, plus the makes.
    ///
    /// 1. If `a2` or `a3` is symmetric to itself about A (`self_symmetric(A, false, null)`), the result is
    ///    [`Self::self_symmetry_identical`].
    /// 2. The result is `false` if `a2` is not angular (`an_angular_geometry(true)`).
    /// 3. If `a2` and `a3` have one identity class (+144, more than 0), `a2` is a line parallel to A,
    ///    `allowed_implication(a2, A)`, and `causes_tc_contradiction(a2, A, IDENTICAL)` is `false`: the IDENTICAL of
    ///    `a2` and A (`make_constraint`, 0x5f12d0), the constraint loop "DCM2_imply_symmetry_identicals", and the prune
    ///    of the star with the status 15 (slot 58). The result is `true`.
    /// 4. If `a2` is not parallel to `a3`: the PARALLEL of the end that is not parallel to A and A (refer to
    ///    [`Self::imply_symmetric_parallel`]), then [`Self::imply_symmetry_identicals_alignments`], and the result is
    ///    `true`. With no end parallel to A, or if a test of the make is `false`, the result is `false`.
    /// 5. Else the result is `false` if `a2` is not parallel to A, and else the result of
    ///    [`Self::imply_symmetry_identicals_alignments`].
    ///
    /// # Panics
    ///
    /// As [`Self::self_symmetry_identical`], [`Self::imply_symmetric_parallel`], and
    /// [`Self::imply_symmetry_identicals_alignments`], and for the type classes of a partition with types tables that
    /// are not complete.
    pub(crate) fn imply_symmetry_identicals(
        &mut self,
        d: Id<DNode>,
        a2: Id<GNode>,
        a3: Id<GNode>,
        system: Id<NodeList<DNode>>,
    ) -> bool {
        let axis = self.star_axis(d);
        let class = self.g_nodes[a2].identity_class;
        let one_class = class > 0 && self.g_nodes[a3].identity_class == class;
        if self.self_symmetric_with(a2, axis, false) || self.self_symmetric_with(a3, axis, false) {
            return self.self_symmetry_identical(d, a2, a3, system);
        }
        if !self.an_angular_geometry_strict(a2) {
            return false;
        }
        let p = self.partition_of_d(d);
        if one_class
            && self.g_parallel(a2, axis)
            && self.geometry(a2).kind == GeometryKind::LINE
            && self.allowed_implication(a2, axis)
        {
            let tt = self.active_tt(p);
            if !self.causes_identical_contradiction(a2, axis, tt) {
                let new = self.make_identical(p, a2, axis, system);
                if self.collect_constraint_loops(p, 0) {
                    let mut members = vec![d];
                    members.extend(self.equivalence_path(a2, axis, GComp::DIRECTION));
                    members.push(new);
                    self.partitions[p].plan.symmetry_identical_loops.push(members);
                }
                self.prune_symmetry_star_d(d);
                return true;
            }
        }
        if !self.g_parallel(a2, a3) {
            let made = if self.g_parallel(a2, axis) {
                self.imply_symmetric_parallel(d, [a2, a3], axis, system)
            } else if self.g_parallel(a3, axis) {
                self.imply_symmetric_parallel(d, [a3, a2], axis, system)
            } else {
                false
            };
            if !made {
                return false;
            }
            let _ = self.imply_symmetry_identicals_alignments(d);
            return true;
        }
        self.g_parallel(a2, axis) && self.imply_symmetry_identicals_alignments(d)
    }

    /// The PARALLEL of step 4 of [`Self::imply_symmetry_identicals`] (decompiled lines 112 to 175): `parallel` is the
    /// end that is parallel to the axis A, and `other` the other end. The result is `false` with no make if `parallel`
    /// is not fixed (+140 is not 0) and `other` is a regenerated parametric, if `allowed_implication(other, A)` is
    /// `false`, if `causes_tc_contradiction(other, A, PARALLEL)` is `true`, or if `other` is perpendicular to A. O(b).
    ///
    /// Else `make_constraint(other, PARALLEL, A, list, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0): the d node
    /// at the head of the list with its alignment (slot 258) and its type classes (slot 210), then
    /// `update_parallel_class(A, class of other)`. With `collect_constraint_loops(0)`, the constraint loop
    /// "DCM2_imply_symmetry_identicals": `add` of the star, `add_path(parallel, A, 1)`, and the new d node.
    ///
    /// # Panics
    ///
    /// For a new d node that counts as alignment specified (`process_new_constraint`, 0x85d640), and for the type
    /// classes of a partition with types tables that are not complete.
    fn imply_symmetric_parallel(
        &mut self,
        d: Id<DNode>,
        [parallel, other]: [Id<GNode>; 2],
        axis: Id<GNode>,
        system: Id<NodeList<DNode>>,
    ) -> bool {
        let p = self.partition_of_d(d);
        if (self.g_nodes[parallel].fixed.0 != 0 && self.a_regenerated_parametric(other, false))
            || !self.allowed_implication(other, axis)
            || self.causes_parallel_contradiction(p, other, axis)
            || self.perpendicular(other, axis)
        {
            return false;
        }
        let new = self.make_unpruned_constraint(other, axis, ConstraintKind::PARALLEL, system);
        self.set_alignment(new);
        assert!(
            !self.count_as_alignment_specified(new),
            "process_new_constraint (0x85d640) of the PARALLEL of DCM2_imply_symmetry_identicals (0xa63980) comes with \
             task B.4"
        );
        self.update_type_classes_of_new_d(p, new);
        let class = self.g_nodes[other].classes[0];
        self.update_parallel_class(p, axis, class);
        if self.collect_constraint_loops(p, 0) {
            let mut members = vec![d];
            members.extend(self.equivalence_path(parallel, axis, GComp::DIRECTION));
            members.push(new);
            self.partitions[p].plan.symmetry_identical_loops.push(members);
        }
        true
    }

    /// `DCM2_self_symmetry_identical::process(d, a2, a3, list)` (0xa637e0) with the aligner of `create_aligner`
    /// (0xa62d40). The result is `true` unless `a2` and `a3` have one identity class or the IDENTICAL causes a
    /// contradiction. O(b) for the bonds of the ends, plus the make.
    ///
    /// 1. If `a2` and `a3` have one identity class (+144, more than 0): the prune of the star with the status 15
    ///    (slot 58, [`Self::prune_symmetry_star_d`]), and the result is `false`.
    /// 2. If `causes_tc_contradiction(a2, a3, IDENTICAL)` is `true`, the result is `false` with no other step.
    /// 3. If `allowed_implication(a2, a3)`: the IDENTICAL of `a2` and `a3` with the alignment `NOT_SPECIFIED`
    ///    (`make_constraint`, 0x5f12d0), and with `collect_constraint_loops(0)` the constraint loop
    ///    "DCM2_self_symmetry_identical::process" of the star and the new d node.
    /// 4. The prune of the star with the status 15.
    ///
    /// The aligner exists for two lines with one of them parallel or perpendicular to the axis. For a directed `a2`
    /// with an aligner, `relative_alignment_sign(a2, a3)` (0x3b98b0) 0 gives the alignment of
    /// `DCM2_self_symmetry_alignment::alignment` (0xa635d0).
    ///
    /// # Panics
    ///
    /// For a directed `a2` with an aligner: `relative_alignment_sign` and `DCM2_self_symmetry_alignment::alignment`
    /// come with task B.4. Also as [`Self::prune_symmetry_star_d`], and for the type classes of a partition with
    /// types tables that are not complete.
    fn self_symmetry_identical(
        &mut self,
        d: Id<DNode>,
        a2: Id<GNode>,
        a3: Id<GNode>,
        system: Id<NodeList<DNode>>,
    ) -> bool {
        let axis = self.star_axis(d);
        let lines = self.geometry(a2).kind == GeometryKind::LINE && self.geometry(a3).kind == GeometryKind::LINE;
        let aligner = lines
            && (self.g_parallel(a2, axis)
                || self.g_parallel(a3, axis)
                || self.perpendicular(a2, axis)
                || self.perpendicular(a3, axis));
        let class = self.g_nodes[a2].identity_class;
        if class > 0 && self.g_nodes[a3].identity_class == class {
            self.prune_symmetry_star_d(d);
            return false;
        }
        let p = self.partition_of_d(d);
        let tt = self.active_tt(p);
        if self.causes_identical_contradiction(a2, a3, tt) {
            return false;
        }
        if self.allowed_implication(a2, a3) {
            assert!(
                !(self.directed(a2) && aligner),
                "relative_alignment_sign (0x3b98b0) and DCM2_self_symmetry_alignment::alignment (0xa635d0) of \
                 DCM2_self_symmetry_identical::process come with task B.4"
            );
            let new = self.make_identical(p, a2, a3, system);
            if self.collect_constraint_loops(p, 0) {
                self.partitions[p].plan.symmetry_identical_loops.push(vec![d, new]);
            }
        }
        self.prune_symmetry_star_d(d);
        true
    }

    /// `DCM2_imply_symmetry_identicals_alignments(d)` (0x267810) of the symmetry star d node `d`. S is the SYMMETRIC
    /// d node of the star (+560), with the ends g1 and g2 of its first bond and its pair. O(1).
    ///
    /// 1. The result is `false` if g1 is not a line or an ellipse (the type without bit 1 is 1).
    /// 2. If the pp alignment classes (+164) of g1 and g2 have one global part (`DCM2_pp_al_global_part`, the class
    ///    without the two low bits, not 0): the result is `false`. With a specified alignment of S (the dimension flag
    ///    0x40), the original first compares the rotation of the two classes with slot 184 of S.
    /// 3. Else the result is `false` if S has no specified alignment. Else the PARALLEL of g1 and g2 with the
    ///    alignment of slot 184.
    ///
    /// # Panics
    ///
    /// For a SYMMETRIC d node with a specified alignment: slot 184, `set_symmetry_not_resolvable`, and the aligned
    /// PARALLEL come with task B.4.
    fn imply_symmetry_identicals_alignments(&self, d: Id<DNode>) -> bool {
        let star = self
            .symmetry_star_of_d(d)
            .expect("a d node of the type 40 is a star d node of a symmetry star");
        let origin = self.g_nodes[star]
            .star
            .as_ref()
            .expect("a star g node has its data")
            .origin;
        let h1 = self.d_nodes[origin].bonds[0];
        let g1 = self.bonds[h1].g_node;
        if self.geometry(g1).kind.0 & !2 != 1 {
            return false;
        }
        assert!(
            self.d_nodes[origin].data.flags & ALIGNMENT_SPECIFIED == 0,
            "DCM2_imply_symmetry_identicals_alignments (0x267810) of a SYMMETRIC with a specified alignment comes with \
             task B.4"
        );
        false
    }

    /// The guard of `DCM2_symmetry_triangle(d, list)` (0xa63fd0) of the symmetry star d node `d` with the axis A and
    /// the ends g (the first bond) and its partner G. The result is 0. O(b²) in the bonds of the two ends.
    ///
    /// The function returns 0 if g and G have one identity class. Else for each active bond of g
    /// (`store_all_active`) of the types 2, 6, or 7 to a line X with no identity class of G, and each active bond of G
    /// of the same type to a line Y: if X and Y are not in the identity class of A, not in one identity class, and
    /// `allowed_implication(X, Y)` is `true`, `distanced(X, Y)` is `false`, X and Y are perpendicular to A, and
    /// `DCM2_sym_top_triangle` gives `true`, the function makes the IDENTICAL of X and Y.
    ///
    /// # Panics
    ///
    /// For X and Y that pass the tests other than `distanced` and `DCM2_sym_top_triangle` (task B.4). The tests do not
    /// change the graph, thus the guard stops for each pair where the original can act.
    fn guard_symmetry_triangle(&self, d: Id<DNode>) -> i32 {
        let axis = self.star_axis(d);
        let h1 = self.d_nodes[d].bonds[0];
        let g = self.bonds[h1].g_node;
        let partner = self.star_partner(h1);
        let class = |x: Id<GNode>| self.g_nodes[x].identity_class;
        if class(g) > 0 && class(partner) == class(g) {
            return 0;
        }
        let line = |x: Id<GNode>| self.geometry(x).kind == GeometryKind::LINE;
        let (mut first, mut second) = (Vec::new(), Vec::new());
        self.store_active_bonds(g, None, &mut first);
        self.store_active_bonds(partner, None, &mut second);
        for &h in &first {
            let kind = self.d_nodes[self.bonds[h].d_node].kind.0;
            if !matches!(kind, 2 | 6 | 7) {
                continue;
            }
            let x = self.other_node(h);
            if (class(x) > 0 && class(partner) == class(x)) || !line(x) {
                continue;
            }
            for &k in &second {
                if self.d_nodes[self.bonds[k].d_node].kind.0 != kind {
                    continue;
                }
                let y = self.other_node(k);
                if !line(y) || (class(x) > 0 && class(x) == class(axis)) {
                    continue;
                }
                if class(y) > 0 && (class(axis) == class(y) || class(x) == class(y)) {
                    continue;
                }
                assert!(
                    !(self.allowed_implication(x, y) && self.perpendicular(axis, x) && self.perpendicular(axis, y)),
                    "DCM2_g_node::distanced and DCM2_sym_top_triangle of DCM2_symmetry_triangle (0xa63fd0) come with \
                     task B.4"
                );
            }
        }
        0
    }

    /// Slot 58 of the symmetry star d node `d` with the status 15: `DCM2_star_d_node::prune` (0x9caf90) calls slot
    /// 367 of its star, `DCM2_rigid_star_node::prune_whole` (0x931c50). O(1).
    ///
    /// `DCM2_star_node::prune_whole` (0x9cd370) gives `DCM2_d_node::prune` (0x4145f0) to the three star d nodes
    /// (+528, +536, +544) in this sequence. If a prune gives `false`, the d nodes of the earlier prunes get
    /// `DCM2_d_node::unprune` (0x413ab0), and the result is `false`. With the result `true`, the rigid star writes 0
    /// into its components (+552). Measured with `gdb` in the CAD model of the seed 301: the components are 3 before
    /// each call. The caller ignores the result.
    ///
    /// # Panics
    ///
    /// For a star d node with a helper object (+288) or a partition with t nodes (task B.4).
    fn prune_symmetry_star_d(&mut self, d: Id<DNode>) {
        let star = self
            .symmetry_star_of_d(d)
            .expect("a d node of the type 40 is a star d node of a symmetry star");
        let p = self.partition_of_d(d);
        assert!(
            !self.use_t_nodes(p),
            "DCM2_star_node::prune_whole (0x9cd370) with t nodes comes with task B.4"
        );
        let nodes = self.star_d_nodes(star);
        let mut done = Vec::new();
        for x in nodes {
            assert!(
                self.d_nodes[x].equal.is_none(),
                "DCM2_d_node::prune (0x4145f0) of a star d node with a helper object (+288) comes with task B.4"
            );
            if !self.prune_without_t_nodes(x, NodeStatus::Redundant) {
                for y in done {
                    self.unprune_d_node(y);
                }
                return;
            }
            done.push(x);
        }
        if let Some(rigid) = self.g_nodes[star].rigid_star.as_mut() {
            rigid.component = 0;
        }
    }

    /// `DCM2_g_node::an_angular_geometry(true)` (0x5913e0): `false` for a regenerated parametric
    /// (`a_regenerated_parametric(false)`) and for an offset curve (slot 12 of the node data, `offset_node`, is not
    /// null for the types 18 thru 21), else the bit of the type in 0x3D007A. O(1).
    pub(super) fn an_angular_geometry_strict(&self, g: Id<GNode>) -> bool {
        if self.a_regenerated_parametric(g, false) || matches!(self.geometry(g).kind.0, 18..=21) {
            return false;
        }
        self.an_angular_geometry(g)
    }

    /// `DCM2_g_node::causes_tc_contradiction(a1, PARALLEL)` (0x5e6ac0) of `g`: with the direction classes of the two
    /// nodes (`direction_class`, 0xb37320) in the active types tables of `p`, the result is `!can_be_merged` (slot
    /// 36). With no direction class of one node, the result is `false`. O(m) in the items of the classes.
    ///
    /// # Panics
    ///
    /// For types tables that are not complete, and for the errors of slot 36 (task B.5).
    fn causes_parallel_contradiction(&mut self, p: Id<Partition>, g: Id<GNode>, a1: Id<GNode>) -> bool {
        let tt = self.active_tt(p);
        let this = self.type_classes.type_class(g, GComp::DIRECTION, tt);
        let other = self.type_classes.type_class(a1, GComp::DIRECTION, tt);
        let (Some(this), Some(other)) = (this, other) else {
            return false;
        };
        !self
            .can_be_merged(this, other)
            .unwrap_or_else(|e| panic!("causes_tc_contradiction (0x5e6ac0) stops at {e}"))
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::SYMMETRY_STAR_D;
    use crate::model::NodeStatus;
    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::edit::status_slot;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// The points 1 and 2 symmetric about the line 3 (the x axis). The SYMMETRIC is active, thus each point has a
    /// star bond. The result also has the star d node of the point 1.
    fn mirror() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.5, 1.0]));
        s.app.shapes.insert(2, Shape::Point([0.5, -1.0]));
        s.app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.dimensions.insert(10, (DType::Symmetric, 0.0));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]).expect("a SYMMETRIC");
        s.activate(d);
        let stack = s.star_stack(g[0]);
        let star_d = s.bonds[stack[0]].d_node;
        assert_eq!(s.d_nodes[star_d].kind, SYMMETRY_STAR_D);
        (s, g, star_d)
    }

    /// The status of `d` in the apply state of the system. O(1).
    fn status(s: &System<TestApp>, d: Id<DNode>) -> i32 {
        s.d_nodes[d].s_status[status_slot(s.globals.apply_state.0)]
    }

    /// Two points are not angular geometries and not on the axis: no rule acts, and no d node is made.
    #[test]
    fn two_points_off_the_axis_give_no_identical() {
        let (mut s, g, star_d) = mirror();
        let main = s.main;
        let system = s.partitions[main].system_dimensions;
        let count = s.d_nodes.len();
        assert!(!s.imply_symmetry_identicals(star_d, g[0], g[1], system));
        assert_eq!(s.guard_symmetry_triangle(star_d), 0);
        assert!(!s.imply_symmetry_identicals_alignments(star_d));
        assert_eq!(s.d_nodes.len(), count);
        assert!(!s.bonds[s.d_nodes[star_d].bonds[0]].passive);
    }

    /// The prune of the whole star gives the status 15 to its three d nodes and writes 0 into the components.
    #[test]
    fn the_prune_of_a_star_d_node_prunes_the_whole_star() {
        let (mut s, _, star_d) = mirror();
        let star = s.symmetry_star_of_d(star_d).expect("a symmetry star");
        assert_eq!(s.g_nodes[star].rigid_star.map(|r| r.component), Some(3));
        s.prune_symmetry_star_d(star_d);
        for d in s.star_d_nodes(star) {
            assert_eq!(status(&s, d), NodeStatus::Redundant as i32);
            assert!(s.bonds[s.d_nodes[d].bonds[0]].passive);
        }
        assert_eq!(s.g_nodes[star].rigid_star.map(|r| r.component), Some(0));
    }

    /// A point on the axis is symmetric to itself. If its partner has the same identity class, the process prunes
    /// the whole star and gives `false`, with no new d node.
    #[test]
    fn a_self_symmetric_end_of_one_class_prunes_the_star() {
        let (mut s, g, star_d) = mirror();
        s.app.shapes.insert(1, Shape::Point([0.5, 0.0]));
        s.app.dimensions.insert(11, (DType::Coincident, 0.0));
        let on_axis = s.add_d(AppPtr::from_addr(11), g[0], g[2]).expect("a COINCIDENT");
        s.activate(on_axis);
        s.g_nodes[g[0]].identity_class = 4;
        s.g_nodes[g[1]].identity_class = 4;
        s.g_nodes[g[2]].identity_class = 5;
        let main = s.main;
        let system = s.partitions[main].system_dimensions;
        let count = s.d_nodes.len();
        assert!(s.self_symmetric_with(g[0], g[2], false));
        assert!(!s.imply_symmetry_identicals(star_d, g[0], g[1], system));
        assert_eq!(s.d_nodes.len(), count);
        assert_eq!(status(&s, star_d), NodeStatus::Redundant as i32);
    }
}
