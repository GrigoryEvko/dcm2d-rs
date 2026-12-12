//! The zero triangles of `prune_overconstrained` (0x644410): `DCM2_strip_zero_triangles` (0xa3dc60, decompiled line
//! 969) and the rule `DCM2_tan_tan_par_alignments` (0x267a60, line 608) of the pass after a start of the rules again.
//!
//! Measured with `gdb` in `x2_comsol_model2`: "d_fixed_ne" holds a between-fixed COINCIDENT of a fixed point and a
//! fixed internal line (no application pointer). The point also has a COINCIDENT of the application to a free line
//! that is parallel to the internal line (the parallel class +148). `zero_triangle` makes a COINCIDENT of the two
//! lines (the type 8 of `make_constraint` becomes 6) at the head of `system_dimension_list`, and prunes the COINCIDENT
//! of the application with the status 14. Thus the function gives `true`, and the rules start again.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::nodes::{Bond, DNode, GNode};
use super::patterns::internal_freedoms_can_be_merged;
use super::symmetric::{geometries_angle_symmetric_dir, geometries_symmetric};
use super::temp_move_transforms::TempMoveTransforms;
use super::type_classes::merge::IDENTICAL_GEOMETRIES_MARK;
use super::type_classes::{GComp, sub_class};
use super::{Partition, System};
use crate::branch::jbe;
use crate::measure::dimension_points::{HelpVector, gm_projected_point};
use crate::model::arena::Id;
use crate::model::dimension::flags;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::model::status::NodeStatus;

/// The bit 0 of d node +296: an identity.
pub(super) const D_IDENTITY: u32 = 1;
/// The bit 1 of d node +296: a d node between two fixed geometries.
pub(super) const D_BETWEEN_FIXED: u32 = 2;
/// The internal type 40: a star d node of a symmetry star.
const SYMMETRY_STAR_D: i32 = 40;
/// The index of the types table of the circles (the mask 514): the list +40 of `DCM2_types_tables`.
const CIRCLE_TABLE: usize = 3;

/// The stack of a point of `strip_zero_circle_line_point_triangle` (0xa3d260, decompiled line 248): 0 if the scalar
/// product of the unit vector from `centre` to `point` (`D3U_normalise`) and `direction` is less than 0, else 1. A NaN
/// gives 1. O(1).
fn intersection_side(centre: Vec2, point: Vec2, direction: Vec2) -> usize {
    if (point - centre).normalised().dot(direction) < 0.0 {
        0
    } else {
        1
    }
}

/// The end of a bond of a d node of `strip_zero_triangles`: the bond and its g node.
#[derive(Clone, Copy)]
struct End {
    /// The bond
    bond: Id<Bond>,
    /// The g node of the bond
    g: Id<GNode>,
}

impl<F: Application> System<F> {
    /// `DCM2_strip_zero_triangles(dimension_list, system_dimension_list, d_fixed_ne)` (0xa3dc60, decompiled line 969
    /// of `prune_overconstrained`). The result is `true` if a rule acts: the rules start again (`LABEL_335`). O(d) walks
    /// of [`Self::strip_zero_triangles_of`].
    ///
    /// The function walks "d_fixed_ne", then `dimension_list`, then `system_dimension_list`. Each walk puts its new
    /// d nodes into `system_dimension_list`. The result is `true` if one of the three walks gives `true`. Else it is
    /// the result of [`Self::strip_zero_circle_line_point_triangle`], which runs after the three walks in each case.
    pub(crate) fn strip_all_zero_triangles(&mut self, p: Id<Partition>, fixed_ne: Id<NodeList<DNode>>) -> bool {
        let (dimensions, system) = (self.partitions[p].dimensions, self.partitions[p].system_dimensions);
        let between_fixed = self.strip_zero_triangles_of(fixed_ne, system);
        let dimension = self.strip_zero_triangles_of(dimensions, system);
        let own = self.strip_zero_triangles_of(system, system);
        let circle_line_point = self.strip_zero_circle_line_point_triangle(p);
        between_fixed || dimension || own || circle_line_point
    }

    /// The static `strip_zero_triangles(list, system_dimension_list)` (0xa288e0): the rules of the zero triangles of
    /// each d node of `list` with an active first bond (+120, +52 is not 1). The result is `true` if a rule acts.
    /// O(d) rules.
    ///
    /// The walk does one abort test before each d node, also before a passive one, and an abort gives `false`. It
    /// reads the next d node after the rule, and it stops when the next d node is the head of the list. A rule puts its
    /// new d node at the head of `system_dimension_list`, thus a walk of that list does not see the new d node.
    ///
    /// | Type | Ends | Rule |
    /// |---|---|---|
    /// | 6 (COINCIDENT) | a point and a line | [`Self::zero_triangle`] on the bond of the point |
    /// | 7 (TANGENT) | a line and a circle | [`Self::zero_tangent_triangle`] on the bond of the circle |
    /// | 40 | | `DCM2_imply_symmetry_identicals` and `DCM2_symmetry_triangle`: refer to [`Self::symmetry_star_zero_triangles`] |
    /// | 42 | | `DCM2_pattern_identical`: refer to [`Self::guard_pattern_identical`] |
    ///
    /// # Panics
    ///
    /// As [`Self::zero_triangle`], [`Self::zero_tangent_triangle`], and [`Self::symmetry_star_zero_triangles`].
    pub(crate) fn strip_zero_triangles_of(&mut self, list: Id<NodeList<DNode>>, system: Id<NodeList<DNode>>) -> bool {
        let Some(mut d) = self.d_lists[list].head() else {
            return false;
        };
        let mut count = 0;
        loop {
            if self.user_abort(false) {
                return false;
            }
            let h1 = self.d_nodes[d].bonds[0];
            if !self.bonds[h1].passive {
                let h2 = self.bonds[h1].pair.expect("a bond of a d node has a pair");
                let (a, b) = (
                    End {
                        bond: h1,
                        g: self.bonds[h1].g_node,
                    },
                    End {
                        bond: h2,
                        g: self.bonds[h2].g_node,
                    },
                );
                count += self.zero_triangle_rule(d, a, b, system);
            }
            d = self.d_nodes[d]
                .links
                .next()
                .expect("a d node of a circular list has a next node");
            if self.d_lists[list].head() == Some(d) {
                return count > 0;
            }
        }
    }

    /// The rule of one d node of [`Self::strip_zero_triangles_of`], by its type and the types of its ends `a` (the
    /// bond +120) and `b`. The result is the count that the rule adds. O(1) plus the rule.
    fn zero_triangle_rule(&mut self, d: Id<DNode>, a: End, b: End, system: Id<NodeList<DNode>>) -> i32 {
        let kind = |s: &Self, g: Id<GNode>| s.geometry(g).kind.0;
        let (ka, kb) = (kind(self, a.g), kind(self, b.g));
        match self.d_nodes[d].kind.0 {
            6 if ka == 0 && kb == 1 => self.zero_triangle(a.bond, system),
            6 if ka == 1 && kb == 0 => self.zero_triangle(b.bond, system),
            7 if ka == 1 && matches!(kb, 2 | 12) => self.zero_tangent_triangle(b.bond, system),
            7 if matches!(ka, 2 | 12) && kb == 1 => self.zero_tangent_triangle(a.bond, system),
            SYMMETRY_STAR_D => self.symmetry_star_zero_triangles(d, system),
            _ => {
                self.guard_pattern_identical(d);
                0
            }
        }
    }

    /// The condition of the graph for an item of [`Self::strip_zero_circle_line_point_triangle`]: a point that joins
    /// the centre of a circle of the unknown list of `p` has an active COINCIDENT to a line. O(n + b).
    ///
    /// The walk starts at each circle. From a circle, it follows the active CONCENTRIC bonds and identities. From a
    /// point, it also follows the active COINCIDENT bonds to points. Interpretation from reading: the position class
    /// (512) of a circle holds the circle and the nodes that these bonds join to its centre. A COINCIDENT of a point
    /// and a circle puts the point on the circle, not on the centre. Thus, without such a point, the class has no
    /// COINCIDENT item to a line class.
    fn centre_point_on_line(&self, p: Id<Partition>) -> bool {
        let kind = |s: &Self, g: Id<GNode>| s.geometry(g).kind.0;
        let mut seen = std::collections::HashSet::new();
        let mut stack: Vec<Id<GNode>> = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown)
            .into_iter()
            .filter(|&g| matches!(kind(self, g), 2 | 12))
            .collect();
        while let Some(g) = stack.pop() {
            if !seen.insert(g) {
                continue;
            }
            let point = kind(self, g) == 0;
            for h in self.active_bonds(g) {
                let node = &self.d_nodes[self.bonds[h].d_node];
                let other = self.other_node(h);
                let coincident = node.kind == ConstraintKind::COINCIDENT;
                match kind(self, other) {
                    1 if point && coincident => return true,
                    0 | 2 | 12
                        if node.kind == ConstraintKind::CONCENTRIC
                            || node.flags & D_IDENTITY != 0
                            || (point && coincident && kind(self, other) == 0) =>
                    {
                        stack.push(other);
                    }
                    _ => {}
                }
            }
        }
        false
    }

    /// `zero_triangle(h, system_dimension_list)` (0xa261c0, static): the point P of the bond `h` has a COINCIDENT to
    /// the line L at the other end. For each other COINCIDENT of P to a line M that is parallel to L, the two lines are
    /// one line. The result is the count of the new COINCIDENT d nodes of L and M. O(b) for b bonds of P.
    ///
    /// The steps, measured with `gdb` in `x2_comsol_model2` where the scenario reaches them:
    ///
    /// 1. `my_set(L)`, then `store_all_active(6)` of P ([`Self::store_active_bonds_of_kind`]), read from the last
    ///    push. Then the position class of P (`point_class`, decompiled line 77), one time before the walk: a
    ///    contradiction gives 0.
    /// 2. Each bond of the stack that is not of the d node of `h`, to the node M: M is parallel to L (the class +148,
    ///    [`Self::g_parallel`]) and is a line. The identity class (+144) of M is 0 or less, or it is not the class of
    ///    L. One of the two lines is not fixed (+140), and [`Self::allowed_implication`] of L and M is `true`.
    /// 3. The direction class of L and the line classes of L and M have no contradiction (in this sequence). Then
    ///    `constraint_not_of_type(M, L, PARALLEL)` is not a PERPENDICULAR with no variable (+128,
    ///    [`Self::perpendicular_with_no_variable`]). A set of L (`my_set`) is not the set of M.
    /// 4. The fixed infos of `DCM2_effectively_fixed` (0x63ca60): refer to [`Self::zero_triangle_fixed_infos`].
    /// 5. The distance test of a fixed line (`LABEL_33`): refer to [`Self::zero_triangle_distances`].
    /// 6. `causes_tc_contradiction(L, M, IDENTICAL)` ([`Self::causes_identical_contradiction`]) is `false`.
    /// 7. `collect_constraint_loops(0)`: with `true`, a `DCM2_constraint_loop` (kind 4, "prune_zero_triangle") of the
    ///    two COINCIDENT d nodes, the two paths, and the new d node goes into the loop list of the partition
    ///    ([`super::plan::PlanState::zero_triangle_loops`]).
    /// 8. `make_constraint(L, IDENTICAL, M, system_dimension_list)` (0x5f12d0, [`Self::make_identical`]). Then the
    ///    COINCIDENT of P and M gets slot 58 (`prune`) with the status 14 if it is not between fixed geometries (bit 1
    ///    of +296). The count increases by 1, and the walk of the stack continues.
    ///
    /// # Panics
    ///
    /// In the functions of the steps, and for an act with types tables that are not complete with a mark other than
    /// `DCM2_geo_2d::identical` (task B.5, part u).
    fn zero_triangle(&mut self, h: Id<Bond>, system: Id<NodeList<DNode>>) -> i32 {
        let own = self.bonds[h].d_node;
        let point = self.bonds[h].g_node;
        let line = self.other_node(h);
        let line_set = self.my_set(line);
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(point, ConstraintKind::COINCIDENT, None, &mut stack);
        stack.reverse();
        let p = self.partition_of(point);
        let tt = self.active_tt(p);
        // Open item (task B.5, part t): with types tables that are not complete (a mark of the make), the port cannot
        // read the classes, and it does the other tests only. The original reads the classes. With complete tables (for
        // example `x2_comsol_model2` and the six COMSOL scenarios with circles), the port reads each class as the
        // original. Measured with a local panic at this point in the port scenarios: eight scenarios need this test,
        // with the marks of a drag (`a_trans_only_line_bond`, for example in `c8_fillet` after its step 26) and of
        // `DCM2_geo_2d::identical` (`x2_comsol_points`). The fixed circle of `k7_lines_and_circle_abort` gives complete
        // tables (its measured radius, `DCM2_internal_freedom::add`).
        //
        // A class test can only reject a rule, thus the port differs only if it acts. Measured with a local panic at
        // the act (a lower bound: the run stopped at the first failure, with no `_with_queries` variant):
        // `x2_comsol_params`, `points`, `circles`, and `pattern` act with tables that are not complete, each with the
        // mark of `DCM2_geo_2d::identical`. In `x2_comsol_pattern` at the step 1219 (the aborts 3918 thru 3933), `gdb`
        // measured that no class test of the original rejects. In the generated model of the seed 5068 (the scenario
        // `g1_zero_triangle_class_test`), the tables have the mark of `DCM2_d_node::exciting` (slot 144), and the original
        // rejects the d nodes 14, 3, and 2 with the position class of the point (`includes_contradiction` at 0xa2626c
        // gives 1, measured with `gdb`). Thus an act with another mark is a stop.
        let marks = self.type_classes.marks(p, tt);
        let complete = marks.is_empty();
        let measured_marks = marks.iter().all(|mark| mark == IDENTICAL_GEOMETRIES_MARK);
        if complete && self.contradicted_class(point, GComp::POSITION, tt) {
            return 0;
        }
        let mut count = 0;
        for bond in stack {
            let coincident = self.bonds[bond].d_node;
            if coincident == own {
                continue;
            }
            let other = self.other_node(bond);
            if !self.zero_triangle_candidate(line, other) {
                continue;
            }
            if complete
                && (self.contradicted_class(line, GComp::DIRECTION, tt)
                    || self.contradicted_class(line, GComp::LINE, tt)
                    || self.contradicted_class(other, GComp::LINE, tt))
            {
                continue;
            }
            // Decompiled line 128: a set of L that is also the set of M gives no IDENTICAL.
            if self.perpendicular_with_no_variable(other, line)
                || (line_set.is_some() && line_set == self.my_set(other))
            {
                continue;
            }
            let node = self.bonds[bond].g_node;
            if !self.zero_triangle_fixed_infos(node, line, other) || !self.zero_triangle_distances(point, line, other) {
                continue;
            }
            if complete && self.causes_identical_contradiction(line, other, tt) {
                continue;
            }
            assert!(
                complete || measured_marks,
                "zero_triangle (0xa261c0) with types tables that are not complete ({}): the class tests (point_class, \
                 direction_class, line_class, and causes_tc_contradiction) come with task B.5 (part u)",
                self.type_classes.marks(p, tt).join(", ")
            );
            // The loop (0xa268c4): add(own), add_path(P, Q, 512), and add_path(L, M, 1), all before the make. Q is the g
            // node of the bond (+8, then +24): `store_all_active` goes through the identity bonds, thus Q can be a
            // point that is identical to P. Measured with `gdb` in `cad_2051_30`: the identity COINCIDENT of P and Q is
            // the second member.
            let looped = self.collect_constraint_loops(p, 0).then(|| {
                let mut members = vec![own];
                members.extend(self.equivalence_path(point, self.bonds[bond].g_node, GComp::POSITION));
                members.extend(self.equivalence_path(line, other, GComp::DIRECTION));
                members
            });
            let new = self.make_identical(p, line, other, system);
            if self.d_nodes[coincident].flags & D_BETWEEN_FIXED == 0 {
                self.prune_without_t_nodes(coincident, NodeStatus::Pruned);
            }
            if let Some(mut members) = looped {
                members.extend([coincident, new]);
                self.partitions[p].plan.zero_triangle_loops.push(members);
            }
            count += 1;
        }
        count
    }

    /// `true` if the class of `g` for the mask `comp` in `tt` has a contradiction (`point_class`, `direction_class`,
    /// and `line_class`, 0xb37380, 0xb37320, and 0xb373e0, with `includes_contradiction`, 0xb32910). O(1).
    ///
    /// # Panics
    ///
    /// If the types tables are not complete ([`super::type_classes::TypeClasses::type_class`]). [`Self::zero_triangle`]
    /// does not call it with types tables of the partition that are not complete.
    fn contradicted_class(&self, g: Id<GNode>, comp: GComp, tt: u8) -> bool {
        self.type_classes
            .type_class(g, comp, tt)
            .is_some_and(|c| self.type_classes.class(c).includes_contradiction())
    }

    /// The tests of step 2 of [`Self::zero_triangle`] for the line `line` and the node `other` (decompiled lines 103
    /// to 110 of 0xa261c0), before the reads of the type classes. O(1).
    fn zero_triangle_candidate(&self, line: Id<GNode>, other: Id<GNode>) -> bool {
        if !self.g_parallel(other, line) || self.geometry(other).kind != GeometryKind::LINE {
            return false;
        }
        let class = self.g_nodes[other].identity_class;
        if class > 0 && self.g_nodes[line].identity_class == class {
            return false;
        }
        let fixed = |g: Id<GNode>| self.g_nodes[g].fixed.0 == 0;
        if fixed(other) && fixed(line) {
            return false;
        }
        self.allowed_implication(line, other)
    }

    /// The test of `constraint_not_of_type(other, line, PARALLEL)` in step 3 of [`Self::zero_triangle`] (decompiled
    /// lines 123 to 127 of 0xa261c0), after the reads of the type classes: `true` if that d node is a PERPENDICULAR
    /// with no variable (+128 is null). O(b) for b bonds of `other`, plus O(n) for the variable test.
    fn perpendicular_with_no_variable(&self, other: Id<GNode>, line: Id<GNode>) -> bool {
        self.constraint_not_of_type(other, line, ConstraintKind::PARALLEL)
            .is_some_and(|d| self.d_nodes[d].kind == ConstraintKind::PERPENDICULAR && !self.dimension_has_variable(d))
    }

    /// `DCM2_g_node::allowed_implication(a1)` (0x5e6f50) of `g`: `false` if the two nodes are fixed (+140 is 0). Else
    /// `false` if the two nodes are unmovable (slot 94, [`Self::unmovable`]), and `true` in the other cases. O(1).
    pub(crate) fn allowed_implication(&self, g: Id<GNode>, a1: Id<GNode>) -> bool {
        if self.g_nodes[g].fixed.0 == 0 && self.g_nodes[a1].fixed.0 == 0 {
            return false;
        }
        !(self.unmovable(g) && self.unmovable(a1))
    }

    /// `DCM2_g_node::allowed_implication(a1, a2, kind)` (0x5e7dd0) of `g`, with the third node `a2` (the axis of a
    /// SYMMETRIC). O(1), plus the walk of `angle_to_fixed`.
    ///
    /// 1. If `g` or `a1` is not fixed (+140 is not 0): `false` if the three nodes are unmovable (slot 94,
    ///    [`Self::unmovable`]), else `true` (`LABEL_4`).
    /// 2. Else if `a2` is not fixed: for a SYMMETRIC (9) about a line `a2` with a node F of `angle_to_fixed`
    ///    ([`Self::angle_to_fixed`]) that is parallel or perpendicular to `a2`, the result is
    ///    [`geometries_angle_symmetric_dir`] of `g` and `a1` with the direction of F (slot 172 with `(1, 1)`), or its
    ///    perpendicular `(y, −x)`. Each other case is step 1.
    /// 3. Else (three fixed nodes): `false` for the manager globals byte +19 ("use best code") with a SYMMETRIC, or if
    ///    one of the three nodes is dragged directly (`being_dragged_directly(false)`). Else `true` for a type that is
    ///    not SYMMETRIC, and [`geometries_symmetric`] of the three geometries for a SYMMETRIC.
    ///
    /// # Panics
    ///
    /// For the types of `g` that [`geometries_symmetric`] does not have (the parametric curves, the splines, and the
    /// conics): task B.3.
    pub(crate) fn allowed_implication_about(
        &self,
        g: Id<GNode>,
        a1: Id<GNode>,
        a2: Id<GNode>,
        kind: ConstraintKind,
    ) -> bool {
        let fixed = |x: Id<GNode>| self.g_nodes[x].fixed.0 == 0;
        let label_4 = || !(self.unmovable(g) && self.unmovable(a1) && self.unmovable(a2));
        if !fixed(g) || !fixed(a1) {
            return label_4();
        }
        let view = self.bond_globals().view;
        if !fixed(a2) {
            if kind != ConstraintKind::SYMMETRIC || self.geometry(a2).kind != GeometryKind::LINE {
                return label_4();
            }
            let Some(f) = self.angle_to_fixed(a2) else {
                return label_4();
            };
            let u = if self.same_parallel_class(a2, f) {
                self.bond_geometry(f).direction(&view)
            } else if self.perpendicular(a2, f) {
                let w = self.bond_geometry(f).direction(&view);
                Vec2::new(w.y, -w.x)
            } else {
                return label_4();
            };
            return geometries_angle_symmetric_dir(
                &self.bond_geometry(g),
                &self.bond_geometry(a1),
                u,
                self.globals.resolutions.angular,
                self.globals.linear_accuracy,
                &view,
            );
        }
        if (self.globals.use_best_code && kind == ConstraintKind::SYMMETRIC)
            || [g, a1, a2].into_iter().any(|x| self.being_dragged_directly(x, false))
        {
            return false;
        }
        if kind != ConstraintKind::SYMMETRIC {
            return true;
        }
        let r = self.globals.resolutions;
        geometries_symmetric(
            &self.bond_geometry(g),
            &self.bond_geometry(a1),
            &self.bond_geometry(a2),
            r.linear,
            r.angular,
            &view,
        )
        .unwrap_or_else(|| {
            panic!(
                "DCM2_geometries_symmetric (0x5c9eb0) of the type {} in allowed_implication (0x5e7dd0) comes with task \
                 B.3",
                self.geometry(g).kind
            )
        })
    }

    /// `DCM2_g_node::constraint_not_of_type(a1, kind)` (0x5e7590) of `g`: the d node of the first bond of `g` from the
    /// head, also a passive bond, to `a1` with a type that is not `kind`, or `None`. O(b) for b bonds of `g`.
    pub(crate) fn constraint_not_of_type(
        &self,
        g: Id<GNode>,
        a1: Id<GNode>,
        kind: ConstraintKind,
    ) -> Option<Id<DNode>> {
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .map(|h| (self.other_node(h), self.bonds[h].d_node))
            .find(|&(x, d)| x == a1 && self.d_nodes[d].kind != kind)
            .map(|(_, d)| d)
    }

    /// The step 4 of [`Self::zero_triangle`]: the fixed infos of the two lines (decompiled lines 130 to 153 of
    /// 0xa261c0). `node` is the node of the bond of the stack (the point or one of its identicals). The result is
    /// `false` if the step skips the bond. O(b) for b bonds of the two lines.
    ///
    /// With no info of one of the two lines (`DCM2_idimension_system::fixed_info`, 0x63ca60), the step continues at
    /// `LABEL_33`. Else the step skips the bond if the info of one line is fixed (`DCM2_fixed_info::fixed`,
    /// 0x4ca3c0) and `distance_to_fixed` of the other line is `true` (`line` first). Then it writes slot 29
    /// (`DCM2_g_node::set_status(2)`) of `line`, of `other`, and of `node`, in this sequence. It also skips the bond
    /// if `inconsistent_effectively_fixed` (0x5e59d0) of `line` or of `other` is `true`. Measured in
    /// `x2_comsol_model2`: the two infos exist and are fixed, and the four calls give `false`.
    fn zero_triangle_fixed_infos(&mut self, node: Id<GNode>, line: Id<GNode>, other: Id<GNode>) -> bool {
        let (Some(first), Some(second)) = (self.fixed_info(line), self.fixed_info(other)) else {
            return true;
        };
        let skip = (self.fixed_info_fixed(&first) && self.distance_to_fixed(other))
            || (self.fixed_info_fixed(&second) && self.distance_to_fixed(line));
        if skip {
            self.set_g_status(line, 2);
            self.set_g_status(other, 2);
            self.set_g_status(node, 2);
            return false;
        }
        !self.inconsistent_effectively_fixed(line) && !self.inconsistent_effectively_fixed(other)
    }

    /// `distance_to_fixed(g)` (0xa26080, static): `true` if a bond of `store_all_active(DISTANCE)` of `g` goes to a
    /// line with a fixed info that is fixed ([`Self::fixed_info_fixed`]). The d node of the bond must have no
    /// variable (+128), must not be an internal equal distance, must not be renormalised (slot 82), and must not be
    /// rigid (v node +232 bit 0). The walk starts at the top of the stack and stops at the first such bond, and it has
    /// no other effect. O(b) for b bonds of `g`.
    fn distance_to_fixed(&self, g: Id<GNode>) -> bool {
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::DISTANCE, None, &mut stack);
        stack.into_iter().rev().any(|h| {
            let d = self.bonds[h].d_node;
            if self.dimension_has_variable(d)
                || self.an_internal_equal_distance(d)
                || self.d_directed(d)
                || self.d_nodes[d].rigid
            {
                return false;
            }
            let line = self.other_node(h);
            self.geometry(line).kind == GeometryKind::LINE
                && self.fixed_info(line).is_some_and(|info| self.fixed_info_fixed(&info))
        })
    }

    /// The step 5 of [`Self::zero_triangle`] (`LABEL_33` and `LABEL_35`, decompiled lines 155 to 219 of 0xa261c0). The
    /// result is `false` if the step skips the bond. O(b) for the fixed set of `point`.
    ///
    /// If the two lines are not fixed (+140), the step does nothing. Else F is the fixed line (L first) and O is the
    /// other line. With a fixed set S of P (`fixed_set`, [`Self::fixed_set_node`]), the step skips the bond if S is on
    /// O and not on F: `L > |(s − o) × ô|` and `|(s − f) × f̂| > L` (`comisd` with `jbe` at 0xa26712 and 0xa26728). s
    /// is slot 50 of S, f and o are slot 51 (`line_base_point(true)`), f̂ and ô are slot 52 (`line_direction(true,
    /// true)`), and L is the linear resolution (g2 globals +88). `×` is `D3U_vec2::operator*` (0xb5f1a0).
    ///
    /// The reads go in this order: f, f̂, s, o, ô. A part child with no cache records each read of its line. Measured
    /// with `gdb` in the CAD model of the seed 89 (size 30): the fixed part child of the line 2 reads its base point,
    /// then its direction.
    ///
    /// Before the reads, a `DCM2_temp_move_transforms` object gets F and S (`apply_to(F, S, null, null)`, 0x6ff650,
    /// [`Self::temp_move_apply_to`]), and its destructor runs after the two products. The reads use the transform of
    /// the present state. Measured in `x2_comsol_model2`: S is P, and the two products are 0. Measured with `gdb` in
    /// the 20 smallest generated CAD models of the baseline 0bedba2e that read the step in a move and evaluate (the
    /// last command 4 or 7, for example the seeds 14643, 19269, and 8724): F and S are fixed nodes with no bit 26 of
    /// +488, thus each of the 94 calls puts no node onto the stack and changes no transform.
    ///
    /// # Panics
    ///
    /// For a geometry with no value, and for a fixed set that is not a point.
    fn zero_triangle_distances(&mut self, point: Id<GNode>, line: Id<GNode>, other: Id<GNode>) -> bool {
        let fixed = |g: Id<GNode>| self.g_nodes[g].fixed.0 == 0;
        let (f, o) = match (fixed(line), fixed(other)) {
            (true, _) => (line, other),
            (false, true) => (other, line),
            (false, false) => return true,
        };
        let Some(set) = self.fixed_set_node(point, None) else {
            return true;
        };
        let mut temp = TempMoveTransforms::new();
        self.temp_move_apply_to(&mut temp, [Some(f), Some(set), None, None]);
        let view = self.bond_globals().view;
        let line_reads = |g: Id<GNode>| {
            assert!(
                matches!(self.zero_triangle_value(g), GeometryValue::Line { .. }),
                "zero_triangle (0xa261c0) reads two lines"
            );
            let geometry = self.bond_geometry(g);
            (
                geometry.line_base_point(&view),
                geometry.line_direction(&view, true, true),
            )
        };
        let (f_point, f_direction) = line_reads(f);
        let s = match self.zero_triangle_value(set) {
            GeometryValue::Point { .. } => self.bond_geometry(set).value(&view),
            _ => panic!("the fixed set of the point of zero_triangle (0xa261c0) is not a point: task B.5"),
        };
        let (o_point, o_direction) = line_reads(o);
        let on_fixed = (s - f_point).cross(f_direction);
        let on_other = (s - o_point).cross(o_direction).abs();
        self.temp_move_release(temp);
        let linear = self.globals.resolutions.linear;
        let skip = !jbe(linear, on_other) && !jbe(on_fixed.abs(), linear);
        !skip
    }

    /// The value of a geometry of [`Self::zero_triangle_distances`]. O(1).
    ///
    /// # Panics
    ///
    /// For a geometry with no value.
    fn zero_triangle_value(&self, g: Id<GNode>) -> GeometryValue {
        self.read_value(g)
            .unwrap_or_else(|| panic!("zero_triangle (0xa261c0) reads a geometry with no value: task K.3"))
    }

    /// `DCM2_g_node::causes_tc_contradiction(a1, IDENTICAL)` (0x5e6ac0) of `g` for two different nodes with no offset
    /// node. O(m) in the items of the classes.
    ///
    /// For the type 8, slot 13 (`offset_base`) of the node data (+120) of the two nodes must be the same node. The
    /// node data of a plain g node gives the node itself, thus two different nodes go to the loop of the sub classes:
    /// for each sub class (for example the direction and the line of a line, the position and the circle of a circle),
    /// the classes of the two nodes in `tt`. If the two classes exist and slot 36 (`can_be_merged`) gives `false`, the
    /// result is `true`.
    ///
    /// The tail of the function (decompiled lines 133 to 160) acts only on the types 2, 3, and 12: if the two nodes
    /// have the internal freedoms of the component 2 (the radius, `internal_freedom(2)`, 0x660910, the index 0) and
    /// `DCM2_internal_freedom::can_be_merged` (0x65ebc0) gives `false`, the result is `true`. Else for an ellipse (3),
    /// the internal freedoms of the component 4 (the index 1) give the result `!can_be_merged`.
    ///
    /// # Panics
    ///
    /// For the errors of slot 36: task B.5. As `internal_freedoms_can_be_merged` (the module `patterns::identical`).
    pub(crate) fn causes_identical_contradiction(&mut self, g: Id<GNode>, a1: Id<GNode>, tt: u8) -> bool {
        let kind = self.geometry(g).kind;
        let mut classes = false;
        for comp in (0..).map_while(|i| sub_class(kind, i)) {
            let this = self.type_classes.type_class(g, comp, tt);
            let other = self.type_classes.type_class(a1, comp, tt);
            let (Some(this), Some(other)) = (this, other) else {
                continue;
            };
            let merged = self
                .can_be_merged(this, other)
                .unwrap_or_else(|e| panic!("causes_tc_contradiction (0x5e6ac0) stops at {e}"));
            if !merged {
                classes = true;
                break;
            }
        }
        if classes || !matches!(kind.0, 2 | 3 | 12) {
            return classes;
        }
        let merged = |index: usize| -> Option<bool> {
            let freedoms = &self.type_classes;
            let this = freedoms.intf_nodes.get(&(g, tt, index))?;
            let other = freedoms.intf_nodes.get(&(a1, tt, index))?;
            Some(internal_freedoms_can_be_merged(
                &freedoms.freedoms[*this],
                &freedoms.freedoms[*other],
            ))
        };
        if merged(0) == Some(false) {
            return true;
        }
        kind == GeometryKind::ELLIPSE && merged(1) == Some(false)
    }

    /// `DCM2_g_node::make_constraint(IDENTICAL, g2, list, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0) on `g1`
    /// for two points, two lines, or two circles: the COINCIDENT of `g1` and `g2` at the head of `list`. The result is
    /// the new d node. O(b) for b bonds of `g1`, plus the type classes, plus O(n) for the ring of a circle.
    ///
    /// The type 8 calls `make_constraint(g1, g2, COINCIDENT, list, null, true, null, true, NOT_SPECIFIED, 3, false)`
    /// (0x5f0ff0): the d node constructor, slot 39 (`just_constructed`), and slot 51 (`initialise(0, true, false)`)
    /// with slot 210 (`update_type_classes`). Measured: the d node has the type 6, the flag word 0x101, and the
    /// property bits 5 for two lines (`x2_comsol_model2`) and 7 for two points (`x2_comsol_circles`, with the rows 2).
    /// Bit 0 of +296 gives [`Self::prune_identity_class_of_new`]. The alignment is not specified, thus
    /// `DCM2_pp_alignment_handler::add_constraint` does not occur.
    ///
    /// Then slot 253 (`add_implied_parallel(list, false, &out, true, NOT_SPECIFIED, false)`, 0x408890, measured as
    /// the slot of the d node of two points) of the new d node: refer to [`Self::add_implied_parallel_with`]. It
    /// makes a PARALLEL only for two lines that are not parallel (no PARALLEL d node and not the same parallel class).
    /// Then the type of `g1` (geometry +24) selects the class step (decompiled lines 102 thru 175):
    ///
    /// - A point (0): the concentric class (+152) of each node of the list ring of `g1` (+16) that has the class of
    ///   `g1` becomes the class of `g2` ([`Self::replace_class_on_ring`]). Measured in the seven acts of
    ///   `x2_comsol_circles`: the two classes are the same, thus the walk changes nothing.
    /// - A line (1): `update_parallel_class(g1, +148 of g2)` (0x5e2850, [`Self::update_parallel_class`]).
    /// - A circle (2): the concentric class (+152) and then the radius class (+156) of the ring of `g1`. Slot 253 makes
    ///   no PARALLEL, because the two ends are not lines. Measured with `gdb` in the 280 acts of
    ///   `DCM2_prune_implied_identical_circles` (0xa3bd00) of 42 generated models: the two nodes are circles of the
    ///   type 2.
    /// - An ellipse (3): `update_parallel_class`, then the concentric class of the ring.
    /// - Each other type (for example a fixed-radius circle, 12): no class step.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::add_implied_parallel_with`] and [`Self::update_parallel_class`].
    pub(crate) fn make_identical(
        &mut self,
        p: Id<Partition>,
        g1: Id<GNode>,
        g2: Id<GNode>,
        list: Id<NodeList<DNode>>,
    ) -> Id<DNode> {
        self.make_identical_with_parallel(p, g1, g2, list).0
    }

    /// [`Self::make_identical`] with the output `out` of `make_constraint`: the new d node and the PARALLEL of its
    /// slot 253, or `None` if slot 253 makes no PARALLEL. O(n) in the g nodes of the partition, plus the callees.
    ///
    /// # Panics
    ///
    /// As [`Self::make_identical`].
    pub(crate) fn make_identical_with_parallel(
        &mut self,
        p: Id<Partition>,
        g1: Id<GNode>,
        g2: Id<GNode>,
        list: Id<NodeList<DNode>>,
    ) -> (Id<DNode>, Option<Id<DNode>>) {
        let d = self.make_unpruned_constraint(g1, g2, ConstraintKind::COINCIDENT, list);
        self.update_type_classes_of_new_d(p, d);
        if self.d_nodes[d].flags & D_IDENTITY != 0 {
            let class = self.g_nodes[g2].identity_class;
            self.prune_identity_class_of_new(g1, class, d);
        }
        let out = self.add_implied_parallel_with(d, list, false, true);
        let concentric = |s: &mut Self| s.replace_class_on_ring(g1, 1, s.g_nodes[g2].classes[1]);
        match self.geometry(g1).kind {
            GeometryKind::POINT => concentric(self),
            GeometryKind::LINE => self.update_parallel_class(p, g1, self.g_nodes[g2].classes[0]),
            GeometryKind::CIRCLE => {
                concentric(self);
                self.replace_class_on_ring(g1, 2, self.g_nodes[g2].classes[2]);
            }
            GeometryKind::ELLIPSE => {
                self.update_parallel_class(p, g1, self.g_nodes[g2].classes[0]);
                concentric(self);
            }
            _ => {}
        }
        (d, out)
    }

    /// The class step of `make_constraint(IDENTICAL)` (0x5f12d0, decompiled lines 102 to 144) for a circle `g1` (the
    /// type 2): each node of the ring of `g1` (the next node +16, from `g1` back to `g1`) whose class `index` (1 for
    /// the concentric class +152, 2 for the radius class +156) is the class of `g1` gets the class `class`. The walk
    /// has no test for the class 0. O(n) for the n nodes of the list of `g1`.
    pub(crate) fn replace_class_on_ring(&mut self, g1: Id<GNode>, index: usize, class: i32) {
        let old = self.g_nodes[g1].classes[index];
        let ring = self.g_nodes[g1]
            .links
            .list()
            .map_or_else(|| vec![g1], |list| nodes_of(&self.g_nodes, &self.g_lists, list));
        for g in ring {
            if self.g_nodes[g].classes[index] == old {
                self.g_nodes[g].classes[index] = class;
            }
        }
    }

    /// `DCM2_g_node::prune_identity_class(a1, false, d)` (0x48d470) of `g` with the new d node `d`, after
    /// `make_constraint`: the port of the module `partition::identity` with `a2` false and the d node. O(n + bonds) in
    /// the class.
    ///
    /// Measured in `x2_comsol_model2`: the internal line gets the class of the line of the application, and the
    /// walks find no bond. Measured in `x2_comsol_pattern`: the walk of the mark goes through the unbreakable
    /// identity of two fixed lines (`identity_unbreakable_class`, 0x48ca40).
    ///
    /// # Panics
    ///
    /// As [`Self::prune_identity_class`] (task K.3).
    pub(crate) fn prune_identity_class_of_new(&mut self, g: Id<GNode>, a1: i32, d: Id<DNode>) {
        self.prune_identity_class(g, a1, false, Some(d));
    }

    /// `strip_zero_circle_line_point_triangle(system)` (0xa3d260, static), the last step of
    /// `DCM2_strip_zero_triangles`. The result is `true` if a call of `prune_excess_intersection_points` makes an
    /// IDENTICAL. O(c·m·k) for c circle classes, m items, and k points of each item, plus the makes.
    ///
    /// The function returns `false` at once without `use_type_classes` (the manager globals byte +16, option 1038100,
    /// or option 10510 more than 0). With an object at the manager globals +344 and its slot 5 `true`, it also
    /// returns `false`. That object is the profile manager of the PGM. Then it walks the classes of the circles (the table +40) of the
    /// active types tables, from the head. A class that is not empty and has no contradiction, with a position class
    /// (512) with no contradiction, walks the bond items of that class to the first passive item. A COINCIDENT item
    /// whose other end is in a line class (1025) with no contradiction is a point of a line L on the centre of a
    /// circle. For such an item:
    ///
    /// 1. The two stacks of the points of the circle and of L: refer to [`Self::circle_line_point_stacks`]. With no
    ///    point, the walk goes to the next item.
    /// 2. [`Self::prune_excess_intersection_points`] of the stack of the negative side, then of the stack of the
    ///    positive side. The result becomes `true` if one of the two calls gives `true`.
    /// 3. The walk reads the next item and the next class from the lists at that time, because a make can change the
    ///    classes.
    ///
    /// The walk needs a COINCIDENT item to a line class in the position class of a circle. The port reads the classes
    /// only if [`Self::centre_point_on_line`] finds such a COINCIDENT in the graph. Else the result is `false`. With
    /// types tables that are not complete (a mark of the make), the result is `false` after the guard
    /// [`Self::guard_circle_line_points_of_graph`], with no walk. Measured with a local panic at this test in the port
    /// scenarios: only `x2_comsol_points` (the mark of `DCM2_geo_2d::identical`) needs it.
    ///
    /// Measured with `gdb` (0xa24080, 0xa242bf, 0xa3d6fd, and 0xa3d7b5) in the generated CAD models of the seeds 4058
    /// and 7620 (size 30): the negative stack is empty, the positive stack has two points, and the function makes one
    /// IDENTICAL of the two points in each pass of the rules. `dm_help_point` gives 1 for most of the points.
    ///
    /// # Panics
    ///
    /// For a class or an item that a make erases, and for the panics of [`Self::circle_line_point_stacks`] and of
    /// [`Self::prune_excess_intersection_points`].
    fn strip_zero_circle_line_point_triangle(&mut self, p: Id<Partition>) -> bool {
        if !self.use_type_classes() {
            return false;
        }
        // The object at the manager globals +344 is the profile manager of the PGM (`register_profile_manager`, slot
        // 2 of the interface): its slot 5 (`pgm.5`, the PGM is active) is asked here, and `true` gives `false`.
        if self.pgm.manager().is_some_and(crate::pgm::ProfileManager::is_active) {
            return false;
        }
        if !self.centre_point_on_line(p) {
            return false;
        }
        let tt = self.active_tt(p);
        if !self.type_classes.marks(p, tt).is_empty() {
            self.guard_circle_line_points_of_graph(p);
            return false;
        }
        let mut result = false;
        let mut next_class = self.type_classes.classes_of(p, tt, CIRCLE_TABLE).first().copied();
        while let Some(c) = next_class {
            if let Some(position) = self.circle_position_class(c) {
                let mut next_item = self.type_classes.class(position).items.first().copied();
                while let Some(t) = next_item {
                    let item = self.type_classes.item(t).expect("an item of a class exists").clone();
                    if item.passive {
                        break;
                    }
                    let line = item.partner.and_then(|o| self.type_classes.item(o)).map(|o| o.class);
                    let coincident = self.d_nodes[self.bonds[item.bond].d_node].kind == ConstraintKind::COINCIDENT;
                    let line = line.filter(|&l| {
                        let class = self.type_classes.class(l);
                        coincident && class.kind() == GComp::LINE && !class.includes_contradiction()
                    });
                    if let Some(stacks) = line.and_then(|line| self.circle_line_point_stacks(c, line, item.bond)) {
                        let negative = self.prune_excess_intersection_points(&stacks[0], item.bond);
                        let positive = self.prune_excess_intersection_points(&stacks[1], item.bond);
                        result |= negative || positive;
                    }
                    let items = &self.type_classes.class(position).items;
                    let at = items.iter().position(|&x| x == t).unwrap_or_else(|| {
                        panic!("strip_zero_circle_line_point_triangle (0xa3d260) after a make that erases its item")
                    });
                    next_item = items.get(at + 1).copied();
                }
            }
            let classes = self.type_classes.classes_of(p, tt, CIRCLE_TABLE);
            let at = classes.iter().position(|&x| x == c).unwrap_or_else(|| {
                panic!("strip_zero_circle_line_point_triangle (0xa3d260) after a make that erases its circle class")
            });
            next_class = classes.get(at + 1).copied();
        }
        result
    }

    /// The position class (512) of the circle class `c` of [`Self::strip_zero_circle_line_point_triangle`], or `None`
    /// if `c` is empty, if `c` or the position class has a contradiction, or if the position class has no item. O(1).
    fn circle_position_class(
        &self,
        c: Id<super::type_classes::TypeClass>,
    ) -> Option<Id<super::type_classes::TypeClass>> {
        let classes = &self.type_classes;
        let class = classes.class(c);
        let &first = class.members.first()?;
        if class.includes_contradiction() {
            return None;
        }
        let position = classes.type_class(first, GComp::POSITION, class.tt)?;
        let position_class = classes.class(position);
        (!position_class.includes_contradiction() && !position_class.items.is_empty()).then_some(position)
    }

    /// The two stacks of [`Self::strip_zero_circle_line_point_triangle`] (decompiled lines 161 thru 386) for the
    /// circle class `circle`, the line class `line`, and the bond `h` of the COINCIDENT item of the position class:
    /// the stack of the negative side and the stack of the positive side, each in the sequence of its pushes. `None`
    /// if slot 47 gives no point. O(k) for k points.
    ///
    /// 1. Slot 47 of the circle class (`mutual_coincident(line class, 512, stack, true)`, 0xa3d422,
    ///    [`Self::mutual_coincident_classes`]) gives the points that are COINCIDENT to the circle and to L.
    /// 2. For each entry from the top: h1 is `h_from_mutual1` (the pair of the bond +8, thus its g node is the point P
    ///    and its pair is the bond of the circle C), and h2 is `h_from_mutual2` (the pair of the bond +16, the bond of a
    ///    point of P to L).
    /// 3. r is the value of C minus the value of the point (slot 169 with `true`, `D3U_vec2::operator-`). If the
    ///    linear resolution (manager globals +88) is more than |r|, the point goes on no stack. Else r becomes its unit
    ///    vector (`D3U_vec2::normalise`), and s is r % the direction of L (slot 172, the g node at the other end of
    ///    `h`). If the angular resolution (manager globals +96) is more than |s|, the point goes on no stack.
    /// 4. With a help point of the COINCIDENT of C ([`Self::circle_end_help_point`]): q is the value of C minus the
    ///    help point. If |q| is more than the linear resolution, q becomes its unit vector, and the point goes on no
    ///    stack if −A is more than (q % the direction) · s.
    /// 5. With s less than 0 (`comisd` with `ja`, thus a NaN is positive), h1 and then h2 go on the negative stack.
    ///    Else they go on the positive stack.
    ///
    /// # Panics
    ///
    /// For an entry with no bond of the circle (+8, the original reads a null pointer), and for the panics of
    /// [`Self::circle_end_help_point`].
    fn circle_line_point_stacks(
        &self,
        circle: Id<super::type_classes::TypeClass>,
        line: Id<super::type_classes::TypeClass>,
        h: Id<Bond>,
    ) -> Option<[Vec<Id<Bond>>; 2]> {
        let points = self.mutual_coincident_classes(circle, line, GComp::POSITION, true);
        if points.is_empty() {
            return None;
        }
        let line_node = self.other_node(h);
        let globals = self.bond_globals();
        let view = &globals.view;
        let (linear, angular) = (globals.linear, globals.angular);
        let pair = |b: Id<Bond>| self.bonds[b].pair.expect("a bond of a d node has a pair");
        let mut stacks: [Vec<Id<Bond>>; 2] = Default::default();
        for entry in &points {
            let to_circle = entry.this_bond.unwrap_or_else(|| {
                panic!(
                    "h_from_mutual1 of a point with no COINCIDENT bond of the circle in \
                     strip_zero_circle_line_point_triangle (0xa3d260) reads a null pointer"
                )
            });
            let (h1, h2) = (pair(to_circle), pair(entry.other_bond));
            let (point, centre) = (self.bonds[h1].g_node, self.bonds[to_circle].g_node);
            let centre_value = self.bond_geometry(centre).value(view);
            let r = centre_value - self.bond_geometry(point).value(view);
            if linear > r.length() {
                continue;
            }
            let direction = self.bond_geometry(line_node).direction(view);
            let s = r.normalised().dot(direction);
            if angular > s.abs() {
                continue;
            }
            if let Some(help) = self.circle_end_help_point(to_circle) {
                let q = centre_value - help;
                if !jbe(q.length(), linear) {
                    let direction = self.bond_geometry(line_node).direction(view);
                    if !jbe(-angular, q.normalised().dot(direction) * s) {
                        continue;
                    }
                }
            }
            let side = usize::from(0.0 <= s || s.is_nan());
            stacks[side].extend([h1, h2]);
        }
        Some(stacks)
    }

    /// `DCM2_dim_end::dm_help_point(hp)` (0x38c0c0) of the end (`DCM2_h_node::dim_end`, 0x61dc70: end 0 for the bond
    /// +120 of the d node, else end 1) of the bond `h` of a circle, then `DCM2_help_point::vector(true)` (0x6198e0) of
    /// `hp`. `None` if the end has no help object (the function gives 0). O(1).
    ///
    /// With a help vector: v is `vector(true)` (slot 3) of the help object. The manager globals byte +34 is 0. In a
    /// state that is not 0, `DCM2_geometry::transform` (the composition) applies to v if it is not the identity to E
    /// and Lg (`am_i_identity`). Then the projection of v onto the circle (`DCM2_gm_projected_point`) replaces v,
    /// unless it fails. `hp` is a new help vector of the circle (`DCM2_help_point(g, false)`) with the base v, thus
    /// its `vector(true)` is v plus zero slot vectors.
    ///
    /// With a help parameter (an end of an ellipse, an offset of an ellipse, a spline, a conic, or a parametric curve):
    /// the point of the curve at `parameter(true)` of the help object, after `new_parameter` in the limits of the curve.
    ///
    /// # Panics
    ///
    /// For a help parameter of another geometry type (task B.3), and for the panics of `gm_projected_point` and of the
    /// evaluators.
    pub(crate) fn circle_end_help_point(&self, h: Id<Bond>) -> Option<Vec2> {
        let d = self.bonds[h].d_node;
        let end = usize::from(self.d_nodes[d].bonds[0] != h);
        let data = &self.d_nodes[d].data;
        if !data.help_points[end] {
            return None;
        }
        let geometry = self.bond_geometry(self.bonds[h].g_node);
        let globals = self.bond_globals();
        let view = &globals.view;
        if let Some(parameter_end) = data.parameters[end].as_ref() {
            // Slot 3 of the help point gives 3 (a help parameter): `new_parameter(dimension_parameter(first))` (slot 8),
            // that is `parameter(true)` of the help object. The help point of the caller is `DCM2_help_point(g,
            // false)` (the decompiled line 206 of 0xa3d260), and `vector(true)` gives the point of the curve at its
            // parameter.
            let mut hp = crate::model::help_parameter::HelpParameter::new(false);
            let t = parameter_end.help.parameter(view.state, true);
            return Some(match geometry.kind {
                GeometryKind::ELLIPSE | GeometryKind::OFFSET_ELLIPSE => {
                    hp.new_parameter(
                        t,
                        crate::model::help_parameter::ParametricLimits::ELLIPSE,
                        globals.epsilon,
                    );
                    crate::construct::ellipse::help_parameter_point(&geometry, &hp, view)
                }
                GeometryKind::SPLINE | GeometryKind::CONIC | GeometryKind::PARAMETRIC => {
                    hp.new_parameter(t, geometry.spline_limits(), globals.epsilon);
                    crate::construct::spline_root::help_parameter_point(&geometry, &hp, view)
                }
                kind => panic!(
                    "the help parameter of DCM2_dim_end::dm_help_point (0x38c0c0) of the geometry type {} comes with \
                     task B.3",
                    kind.0
                ),
            });
        }
        let Some(vector_end) = data.vectors[end].as_ref() else {
            panic!("DCM2_dim_end::dm_help_point (0x38c0c0) of a help object with no data comes with task B.3");
        };
        let mut v = vector_end.vector(view.state, true);
        if view.state.0 != 0 {
            let t = geometry.transform(view);
            if !t.am_i_identity(view.epsilon, globals.accuracy) {
                v = t.apply_with_tolerance(v, view.epsilon);
            }
        }
        let (projected, failed) = gm_projected_point(v, &geometry, &globals);
        if !failed {
            v = projected;
        }
        let mut hp = HelpVector::new(geometry.kind).expect("a circle has a help vector");
        hp.new_vector(v);
        Some(hp.vector(view.state, true))
    }

    /// `prune_excess_intersection_points(stack, a2)` (0xa24080, static): of the points of one side of the centre of a
    /// circle on a line, one point K stays, and each other point becomes identical to K. `stack` holds the bonds in the
    /// sequence of their pushes (h1 to the circle, then h2 to the line, for each point), and `a2` is the bond of the
    /// COINCIDENT item of the centre to the line. The result is `true` if the function makes an IDENTICAL. O(k) for k
    /// points, plus the makes.
    ///
    /// The function reads the stack from the top. Thus the entry 2i is the h2 of a point, and the entry 2i + 1 its h1.
    ///
    /// 1. With a count of 1 or less (`cmp eax, 1` with `jle`), the result is `false`.
    /// 2. K is the first point i, from 1 while 2i is less than the count − 1, whose h1 or h2 has a d node between fixed
    ///    geometries (+296 bit 1) or in parallel with a dependence (in the sequence h1 then h2). With no such point, K
    ///    is the point 0. G is the g node of the h1 of K.
    /// 3. The function pops two entries for each point: h2, then h1 (with a count of 1, only h2 and the last h1). The
    ///    h1 of K, or an h1 whose d node is between fixed geometries, goes to the next point. An h1 or an h2 whose d
    ///    node is in parallel with a dependence, or an h2 whose d node is between fixed geometries, also goes. Then
    ///    [`Self::allowed_implication`] of the g node Q of h1 and G must be `true`, and `causes_tc_contradiction(Q, G,
    ///    IDENTICAL)` ([`Self::causes_identical_contradiction`]) `false`.
    /// 4. `make_constraint(Q, IDENTICAL, G, system_dimension_list, null, null, NOT_SPECIFIED, false, true)`
    ///    ([`Self::make_identical`]) of the partition of G, then slot 58 (`prune(14)`) of the d nodes of h1 and h2.
    /// 5. With `collect_constraint_loops(0)`: a `DCM2_constraint_loop` ("strip_zero_circle_line_point_triangle")
    ///    of the d nodes of `a2` and of the two bonds of K and of the point, with the paths of the line (1025) from the
    ///    other end of `a2` to the lines of the two h2, and of the position (512) from the g node of `a2` to the circles
    ///    of the two h1 and between the two points of each point. The new d node is the implied d node.
    ///
    /// # Panics
    ///
    /// For a d node of step 4 with a helper object (+288), and for the panics of the callees.
    fn prune_excess_intersection_points(&mut self, stack: &[Id<Bond>], a2: Id<Bond>) -> bool {
        let top: Vec<Id<Bond>> = stack.iter().rev().copied().collect();
        let count = top.len();
        if i64::try_from(count).unwrap_or(i64::MAX) <= 1 {
            return false;
        }
        let between_fixed = |s: &Self, h: Id<Bond>| s.d_nodes[s.bonds[h].d_node].flags & D_BETWEEN_FIXED != 0;
        let quiet = |s: &Self, h: Id<Bond>| !between_fixed(s, h) && !s.in_parallel_with_dependence(s.bonds[h].d_node);
        let (mut kept_line, mut kept_circle) = (top[0], top[1]);
        let mut i = 2;
        while count - 1 > i {
            if !quiet(self, top[i + 1]) || !quiet(self, top[i]) {
                (kept_line, kept_circle) = (top[i], top[i + 1]);
                break;
            }
            i += 2;
        }
        let target = self.bonds[kept_circle].g_node;
        let p = self.partition_of(target);
        let tt = self.active_tt(p);
        let mut made = false;
        let mut circle_bond: Option<Id<Bond>> = None;
        let mut next = 0;
        while next < count {
            let line_bond = top[next];
            next += 1;
            if next < count {
                circle_bond = Some(top[next]);
                next += 1;
            }
            let h1 = circle_bond.expect("a stack of two entries or more gives an h1 before its last pop");
            if h1 == kept_circle || between_fixed(self, h1) {
                continue;
            }
            if self.in_parallel_with_dependence(self.bonds[h1].d_node) || !quiet(self, line_bond) {
                continue;
            }
            let other = self.bonds[h1].g_node;
            if !self.allowed_implication(other, target) || self.causes_identical_contradiction(other, target, tt) {
                continue;
            }
            let list = self.partitions[p].system_dimensions;
            let new = self.make_identical(p, other, target, list);
            for h in [h1, line_bond] {
                let d = self.bonds[h].d_node;
                assert!(
                    self.d_nodes[d].equal.is_none(),
                    "DCM2_d_node::prune (0x4145f0) of a d node with a helper object (+288) in \
                     prune_excess_intersection_points (0xa24080) comes with task B.5"
                );
                let _ = self.prune_without_t_nodes(d, NodeStatus::Pruned);
            }
            made = true;
            if self.collect_constraint_loops(p, 0) {
                let d = |h: Id<Bond>| self.bonds[h].d_node;
                let mut members = vec![d(a2), d(kept_circle), d(kept_line)];
                members.extend(self.intersection_loop_paths(a2, kept_circle, kept_line));
                members.extend([new, d(h1), d(line_bond)]);
                members.extend(self.intersection_loop_paths(a2, h1, line_bond));
                self.partitions[p].plan.zero_triangle_loops.push(members);
            }
        }
        made
    }

    /// The three `add_path` calls (0x318e10) of the loop of [`Self::prune_excess_intersection_points`] for the point
    /// with the bond `circle` (h1) and the bond `line` (h2), in their sequence: the line (1025) from the other end of
    /// `a2` to the line of h2, the position (512) from the g node of `a2` to the circle of h1, and the position from
    /// the point of h2 to the point of h1. O(n + b) for each path.
    fn intersection_loop_paths(&self, a2: Id<Bond>, circle: Id<Bond>, line: Id<Bond>) -> Vec<Id<DNode>> {
        let g = |h: Id<Bond>| self.bonds[h].g_node;
        let pair = |h: Id<Bond>| self.bonds[h].pair.expect("a bond of a d node has a pair");
        let mut path = self.equivalence_path(g(pair(a2)), g(pair(line)), GComp::LINE);
        path.extend(self.equivalence_path(g(a2), g(pair(circle)), GComp::POSITION));
        path.extend(self.equivalence_path(g(line), g(circle), GComp::POSITION));
        path
    }

    /// The guard of [`Self::strip_zero_circle_line_point_triangle`] with types tables that are not complete: the port
    /// cannot read the classes, thus it counts the points of the graph. O(c·b²) for c circles and b bonds.
    ///
    /// For each circle C of the unknown list of `p`, the centre group is C and the nodes that the walk of
    /// [`Self::centre_point_on_line`] joins to its centre. For each active COINCIDENT of a point of the group to a line
    /// L, the points of the unknown list with an active COINCIDENT to C (or to a node of its identity class) and an
    /// active COINCIDENT to L (or to a node of its identity class) go to the side of the centre on L
    /// ([`intersection_side`]). Points of one identity class (+144, more than 0) count one time. The classes of the
    /// original can only join more points, thus two points on one side of the graph are two points on one side of the
    /// classes. O(c·n·b) for c circles, n points, and b bonds.
    ///
    /// In the generated models (seeds 0 to 19999, size 30) the guard stops 2 COMSOL and 6 CAD models. Measured with
    /// `gdb` (breakpoints on 0xa24080 and on the return of its make, 0xa242c4), the original makes an IDENTICAL in 7
    /// of them (1 to 10 makes), and not in `cad_12224_30`. Without the rule of the identity classes, the guard stopped
    /// 287 models, and the sampled ones had no make.
    ///
    /// Measured with `gdb` in the COMSOL model of the seed 1496 (size 30), whose tables are not complete: in the second
    /// pass of the rules (the abort 4201), the stack of `prune_excess_intersection_points` (0xa24080) holds the points
    /// 21 and 3 on the circle 18, which are COINCIDENT to the lines 19 and 2 of the identity class 26 of the line 25 of
    /// the centre point 17. The function makes an IDENTICAL of the two points (0x5f12d0 with `esi` 8). The seed 11320
    /// makes it at the abort 3325. The port gave `false` with no walk, and each model differed later at a run of
    /// `abort_dcm` (the indices 6436 and 5382).
    ///
    /// # Panics
    ///
    /// For two points or more on one side: `prune_excess_intersection_points` (0xa24080) can then make an IDENTICAL
    /// (task B.5, part t).
    fn guard_circle_line_points_of_graph(&self, p: Id<Partition>) {
        let kind = |s: &Self, g: Id<GNode>| s.geometry(g).kind.0;
        let coincident = |s: &Self, h: Id<Bond>| s.d_nodes[s.bonds[h].d_node].kind == ConstraintKind::COINCIDENT;
        let unknown = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        let circles = unknown.iter().filter(|&&g| matches!(kind(self, g), 2 | 12));
        let points: Vec<Id<GNode>> = unknown.iter().copied().filter(|&g| kind(self, g) == 0).collect();
        for &c in circles {
            let mut group = vec![c];
            let mut seen = std::collections::HashSet::from([c]);
            let mut next = 0;
            while let Some(&g) = group.get(next) {
                next += 1;
                let point = kind(self, g) == 0;
                for h in self.active_bonds(g) {
                    let other = self.other_node(h);
                    let node = &self.d_nodes[self.bonds[h].d_node];
                    let joins = node.kind == ConstraintKind::CONCENTRIC
                        || node.flags & D_IDENTITY != 0
                        || (point && coincident(self, h) && kind(self, other) == 0);
                    if matches!(kind(self, other), 0 | 2 | 12) && joins && seen.insert(other) {
                        group.push(other);
                    }
                }
            }
            let lines: Vec<Id<GNode>> = (group.iter())
                .filter(|&&g| kind(self, g) == 0)
                .flat_map(|&g| self.active_bonds(g))
                .filter(|&h| coincident(self, h) && kind(self, self.other_node(h)) == 1)
                .map(|h| self.other_node(h))
                .collect();
            let same = |x: Id<GNode>, y: Id<GNode>| {
                let class = self.g_nodes[x].identity_class;
                x == y || (class > 0 && class == self.g_nodes[y].identity_class)
            };
            let on = |x: Id<GNode>, y: Id<GNode>| {
                (self.active_bonds(x).into_iter()).any(|h| coincident(self, h) && same(self.other_node(h), y))
            };
            for line in lines {
                let GeometryValue::Line { direction, .. } = self.zero_triangle_value(line) else {
                    continue;
                };
                let centre = self.position_value(c);
                // The identities of the points of each side: an IDENTICAL of two points of one identity class makes
                // no change, thus such points count one time.
                let mut sides: [std::collections::HashSet<Result<i32, Id<GNode>>>; 2] = Default::default();
                for &x in &points {
                    if on(x, c) && on(x, line) {
                        // The walk of the original reads the direction of the line for such a point (slot 172 in
                        // `circle_line_point_stacks`): a part child sends callbacks that the guard does not have.
                        assert!(
                            !self.geometry(line).frustum_reads,
                            "the reads of a part child line in strip_zero_circle_line_point_triangle (0xa3d260) with \
                             types tables that are not complete come with task B.5, part t"
                        );
                        let class = self.g_nodes[x].identity_class;
                        let identity = if class > 0 { Ok(class) } else { Err(x) };
                        sides[intersection_side(centre, self.position_value(x), direction)].insert(identity);
                    }
                }
                assert!(
                    sides.iter().all(|side| side.len() < 2),
                    "prune_excess_intersection_points (0xa24080) of two points or more on one side of the centre of \
                     a circle in strip_zero_circle_line_point_triangle (0xa3d260) with types tables that are not \
                     complete comes with task B.5, part t"
                );
            }
        }
    }

    /// Slot 169 (`value`) of a point or of a circle (its centre). O(1).
    ///
    /// # Panics
    ///
    /// For a geometry that is not a point or a circle, and for a geometry with no value.
    fn position_value(&self, g: Id<GNode>) -> Vec2 {
        match self.zero_triangle_value(g) {
            GeometryValue::Point { position } => position,
            GeometryValue::Circle { centre, .. } => centre,
            _ => {
                panic!("slot 169 of strip_zero_circle_line_point_triangle (0xa3d260) of a geometry that is not a point")
            }
        }
    }

    /// The guard of `DCM2_tan_tan_par_alignments(unknown_list)` (0x267a60, decompiled line 608 of
    /// `prune_overconstrained`). The rule runs only in a pass after a start of the rules again (the low byte of
    /// `[rbp−0x1AC0]`, refer to [`super::prune::RuleFlags::alignments`]). O(n·b²) for n nodes and b bonds of a node.
    ///
    /// The rule walks each line of the list from the head, and the active bonds of the line. For a TANGENT to a circle
    /// (the types 2 and 12), `store_all_active(7)` of the circle gives its TANGENT bonds. For each one to a different
    /// node with the identity class (+144) of the line, more than 0, the rule reads the alignment bits (dd +120, bit
    /// 0x40) of the two d nodes, and it can change the alignments (slot 29, the status 2). Each other case gives
    /// `false` with no change.
    ///
    /// If the dimension data (slot 320) of the two TANGENT d nodes has no bit 0x40 (the alignment is not specified),
    /// the rule goes to the next bond (`LABEL_37`) with no change. Only a specified alignment makes the three alignable
    /// pairs (`DCM2_tangent_alignable_pair` and `DCM2_parallel_alignable_pair`). `gdb` measured the 6 CAD models of
    /// main 486c1fd6 that stopped here (the seeds 22500, 25069, 27810, 34972, 38178, and 39970, task C.1ih): no call of
    /// a function of the alignable pairs occurs, thus the two bits are clear in each case.
    ///
    /// # Panics
    ///
    /// For two lines of one identity class with a TANGENT to the same circle, if one of the two TANGENT d nodes has a
    /// specified alignment: the alignments of the rule come with task B.5.
    pub(crate) fn guard_tan_tan_par_alignments(&self, p: Id<Partition>) {
        for line in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if self.geometry(line).kind != GeometryKind::LINE {
                continue;
            }
            let class = self.g_nodes[line].identity_class;
            for h in self.active_bonds(line) {
                let circle = self.other_node(h);
                if self.d_nodes[self.bonds[h].d_node].kind != ConstraintKind::TANGENT
                    || !matches!(self.geometry(circle).kind.0, 2 | 12)
                {
                    continue;
                }
                let mut tangents = Vec::new();
                self.store_active_bonds_of_kind(circle, ConstraintKind::TANGENT, None, &mut tangents);
                let specified = |d: Id<DNode>| self.d_nodes[d].data.flags & flags::ALIGNMENT_SPECIFIED != 0;
                let own = specified(self.bonds[h].d_node);
                let acts = tangents.into_iter().any(|t| {
                    let other = self.other_node(t);
                    let other_class = self.g_nodes[other].identity_class;
                    other != line && other_class > 0 && other_class == class && (own || specified(self.bonds[t].d_node))
                });
                assert!(
                    !acts,
                    "the alignments of DCM2_tan_tan_par_alignments (0x267a60) for two identical lines with a TANGENT to \
                     one circle, with a specified alignment, come with task B.5"
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::kinds::ConstraintKind;
    use crate::model::list::NodeList;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};
    use crate::system::type_classes::GComp;

    #[test]
    fn the_side_of_a_point_is_the_sign_of_the_scalar_product() {
        use d3u::geom::Vec2;
        let (centre, direction) = (Vec2::new(1.0, 1.0), Vec2::new(2.0, 0.0));
        assert_eq!(super::intersection_side(centre, Vec2::new(0.0, 1.0), direction), 0);
        assert_eq!(super::intersection_side(centre, Vec2::new(3.0, 1.0), direction), 1);
        assert_eq!(
            super::intersection_side(centre, Vec2::new(1.0, 4.0), direction),
            1,
            "0 is not less than 0"
        );
        assert_eq!(
            super::intersection_side(centre, centre, direction),
            1,
            "a zero vector gives (1, 0)"
        );
    }

    /// Two free points allow a SYMMETRIC. With the three nodes fixed, the geometry decides: the points 1 and 2 are
    /// mirrors in the line 3, and the points 1 and 4 are not. A type other than SYMMETRIC is allowed.
    #[test]
    fn a_symmetric_of_fixed_nodes_needs_the_mirror_geometry() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([1.0, 2.0]));
        app.shapes.insert(2, Shape::Point([1.0, -2.0]));
        app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.shapes.insert(4, Shape::Point([2.0, -2.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=4)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let sym = ConstraintKind::SYMMETRIC;
        assert!(s.allowed_implication_about(g[0], g[1], g[2], sym));
        for &x in &g {
            s.g_nodes[x].fixed = crate::system::nodes::FixedState(0);
        }
        assert!(s.allowed_implication_about(g[0], g[1], g[2], sym));
        assert!(!s.allowed_implication_about(g[0], g[3], g[2], sym));
        assert!(s.allowed_implication_about(g[0], g[3], g[2], ConstraintKind::PARALLEL));
    }

    #[test]
    fn a_line_through_the_centre_of_a_circle_has_one_point_of_the_circle_on_each_side() {
        // The circle 1, the line 2 through its centre, the centre point 3, and the points 4 and 5 of the circle and
        // of the line on the two sides of the centre.
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        app.shapes.insert(2, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.shapes.insert(3, Shape::Point([0.0, 0.0]));
        app.shapes.insert(4, Shape::Point([1.0, 0.0]));
        app.shapes.insert(5, Shape::Point([-1.0, 0.0]));
        let ends = [(1, 3, DType::Concentric), (3, 2, DType::Coincident)];
        let more = [(1, 4), (2, 4), (1, 5), (2, 5)].map(|(a, b)| (a, b, DType::Coincident));
        for (i, &(_, _, kind)) in ends.iter().chain(&more).enumerate() {
            app.dimensions.insert(10 + i, (kind, 0.0));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=5)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        for (i, &(a, b, _)) in ends.iter().chain(&more).enumerate() {
            s.add_d(AppPtr::from_addr(10 + i), g[a - 1], g[b - 1])
                .expect("a d node");
        }
        let main = s.main;
        s.initialise_nodes(main, false);
        let (a1, a2) = (s.temporary_d_list(main), s.temporary_d_list(main));
        s.initialise_type_classes(main, 0, a1, a2);
        assert_eq!(s.type_classes.marks(main, 0), [] as [String; 0]);
        let tc = &s.type_classes;
        let circle = tc.type_class(g[0], GComp::CIRCLE, 0).expect("the circle class");
        let line = tc.type_class(g[1], GComp::LINE, 0).expect("the line class");
        let centre = tc.type_class(g[0], GComp::POSITION, 0).expect("the centre class");
        assert_eq!(tc.type_class(g[2], GComp::POSITION, 0), Some(centre), "the CONCENTRIC");
        let item = tc
            .class(centre)
            .items
            .iter()
            .copied()
            .find(|&t| {
                let x = tc.item(t).expect("an item");
                x.partner.and_then(|o| tc.item(o)).is_some_and(|o| o.class == line)
            })
            .expect("the COINCIDENT of the centre point and the line");
        let bond = tc.item(item).expect("an item").bond;
        let stacks = s.circle_line_point_stacks(circle, line, bond).expect("two points");
        assert_eq!(stacks.each_ref().map(Vec::len), [2, 2], "one point on each side");
        let circle_bond = stacks[0][0];
        assert_eq!(s.other_node(circle_bond), g[0], "h1 goes to the circle");
        assert_eq!(
            s.bonds[circle_bond].g_node, g[3],
            "the point (1, 0) is on the negative side"
        );
        assert_eq!(s.other_node(stacks[0][1]), g[1], "h2 goes to the line");
        assert!(!s.strip_zero_circle_line_point_triangle(main));
    }

    #[test]
    fn two_points_on_one_side_of_the_centre_become_identical() {
        let mut s = two_points_on_a_circle_and_a_line_of_its_centre([1.0, 0.0]);
        let main = s.main;
        s.initialise_nodes(main, false);
        let (a1, a2) = (s.temporary_d_list(main), s.temporary_d_list(main));
        s.initialise_type_classes(main, 0, a1, a2);
        assert_eq!(s.type_classes.marks(main, 0), [] as [String; 0]);
        let system = s.partitions[main].system_dimensions;
        assert!(s.d_lists[system].head().is_none());
        assert!(
            s.strip_zero_circle_line_point_triangle(main),
            "the function makes an IDENTICAL"
        );
        let new = s.d_lists[system].head().expect("the new d node");
        let ends = s.d_nodes[new].bonds.map(|h| s.geometry(s.bonds[h].g_node).kind);
        assert_eq!(s.d_nodes[new].kind, ConstraintKind::COINCIDENT);
        assert_eq!(ends, [crate::model::kinds::GeometryKind::POINT; 2]);
        let pruned = s
            .d_nodes
            .iter()
            .filter(|(_, d)| d.s_status.contains(&(crate::model::status::NodeStatus::Pruned as i32)))
            .count();
        assert_eq!(
            pruned, 2,
            "the COINCIDENT of the other point to the circle and to the line"
        );
    }

    #[test]
    fn a_stack_of_one_point_makes_no_identical() {
        let mut s = two_points_on_a_circle_and_a_line_of_its_centre([-1.0, 0.0]);
        let bond = s.bonds.iter().next().map(|(h, _)| h).expect("a bond");
        assert!(!s.prune_excess_intersection_points(&[bond], bond));
        assert!(!s.prune_excess_intersection_points(&[], bond));
    }

    /// A circle (application pointer 1) with a TANGENT (10 and 11) to each of two lines (2 and 3) on the two sides of
    /// the circle. Return the system and the two lines.
    fn circle_and_two_tangent_lines() -> (
        System<TestApp>,
        [crate::model::arena::Id<crate::system::nodes::GNode>; 2],
    ) {
        circle_and_two_tangent_lines_at(-1.0)
    }

    /// The unit circle (application pointer 1) at the origin with a TANGENT (10 and 11) to each of two horizontal
    /// lines: the line 2 at y = 1 and the line 3 at y = `y`. Return the system and the two lines.
    fn circle_and_two_tangent_lines_at(
        y: f64,
    ) -> (
        System<TestApp>,
        [crate::model::arena::Id<crate::system::nodes::GNode>; 2],
    ) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        app.shapes.insert(2, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        app.shapes.insert(3, Shape::Line([0.0, y], [1.0, 0.0]));
        app.dimensions.insert(10, (DType::Tangent, 0.0));
        app.dimensions.insert(11, (DType::Tangent, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a TANGENT");
        s.add_d(AppPtr::from_addr(11), g[0], g[2]).expect("a TANGENT");
        (s, [g[1], g[2]])
    }

    #[test]
    fn a_zero_triangle_joins_two_parallel_lines_one_time() {
        use crate::model::status::NodeStatus;
        let (mut s, [point, fixed_line, line], app_d, [fixed_ne, system]) = fixed_point_on_two_lines();
        assert!(s.strip_zero_triangles_of(fixed_ne, system), "the rule acts");
        let new = s.d_lists[system].head().expect("the new d node is at the head");
        let node = &s.d_nodes[new];
        assert_eq!(
            (node.kind, node.flags, node.properties),
            (ConstraintKind::COINCIDENT, 0x101, 5)
        );
        assert_eq!(s.bonds[node.bonds[0]].g_node, fixed_line);
        assert_eq!(
            s.g_nodes[fixed_line].identity_class, 2,
            "prune_identity_class gives the class of the line 3"
        );
        assert!(s.d_nodes[app_d].s_status.contains(&(NodeStatus::Pruned as i32)));
        assert!(s.bonds[s.d_nodes[app_d].bonds[0]].passive);
        let _ = (point, line);
        assert!(
            !s.strip_zero_triangles_of(fixed_ne, system),
            "the pruned COINCIDENT gives no second result true"
        );
    }

    /// The types tables of the partition of the model of [`fixed_point_on_two_lines`] get the mark `mark`. O(1).
    fn mark_the_tables(s: &mut System<TestApp>, mark: &str) {
        let main = s.main;
        let tt = s.active_tt(main);
        let tables = s.type_classes.tables.entry((main, tt)).or_default();
        tables.marks.push(mark.to_owned());
    }

    #[test]
    fn a_zero_triangle_acts_with_the_measured_mark_of_identical_geometries() {
        let (mut s, _, _, [fixed_ne, system]) = fixed_point_on_two_lines();
        mark_the_tables(&mut s, super::IDENTICAL_GEOMETRIES_MARK);
        assert!(s.strip_zero_triangles_of(fixed_ne, system), "the rule acts");
    }

    #[test]
    #[should_panic(expected = "zero_triangle (0xa261c0) with types tables that are not complete (slot 144")]
    fn a_zero_triangle_with_another_mark_stops_at_the_act() {
        let (mut s, _, _, [fixed_ne, system]) = fixed_point_on_two_lines();
        mark_the_tables(&mut s, "slot 144 (DCM2_d_node::exciting, 0x402650)");
        s.strip_zero_triangles_of(fixed_ne, system);
    }

    /// A fixed point 1 on a fixed line 2, and a free line 3 through the point, parallel to the line 2. The
    /// between-fixed COINCIDENT of 1 and 2 is in the list "d_fixed_ne", and the COINCIDENT 10 of 1 and 3 is of the
    /// application. The result is the system, the three g nodes, the COINCIDENT 10, and the lists "d_fixed_ne" and
    /// `system_dimension_list`.
    #[allow(clippy::type_complexity)]
    fn fixed_point_on_two_lines() -> (System<TestApp>, [Id<GNode>; 3], Id<DNode>, [Id<NodeList<DNode>>; 2]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([1.0, 2.0]));
        app.shapes.insert(2, Shape::Line([0.0, 2.0], [1.0, 0.0]));
        app.shapes.insert(3, Shape::Line([1.0, 2.0], [2.0, 0.0]));
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let (point, fixed_line, line) = (g[0], g[1], g[2]);
        s.fix(point);
        s.fix(fixed_line);
        let app_d = s.add_d(AppPtr::from_addr(10), point, line).expect("a COINCIDENT");
        let main = s.main;
        let (fixed_ne, system) = (s.temporary_d_list(main), s.partitions[main].system_dimensions);
        let between = s.make_constraint(point, fixed_line, ConstraintKind::COINCIDENT, fixed_ne);
        s.d_nodes[between].flags |= super::D_BETWEEN_FIXED;
        for (x, class) in [(point, 3), (fixed_line, 1), (line, 2)] {
            s.g_nodes[x].identity_class = class;
        }
        s.g_nodes[fixed_line].classes[0] = 1;
        s.g_nodes[line].classes[0] = 1;
        (s, [point, fixed_line, line], app_d, [fixed_ne, system])
    }

    /// The circle 1 at the origin (radius 1) with its centre point 2 (a CONCENTRIC), the line 3 through the centre
    /// point (a COINCIDENT), and the points 4 at (1, 0) and 5 at `other`, each COINCIDENT to the circle and to the line.
    fn two_points_on_a_circle_and_a_line_of_its_centre(other: [f64; 2]) -> System<TestApp> {
        let mut app = TestApp::default();
        let shapes = [
            Shape::Circle([0.0, 0.0], 1.0),
            Shape::Point([0.0, 0.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Point([1.0, 0.0]),
            Shape::Point(other),
        ];
        for (a, shape) in (1..).zip(shapes) {
            app.shapes.insert(a, shape);
        }
        let pairs = [(2, 1, DType::Concentric), (2, 3, DType::Coincident)]
            .into_iter()
            .chain(
                [4, 5]
                    .into_iter()
                    .flat_map(|q| [(q, 1, DType::Coincident), (q, 3, DType::Coincident)]),
            );
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=5)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        for (ad, (a, b, kind)) in (10..).zip(pairs) {
            s.app.dimensions.insert(ad, (kind, 0.0));
            s.add_d(AppPtr::from_addr(ad), g[a - 1], g[b - 1])
                .expect("a constraint");
        }
        s
    }

    #[test]
    fn two_points_on_the_two_sides_of_the_centre_pass_the_guard_of_the_graph() {
        let s = two_points_on_a_circle_and_a_line_of_its_centre([-1.0, 0.0]);
        s.guard_circle_line_points_of_graph(s.main);
    }

    #[test]
    fn two_points_of_one_identity_class_on_one_side_pass_the_guard_of_the_graph() {
        let mut s = two_points_on_a_circle_and_a_line_of_its_centre([1.0, 0.0]);
        let points: Vec<_> = crate::model::list::nodes_of(&s.g_nodes, &s.g_lists, s.partitions[s.main].unknown)
            .into_iter()
            .filter(|&g| s.geometry(g).kind == crate::model::kinds::GeometryKind::POINT)
            .collect();
        for g in points {
            s.g_nodes[g].identity_class = 4;
        }
        s.guard_circle_line_points_of_graph(s.main);
    }

    #[test]
    #[should_panic(expected = "prune_excess_intersection_points (0xa24080) of two points or more on one side")]
    fn two_points_on_one_side_of_the_centre_stop_the_guard_of_the_graph() {
        let s = two_points_on_a_circle_and_a_line_of_its_centre([1.0, 0.0]);
        s.guard_circle_line_points_of_graph(s.main);
    }

    #[test]
    fn a_perpendicular_with_no_variable_stops_the_zero_triangle_of_two_lines() {
        use crate::model::kinds::ConstraintKind;
        let (mut s, [a, b]) = circle_and_two_tangent_lines();
        assert!(!s.perpendicular_with_no_variable(b, a), "no d node of the two lines");
        let main = s.main;
        let list = s.temporary_d_list(main);
        let d = s.make_constraint(a, b, ConstraintKind::PERPENDICULAR, list);
        assert!(s.perpendicular_with_no_variable(b, a));
        let variable = s.g_nodes.iter().next().map(|(g, _)| g).expect("a g node");
        s.dimension_variables.insert(d, variable);
        assert!(!s.perpendicular_with_no_variable(b, a), "a variable at +128");
        s.dimension_variables.remove(&d);
        s.d_nodes[d].kind = ConstraintKind::ANGLE;
        assert!(!s.perpendicular_with_no_variable(b, a), "an ANGLE");
    }

    #[test]
    fn two_lines_of_different_classes_give_the_tangent_rule_no_work() {
        let (mut s, [a, b]) = circle_and_two_tangent_lines();
        s.g_nodes[a].identity_class = 1;
        s.g_nodes[b].identity_class = 2;
        s.guard_tan_tan_par_alignments(s.main);
        s.g_nodes[b].identity_class = 0;
        s.g_nodes[a].identity_class = 0;
        s.guard_tan_tan_par_alignments(s.main);
    }

    #[test]
    fn two_identical_lines_with_no_specified_alignment_give_the_tangent_rule_no_work() {
        let (mut s, [a, b]) = circle_and_two_tangent_lines();
        s.g_nodes[a].identity_class = 3;
        s.g_nodes[b].identity_class = 3;
        s.guard_tan_tan_par_alignments(s.main);
    }

    #[test]
    #[should_panic(expected = "DCM2_tan_tan_par_alignments (0x267a60) for two identical lines")]
    fn two_identical_lines_with_a_specified_tangent_alignment_stop_the_tangent_rule() {
        let (mut s, [a, b]) = circle_and_two_tangent_lines();
        s.g_nodes[a].identity_class = 3;
        s.g_nodes[b].identity_class = 3;
        let h = crate::model::list::nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[b].bonds)[0];
        let d = s.bonds[h].d_node;
        s.d_nodes[d].data.flags |= super::flags::ALIGNMENT_SPECIFIED;
        s.guard_tan_tan_par_alignments(s.main);
    }

    /// The bond of the circle of the TANGENT of the line `line` in the model of [`circle_and_two_tangent_lines_at`].
    fn circle_bond(s: &System<TestApp>, line: Id<GNode>) -> crate::model::arena::Id<crate::system::nodes::Bond> {
        let h = crate::model::list::nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[line].bonds)[0];
        s.bonds[h].pair.expect("a pair")
    }

    #[test]
    fn the_tangent_triangle_of_two_lines_in_different_parallel_classes_gives_0() {
        let (mut s, [a, b]) = circle_and_two_tangent_lines_at(1.0);
        let main = s.main;
        assert!(!s.centre_point_on_line(main), "no point joins the centre of the circle");
        s.g_nodes[a].classes[0] = 1;
        s.g_nodes[b].classes[0] = 2;
        let (h, system) = (circle_bond(&s, a), s.partitions[main].system_dimensions);
        assert_eq!(s.zero_tangent_triangle(h, system), 0);
    }

    #[test]
    fn two_parallel_lines_on_the_two_sides_of_a_circle_stay_two_lines() {
        let (mut s, [a, b]) = circle_and_two_tangent_lines();
        s.g_nodes[a].classes[0] = 1;
        s.g_nodes[b].classes[0] = 1;
        let (h, system) = (circle_bond(&s, a), s.partitions[s.main].system_dimensions);
        assert_eq!(
            s.zero_tangent_triangle(h, system),
            0,
            "the two touch points are opposite"
        );
        assert!(s.d_lists[system].head().is_none());
    }

    #[test]
    fn two_parallel_lines_that_touch_a_circle_at_one_point_become_one_line() {
        use crate::model::status::NodeStatus;
        let (mut s, [a, b]) = circle_and_two_tangent_lines_at(1.0);
        s.g_nodes[a].classes[0] = 1;
        s.g_nodes[b].classes[0] = 1;
        let (h, system) = (circle_bond(&s, a), s.partitions[s.main].system_dimensions);
        let tangent = s.bonds[circle_bond(&s, b)].d_node;
        assert_eq!(s.zero_tangent_triangle(h, system), 1);
        let new = s.d_lists[system].head().expect("the new d node is at the head");
        assert_eq!(s.d_nodes[new].kind, ConstraintKind::COINCIDENT);
        assert_eq!(
            s.d_nodes[new].bonds.map(|x| s.bonds[x].g_node),
            [a, b],
            "make_constraint(L, IDENTICAL, M)"
        );
        assert!(s.d_nodes[tangent].s_status.contains(&(NodeStatus::Pruned as i32)));
        assert_eq!(
            s.zero_tangent_triangle(h, system),
            0,
            "the pruned TANGENT is not active"
        );
    }

    #[test]
    fn two_fixed_lines_give_the_tangent_triangle_no_work() {
        let (mut s, [a, b]) = circle_and_two_tangent_lines_at(1.0);
        s.g_nodes[a].classes[0] = 1;
        s.g_nodes[b].classes[0] = 1;
        s.fix(a);
        s.fix(b);
        let (h, system) = (circle_bond(&s, a), s.partitions[s.main].system_dimensions);
        assert_eq!(s.zero_tangent_triangle(h, system), 0);
    }

    #[test]
    fn a_line_with_two_fixed_points_of_different_classes_is_pinned() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        app.shapes.insert(3, Shape::Point([1.0, 0.0]));
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        app.dimensions.insert(11, (DType::Coincident, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a COINCIDENT");
        s.add_d(AppPtr::from_addr(11), g[0], g[2]).expect("a COINCIDENT");
        assert!(!s.line_coi_to_two_fixed_points(g[0]), "no fixed point");
        s.fix(g[1]);
        assert!(!s.line_coi_to_two_fixed_points(g[0]), "one fixed point");
        s.fix(g[2]);
        assert!(
            s.line_coi_to_two_fixed_points(g[0]),
            "two fixed points with the class 0"
        );
        s.g_nodes[g[1]].identity_class = 5;
        s.g_nodes[g[2]].identity_class = 5;
        assert!(!s.line_coi_to_two_fixed_points(g[0]), "two fixed points of one class");
        assert!(!s.line_coi_to_two_fixed_points(g[1]), "a point is not a line");
    }
}
