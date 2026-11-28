//! `DCM2_imply_identical_patterns(unknown_list, system_dimension_list, patterned)` (0x7ea9a0, decompiled line 1261 of
//! `prune_overconstrained`): two linear patterns that make one pattern, and the PATTERNED constraints that the stars
//! of the lines imply (task B.4).
//!
//! The rule has four parts after its entry tests:
//!
//! 1. The linear pattern nodes with a star in their active bonds, and a test for two of them with parallel references
//!    ([`System::parallel_pattern_references`]).
//! 2. For each pattern star of the list: the parallel branch ([`System::identical_patterns_parallel`]) if two
//!    references are parallel, and then `imply_identical_patterns_case_3` (0x7e07c0,
//!    [`System::identical_patterns_case_3`]).
//! 3. The circles of the closed circular patterns ([`System::guard_identical_circular_patterns`]).
//! 4. The lines with COINCIDENT bonds ([`System::identical_pattern_lines`]).
//!
//! The port has the paths that `gdb` measured in `x2_comsol_pattern`: 29 calls, each with the result 0. 20 calls have
//! the count 0 of the PATTERNED constraints and return at once. The other 9 calls have these paths:
//!
//! - Step 1219 (call 14) and the calls 17 and 21 (the count 10): three linear pattern nodes with an active star, and
//!   their three pairs of references are not parallel. Of the three `case_3` calls, two return at the gact (not a
//!   point). The third reads the COINCIDENT bonds of its gact (the count 4 with one identical) and one circle, which
//!   has no active star bond. No node is a circular pattern node. The line walk reads 8 lines. 6 lines have active
//!   COINCIDENT bonds and get `store_all_active(42)`. The 4 star bonds of the lines g4, g5, g7, and g8 (the identity
//!   classes) have a pattern node with two active bonds and a value, and each line is `perpendicular` to its
//!   reference. The 6 points of their COINCIDENT bonds give 4 star bonds. Each partner is `coincident_to` the partner
//!   of the line, and the two references are not parallel.
//! - The calls 18, 22, 24, and 27 (the count 5): two linear pattern nodes, not parallel. The two `case_3` calls return
//!   at the gact. The line walk gets 4 lines that are perpendicular to their references, and their points have no
//!   active star bond.
//! - The calls 25 and 28 (step 2623 and step 3120, the count 12): five linear pattern nodes, and the references of the
//!   seventh pair (in the sequence of the stack) are parallel. Thus each star gets the parallel branch. Three gacts are
//!   points: one has no COINCIDENT bond, and the points of the COINCIDENT lines of the two others have no active star
//!   bond. Of the 6 lines, 2 are in the parallel class of the reference, and `DCM2_geometries_parallel` gives 0 three
//!   times and 1 one time. Then the five `case_3` calls and the line walk, as in step 1219.
//!
//! No call reads the tree store (`DCM2_pattern_tree_store::get_tree`, 0x8003b0), `DCM2_pattern_tree::mult` (0x7fe380),
//! `bond_exists` (0x7cc550), or `line_through_points` (0x5f18d0). Thus the port has no tree store, and each branch that
//! reads it is a named panic. The cad model of the seed 4376 of the generator gets to the stars of the points in the
//! parallel branch, where each `line_through_points` gives null ([`System::identical_parallel_point_stars`]). Each
//! branch that can make a constraint is also a named panic, thus the result of the port is always `false`.
//!
//! Each `store_all_active` fills a stack, and the rule reads each stack from its top ([`System::stack_of_kind`]).

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::super::failure::rig::geometries_parallel;
use super::super::nodes::GNode;
use super::super::pattern_star::PATTERN_STAR_D;
use super::super::star::StarKind;
use super::super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

impl<F: Application> System<F> {
    /// `DCM2_imply_identical_patterns(unknown_list, system_dimension_list, patterned)` (0x7ea9a0). The result is `true`
    /// if the rule made a constraint, which the port does not do. O(n + l² + s·a·b) for the n nodes of the list, the l
    /// linear pattern nodes, and the a and b active bonds of the ends and the lines of the s stars.
    ///
    /// 1. With the count 1 or less of the PATTERNED constraints (global data +80), or with an empty list, the result is
    ///    `false`.
    /// 2. [`Self::parallel_pattern_references`] of the linear pattern nodes with a star
    ///    ([`Self::linear_patterns_with_stars`]).
    /// 3. For each node of the list that is a pattern star (slot 134, `pattern_star`) and whose third star d node (+544)
    ///    has an active first bond (+120, +52 is 0): [`Self::identical_patterns_parallel`] if the references are
    ///    parallel, then [`Self::identical_patterns_case_3`].
    /// 4. [`Self::guard_identical_circular_patterns`] and [`Self::identical_pattern_lines`].
    ///
    /// # Panics
    ///
    /// In each branch that no scenario reaches (task B.4).
    pub(crate) fn imply_identical_patterns(&self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.patterned <= 1 {
            return false;
        }
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        if nodes.is_empty() {
            return false;
        }
        let parallel = self.parallel_pattern_references(&self.linear_patterns_with_stars(&nodes));
        for &g in &nodes {
            let is_pattern_star = self.g_nodes[g]
                .star
                .as_ref()
                .is_some_and(|data| data.kind == StarKind::Pattern);
            if !is_pattern_star {
                continue;
            }
            let third = self.star_d_nodes(g)[2];
            if self.bonds[self.d_nodes[third].bonds[0]].passive {
                continue;
            }
            if parallel {
                self.identical_patterns_parallel(g);
            }
            self.identical_patterns_case_3(g);
        }
        self.guard_identical_circular_patterns(&nodes);
        self.identical_pattern_lines(&nodes);
        false
    }

    /// The first loop of the rule (decompiled lines 225 to 287): each linear pattern node of `nodes` (slot 135,
    /// `pattern_node`, and slot 137, `linear_pattern_node`) with a d node of the type 42 in its active bonds (the first
    /// bonds of the full bond list +168, as many as its active count +16). The rule pushes them on a stack, thus the
    /// result is in the opposite sequence of the list. O(n + b).
    fn linear_patterns_with_stars(&self, nodes: &[Id<GNode>]) -> Vec<Id<GNode>> {
        let mut linear: Vec<Id<GNode>> = nodes
            .iter()
            .copied()
            .filter(|&g| {
                self.geometry(g).kind == GeometryKind::LINEAR_PATTERN
                    && self
                        .active_bonds(g)
                        .into_iter()
                        .any(|h| self.d_nodes[self.bonds[h].d_node].kind == PATTERN_STAR_D)
            })
            .collect();
        linear.reverse();
        linear
    }

    /// The pairs of the rule (decompiled lines 288 to 341): `true` if two pattern nodes i < j of `linear` that are not in
    /// one positive identity class (+144) have references (slot 369, `pattern_reference`) in one parallel class
    /// (`DCM2_g_node::parallel`, 0x48d0b0). The walk stops at the first such pair. O(l²).
    fn parallel_pattern_references(&self, linear: &[Id<GNode>]) -> bool {
        linear.iter().enumerate().any(|(i, &a)| {
            let class = self.g_nodes[a].identity_class;
            let reference = self.pattern_reference(a);
            linear[i + 1..].iter().any(|&b| {
                (class <= 0 || class != self.g_nodes[b].identity_class)
                    && self.same_parallel_class(reference, self.pattern_reference(b))
            })
        })
    }

    /// The entry test of the parallel branch and of `case_3`: the pattern node P of `star` (the g node of the first bond
    /// of its third star d node, +544) is a linear pattern, and the gact is a point. The result is `(P, gact)`. O(1).
    fn linear_star_with_point_gact(&self, star: Id<GNode>) -> Option<(Id<GNode>, Id<GNode>)> {
        let pattern = self.star_third_node(star);
        let gact = self.gact_node(star);
        (self.geometry(pattern).kind == GeometryKind::LINEAR_PATTERN && self.geometry(gact).kind == GeometryKind::POINT)
            .then_some((pattern, gact))
    }

    /// The parallel branch of the rule for the pattern star `star` (decompiled lines 358 to 528). O(a·b) for the a
    /// active COINCIDENT bonds of the gact and the b active COINCIDENT bonds of its lines.
    ///
    /// The pattern node P (the third end of the star) must be a linear pattern, and the gact must be a point. R is the
    /// reference of P. For each active COINCIDENT bond of the gact, from the top of the stack, to a line L: L must not be
    /// in the parallel class of R, and `DCM2_geometries_parallel(L, R, linear, angular)` (0x5c00e0, the resolutions of
    /// the manager globals +88 and +96) must be false. Then each active COINCIDENT bond of L to a point X that is not
    /// in the positive identity class (+144) of the gact gets [`Self::identical_parallel_point_stars`].
    ///
    /// Measured with `gdb` in the calls 25 and 28 of `x2_comsol_pattern`: each such point X has no active star bond.
    ///
    /// # Panics
    ///
    /// Where [`Self::identical_parallel_point_stars`] panics.
    fn identical_patterns_parallel(&self, star: Id<GNode>) {
        let Some((pattern, gact)) = self.linear_star_with_point_gact(star) else {
            return;
        };
        let reference = self.pattern_reference(pattern);
        let goth = self.goth_node(star);
        let class = self.g_nodes[gact].identity_class;
        let view = self.bond_globals().view;
        let angular = self.globals.resolutions.angular;
        for h in self.stack_of_kind(gact, ConstraintKind::COINCIDENT) {
            let line = self.other_node(h);
            if !self.is_line(line)
                || self.same_parallel_class(line, reference)
                || geometries_parallel(
                    &self.bond_geometry(line),
                    &self.bond_geometry(reference),
                    angular,
                    &view,
                )
            {
                continue;
            }
            for k in self.stack_of_kind(line, ConstraintKind::COINCIDENT) {
                let point = self.other_node(k);
                let other = self.g_nodes[point].identity_class;
                if self.geometry(point).kind != GeometryKind::POINT || (other > 0 && other == class) {
                    continue;
                }
                self.identical_parallel_point_stars(point, pattern, reference, goth);
            }
        }
    }

    /// The walk of the stars of a point X in the parallel branch (decompiled lines 436 to 490). `pattern` is the
    /// pattern node P of the star of the gact, `reference` is its reference R, and `goth` is the goth of that star. O(b)
    /// for the b active star bonds of X and their `line_through_points`.
    ///
    /// For each active star bond k of X (`store_all_active(42)`, from the top of the stack), with its star partner Y
    /// (`DCM2_h_node::star_partner`) and the pattern node Q of its star (`DCM2_h_node::pattern_star`, then the third
    /// end): Q must not be P, Q must be a linear pattern, and R must be in the parallel class of the reference of Q.
    /// Then `line_through_points(goth, Y, null, null, true)` (0x5f18d0, [`Self::line_through_points`]).
    ///
    /// Measured with `gdb` in the cad model of the seed 4376 of the generator (the size 30): 8 star bonds pass the
    /// tests, and each `line_through_points` gives null. No call of `x2_comsol_pattern` gets here.
    ///
    /// # Panics
    ///
    /// For a line through the goth and Y: the PARALLEL test of that line, the multiplier (slot 293), and slot 374
    /// (`replace_by`) come with task B.4.
    fn identical_parallel_point_stars(
        &self,
        point: Id<GNode>,
        pattern: Id<GNode>,
        reference: Id<GNode>,
        goth: Id<GNode>,
    ) {
        for k in self.stack_of_kind(point, PATTERN_STAR_D) {
            let partner = self
                .bond_star_partner(k)
                .expect("a star bond of a point has a star partner (slot 277)");
            let other = self.star_bond_pattern(k);
            if other == pattern
                || self.geometry(other).kind != GeometryKind::LINEAR_PATTERN
                || !self.same_parallel_class(reference, self.pattern_reference(other))
            {
                continue;
            }
            assert!(
                self.line_through_points(goth, partner).is_none(),
                "the line through the goth and a star partner in the parallel branch of DCM2_imply_identical_patterns \
                 (0x7ea9a0, decompiled lines 463 to 489) comes with task B.4"
            );
        }
    }

    /// `imply_identical_patterns_case_3(star, store)` (0x7e07c0) of the pattern star `star`. The result is `true` if
    /// the function made two pattern nodes identical, which the port does not do. O(a·b) for the a active COINCIDENT
    /// bonds of the gact and the b active star bonds of its circles.
    ///
    /// The pattern node P (the third end of the star) must be a linear pattern, and the gact must be a point. Then each
    /// active COINCIDENT bond of the gact, from the top of the stack, to a circle (the type 2 only, the filter of
    /// `active_bond_iter`) gets `store_all_active(42)` of the circle. A star bond whose pattern node (`pattern_star`,
    /// then the third end) is P does not change the walk.
    ///
    /// Measured with `gdb` in `x2_comsol_pattern`: of the 27 calls, the gact of 18 stars is not a point, 4 gacts have no
    /// COINCIDENT bond to a circle, and the one circle of each of the 5 other gacts has no active star bond.
    ///
    /// # Panics
    ///
    /// For a star bond of a circle with a pattern node that is not P: the tree of that pattern node
    /// (`DCM2_pattern_tree_store::get_tree`, 0x8003b0) and the walk of `case_3` after it come with task B.4.
    fn identical_patterns_case_3(&self, star: Id<GNode>) {
        let Some((pattern, gact)) = self.linear_star_with_point_gact(star) else {
            return;
        };
        for h in self.stack_of_kind(gact, ConstraintKind::COINCIDENT) {
            let circle = self.other_node(h);
            if self.geometry(circle).kind != GeometryKind::CIRCLE {
                continue;
            }
            assert!(
                self.stack_of_kind(circle, PATTERN_STAR_D)
                    .into_iter()
                    .all(|k| self.star_bond_pattern(k) == pattern),
                "the tree store (get_tree, 0x8003b0) of imply_identical_patterns_case_3 (0x7e07c0) comes with task B.4"
            );
        }
    }

    /// The third loop of the rule (decompiled lines 552 to 826): the circles of a circular pattern node (slot 138,
    /// `circular_pattern_node`) with its +540 not 0 and the sense of its geometry determined (slot 102,
    /// [`Self::sense_determined`]). O(n).
    ///
    /// Measured with `gdb` in `x2_comsol_pattern`: no list of a call with more than one PATTERNED constraint has a
    /// circular pattern node.
    ///
    /// # Panics
    ///
    /// For such a node: its pattern tree, the subtrees of its circles, and
    /// `patterned_centre_concentric_by_tangencies` (decompiled lines 567 to 969) come with task B.4.
    fn guard_identical_circular_patterns(&self, nodes: &[Id<GNode>]) {
        for &g in nodes {
            let closed = self.circular_pattern_int_540(g).is_some_and(|v| v != 0) && self.sense_determined(g);
            assert!(
                !closed,
                "the circles of a circular pattern in DCM2_imply_identical_patterns (0x7ea9a0, decompiled lines 567 to \
                 969) come with task B.4"
            );
        }
    }

    /// The line walk of the rule (decompiled lines 1015 to 1200). O(n + l·s·a·b) for the l lines, their s star bonds
    /// and a COINCIDENT bonds, and the b star bonds of the points.
    ///
    /// Each line of `nodes` with no flag of the auto reset flag gets `set_flag_on_identicals`. A line with active
    /// COINCIDENT bonds (the low 32 bits of the count) then gets `store_all_active(42)`. For each star bond h of the
    /// line, from the top of the stack, with the pattern node P of its d node (slot 290, `pattern_node`): P must have
    /// two active bonds (+168, its +16) and a value (slot 370, `value_dimensioned`), and the line must be
    /// `perpendicular` (0x48d0d0) to the reference R of P. Then [`Self::identical_pattern_points`] for each COINCIDENT
    /// bond of the line, from the top of the stack.
    fn identical_pattern_lines(&self, nodes: &[Id<GNode>]) {
        let mut flagged = HashSet::new();
        for &line in nodes {
            if !self.is_line(line) || flagged.contains(&line) {
                continue;
            }
            self.flag_active_identicals(line, &mut flagged);
            let coincidents = self.stack_of_kind(line, ConstraintKind::COINCIDENT);
            if coincidents.is_empty() {
                continue;
            }
            for h in self.stack_of_kind(line, PATTERN_STAR_D) {
                let partner = self
                    .bond_star_partner(h)
                    .expect("a star bond of a line has a star partner (slot 277)");
                let pattern = self.star_bond_pattern(h);
                if self.g_nodes[pattern].bond_counts.0[0] != 2 || self.pattern_value_dimensioned(pattern) <= 0 {
                    continue;
                }
                let reference = self.pattern_reference(pattern);
                if !self.perpendicular(line, reference) {
                    continue;
                }
                for &c in &coincidents {
                    self.identical_pattern_points(self.other_node(c), partner, pattern);
                }
            }
        }
    }

    /// The walk of one COINCIDENT bond of a line in [`Self::identical_pattern_lines`] (decompiled lines 1070 to
    /// 1169). `point` is the other node of the bond, `partner` is the star partner of the star bond of the line, and
    /// `pattern` is its pattern node P. O(b) for the b active star bonds of `point`.
    ///
    /// For a point, each active star bond k (`store_all_active(42)`, from the top of the stack) with its star partner Y
    /// (slot 277): if Y is `coincident_to` (0x5f2150) `partner`, the pattern node Q of k must not be in the positive
    /// identity class (+144) of P and must have no value (slot 370). Then the references of P and Q are compared
    /// (`DCM2_g_node::parallel`, 0x48d0b0).
    ///
    /// Measured with `gdb` in `x2_comsol_pattern`: in the 9 calls, the 20 such pairs of references are not parallel.
    ///
    /// # Panics
    ///
    /// For two parallel references: `line_through_points` (0x5f18d0), `DCM2_g_node::patterned`, and
    /// `make_pattern_constraint` (decompiled lines 1111 to 1157) come with task B.4.
    fn identical_pattern_points(&self, point: Id<GNode>, partner: Id<GNode>, pattern: Id<GNode>) {
        if self.geometry(point).kind != GeometryKind::POINT {
            return;
        }
        let class = self.g_nodes[pattern].identity_class;
        let reference = self.pattern_reference(pattern);
        for k in self.stack_of_kind(point, PATTERN_STAR_D) {
            let end = self
                .bond_star_partner(k)
                .expect("a star bond of a point has a star partner (slot 277)");
            if !self.coincident_to(end, partner) {
                continue;
            }
            let other = self.star_bond_pattern(k);
            let other_class = self.g_nodes[other].identity_class;
            if (class > 0 && class == other_class) || self.pattern_value_dimensioned(other) > 0 {
                continue;
            }
            assert!(
                !self.same_parallel_class(reference, self.pattern_reference(other)),
                "line_through_points and make_pattern_constraint in the line walk of DCM2_imply_identical_patterns \
                 (0x7ea9a0, decompiled lines 1111 to 1157) come with task B.4"
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::super::prune_guards::tests::{constrain, lines, points};
    use super::super::tree::tests::with_classes;
    use super::*;
    use crate::model::geometry::GeometryValue;
    use crate::system::test_app::{Shape, TestApp};

    /// Add the geometries `a` and `b` (the application pointers 30 and 31), a linear pattern of `reference` (32), and a
    /// PATTERNED d node (33) of the two geometries with its star. The count of the PATTERNED constraints becomes 2. The
    /// result gives the two geometries and the pattern node.
    fn second_star(s: &mut System<TestApp>, reference: Id<GNode>, a: Shape, b: Shape) -> [Id<GNode>; 3] {
        s.app.shapes.insert(30, a);
        s.app.shapes.insert(31, b);
        s.app.dimensions.insert(33, (DType::Patterned, 0.0));
        s.app.multipliers.insert(33, 1);
        let x = s.add_g(AppPtr::from_addr(30)).expect("the first end");
        let y = s.add_g(AppPtr::from_addr(31)).expect("the second end");
        let pattern = s
            .add_pattern(AppPtr::from_addr(32), reference)
            .expect("a second linear pattern");
        let d = s
            .add_d3(AppPtr::from_addr(33), x, y, pattern)
            .expect("a second patterned dimension");
        s.prepare_patterned_for_resolve(d, true);
        let main = s.main;
        s.partitions[main].global_data.patterned = 2;
        [x, y, pattern]
    }

    /// Give the cached value of a line with the direction `direction` to `g`.
    fn as_line(s: &mut System<TestApp>, g: Id<GNode>, direction: [f64; 2]) {
        s.geometry_mut(g).cached = Some(GeometryValue::Line {
            point: Vec2::new(0.0, 0.0),
            direction: Vec2::new(direction[0], direction[1]),
        });
    }

    #[test]
    fn one_star_gives_false_and_one_patterned_constraint_gives_false_at_once() {
        let (mut s, _, _) = points();
        let main = s.main;
        assert!(!s.imply_identical_patterns(main), "one PATTERNED constraint");
        s.partitions[main].global_data.patterned = 2;
        assert!(!s.imply_identical_patterns(main));
    }

    #[test]
    fn the_stack_of_the_linear_patterns_has_the_opposite_sequence_of_the_list() {
        let (mut s, g, _) = points();
        let [.., second] = second_star(&mut s, g[0], Shape::Point([0.0, 2.0]), Shape::Point([3.0, 2.0]));
        let nodes = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[s.main].unknown);
        let in_list: Vec<_> = nodes.iter().copied().filter(|&n| n == second || n == g[3]).collect();
        assert_eq!(in_list.len(), 2);
        assert_eq!(s.linear_patterns_with_stars(&nodes), [in_list[1], in_list[0]]);
        assert!(
            !s.parallel_pattern_references(&[second, g[3]]),
            "the class 0 is not a parallel class"
        );
        s.g_nodes[g[0]].classes[0] = 5;
        assert!(
            s.parallel_pattern_references(&[second, g[3]]),
            "one reference with a parallel class"
        );
        s.g_nodes[second].identity_class = 3;
        s.g_nodes[g[3]].identity_class = 3;
        assert!(
            !s.parallel_pattern_references(&[second, g[3]]),
            "one positive identity class"
        );
        assert!(!s.imply_identical_patterns(s.main));
    }

    #[test]
    #[should_panic(expected = "the line through the goth and a star partner in the parallel branch")]
    fn the_parallel_branch_stops_at_a_line_through_the_goth_and_a_star_partner() {
        let (mut s, mut g, _) = points();
        s.app.shapes.insert(12, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        s.app.shapes.insert(13, Shape::Line([1.0, 0.0], [0.0, 1.0]));
        s.app.shapes.insert(14, Shape::Line([0.0, 0.0], [1.0, 1.0]));
        let reference = s.add_g(AppPtr::from_addr(12)).expect("the second reference");
        let line = s.add_g(AppPtr::from_addr(13)).expect("a line across the references");
        let across = s
            .add_g(AppPtr::from_addr(14))
            .expect("a second line across the references");
        let [x, y, pattern] = second_star(&mut s, reference, Shape::Point([0.0, 2.0]), Shape::Point([3.0, 2.0]));
        g.extend([reference, line, across, x, y, pattern]);
        with_classes(&mut s, &g);
        s.g_nodes[g[0]].classes[0] = 5;
        s.g_nodes[reference].classes[0] = 5;
        let main = s.main;
        assert!(!s.imply_identical_patterns(main), "the gacts have no COINCIDENT bond");
        for end in [g[1], g[2], x] {
            constrain(&mut s, end, line, ConstraintKind::COINCIDENT);
        }
        assert!(
            !s.imply_identical_patterns(main),
            "no line goes through the goth and the star partner"
        );
        for end in [g[1], g[2], y] {
            constrain(&mut s, end, across, ConstraintKind::COINCIDENT);
        }
        s.imply_identical_patterns(main);
    }

    #[test]
    fn a_line_of_the_gact_parallel_to_the_reference_is_not_read() {
        let (mut s, mut g, _) = points();
        s.app.shapes.insert(12, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        s.app.shapes.insert(13, Shape::Line([0.0, 3.0], [1.0, 0.0]));
        let reference = s.add_g(AppPtr::from_addr(12)).expect("the second reference");
        let line = s
            .add_g(AppPtr::from_addr(13))
            .expect("a line parallel to the references");
        let second = second_star(&mut s, reference, Shape::Point([0.0, 2.0]), Shape::Point([3.0, 2.0]));
        g.extend([reference, line]);
        g.extend(second);
        with_classes(&mut s, &g);
        s.g_nodes[g[0]].classes[0] = 5;
        s.g_nodes[reference].classes[0] = 5;
        for end in [g[1], g[2]] {
            constrain(&mut s, end, line, ConstraintKind::COINCIDENT);
        }
        assert!(!s.imply_identical_patterns(s.main), "DCM2_geometries_parallel is true");
        s.g_nodes[line].classes[0] = 5;
        assert!(!s.imply_identical_patterns(s.main), "the line is in the parallel class");
    }

    #[test]
    #[should_panic(expected = "the tree store (get_tree, 0x8003b0) of imply_identical_patterns_case_3 (0x7e07c0)")]
    fn a_circle_of_the_gact_with_the_star_of_another_pattern_stops_case_3() {
        let (mut s, g, _) = points();
        let [circle, ..] = second_star(
            &mut s,
            g[0],
            Shape::Circle([0.0, 1.0], 0.5),
            Shape::Circle([3.0, 1.0], 0.5),
        );
        let main = s.main;
        assert!(!s.imply_identical_patterns(main), "the gact has no COINCIDENT bond");
        for &end in &g[1..3] {
            constrain(&mut s, end, circle, ConstraintKind::COINCIDENT);
        }
        s.imply_identical_patterns(main);
    }

    #[test]
    #[should_panic(expected = "the circles of a circular pattern in DCM2_imply_identical_patterns (0x7ea9a0")]
    fn a_circular_pattern_with_its_count_and_its_sense_stops() {
        let (mut s, g, _) = points();
        let pattern = s.add_pattern(AppPtr::from_addr(11), g[1]).expect("a circular pattern");
        let main = s.main;
        s.partitions[main].global_data.patterned = 2;
        assert!(!s.imply_identical_patterns(main), "+540 is 0");
        s.g_nodes[pattern].pattern.as_mut().expect("the pattern data").int_540 = 4;
        assert!(!s.imply_identical_patterns(main), "the sense is not determined");
        s.init_sense(pattern, 1, false);
        s.imply_identical_patterns(main);
    }

    /// The model of [`lines`] with a value of its pattern node, a PARALLEL of the pattern node and its reference (thus
    /// two active bonds), and a second star of the points X and Y with a pattern of a second reference. The line g1 is
    /// perpendicular to the reference g0, and a COINCIDENT joins g1 and X. The result gives the nodes 0 to 3, the
    /// second reference, and X, Y, and the second pattern node.
    fn perpendicular_line() -> (System<TestApp>, Vec<Id<GNode>>) {
        let (mut s, mut g, _) = lines();
        as_line(&mut s, g[1], [1.0, 0.0]);
        as_line(&mut s, g[2], [1.0, 0.0]);
        s.app.dimensions.insert(21, (DType::PatternValue, 1.5));
        s.add_r(AppPtr::from_addr(21), g[3]).expect("the step of the pattern");
        constrain(&mut s, g[3], g[0], ConstraintKind::PARALLEL);
        s.app.shapes.insert(12, Shape::Line([0.0, 1.0], [0.0, 1.0]));
        let reference = s.add_g(AppPtr::from_addr(12)).expect("the second reference");
        g.push(reference);
        g.extend(second_star(
            &mut s,
            reference,
            Shape::Point([0.0, 2.0]),
            Shape::Point([3.0, 2.0]),
        ));
        with_classes(&mut s, &g);
        s.g_nodes[g[0]].classes[0] = -5;
        s.g_nodes[g[1]].classes[0] = 5;
        constrain(&mut s, g[1], g[5], ConstraintKind::COINCIDENT);
        (s, g)
    }

    #[test]
    fn the_line_walk_needs_the_partner_of_the_point_coincident_to_the_partner_of_the_line() {
        let (mut s, g) = perpendicular_line();
        assert_eq!(
            s.g_nodes[g[3]].bond_counts.0[0], 2,
            "the pattern node has two active bonds"
        );
        assert!(s.pattern_value_dimensioned(g[3]) > 0, "the pattern node has a value");
        assert!(s.perpendicular(g[1], g[0]));
        assert!(!s.imply_identical_patterns(s.main), "Y is not coincident to g2");
        constrain(&mut s, g[6], g[2], ConstraintKind::COINCIDENT);
        assert!(!s.imply_identical_patterns(s.main), "the references are not parallel");
    }

    #[test]
    #[should_panic(expected = "line_through_points and make_pattern_constraint in the line walk")]
    fn the_line_walk_stops_at_two_parallel_references() {
        let (mut s, g) = perpendicular_line();
        constrain(&mut s, g[6], g[2], ConstraintKind::COINCIDENT);
        s.g_nodes[g[4]].classes[0] = -5;
        s.imply_identical_patterns(s.main);
    }
}
