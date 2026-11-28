//! `DCM2_pattern_implies_coincident(unknown_list, list)` (0x7efb70): the implied COINCIDENT and CONCENTRIC
//! constraints of the circular patterns (task B.4).
//!
//! `prune_overconstrained` (0x644410) calls the rule two times. In each pass of the rules, the decompiled line 1255
//! gives `system_dimension_list` as the list, and a result that is not 0 starts the rules again. After the rules, the
//! line 1931 gives null, and the caller does not read the result.
//!
//! The port has the paths that `gdb` measured in `x2_comsol_pattern`: 49 calls, each with the result 0. No call gets
//! to `find_circular_path`, `imply_coincidents`, `gather_tree`, a pattern tree, or the `store_all_active(42)` of the
//! closed pattern step. From the reading, the rule has no abort test. The calls before step 1682 have these paths:
//!
//! - In step 1219 (the sixth `DCM_re_evaluate`), the partition with 24 nodes (7 points, 10 lines, 1 circle, 3 star
//!   nodes, and 3 linear patterns) gets the two calls with the count 10 of the PATTERNED constraints. With the list,
//!   the walk flags 21 nodes (three are identicals of a previous node) and reads the COINCIDENT bonds of 6 points.
//!   Two points have more than two such bonds (4 and 3). For their pairs of lines, `store_all_active(42)` of the
//!   first line occurs 6 times, `star_partner` 4 times, and the 4 patterns of the stars are linear. The port gives
//!   the same sequence of points, counts, lines, partners, and pattern types. With no list, 6 points have more than
//!   one COINCIDENT bond, `store_all_active(42)` occurs 5 times, and the 2 patterns are linear. The port stops before
//!   this call (at `DCM2_imply_identical_patterns`), thus only the original is measured there.
//! - The other calls before step 1682 have the count 0, or an empty unknown list, and return at once.
//!
//! The circular pattern of step 1682 and the circular pattern of `p4_circular_pattern` go into the steps of the type
//! 17 (refer to [`System::circular_pattern_with_list`] and [`System::circular_pattern_without_list`]). The port does
//! not have two callees of these steps, `process_patterned_rigid_sets` (0x7ccde0) and
//! `pattern_imply_prune_angle_case_one` (0x7e4f00). Their guard is the interpretation of the previous guard of the
//! rule, and it stops where they can act. Each branch that makes a constraint is a named panic. Thus the result of the
//! port is always `false`.
//!
//! Each `DCM2_g_node::store_all_active` (0x5ea880) fills a stack. The rule reads the stack from index 0, which is its
//! top: the opposite sequence of the pushes.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::super::nodes::{Bond, GNode};
use super::super::pattern_star::PATTERN_STAR_D;
use super::super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

impl<F: Application> System<F> {
    /// `DCM2_pattern_implies_coincident(unknown_list, list)` (0x7efb70). `with_list` selects the call with
    /// `system_dimension_list` (line 1255 of `prune_overconstrained`), else the call with null (line 1931). The result
    /// is `true` if the rule made a constraint, which the port does not do. O(n + p·a·b) for the n nodes of the list,
    /// the p points, and the a COINCIDENT bonds and b star bonds of their lines.
    ///
    /// The rule returns 0 at once for an empty unknown list, or if the count of the PATTERNED constraints (the global
    /// data +80 of the first node) is 0. Then [`Self::implies_coincident_with_list`] or
    /// [`Self::implies_coincident_without_list`].
    ///
    /// # Panics
    ///
    /// In the branches of a circular pattern node and in each branch that can make a constraint (task B.4).
    pub(crate) fn pattern_implies_coincident(&self, p: Id<Partition>, with_list: bool) -> bool {
        let partition = &self.partitions[p];
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, partition.unknown);
        if nodes.is_empty() || partition.global_data.patterned == 0 {
            return false;
        }
        if with_list {
            self.implies_coincident_with_list(p, &nodes);
        } else {
            self.implies_coincident_without_list(&nodes);
        }
        false
    }

    /// The branch with a list (decompiled lines 174 to 691). O(n + p·a·b).
    ///
    /// 1. For each node of the list, slot 138 (`circular_pattern_node`). A circular pattern node with its +540 not 0
    ///    and even gets the closed pattern step (lines 190 to 262), which can make a COINCIDENT.
    /// 2. For each node with no flag of the auto reset flag: `set_flag_on_identicals` (0x5efc50). A circular pattern
    ///    node (the type 17) gets [`Self::circular_pattern_with_list`]. A point gets
    ///    [`Self::coincident_lines_with_list`]. The other nodes get nothing.
    ///
    /// # Panics
    ///
    /// For the closed pattern step, and in the steps of a circular pattern node that can make a constraint (task B.4).
    fn implies_coincident_with_list(&self, p: Id<Partition>, nodes: &[Id<GNode>]) {
        for &g in nodes {
            let closed = self.circular_pattern_int_540(g).is_some_and(|v| v != 0 && v & 1 == 0);
            assert!(
                !closed,
                "the closed circular pattern of DCM2_pattern_implies_coincident (0x7efb70, decompiled lines 190 to \
                 262) comes with task B.4"
            );
        }
        let mut flagged = HashSet::new();
        for &g in nodes {
            if flagged.contains(&g) {
                continue;
            }
            self.flag_active_identicals(g, &mut flagged);
            match self.geometry(g).kind {
                GeometryKind::CIRCULAR_PATTERN => self.circular_pattern_with_list(p, g),
                GeometryKind::POINT => self.coincident_lines_with_list(g),
                _ => {}
            }
        }
    }

    /// The steps of a circular pattern node in the branch with a list (decompiled lines 382 to 686). Slot 135
    /// (`pattern_node`) gives the node itself. O(b) in the bonds of the node and of the ends of its stars, plus
    /// `concentric_point`.
    ///
    /// 1. `process_patterned_rigid_sets(pattern, list, unknown_list, true, true)` (0x7ccde0). The port does not have
    ///    it: [`Self::guard_circular_pattern_callees`] stops where it can act.
    /// 2. With C = `concentric_point(pattern, false)` (0x5ffc30) not null: for each active star bond of the type 42 of
    ///    the pattern node, from the top of the stack, if the gact of its pattern star is a line and C is
    ///    `coincident_to` the gact, `imply_coincidents(gact, pattern, C, ..)` (0x7cd700).
    /// 3. If the count of the circles (the global data +12) is more than 2 and the +540 of the node is not 0: the tree
    ///    of the circles of the pattern (`only_circles`) and the CONCENTRIC or IDENTICAL constraints of lines 487 to
    ///    684.
    ///
    /// Measured with `gdb`: in the two calls of `p4_circular_pattern` and in the calls of steps 1682 to 3120 of
    /// `x2_comsol_pattern`, `process_patterned_rigid_sets` gives 0 (`generate_trees`, then `imply_patterned`,
    /// `process_polygon_side`, and `process_patterned_erts`, each with 0). C is the centre point. The gact of the one
    /// star of `p4_circular_pattern` is a point, and the node of `x2_comsol_pattern` has no active star bond. The count
    /// of the circles is 0.
    ///
    /// # Panics
    ///
    /// At `imply_coincidents`, at the tree of step 3, and where the guard of step 1 stops (task B.4).
    fn circular_pattern_with_list(&self, p: Id<Partition>, pattern: Id<GNode>) {
        self.guard_circular_pattern_callees(pattern, "process_patterned_rigid_sets (0x7ccde0)");
        if let Some(centre) = self.concentric_point(pattern, false) {
            for h in self.stack_of_kind(pattern, PATTERN_STAR_D) {
                let Some(star) = self.pattern_star_of_d(self.bonds[h].d_node) else {
                    continue;
                };
                let gact = self.gact_node(star);
                assert!(
                    !self.is_line(gact) || !self.coincident_to(centre, gact),
                    "imply_coincidents (0x7cd700) of DCM2_pattern_implies_coincident (0x7efb70, decompiled line 439) \
                     comes with task B.4"
                );
            }
        }
        let int_540 = self.circular_pattern_int_540(pattern).unwrap_or(0);
        assert!(
            self.partitions[p].global_data.circles <= 2 || int_540 == 0,
            "the tree of the circles of a circular pattern in DCM2_pattern_implies_coincident (0x7efb70, decompiled \
             lines 486 to 684) comes with task B.4"
        );
    }

    /// The guard of the two callees of the circular pattern node `pattern` that the port does not have:
    /// `process_patterned_rigid_sets` (0x7ccde0) in the branch with a list, and `pattern_imply_prune_angle_case_one`
    /// (0x7e4f00) in the branch with no list. O(b) in the bonds of the node and of the ends of its stars.
    ///
    /// Interpretation from the reading of the previous guard of the rule (not a port): `generate_trees` (0x805cd0)
    /// makes a tree only for two bonds of the type 42 on the node, or for ends in the point class of the node, and
    /// `pattern_imply_prune_angle_case_one` acts only if `collect_patterned_set` (0x7c0db0) of a point gact gives more
    /// than two nodes. Thus the guard lets the node pass only if its +540 is 0, its full bond list has one star d node
    /// of the type 42 or none, and each end of that star is a point that is not concentric with the node (the
    /// concentric class +152 in place of the point class) and that has only active bonds of the type 42.
    ///
    /// # Panics
    ///
    /// If the node does not pass: `callee` comes with task B.4.
    fn guard_circular_pattern_callees(&self, pattern: Id<GNode>, callee: &str) {
        let int_540 = self.circular_pattern_int_540(pattern).unwrap_or(0);
        let stars: Vec<_> = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[pattern].bonds)
            .into_iter()
            .map(|h| self.bonds[h].d_node)
            .filter(|&d| self.d_nodes[d].kind == PATTERN_STAR_D)
            .collect();
        let simple_end = |end: Id<GNode>| {
            let mut bonds = Vec::new();
            self.store_active_bonds(end, None, &mut bonds);
            self.geometry(end).kind == GeometryKind::POINT
                && !self.concentric(end, pattern)
                && bonds
                    .iter()
                    .all(|&h| self.d_nodes[self.bonds[h].d_node].kind == PATTERN_STAR_D)
        };
        let passes = int_540 == 0
            && stars.len() <= 1
            && stars.iter().all(|&d| {
                let star = self
                    .pattern_star_of_d(d)
                    .expect("a d node of the type 42 is a star d node of a pattern star");
                simple_end(self.gact_node(star)) && simple_end(self.goth_node(star))
            });
        assert!(
            passes,
            "{callee} of the circular pattern node in DCM2_pattern_implies_coincident (0x7efb70) comes with task B.4"
        );
    }

    /// The point steps of the branch with a list (decompiled lines 288 to 381). O(a²·b) for the a active COINCIDENT
    /// bonds of `point` and the b star bonds of its lines.
    ///
    /// With three or more active COINCIDENT bonds, for each pair of bonds i < j to the lines A and B: each active star
    /// bond h of the type 42 of A (`store_all_active`), if B is not the star partner of h (`DCM2_h_node::star_partner`,
    /// 0x61dd70). If the pattern node of the star of h is circular and not concentric with `point`,
    /// `find_circular_path(3, point, A, B, pattern)` (0x7ef950) and a CONCENTRIC of the pattern node and `point`.
    ///
    /// # Panics
    ///
    /// At `find_circular_path` (task B.4).
    fn coincident_lines_with_list(&self, point: Id<GNode>) {
        let bonds = self.stack_of_kind(point, ConstraintKind::COINCIDENT);
        // `cmp eax, 2` and `jle` at 0x7f087b: the low 32 bits of the count, signed.
        if bonds.len() <= 2 {
            return;
        }
        for (i, &hi) in bonds.iter().enumerate() {
            let a = self.other_node(hi);
            if !self.is_line(a) {
                continue;
            }
            for &hj in &bonds[i + 1..] {
                let b = self.other_node(hj);
                if !self.is_line(b) {
                    continue;
                }
                for h in self.stack_of_kind(a, PATTERN_STAR_D) {
                    if self.bond_star_partner(h) == Some(b) {
                        continue;
                    }
                    let pattern = self.star_bond_pattern(h);
                    assert!(
                        self.geometry(pattern).kind != GeometryKind::CIRCULAR_PATTERN
                            || self.concentric(pattern, point),
                        "find_circular_path (0x7ef950) in the branch with a list of DCM2_pattern_implies_coincident \
                         (0x7efb70, decompiled line 348) comes with task B.4"
                    );
                }
            }
        }
    }

    /// The branch with no list (decompiled lines 696 to 1009). O(n + p·a²·b).
    ///
    /// For each node of the list: a point with no flag of the auto reset flag gets `set_flag_on_identicals` and
    /// [`Self::coincident_lines_without_list`]. Then each node gets slot 138 (`circular_pattern_node`). A circular
    /// pattern node gets [`Self::circular_pattern_without_list`].
    ///
    /// # Panics
    ///
    /// In the steps of a circular pattern node that can make a constraint (task B.4).
    fn implies_coincident_without_list(&self, nodes: &[Id<GNode>]) {
        let mut flagged = HashSet::new();
        for &g in nodes {
            if self.geometry(g).kind == GeometryKind::POINT && !flagged.contains(&g) {
                self.flag_active_identicals(g, &mut flagged);
                self.coincident_lines_without_list(g);
            }
            if self.circular_pattern_int_540(g).is_some() {
                self.circular_pattern_without_list(g);
            }
        }
    }

    /// The steps of a circular pattern node in the branch with no list (decompiled lines 834 to 1009). O(b) in the
    /// bonds of the node and of the ends of its stars, plus `concentric_point`.
    ///
    /// 1. `pattern_imply_prune_angle_case_one(pattern, null)` (0x7e4f00). The port does not have it:
    ///    [`Self::guard_circular_pattern_callees`] stops where it can act.
    /// 2. The node goes to the next node if its byte +536 is set, if its reference (slot 369, `pattern_reference`) is
    ///    not a point and has no `concentric_point(false)`, or if its +540 is 0 or not a multiple of 4.
    /// 3. Else the pattern tree of the node, and a `DCM2_constraint_loop` "prune_closed_circular_pattern_coi_points"
    ///    for each pair of perpendicular lines through the centre (lines 855 to 993).
    ///
    /// Measured with `gdb`: in the two calls of `p4_circular_pattern` and in the calls of steps 1682 to 3120 of
    /// `x2_comsol_pattern`, `pattern_imply_prune_angle_case_one` gives 0, the byte +536 is 0, the reference is the
    /// centre point, and the +540 is 0.
    ///
    /// # Panics
    ///
    /// At the pattern tree of step 3, and where the guard of step 1 stops (task B.4).
    fn circular_pattern_without_list(&self, pattern: Id<GNode>) {
        self.guard_circular_pattern_callees(pattern, "pattern_imply_prune_angle_case_one (0x7e4f00)");
        let data = self.g_nodes[pattern]
            .pattern
            .as_ref()
            .expect("a circular pattern node has its pattern data");
        if data.byte_536 {
            return;
        }
        let reference = self.pattern_reference(pattern);
        if self.geometry(reference).kind != GeometryKind::POINT && self.concentric_point(reference, false).is_none() {
            return;
        }
        assert!(
            data.int_540 == 0 || data.int_540 & 3 != 0,
            "the closed circular pattern of DCM2_pattern_implies_coincident (0x7efb70, decompiled lines 855 to 993) \
             comes with task B.4"
        );
    }

    /// The point steps of the branch with no list (decompiled lines 703 to 832). O(a²·b) for the a active COINCIDENT
    /// bonds of `point` and the b star bonds of its lines.
    ///
    /// With two or more active COINCIDENT bonds, for each pair of bonds i < j to the lines A and B, with the bond j
    /// not passive (+52): each active star bond h of the type 42 of A. If the pattern node of the star of h is
    /// circular and concentric with `point`, `find_circular_path(2, point, A, B, pattern)` (0x7ef950) and
    /// `DCM2_rigid_star_node::prune_centre_component` of the stars of the path.
    ///
    /// # Panics
    ///
    /// At `find_circular_path` (task B.4).
    fn coincident_lines_without_list(&self, point: Id<GNode>) {
        let bonds = self.stack_of_kind(point, ConstraintKind::COINCIDENT);
        // `cmp eax, 1` and `jle` at 0x7f0b09: the low 32 bits of the count, signed.
        if bonds.len() <= 1 {
            return;
        }
        for (i, &hi) in bonds.iter().enumerate() {
            let a = self.other_node(hi);
            if !self.is_line(a) {
                continue;
            }
            for &hj in &bonds[i + 1..] {
                if self.bonds[hj].passive {
                    continue;
                }
                let b = self.other_node(hj);
                if !self.is_line(b) {
                    continue;
                }
                for h in self.stack_of_kind(a, PATTERN_STAR_D) {
                    let pattern = self.star_bond_pattern(h);
                    assert!(
                        self.geometry(pattern).kind != GeometryKind::CIRCULAR_PATTERN
                            || !self.concentric(pattern, point),
                        "find_circular_path (0x7ef950) in the branch with no list of DCM2_pattern_implies_coincident \
                         (0x7efb70, decompiled line 760) comes with task B.4"
                    );
                }
            }
        }
    }

    /// The stack of `store_all_active(kind, stack, null)` (0x5ea880) of `g`, from its top: the opposite sequence of
    /// the pushes. O(n + b) in the identicals of `g`.
    pub(super) fn stack_of_kind(&self, g: Id<GNode>, kind: ConstraintKind) -> Vec<Id<Bond>> {
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(g, kind, None, &mut bonds);
        bonds.reverse();
        bonds
    }

    /// `true` if the geometry of `g` is a line (the type 1). O(1).
    pub(super) fn is_line(&self, g: Id<GNode>) -> bool {
        self.geometry(g).kind == GeometryKind::LINE
    }

    /// The +540 of a circular pattern node (slot 138, `circular_pattern_node`, gives the node), or `None` for each
    /// other node. O(1).
    pub(super) fn circular_pattern_int_540(&self, g: Id<GNode>) -> Option<i32> {
        (self.geometry(g).kind == GeometryKind::CIRCULAR_PATTERN)
            .then(|| self.g_nodes[g].pattern.as_ref().map_or(0, |data| data.int_540))
    }

    /// The pattern node of the star of the star bond `h` of a line: slot 134 (`pattern_star`) of the other node of `h`,
    /// then the g node of the first bond of its third star d node (+544, +120, +8, and +24). For the bond of a line,
    /// that is [`Self::bond_pattern_node`]. O(1).
    ///
    /// # Panics
    ///
    /// If the other node of `h` is not a pattern star.
    pub(super) fn star_bond_pattern(&self, h: Id<Bond>) -> Id<GNode> {
        self.bond_pattern_node(h)
            .expect("the d node of a bond of store_all_active(42) has the type 42")
    }

    /// `DCM2_h_node::star_partner()` (0x61dd70) of the star bond `h`: slot 277 of its d node with the g node of `h`.
    /// For a star d node of a pattern star, that is `DCM2_star_node::partner` (0x9ccee0,
    /// [`Self::star_partner_of`]). The base d node gives null. O(1).
    pub(super) fn bond_star_partner(&self, h: Id<Bond>) -> Option<Id<GNode>> {
        let star = self.pattern_star_of_d(self.bonds[h].d_node)?;
        self.star_partner_of(star, self.bonds[h].g_node)
    }
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;
    use dcm_types::AppPtr;

    use super::super::prune_guards::tests::{constrain, lines, points};
    use super::*;
    use crate::model::geometry::GeometryValue;
    use crate::system::test_app::Shape;

    #[test]
    fn the_rule_gives_false_with_no_patterned_constraint_and_for_two_points() {
        let (mut s, _, _) = points();
        let main = s.main;
        assert!(!s.pattern_implies_coincident(main, true));
        assert!(!s.pattern_implies_coincident(main, false));
        s.partitions[main].global_data.patterned = 0;
        assert!(!s.pattern_implies_coincident(main, true));
    }

    /// A point with COINCIDENT bonds to the two lines of a linear pattern star and to the line of the pattern: the
    /// pairs read the star bonds, and the linear pattern gives no constraint.
    #[test]
    fn the_lines_of_a_linear_pattern_star_give_no_constraint() {
        let (mut s, g, _) = lines();
        for (x, y) in [(g[1], 0.0), (g[2], 0.5)] {
            s.geometry_mut(x).cached = Some(GeometryValue::Line {
                point: Vec2::new(0.0, y),
                direction: Vec2::new(1.0, 0.0),
            });
        }
        s.app.shapes.insert(5, Shape::Point([0.0, 0.0]));
        let point = s.add_g(AppPtr::from_addr(5)).expect("the point 5");
        for &line in &g[..3] {
            constrain(&mut s, point, line, ConstraintKind::COINCIDENT);
        }
        let main = s.main;
        assert_eq!(s.stack_of_kind(point, ConstraintKind::COINCIDENT).len(), 3);
        assert_eq!(s.stack_of_kind(g[1], PATTERN_STAR_D).len(), 1);
        assert!(!s.pattern_implies_coincident(main, true));
        assert!(!s.pattern_implies_coincident(main, false));
    }

    /// The model of [`points`] with a circular pattern of the point 2, with no star, and with `int_540` at +540.
    fn circular(int_540: i32) -> System<crate::system::test_app::TestApp> {
        let (mut s, g, _) = points();
        let pattern = s.add_pattern(AppPtr::from_addr(11), g[1]).expect("a circular pattern");
        assert_eq!(s.geometry(pattern).kind, GeometryKind::CIRCULAR_PATTERN);
        s.g_nodes[pattern].pattern.as_mut().expect("the pattern data").int_540 = int_540;
        s
    }

    #[test]
    fn a_circular_pattern_node_with_no_star_gives_false() {
        let s = circular(0);
        assert!(!s.pattern_implies_coincident(s.main, true));
        assert!(!s.pattern_implies_coincident(s.main, false));
    }

    #[test]
    #[should_panic(
        expected = "the closed circular pattern of DCM2_pattern_implies_coincident (0x7efb70, decompiled \
                               lines 190"
    )]
    fn an_even_int_540_stops_the_first_walk_of_the_branch_with_a_list() {
        let s = circular(4);
        s.pattern_implies_coincident(s.main, true);
    }

    #[test]
    #[should_panic(expected = "process_patterned_rigid_sets (0x7ccde0) of the circular pattern node")]
    fn an_odd_int_540_stops_at_process_patterned_rigid_sets() {
        let s = circular(3);
        s.pattern_implies_coincident(s.main, true);
    }

    #[test]
    #[should_panic(expected = "pattern_imply_prune_angle_case_one (0x7e4f00) of the circular pattern node")]
    fn an_int_540_stops_at_pattern_imply_prune_angle_case_one() {
        let s = circular(4);
        s.pattern_implies_coincident(s.main, false);
    }
}
