//! `DCM2_pattern_diamonds(unknown_list, dimension_list, system_dimension_list, patterned)` (0x7e2030, decompiled line
//! 1219 of `prune_overconstrained`): the implied PATTERNED constraints of the pattern diamonds (task B.4).
//!
//! The port has the paths that `gdb` measured in `x2_comsol_pattern` (29 calls, each with the result 0, no d node, and no
//! abort callback):
//!
//! - 20 calls with the count 0 of the PATTERNED constraints return at once.
//! - In 9 calls, each pattern node gets its tree and grid. Each d node of the type 42 of a pattern node gets slot 253
//!   (`add_implied_parallel`, always 0). Most patterns are directed distance patterns, which have no diamond search.
//! - In 5 calls (the aborts 4327, 5959, 8023, 10226, and 12316 of the record), one linear pattern goes into the diamond
//!   search. Four pairs (X, Y) pass the first tests. For each pair, `grid_number(X)` is −1, `mult(X, Y)` is false, X is
//!   a line, `implied_coi_to_centre` gives 0 for the linear pattern, `equal_radius` is false, the byte +19 of the
//!   manager globals is 0, and `another_pattern_pair` gives 0.
//! - The tail reads 18 points of the trees. Five COINCIDENT bonds to a circle get to `allowed_implication`, and each of
//!   these circles has 5 or fewer active COINCIDENT bonds.
//!
//! `another_pattern_pair` has all its tests. A second pair that it finds (the result 1) goes to the tests of the
//! implied PATTERNED in the caller, which is a named panic.
//!
//! Each other branch that the scenario does not reach is a named panic. The rule makes no constraint in the port, thus its
//! result is always `false`.
//!
//! The rule, the tree, and the grid read only the active bonds of a bond list: the first bonds from the head, as many as
//! the active count (+16 of the list). Measured with `gdb` in `x2_comsol_pattern` at the entry of the call of the abort
//! 4327: the linear pattern node g54 has the active count 2 and 9 bonds. Its active bonds are the star d node c253 and
//! the PARALLEL c238, and the seven other star d nodes (c241 to c262) are not active. The internal pattern nodes g72
//! and g75 of the two directed distances have the counts 2 and 2, and each one is a directed distance pattern. The port
//! has the same bonds and counts.

use dcm_frustum::app::Application;

use super::super::nodes::{Bond, DNode, GNode};
use super::super::pattern_star::PATTERN_STAR_D;
use super::super::{Partition, System};
use super::tree::PatternTree;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

/// The ends of one pattern star in the diamond search: the pattern node (v27), the gact (v29), and the goth (v162),
/// with the multiplier of the star (v155).
#[derive(Clone, Copy, Debug)]
struct StarEnds {
    /// The pattern node
    pattern: Id<GNode>,
    /// The gact of the star
    gact: Id<GNode>,
    /// The goth of the star
    goth: Id<GNode>,
    /// Slot 293 of the first star d node (`DCM2_pattern_d_node::pattern_multiplier(gact, goth)`, 0x7be5b0): the
    /// signed multiplier of the PATTERNED d node of the star ([`System::signed_pattern_multiplier`])
    multiplier: i32,
}

impl<F: Application> System<F> {
    /// `DCM2_pattern_diamonds` (0x7e2030). The result is `true` if the rule made a constraint, which the port does not
    /// do. O(p·(n + b) + s·a·b) for the p pattern nodes, the nodes and bonds of their trees, and the active bonds a and
    /// b of the ends of the s stars.
    ///
    /// 1. With the count 0 of the PATTERNED constraints (global data +80), the result is `false`.
    /// 2. The pattern nodes (the types 16 and 17, slot 135) of `unknown_list` go to a stack, thus the rule takes them in
    ///    the opposite sequence of the list. Each one gets its tree ([`Self::pattern_tree`]) and its grid
    ///    ([`Self::pattern_grid`]).
    /// 3. The d nodes of the type 42 of the active bonds of the pattern node (the first bonds of the full bond list
    ///    +168, as many as its active count +16) go to a stack. For each one, if the
    ///    pattern of the star is not a directed distance pattern ([`Self::directed_distance_pattern`]) and its gact is
    ///    a point or a line, the diamond search ([`Self::pattern_diamond_search`]). Then slot 253
    ///    (`DCM2_pattern_d_node::add_implied_parallel(system_dimension_list, false, null, true, 0, false)`, 0x7be2d0,
    ///    the call at 0x7e241c), whose result the rule does not read. Slot 253 gives 0 in each measured call, thus the
    ///    port does its tests ([`Self::pattern_implied_parallel_ends`]), and a PARALLEL is a named panic.
    /// 4. The tail ([`Self::pattern_diamond_circles`]).
    ///
    /// # Panics
    ///
    /// For a PARALLEL of slot 253, and in the branches of the search and the tail that no scenario reaches (task B.4).
    pub(crate) fn pattern_diamonds(&self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.patterned == 0 {
            return false;
        }
        let unknown = self.partitions[p].unknown;
        let patterns: Vec<Id<GNode>> = nodes_of(&self.g_nodes, &self.g_lists, unknown)
            .into_iter()
            .filter(|&g| {
                matches!(
                    self.geometry(g).kind,
                    GeometryKind::LINEAR_PATTERN | GeometryKind::CIRCULAR_PATTERN
                )
            })
            .collect();
        for &pattern in patterns.iter().rev() {
            let tree = self.pattern_tree(pattern);
            let grid = self.pattern_grid(pattern);
            let stars: Vec<Id<DNode>> = self
                .active_bonds(pattern)
                .into_iter()
                .map(|h| self.bonds[h].d_node)
                .filter(|&d| self.d_nodes[d].kind == PATTERN_STAR_D)
                .collect();
            for &d in stars.iter().rev() {
                let ends = self.pattern_star_ends_of(d);
                if !self.directed_distance_pattern(ends.pattern) && self.geometry(ends.gact).kind.0 <= 1 {
                    self.pattern_diamond_search(ends, &tree, &grid);
                }
                assert!(
                    self.pattern_implied_parallel_ends(d).is_none(),
                    "the PARALLEL of DCM2_pattern_d_node::add_implied_parallel (0x7be2d0) in DCM2_pattern_diamonds \
                     (0x7e2030) comes with task B.4"
                );
            }
            self.pattern_diamond_circles(&tree);
        }
        false
    }

    /// The ends of the pattern star of the star d node `d`: slot 291 (`pattern_star`), and slot 290 (`pattern_node`) of
    /// its first star d node (+528). The multiplier is slot 293 of that first star d node, which reads the PATTERNED
    /// d node of the star (+560). O(1).
    fn pattern_star_ends_of(&self, d: Id<DNode>) -> StarEnds {
        let star = self
            .pattern_star_of_d(d)
            .expect("a d node of the type 42 is a star d node of a pattern star");
        let (gact, goth) = (self.gact_node(star), self.goth_node(star));
        let origin = self
            .pattern_star_origin(d)
            .expect("a pattern star has its PATTERNED d node (+560)");
        StarEnds {
            pattern: self.star_third_node(star),
            gact,
            goth,
            multiplier: self.signed_pattern_multiplier(origin, gact, goth),
        }
    }

    /// `DCM2_g_node_util::directed_distance_pattern(g)` (0x609a50): a linear pattern node that is a system node (slot
    /// 55, `system(false)`), with the active count 2 of its full bond list (+168, its +16), and with a value dimension:
    /// slot 137 (`linear_pattern_node`, which gives the node) and slot 370 (`value_dimensioned(null)`, 0x79da70). Slot
    /// 370 gives in its low byte `true` if the active count of the radius bond list (+176) is more than 0, and the
    /// caller reads that byte. O(1).
    ///
    /// Measured with `gdb` in `x2_comsol_pattern`, in the call 25 of 29 of `DCM2_pattern_diamonds`: the internal pattern
    /// nodes g147 and g148 have the active count 2 and 3 bonds (the third is a d node of the type 63), and each one is
    /// a directed distance pattern.
    #[must_use]
    pub fn directed_distance_pattern(&self, g: Id<GNode>) -> bool {
        self.geometry(g).kind == GeometryKind::LINEAR_PATTERN
            && self.system_node(g)
            && self.g_nodes[g].bond_counts.0[0] == 2
            && self.pattern_value_dimensioned(g) > 0
    }

    /// `true` if `c` is a positive identity class (+144) of one of `nodes`. O(k) for k nodes.
    fn in_identity_class(&self, c: i32, nodes: &[Id<GNode>]) -> bool {
        c > 0 && nodes.iter().any(|&g| self.g_nodes[g].identity_class == c)
    }

    /// The active bonds of `g` in the sequence that the rule reads them: the stack of `store_all_active` (0x5e85d0)
    /// from its top, which is the opposite sequence of the pushes. O(n + b) in the identicals of `g`.
    fn active_bonds_from_top(&self, g: Id<GNode>) -> Vec<Id<Bond>> {
        let mut bonds = Vec::new();
        self.store_active_bonds(g, None, &mut bonds);
        bonds.reverse();
        bonds
    }

    /// The diamond search of `DCM2_pattern_diamonds` (decompiled lines 375 to 907) for one star. O(a·b) for the active
    /// bonds a of the gact and b of the goth.
    ///
    /// For each active bond hx of the gact to X and each active bond hy of the goth to Y, in the sequence of the
    /// stacks:
    ///
    /// 1. hx has a diamond type ([`Self::diamond_type`]). X is not in the positive identity class of the gact or the
    ///    goth, is not self patterned ([`Self::self_patterned`]), and is a point or a line.
    /// 2. hy has the type of hx, a diamond type, and the class number of hx if that number is not 0.
    /// 3. The grid numbers of X and Y are not one number (−1 for X is no number). Y is not in the positive identity
    ///    class of X, the gact, or the goth. Y has the type of X, is not self patterned, and `mult(X, Y)` of the tree
    ///    is false.
    /// 4. For a line X, `implied_coi_to_centre(X, gact)` ([`Self::implied_coi_to_centre`]).
    /// 5. The count c is the freedoms of X (`DCM2_gm_degrees_of_freedom`, 0x5bf290), minus the rows of hx (slot 64),
    ///    minus 1, plus 1 if `equal_radius(X, Y, false)` is false.
    /// 6. With c not 0 and the byte +19 of the manager globals clear: `another_pattern_pair` must find a pair
    ///    ([`Self::another_pattern_pair`]).
    ///
    /// # Panics
    ///
    /// For the count 0, for the byte +19, and for a pair of `another_pattern_pair`: the tests and the constraint after
    /// them come with task B.4.
    fn pattern_diamond_search(&self, ends: StarEnds, tree: &PatternTree, grid: &super::grid::PatternGrid) {
        let StarEnds {
            pattern, gact, goth, ..
        } = ends;
        let ys = self.active_bonds_from_top(goth);
        for hx in self.active_bonds_from_top(gact) {
            let dx = self.bonds[hx].d_node;
            let x = self.other_node(hx);
            let cx = self.g_nodes[x].identity_class;
            if !self.diamond_type(dx)
                || self.in_identity_class(cx, &[gact, goth])
                || self.self_patterned(x, pattern)
                || self.geometry(x).kind.0 > 1
            {
                continue;
            }
            let gx = grid.grid_number(cx);
            for &hy in &ys {
                let dy = self.bonds[hy].d_node;
                if self.d_nodes[dy].kind != self.d_nodes[dx].kind || !self.diamond_type(dy) {
                    continue;
                }
                let class = self.class_number(dx);
                if class != 0 && class != self.class_number(dy) {
                    continue;
                }
                let y = self.other_node(hy);
                let cy = self.g_nodes[y].identity_class;
                if (gx != -1 && gx == grid.grid_number(cy))
                    || self.in_identity_class(cy, &[x, gact, goth])
                    || self.geometry(x).kind != self.geometry(y).kind
                    || self.self_patterned(y, pattern)
                    || self.geometry(y).kind.0 > 1
                    || tree.mult(cx, cy).is_some()
                {
                    continue;
                }
                if self.geometry(x).kind == GeometryKind::LINE {
                    assert!(
                        !self.implied_coi_to_centre(x, gact, tree),
                        "the rotated directions of DCM2_pattern_diamonds (0x7e2030) after implied_coi_to_centre come \
                         with task B.4"
                    );
                }
                let freedoms =
                    i32::try_from(self.geometry(x).kind.freedoms()).expect("the freedoms of a type are small");
                let count = i32::from(!self.equal_radius_classes(x, y)) + (freedoms - self.d_rows(dx)) - 1;
                assert!(
                    count != 0,
                    "the implied PATTERNED of a pattern diamond with no free freedom (DCM2_pattern_diamonds, 0x7e2030) \
                     comes with task B.4"
                );
                assert!(
                    !self.globals.use_best_code,
                    "the perpendicular test of DCM2_pattern_diamonds (0x7e2030) with the manager globals byte +19 comes \
                     with task B.4"
                );
                assert!(
                    !self.another_pattern_pair([x, y], ends, tree),
                    "the second pattern pair of DCM2_pattern_diamonds (0x7e2030) comes with task B.4"
                );
            }
        }
    }

    /// `implied_coi_to_centre(g, gact, tree)` (0x7c6c80): `false` for a tree of a linear pattern node (the first test
    /// of the function). O(1).
    ///
    /// # Panics
    ///
    /// For a circular pattern node: the COINCIDENT bonds to the centre come with task B.4.
    fn implied_coi_to_centre(&self, _g: Id<GNode>, _gact: Id<GNode>, tree: &PatternTree) -> bool {
        assert!(
            self.geometry(tree.pattern).kind != GeometryKind::CIRCULAR_PATTERN,
            "implied_coi_to_centre (0x7c6c80) of a circular pattern comes with task B.4"
        );
        false
    }

    /// `another_pattern_pair(&hx, &hy, X, Y, pattern, tree, mult, gact, goth, null, null)` (0x7cc960): `true` if an
    /// active bond of X to X2 and an active bond of Y to Y2 make a second pair of the pattern. O(a·b) for the active
    /// bonds a of X and b of Y.
    ///
    /// The bonds of X and of Y come from their stacks, from the top. A bond of X must have a diamond type
    /// ([`Self::diamond_type`]: the types 2 and 4 to 7, or the type 0 with a class number), and X2 must be a point or a
    /// line (or a circle for the type 7 of a linear pattern). X2 must not be in the positive identity class of Y, the
    /// gact, or the goth. A bond of Y must have the type of the bond of X and a diamond type, and the class number of
    /// the bond of X if that number is not 0. Y2 must have the type of X2 and must not be in the positive identity
    /// class of X, the gact, or the goth. Then the pair is a pair if X2 and Y2 are in one positive identity class and
    /// X2 is self patterned ([`Self::self_patterned`]), or if `mult(X2, Y2, &m)` of the tree is true and slot 367 of
    /// the pattern node (`equal_multipliers(m, mult, false)`, [`Self::equal_multipliers`]) is true.
    fn another_pattern_pair(&self, [x, y]: [Id<GNode>; 2], ends: StarEnds, tree: &PatternTree) -> bool {
        let StarEnds {
            pattern,
            gact,
            goth,
            multiplier,
        } = ends;
        let ys = self.active_bonds_from_top(y);
        for hx in self.active_bonds_from_top(x) {
            let d = self.bonds[hx].d_node;
            let kind = self.d_nodes[d].kind;
            if !self.diamond_type(d) {
                continue;
            }
            let x2 = self.other_node(hx);
            let k2 = self.geometry(x2).kind;
            let circle_of_7 = kind.0 == 7
                && matches!(k2, GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE)
                && self.geometry(pattern).kind == GeometryKind::LINEAR_PATTERN;
            let c2 = self.g_nodes[x2].identity_class;
            if (k2.0 > 1 && !circle_of_7) || self.in_identity_class(c2, &[y, gact, goth]) {
                continue;
            }
            for &hy in &ys {
                let dy = self.bonds[hy].d_node;
                if self.d_nodes[dy].kind != kind || !self.diamond_type(dy) {
                    continue;
                }
                let class = self.class_number(d);
                if class != 0 && class != self.class_number(dy) {
                    continue;
                }
                let y2 = self.other_node(hy);
                let c3 = self.g_nodes[y2].identity_class;
                if self.geometry(y2).kind != k2 || self.in_identity_class(c3, &[x, goth, gact]) {
                    continue;
                }
                if (c3 == c2 && c2 > 0 && self.self_patterned(x2, pattern))
                    || tree
                        .mult(c2, c3)
                        .is_some_and(|m| self.equal_multipliers(pattern, m, multiplier))
                {
                    return true;
                }
            }
        }
        false
    }

    /// The tail of `DCM2_pattern_diamonds` (decompiled lines 910 to 1293): for each point of the tree (from the head),
    /// each active COINCIDENT bond (from the top of the stack) to a circle (the type 2) that is not concentric with the
    /// pattern node and has `allowed_implication(circle, pattern)` (0x5e6f50). Such a circle with more than 5 active
    /// COINCIDENT bonds can give a CONCENTRIC. O(t·a·c) for the t points of the tree, their a bonds, and the c bonds
    /// of the circles.
    ///
    /// # Panics
    ///
    /// For a circle with more than 5 active COINCIDENT bonds: the pseudo pattern diamond with circles comes with task
    /// B.4.
    fn pattern_diamond_circles(&self, tree: &PatternTree) {
        for node in &tree.nodes {
            if self.geometry(node.g).kind != GeometryKind::POINT {
                continue;
            }
            let mut bonds = Vec::new();
            self.store_active_bonds_of_kind(node.g, ConstraintKind::COINCIDENT, None, &mut bonds);
            for &h in bonds.iter().rev() {
                let circle = self.other_node(h);
                if self.geometry(circle).kind != GeometryKind::CIRCLE
                    || self.concentric(circle, tree.pattern)
                    || !self.allowed_implication(circle, tree.pattern)
                {
                    continue;
                }
                let mut coincidents = Vec::new();
                self.store_active_bonds_of_kind(circle, ConstraintKind::COINCIDENT, None, &mut coincidents);
                assert!(
                    coincidents.len() <= 5,
                    "the pseudo pattern diamond with circles of DCM2_pattern_diamonds (0x7e2030) comes with task B.4"
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::super::prune_guards::tests::{constrain, lines, points};
    use super::super::tree::tests::with_classes;
    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// The count of the d nodes of the type `kind`.
    fn count(s: &System<TestApp>, kind: ConstraintKind) -> usize {
        s.d_nodes.iter().filter(|(_, d)| d.kind == kind).count()
    }

    /// The model of [`points`] with the identity classes 1 to 6 and the lines 4 and 5.
    fn diamond_lines() -> (System<TestApp>, Vec<Id<GNode>>, [Id<GNode>; 2]) {
        let (mut s, mut g, _) = points();
        s.app.shapes.insert(4, Shape::Line([5.0, 5.0], [0.0, 1.0]));
        s.app.shapes.insert(5, Shape::Line([6.0, 5.0], [0.0, 1.0]));
        let x = s.add_g(AppPtr::from_addr(4)).expect("the line 4");
        let y = s.add_g(AppPtr::from_addr(5)).expect("the line 5");
        g.extend([x, y]);
        with_classes(&mut s, &g);
        (s, g, [x, y])
    }

    /// The model of [`diamond_lines`] with a DISTANCE of each point to the line 4.
    fn distance_lines() -> (System<TestApp>, Vec<Id<GNode>>, [Id<GNode>; 2]) {
        let (mut s, g, [x, y]) = diamond_lines();
        constrain(&mut s, g[1], x, ConstraintKind::DISTANCE);
        constrain(&mut s, g[2], x, ConstraintKind::DISTANCE);
        (s, g, [x, y])
    }

    #[test]
    fn the_rule_with_two_points_makes_no_parallel_and_gives_false() {
        let (s, _, _) = points();
        let before = count(&s, ConstraintKind::PARALLEL);
        assert!(!s.pattern_diamonds(s.main));
        assert_eq!(count(&s, ConstraintKind::PARALLEL), before);
    }

    #[test]
    #[should_panic(
        expected = "the PARALLEL of DCM2_pattern_d_node::add_implied_parallel (0x7be2d0) in DCM2_pattern_diamonds"
    )]
    fn the_pattern_diamonds_stop_at_the_implied_parallel_of_two_lines() {
        let (s, _, _) = lines();
        s.pattern_diamonds(s.main);
    }

    #[test]
    fn a_star_d_node_with_a_passive_bond_on_the_pattern_node_is_not_read() {
        let (mut s, g, d) = lines();
        let [_, _, third] = s.star_d_nodes(s.d_nodes[d].star.expect("the PATTERNED d node has its star"));
        let h = s
            .active_bonds(g[3])
            .into_iter()
            .find(|&h| s.bonds[h].d_node == third)
            .expect("the third star d node is an active bond of the pattern node");
        s.passify_bond(h);
        assert_eq!(s.g_nodes[g[3]].bond_counts.0, [0, 1]);
        assert!(!s.pattern_diamonds(s.main), "no slot 253 and no PARALLEL");
    }

    #[test]
    fn the_rule_gives_false_at_once_with_no_patterned_constraint() {
        let (mut s, _, _) = lines();
        let main = s.main;
        s.partitions[main].global_data.patterned = 0;
        let before = s.d_nodes.len();
        assert!(!s.pattern_diamonds(main));
        assert_eq!(s.d_nodes.len(), before, "no slot 253");
    }

    #[test]
    fn a_distance_with_no_class_number_is_not_a_pattern_diamond() {
        let (s, _, _) = distance_lines();
        let before = s.d_nodes.len();
        assert!(!s.pattern_diamonds(s.main));
        assert_eq!(s.d_nodes.len(), before);
    }

    #[test]
    fn a_distance_of_the_line_of_a_pair_with_no_class_number_is_not_a_second_pair() {
        let (mut s, g, [x, y]) = distance_lines();
        constrain(&mut s, g[1], x, ConstraintKind::COINCIDENT);
        constrain(&mut s, g[2], y, ConstraintKind::COINCIDENT);
        let before = s.d_nodes.len();
        assert!(!s.pattern_diamonds(s.main));
        assert_eq!(s.d_nodes.len(), before);
    }

    #[test]
    fn two_coincidents_to_two_lines_with_no_second_pair_are_not_a_pattern_diamond() {
        let (mut s, g, [x, y]) = diamond_lines();
        constrain(&mut s, g[1], x, ConstraintKind::COINCIDENT);
        constrain(&mut s, g[2], y, ConstraintKind::COINCIDENT);
        let before = s.d_nodes.len();
        assert!(!s.pattern_diamonds(s.main));
        assert_eq!(s.d_nodes.len(), before);
    }

    /// The model of [`diamond_lines`] with a COINCIDENT of the points 2 and 3 to the lines, and a COINCIDENT of each
    /// line to a point of the identity class 7: X2 and Y2 of a second pair.
    fn second_pair_lines() -> System<TestApp> {
        let (mut s, g, [x, y]) = diamond_lines();
        constrain(&mut s, g[1], x, ConstraintKind::COINCIDENT);
        constrain(&mut s, g[2], y, ConstraintKind::COINCIDENT);
        s.app.shapes.insert(6, Shape::Point([7.0, 1.0]));
        s.app.shapes.insert(7, Shape::Point([8.0, 1.0]));
        let (p6, p7) = (
            s.add_g(AppPtr::from_addr(6)).expect("the point 6"),
            s.add_g(AppPtr::from_addr(7)).expect("the point 7"),
        );
        s.g_nodes[p6].identity_class = 7;
        s.g_nodes[p7].identity_class = 7;
        constrain(&mut s, x, p6, ConstraintKind::COINCIDENT);
        constrain(&mut s, y, p7, ConstraintKind::COINCIDENT);
        s
    }

    #[test]
    fn a_second_pair_in_one_identity_class_with_another_multiplier_is_not_a_pair() {
        // X2 is a point, thus it is not self patterned. `mult(X2, Y2)` gives 0, and the star has the multiplier 2.
        let s = second_pair_lines();
        let before = s.d_nodes.len();
        assert!(!s.pattern_diamonds(s.main));
        assert_eq!(s.d_nodes.len(), before);
    }

    #[test]
    #[should_panic(expected = "the second pattern pair of DCM2_pattern_diamonds (0x7e2030)")]
    fn a_second_pair_in_one_identity_class_with_the_multiplier_0_stops() {
        let mut s = second_pair_lines();
        for data in s.patterned.values_mut() {
            data.multiplier = 0;
        }
        s.pattern_diamonds(s.main);
    }

    #[test]
    #[should_panic(expected = "the pseudo pattern diamond with circles of DCM2_pattern_diamonds (0x7e2030)")]
    fn a_circle_of_a_tree_point_with_six_coincidents_stops() {
        let (mut s, g, _) = points();
        with_classes(&mut s, &g);
        s.app.shapes.insert(4, Shape::Circle([0.0, 1.0], 1.0));
        let circle = s.add_g(AppPtr::from_addr(4)).expect("the circle");
        constrain(&mut s, g[1], circle, ConstraintKind::COINCIDENT);
        for i in 0..5 {
            s.app.shapes.insert(10 + i, Shape::Point([0.0, 2.0]));
            let point = s.add_g(AppPtr::from_addr(10 + i)).expect("a point on the circle");
            s.g_nodes[point].identity_class = 20 + i32::try_from(i).expect("small");
            constrain(&mut s, point, circle, ConstraintKind::COINCIDENT);
        }
        s.pattern_diamonds(s.main);
    }

    #[test]
    fn a_plain_linear_pattern_is_not_a_directed_distance_pattern() {
        let (s, g, _) = points();
        assert!(!s.directed_distance_pattern(g[3]));
        assert!(!s.directed_distance_pattern(g[0]), "a line is not a pattern");
    }
}
