//! The guards of the pattern rules of `prune_overconstrained` (0x644410) that the port does not have (task B.4).
//!
//! Each rule of the original can make an implied constraint and then give `true`. The port does not have these rules
//! and uses the result `false`. Each guard reads the tests of the decompiled code up to the first test that the port
//! does not have. If the tests agree, the rule can act, and the guard stops with a named panic. Thus the port never
//! ignores a rule silently.
//!
//! A guard can stop also where the original does not act, because it does not do the last tests of the rule. In
//! `x2_comsol_pattern`, the guard of `DCM2_pattern_diamonds` stops at its diamond search (step 1219). Measured with
//! `gdb`, the seven rules of these guards have 223 calls in that scenario with the result 0, and no d node or g node
//! is made, erased, or pruned in them (the calls include the returns at the entry tests).

use dcm_frustum::app::Application;

use super::super::nodes::{DNode, GNode};
use super::super::pattern_star::PATTERN_STAR_D;
use super::super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

/// The constraint types that the diamond search of `DCM2_pattern_diamonds` (0x7e2030) accepts: the type 0 (with a
/// class number) and the types 2 to 7 with the byte 1 in `CSWTCH_4636` (0xba2b60, the bytes 1 0 1 1 1 1).
const DIAMOND_KINDS: [i32; 6] = [0, 2, 4, 5, 6, 7];
/// The internal type 40: the d node of a symmetry star.
const SYMMETRY_STAR_D: ConstraintKind = ConstraintKind(40);

impl<F: Application> System<F> {
    /// The pattern nodes (the types 16 and 17) of `unknown_list` with the d nodes of the type 42 of their bond lists
    /// (the walk of all bonds, from the head). O(n + b).
    fn pattern_star_d_nodes(&self, p: Id<Partition>) -> Vec<(Id<GNode>, Id<DNode>)> {
        let unknown = self.partitions[p].unknown;
        nodes_of(&self.g_nodes, &self.g_lists, unknown)
            .into_iter()
            .filter(|&g| self.is_pattern_node(g))
            .flat_map(|g| {
                nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
                    .into_iter()
                    .map(|h| self.bonds[h].d_node)
                    .filter(|&d| self.d_nodes[d].kind == PATTERN_STAR_D)
                    .map(move |d| (g, d))
            })
            .collect()
    }

    /// `true` for a linear (16) or a circular (17) pattern node. O(1).
    fn is_pattern_node(&self, g: Id<GNode>) -> bool {
        matches!(
            self.geometry(g).kind,
            GeometryKind::LINEAR_PATTERN | GeometryKind::CIRCULAR_PATTERN
        )
    }

    /// The two ends of the pattern star of a star d node of the type 42: `gact_node` and `goth_node`. O(1).
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a pattern star.
    fn pattern_star_ends(&self, d: Id<DNode>) -> (Id<GNode>, Id<GNode>) {
        let star = self
            .pattern_star_of_d(d)
            .expect("a d node of the type 42 is a star d node of a pattern star");
        (self.gact_node(star), self.goth_node(star))
    }

    /// The constraint types of the active bonds of `g` (`store_all_active(stack, null)`, 0x5e85d0). O(n + b) in the
    /// identicals of `g`.
    fn active_kinds(&self, g: Id<GNode>) -> Vec<i32> {
        let mut bonds = Vec::new();
        self.store_active_bonds(g, None, &mut bonds);
        bonds
            .into_iter()
            .map(|h| self.d_nodes[self.bonds[h].d_node].kind.0)
            .collect()
    }

    /// The count of the active bonds of `g` of the type `kind` (`store_all_active(kind, stack, null)`, 0x5ea880).
    /// O(n + b) in the identicals of `g`.
    fn active_count_of_kind(&self, g: Id<GNode>, kind: ConstraintKind) -> usize {
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(g, kind, None, &mut bonds);
        bonds.len()
    }

    /// `true` if a point of `unknown_list` has an active COINCIDENT to a circle of a type of `circles`, and that circle
    /// has more than `more_than` active COINCIDENT bonds. O(n + b).
    fn point_on_circle_with_coincidents(&self, p: Id<Partition>, circles: &[GeometryKind], more_than: usize) -> bool {
        let unknown = self.partitions[p].unknown;
        nodes_of(&self.g_nodes, &self.g_lists, unknown)
            .into_iter()
            .filter(|&g| self.geometry(g).kind == GeometryKind::POINT)
            .any(|g| {
                let mut bonds = Vec::new();
                self.store_active_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut bonds);
                bonds.into_iter().any(|h| {
                    let circle = self.other_node(h);
                    circles.contains(&self.geometry(circle).kind)
                        && self.active_count_of_kind(circle, ConstraintKind::COINCIDENT) > more_than
                })
            })
    }

    /// `DCM2_g_node::self_patterned(pattern)` (0x7befe0). O(1).
    ///
    /// For a linear pattern, `g` is a line with the parallel class of the pattern node. For a circular pattern, `g`
    /// is a point, a circle, or a fixed radius circle with the concentric class of the pattern node.
    pub(crate) fn self_patterned(&self, g: Id<GNode>, pattern: Id<GNode>) -> bool {
        let kind = self.geometry(g).kind;
        match self.geometry(pattern).kind {
            GeometryKind::LINEAR_PATTERN => kind == GeometryKind::LINE && self.same_parallel_class(g, pattern),
            GeometryKind::CIRCULAR_PATTERN => {
                matches!(
                    kind,
                    GeometryKind::POINT | GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE
                ) && self.concentric(g, pattern)
            }
            _ => false,
        }
    }

    /// The guard of `DCM2_pattern_diamonds(unknown_list, dimension_list, system_dimension_list, patterned)` (0x7e2030,
    /// decompiled line 1219 of `prune_overconstrained`). O(n + b).
    ///
    /// The rule returns 0 at once if the count of the PATTERNED constraints (global data +80) is 0. Else it takes each
    /// pattern node of `unknown_list` and each d node of the type 42 of its bond list. For each such d node, these
    /// steps can write:
    ///
    /// 1. Slot 253 (`DCM2_pattern_d_node::add_implied_parallel(system_dimension_list, false, null, true, 0, false)`,
    ///    0x7be2d0, the call at 0x7e241c), always. The guard does the tests of the port of slot 253
    ///    ([`Self::pattern_implied_parallel_ends`]). The rule does not read its result.
    /// 2. The diamond search, if gact is a point or a line: an active bond of gact and an active bond of goth that pass
    ///    the first tests of the search (refer to [`Self::pattern_diamond_candidate`]) can give an implied PATTERNED
    ///    (`make_pattern_constraint`) after the tests of the pattern grid and the pattern tree.
    /// 3. The tail, for each point of the pattern tree: a COINCIDENT to a circle (the type 2) with more than 5 active
    ///    COINCIDENT bonds can give a CONCENTRIC.
    ///
    /// Measured with `gdb` in `x2_comsol_pattern`: 9 calls with a PATTERNED count, 2 thru 5 calls of slot 253 in each
    /// with the result 0, no d node, and the result 0. The port stops in step 2 at the first call (abort 4327 of the
    /// record), because it has no pattern grid and no pattern tree.
    ///
    /// # Panics
    ///
    /// Where one of the three steps can write: task B.4.
    pub(crate) fn guard_pattern_diamonds(&self, p: Id<Partition>) {
        if self.partitions[p].global_data.patterned == 0 {
            return;
        }
        let stars = self.pattern_star_d_nodes(p);
        for &(pattern, d) in &stars {
            let (gact, goth) = self.pattern_star_ends(d);
            assert!(
                self.pattern_implied_parallel_ends(d).is_none(),
                "the PARALLEL of DCM2_pattern_d_node::add_implied_parallel (0x7be2d0) in DCM2_pattern_diamonds \
                 (0x7e2030) comes with task B.4"
            );
            if !matches!(self.geometry(gact).kind, GeometryKind::POINT | GeometryKind::LINE) {
                continue;
            }
            assert!(
                !self.pattern_diamond_candidate(pattern, gact, goth),
                "DCM2_pattern_grid::grid_number and DCM2_pattern_tree::mult of the diamond search of \
                 DCM2_pattern_diamonds (0x7e2030) come with task B.4"
            );
        }
        assert!(
            stars.is_empty() || !self.point_on_circle_with_coincidents(p, &[GeometryKind::CIRCLE], 5),
            "the circles of the pattern tree of DCM2_pattern_diamonds (0x7e2030) come with task B.4"
        );
    }

    /// The tests of the diamond search of `DCM2_pattern_diamonds` (0x7e2030, decompiled lines 401 to 467) up to the
    /// first test that the port does not have: `true` if an active bond hx of `gact` and an active bond hy of `goth`
    /// pass them. O(a·b) for the active bonds a of `gact` and b of `goth`.
    ///
    /// The type of hx must be in [`DIAMOND_KINDS`] (the type 0 with a class number). Its other end X must not be in
    /// the positive identity class of `gact` or `goth`, must not be self-patterned, and must be a point or a line.
    /// hy must have the same type and, if hx has a class number, the same class number. Its other end Y must not be in
    /// the positive identity class of X, `gact`, or `goth`, must have the type of X, and must not be self-patterned.
    /// Then the original reads the pattern grid (`grid_number`) and the pattern tree (`mult`), which the port does not
    /// have.
    fn pattern_diamond_candidate(&self, pattern: Id<GNode>, gact: Id<GNode>, goth: Id<GNode>) -> bool {
        let diamond = |d: Id<DNode>| {
            let kind = self.d_nodes[d].kind.0;
            DIAMOND_KINDS.contains(&kind) && (kind != 0 || self.class_number(d) != 0)
        };
        let other_class =
            |c: i32, nodes: &[Id<GNode>]| c > 0 && nodes.iter().any(|&g| self.g_nodes[g].identity_class == c);
        let (mut a, mut b) = (Vec::new(), Vec::new());
        self.store_active_bonds(gact, None, &mut a);
        self.store_active_bonds(goth, None, &mut b);
        a.into_iter().any(|hx| {
            let dx = self.bonds[hx].d_node;
            let x = self.other_node(hx);
            if !diamond(dx)
                || other_class(self.g_nodes[x].identity_class, &[gact, goth])
                || self.self_patterned(x, pattern)
                || self.geometry(x).kind.0 > 1
            {
                return false;
            }
            b.iter().any(|&hy| {
                let dy = self.bonds[hy].d_node;
                let y = self.other_node(hy);
                let class = self.class_number(dx);
                self.d_nodes[dy].kind == self.d_nodes[dx].kind
                    && diamond(dy)
                    && (class == 0 || class == self.class_number(dy))
                    && !other_class(self.g_nodes[y].identity_class, &[x, gact, goth])
                    && self.geometry(y).kind == self.geometry(x).kind
                    && !self.self_patterned(y, pattern)
            })
        })
    }

    /// The guard of `DCM2_identical_pattern_diamonds(unknown_list, patterned)` (0x7dfe80, decompiled line 1226 of
    /// `prune_overconstrained`). O(n).
    ///
    /// The rule returns 0 at once if the count of the PATTERNED constraints is 1 or less. Else it collects the linear
    /// and the circular pattern nodes of `unknown_list`, and compares each pair of the same type.
    ///
    /// # Panics
    ///
    /// For two PATTERNED constraints and two pattern nodes of the same type: task B.4.
    pub(crate) fn guard_identical_pattern_diamonds(&self, p: Id<Partition>) {
        let partition = &self.partitions[p];
        if partition.global_data.patterned <= 1 {
            return;
        }
        let kinds: Vec<GeometryKind> = nodes_of(&self.g_nodes, &self.g_lists, partition.unknown)
            .into_iter()
            .map(|g| self.geometry(g).kind)
            .collect();
        let count = |kind| kinds.iter().filter(|&&k| k == kind).count();
        assert!(
            count(GeometryKind::LINEAR_PATTERN) <= 1 && count(GeometryKind::CIRCULAR_PATTERN) <= 1,
            "DCM2_identical_pattern_diamonds (0x7dfe80) comes with task B.4"
        );
    }

    /// The guard of `DCM2_pattern_implies_coincident(unknown_list, list)` (0x7efb70). The decompiled line 1255 of
    /// `prune_overconstrained` gives `system_dimension_list` as the list, and the line 1931 gives null. O(n + b).
    ///
    /// The rule returns 0 at once if the count of the PATTERNED constraints (global data +80, from g node +56) is 0.
    /// The two branches of the list have these steps that can write:
    ///
    /// - A circular pattern node with +540 not 0: the COINCIDENT of two lines, the tree of the circles, and the
    ///   polygon after `pattern_imply_prune_angle_case_one`.
    /// - A line with an active bond of the type 42, at a point with two or more COINCIDENT bonds to lines.
    /// - A pattern star with a line as gact (`concentric_point` and `imply_coincidents`).
    /// - `process_patterned_rigid_sets` (0x7ccde0) with the list: `generate_trees` (0x805cd0) makes a tree only for two
    ///   bonds of the type 42 on the circular pattern node, or for ends in the point class of the node.
    /// - `pattern_imply_prune_angle_case_one` (0x7e4f00) without the list: it acts only if `collect_patterned_set` of
    ///   a point gact gives more than two nodes.
    ///
    /// Interpretation: the guard uses the concentric class (+152) for the point class, and it stops for each end of a
    /// star with an active bond that is not of the type 42, because such a bond can add nodes to the patterned set.
    ///
    /// # Panics
    ///
    /// Where one of these steps can act: task B.4.
    pub(crate) fn guard_pattern_implies_coincident(&self, p: Id<Partition>) {
        let partition = &self.partitions[p];
        if partition.global_data.patterned == 0 {
            return;
        }
        let acts = nodes_of(&self.g_nodes, &self.g_lists, partition.unknown)
            .into_iter()
            .any(|g| self.pattern_implies_coincident_can_act(g));
        assert!(!acts, "DCM2_pattern_implies_coincident (0x7efb70) comes with task B.4");
    }

    /// The tests of [`Self::guard_pattern_implies_coincident`] for the node `g` of `unknown_list`. O(b) in the bonds
    /// of `g` and of the ends of its stars.
    fn pattern_implies_coincident_can_act(&self, g: Id<GNode>) -> bool {
        let kind = self.geometry(g).kind;
        if kind == GeometryKind::LINE {
            return self.active_count_of_kind(g, PATTERN_STAR_D) > 0;
        }
        if kind != GeometryKind::CIRCULAR_PATTERN {
            return false;
        }
        let int_540 = self.g_nodes[g].pattern.as_ref().map_or(0, |data| data.int_540);
        let stars: Vec<Id<DNode>> = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .map(|h| self.bonds[h].d_node)
            .filter(|&d| self.d_nodes[d].kind == PATTERN_STAR_D)
            .collect();
        if int_540 != 0 || stars.len() > 1 {
            return true;
        }
        stars.into_iter().any(|d| {
            let (gact, goth) = self.pattern_star_ends(d);
            [gact, goth].into_iter().any(|end| {
                self.geometry(end).kind != GeometryKind::POINT
                    || self.concentric(end, g)
                    || self.active_kinds(end).into_iter().any(|k| k != PATTERN_STAR_D.0)
            })
        })
    }

    /// The guard of `DCM2_imply_identical_patterns(unknown_list, system_dimension_list, patterned)` (0x7ea9a0,
    /// decompiled line 1261 of `prune_overconstrained`). O(n + b).
    ///
    /// The rule returns 0 at once if the count of the PATTERNED constraints is 1 or less. Else it collects each linear
    /// pattern node (slot 137 of slot 135, `linear_pattern_node` of `pattern_node`, 0x270bc0) with a d node of the
    /// type 42 in its bond list, and compares each pair.
    ///
    /// # Panics
    ///
    /// For two PATTERNED constraints and two such linear pattern nodes: task B.4.
    pub(crate) fn guard_imply_identical_patterns(&self, p: Id<Partition>) {
        if self.partitions[p].global_data.patterned <= 1 {
            return;
        }
        let mut linear: Vec<Id<GNode>> = self
            .pattern_star_d_nodes(p)
            .into_iter()
            .map(|(g, _)| g)
            .filter(|&g| self.geometry(g).kind == GeometryKind::LINEAR_PATTERN)
            .collect();
        linear.dedup();
        assert!(
            linear.len() <= 1,
            "DCM2_imply_identical_patterns (0x7ea9a0) comes with task B.4"
        );
    }

    /// The guard of `DCM2_symmetry_implies_pattern(unknown_list, system_dimension_list, patterned)` (0x7fbde0,
    /// decompiled line 1277 of `prune_overconstrained`). O(n + b).
    ///
    /// The rule returns 0 at once if the count of the PATTERNED constraints is 0. Else it takes each point of
    /// `unknown_list` with no flag, with active bonds of the type 42 (a pattern star) and of the type 40 (a symmetry
    /// star).
    ///
    /// # Panics
    ///
    /// For a point with the two types of star bonds: task B.4.
    pub(crate) fn guard_symmetry_implies_pattern(&self, p: Id<Partition>) {
        let partition = &self.partitions[p];
        if partition.global_data.patterned == 0 {
            return;
        }
        let both = nodes_of(&self.g_nodes, &self.g_lists, partition.unknown)
            .into_iter()
            .filter(|&g| self.geometry(g).kind == GeometryKind::POINT)
            .any(|g| {
                self.active_count_of_kind(g, PATTERN_STAR_D) > 0 && self.active_count_of_kind(g, SYMMETRY_STAR_D) > 0
            });
        assert!(!both, "DCM2_symmetry_implies_pattern (0x7fbde0) comes with task B.4");
    }

    /// The guard of `DCM2_imply_equal_radius_pattern_diamonds(unknown_list)` (0x7d85a0, decompiled line 1425 of
    /// `prune_overconstrained`). O(n + b).
    ///
    /// The rule has no count test. For each pattern node of `unknown_list`, the static
    /// `imply_equal_radius_pattern_diamonds` (0x7c8150) walks the points of the pattern tree. It acts only for a
    /// point with an active COINCIDENT to a circle (the type 2 or 12) that has two or more active COINCIDENT bonds.
    ///
    /// # Panics
    ///
    /// For a pattern node and such a point: task B.4.
    pub(crate) fn guard_imply_equal_radius_pattern_diamonds(&self, p: Id<Partition>) {
        let unknown = self.partitions[p].unknown;
        if !nodes_of(&self.g_nodes, &self.g_lists, unknown)
            .into_iter()
            .any(|g| self.is_pattern_node(g))
        {
            return;
        }
        let circles = [GeometryKind::CIRCLE, GeometryKind::FIXED_RADIUS_CIRCLE];
        assert!(
            !self.point_on_circle_with_coincidents(p, &circles, 1),
            "DCM2_imply_equal_radius_pattern_diamonds (0x7d85a0) comes with task B.4"
        );
    }

    /// The guard of `DCM2_pattern_identical(d, g, partner, list)` (0x7d72b0) in the static `strip_zero_triangles`
    /// (0xa288e0). O(1).
    ///
    /// The walk calls the rule for each d node of the type 42 with an active first bond whose node is not the pattern
    /// node (slot 290): an end of the star. `g` is that node and `partner` is slot 277 (`star_partner`). The rule
    /// returns 0 at once if no end is [`Self::self_patterned`]. Else it can make a constraint of the type 8 and set
    /// the status 15 of the d node.
    ///
    /// # Panics
    ///
    /// For an end that is self patterned: task B.4.
    pub(crate) fn guard_pattern_identical(&self, d: Id<DNode>) {
        let node = &self.d_nodes[d];
        if node.kind != PATTERN_STAR_D || self.bonds[node.bonds[0]].passive {
            return;
        }
        let star = self
            .pattern_star_of_d(d)
            .expect("a d node of the type 42 is a star d node of a pattern star");
        let pattern = self.star_third_node(star);
        let g = self.bonds[node.bonds[0]].g_node;
        if g == pattern {
            return;
        }
        let partner = self
            .star_partner_of(star, g)
            .expect("an end of a pattern star has a partner (slot 277)");
        assert!(
            !self.self_patterned(g, pattern) && !self.self_patterned(partner, pattern),
            "DCM2_pattern_identical (0x7d72b0) comes with task B.4"
        );
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the line 1, the points 2 and 3, a linear pattern of the line, and a PATTERNED d node of the points
    /// with its pattern star, as the recorded scenarios. The result also gives the nodes 1 to 3, the pattern node, and
    /// the PATTERNED d node.
    fn points() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(3, Shape::Point([3.25, 0.5]));
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app.multipliers.insert(20, 2);
        let mut g: Vec<_> = (1..=3).map(|x| s.add_g(AppPtr::from_addr(x)).unwrap()).collect();
        let pattern = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a linear pattern");
        g.push(pattern);
        let d = s
            .add_d3(AppPtr::from_addr(20), g[1], g[2], pattern)
            .expect("a patterned dimension");
        s.prepare_patterned_for_resolve(d, true);
        let main = s.main;
        s.partitions[main].global_data.patterned = 1;
        (s, g, d)
    }

    /// The system of [`points`] with two lines as the ends of the star. The port has no root function for a pattern
    /// star of two lines, thus the ends get the type of a line after the star is made.
    fn lines() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let (mut s, g, d) = points();
        s.geometry_mut(g[1]).kind = GeometryKind::LINE;
        s.geometry_mut(g[2]).kind = GeometryKind::LINE;
        (s, g, d)
    }

    /// Add an active constraint of the type `kind` between `a` and `b` in the system dimension list.
    fn constrain(s: &mut System<TestApp>, a: Id<GNode>, b: Id<GNode>, kind: ConstraintKind) -> Id<DNode> {
        let list = s.partitions[s.main].system_dimensions;
        let d = s.make_unpruned_constraint(a, b, kind, list);
        s.activate(d);
        d
    }

    /// The star d nodes of the PATTERNED d node `d`.
    fn star_d_nodes(s: &System<TestApp>, d: Id<DNode>) -> [Id<DNode>; 3] {
        s.star_d_nodes(s.d_nodes[d].star.expect("the PATTERNED d node has its star"))
    }

    #[test]
    fn no_guard_stops_for_one_patterned_constraint_between_two_points() {
        let (s, _, d) = points();
        let main = s.main;
        s.guard_pattern_diamonds(main);
        s.guard_identical_pattern_diamonds(main);
        s.guard_pattern_implies_coincident(main);
        s.guard_imply_identical_patterns(main);
        s.guard_symmetry_implies_pattern(main);
        s.guard_imply_equal_radius_pattern_diamonds(main);
        for x in star_d_nodes(&s, d) {
            s.guard_pattern_identical(x);
        }
    }

    #[test]
    #[should_panic(
        expected = "the PARALLEL of DCM2_pattern_d_node::add_implied_parallel (0x7be2d0) in DCM2_pattern_diamonds"
    )]
    fn the_pattern_diamonds_stop_at_the_implied_parallel_of_two_lines() {
        let (s, _, _) = lines();
        s.guard_pattern_diamonds(s.main);
    }

    #[test]
    #[should_panic(expected = "DCM2_pattern_grid::grid_number and DCM2_pattern_tree::mult of the diamond search")]
    fn the_pattern_diamonds_stop_at_two_ends_with_a_coincident_to_two_other_lines() {
        let (mut s, g, [x, y]) = diamond_lines();
        constrain(&mut s, g[1], x, ConstraintKind::COINCIDENT);
        constrain(&mut s, g[2], y, ConstraintKind::COINCIDENT);
        s.guard_pattern_diamonds(s.main);
    }

    /// The model of [`points`] with the lines 4 and 5, a DISTANCE of each point to the line 4, and a COINCIDENT of the
    /// point 2 and the line 4.
    fn diamond_lines() -> (System<TestApp>, Vec<Id<GNode>>, [Id<GNode>; 2]) {
        let (mut s, g, _) = points();
        s.app.shapes.insert(4, Shape::Line([5.0, 5.0], [0.0, 1.0]));
        s.app.shapes.insert(5, Shape::Line([6.0, 5.0], [0.0, 1.0]));
        let x = s.add_g(AppPtr::from_addr(4)).expect("the line 4");
        let y = s.add_g(AppPtr::from_addr(5)).expect("the line 5");
        constrain(&mut s, g[1], x, ConstraintKind::DISTANCE);
        constrain(&mut s, g[2], x, ConstraintKind::DISTANCE);
        (s, g, [x, y])
    }

    #[test]
    fn a_distance_with_no_class_number_and_one_coincident_are_not_a_pattern_diamond() {
        let (mut s, g, [x, _]) = diamond_lines();
        s.guard_pattern_diamonds(s.main);
        constrain(&mut s, g[1], x, ConstraintKind::COINCIDENT);
        s.guard_pattern_diamonds(s.main);
    }

    #[test]
    #[should_panic(expected = "DCM2_identical_pattern_diamonds (0x7dfe80)")]
    fn the_identical_pattern_diamonds_stop_at_two_linear_patterns() {
        let (mut s, g, _) = points();
        s.add_pattern(AppPtr::from_addr(11), g[0])
            .expect("a second linear pattern");
        s.guard_identical_pattern_diamonds(s.main);
        let main = s.main;
        s.partitions[main].global_data.patterned = 2;
        s.guard_identical_pattern_diamonds(main);
    }

    #[test]
    #[should_panic(expected = "DCM2_pattern_implies_coincident (0x7efb70)")]
    fn the_pattern_implies_coincident_stops_at_a_line_with_a_pattern_star() {
        let (s, _, _) = lines();
        s.guard_pattern_implies_coincident(s.main);
    }

    #[test]
    #[should_panic(expected = "DCM2_imply_identical_patterns (0x7ea9a0)")]
    fn the_identical_patterns_stop_at_two_linear_patterns_with_stars() {
        let (mut s, g, _) = points();
        s.app.shapes.insert(4, Shape::Point([0.0, 2.0]));
        s.app.shapes.insert(5, Shape::Point([3.0, 2.0]));
        s.app.dimensions.insert(21, (DType::Patterned, 0.0));
        s.app.multipliers.insert(21, 1);
        let (p4, p5) = (
            s.add_g(AppPtr::from_addr(4)).expect("the point 4"),
            s.add_g(AppPtr::from_addr(5)).expect("the point 5"),
        );
        let pattern = s
            .add_pattern(AppPtr::from_addr(11), g[0])
            .expect("a second linear pattern");
        let d = s
            .add_d3(AppPtr::from_addr(21), p4, p5, pattern)
            .expect("a second patterned dimension");
        s.prepare_patterned_for_resolve(d, true);
        s.guard_imply_identical_patterns(s.main);
        let main = s.main;
        s.partitions[main].global_data.patterned = 2;
        s.guard_imply_identical_patterns(main);
    }

    #[test]
    #[should_panic(expected = "DCM2_symmetry_implies_pattern (0x7fbde0)")]
    fn the_symmetry_implies_pattern_stops_at_a_point_with_two_types_of_stars() {
        let (mut s, g, _) = points();
        s.guard_symmetry_implies_pattern(s.main);
        constrain(&mut s, g[1], g[0], SYMMETRY_STAR_D);
        s.guard_symmetry_implies_pattern(s.main);
    }

    #[test]
    #[should_panic(expected = "DCM2_imply_equal_radius_pattern_diamonds (0x7d85a0)")]
    fn the_equal_radius_pattern_diamonds_stop_at_a_point_on_a_circle_with_two_coincidents() {
        let (mut s, g, _) = points();
        s.app.shapes.insert(4, Shape::Circle([0.0, 1.0], 1.0));
        s.app.shapes.insert(5, Shape::Point([0.0, 2.0]));
        let circle = s.add_g(AppPtr::from_addr(4)).expect("the circle");
        let point = s.add_g(AppPtr::from_addr(5)).expect("the point 5");
        constrain(&mut s, g[1], circle, ConstraintKind::COINCIDENT);
        s.guard_imply_equal_radius_pattern_diamonds(s.main);
        constrain(&mut s, point, circle, ConstraintKind::COINCIDENT);
        s.guard_imply_equal_radius_pattern_diamonds(s.main);
    }

    #[test]
    #[should_panic(expected = "DCM2_pattern_identical (0x7d72b0)")]
    fn the_pattern_identical_stops_at_a_line_parallel_to_its_pattern() {
        let (mut s, g, d) = lines();
        let [d1, _, d3] = star_d_nodes(&s, d);
        s.guard_pattern_identical(d1);
        s.g_nodes[g[1]].classes[0] = 5;
        s.g_nodes[g[3]].classes[0] = 5;
        s.guard_pattern_identical(d3);
        s.guard_pattern_identical(d1);
    }

    /// Slot 174 of a pattern star (0x7a5990) resolves the star also with an active bond. The base resolve of the port
    /// gives `false` there, thus it stops.
    #[test]
    #[should_panic(expected = "DCM2_pattern_star::resolve (0x7a5990)")]
    fn the_resolve_of_a_pattern_star_with_an_active_bond_stops() {
        let (mut s, _, d) = points();
        let star = s.d_nodes[d].star.expect("the PATTERNED d node has its star");
        assert!(s.g_nodes[star].bond_counts.0[0] > 0, "the star has active bonds");
        let (main, unknown) = (s.main, s.partitions[s.main].unknown);
        s.resolve_node(main, star, unknown);
    }
}
