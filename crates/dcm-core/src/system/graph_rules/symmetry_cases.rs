//! `DCM2_prune_symmetry_cases(unknown_list, dimension_list, system_dimension_list, global)` (0xa78760, decompiled
//! line 1839 of `prune_overconstrained`). The caller does not read its result.
//!
//! The rule returns at once if the SYMMETRIC count (global data +52) is 0. Else `system_dimension_list` goes into a
//! local list (one d node after the other from the head, thus the local list has the opposite sequence), and these
//! functions run:
//!
//! 1. `prune_miscellaneous_cases(local)` (0xa710c0), `midpoint_occ_misc(unknown_list, null, ..)` (0xa53860), and
//!    `midpoint_occs` (0xa6f8c0) on `dimension_list` and then on the local list.
//! 2. `prune_misc_case_13` (0xa78320) of each active symmetry star d node (the type 41) of the local list whose first
//!    star geometry is a line, and `prune_misc_case_15` (0xa50b70) of each circle (the types 2 and 12) of
//!    `unknown_list`.
//! 3. `midpoint_circle_lines(unknown_list, null)` (0xa6fbb0) and `prune_spline_end_conditions` (0xa57b60).
//! 4. `equal_distance_coincident_points_(dimension_list, null)` and `(local, null)` (0xa59750,
//!    [`System::equal_distance_coincident_points`]).
//! 5. `prune_sym_patterned_to_fixed(unknown_list)` (0xa4df80). Then the local list goes back to
//!    `system_dimension_list` with the sequence of the entry.
//!
//! The port has only step 4. The measure of task C.1gk (with `gdb` on the CAD and COMSOL profiles and on the first
//! 10,222 models of the `wide` profile, a breakpoint on each function that changes the graph between the call and the
//! return of the rule) sees a change in step 4 in 19 CAD, 30 COMSOL, and 5 `wide` models (for example the CAD seeds
//! 1425, 3102, and 7619, size 30). Step 1 changes the graph only in the CAD seed 29103: `prune_midpoint_case_5`
//! (0xa58a60) of `midpoint_occs` prunes two d nodes (measured with `gdb`, task C.1gp). That seed stops before at
//! `DCM2_prune_reflexive`. Refer to the table of the module `prune_rules`.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::status::NodeStatus;
use crate::system::nodes::{DNode, GNode};
use crate::system::{Partition, System};

/// The internal type 41: the d node of a symmetry star that `DCM2_symmetric_d_node::make_star` makes.
const SYMMETRY_STAR: i32 = 41;

impl<F: Application> System<F> {
    /// `DCM2_prune_symmetry_cases` (0xa78760) with its step 4: refer to the module doc. O(s·b²) for s symmetry star
    /// d nodes with b DISTANCE bonds at each end.
    pub(crate) fn prune_symmetry_cases(&mut self, p: Id<Partition>) {
        if self.partitions[p].global_data.symmetric == 0 {
            return;
        }
        let dimensions = nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions);
        let mut local = nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].system_dimensions);
        local.reverse();
        self.guard_prune_misc_case_7_reads(&local);
        for &d in dimensions.iter().chain(&local) {
            self.prune_midpoint_case_5(d);
        }
        self.equal_distance_coincident_points(&dimensions);
        self.equal_distance_coincident_points(&local);
    }

    /// The guard of the reads of `prune_misc_case_7(h)` (0xa50020) in `prune_miscellaneous_cases(local)` (0xa710c0)
    /// of step 1. O(d) in the d nodes of the local list.
    ///
    /// The second walk of `prune_miscellaneous_cases` gives each active symmetry star d node (the type 41) of the local
    /// list whose first end (slot 282) is a line the cases 2, 3, 4, 5, 7, and 12. Case 7 reads the axis A of the star
    /// (slot 287): if A is fixed (+140 is 0), it reads the base point and the direction of A (slots 51 and 52) at
    /// once. A part child calls the application at each read. Measured with `gdb` in the `matrix` seed 4881: the
    /// fixed part child line 8 gives `line_point` in `DCM2_geometry::line_base_point` of `prune_misc_case_7`. The port
    /// has no port of `prune_miscellaneous_cases`, thus a part child axis there is a named stop.
    ///
    /// # Panics
    ///
    /// For a fixed axis that is a part child: task K.3.
    fn guard_prune_misc_case_7_reads(&self, local: &[Id<DNode>]) {
        for &d in local {
            let first = self.d_nodes[d].bonds[0];
            if self.d_nodes[d].kind.0 != SYMMETRY_STAR || self.bonds[first].passive {
                continue;
            }
            let star = self
                .symmetry_star_of_d(d)
                .expect("a d node of the type 41 is a star d node of a symmetry star");
            if self.geometry(self.gact_node(star)).kind != GeometryKind::LINE {
                continue;
            }
            let axis = self.star_third_node(star);
            assert!(
                self.g_nodes[axis].fixed.0 != 0 || !self.geometry(axis).frustum_reads,
                "the reads of a fixed part child axis in prune_misc_case_7 (0xa50020) of prune_miscellaneous_cases \
                 (0xa710c0) come with task K.3"
            );
        }
    }

    /// `prune_midpoint_case_5(d)` (0xa58a60) in `midpoint_occs` (0xa6f8c0) of step 1. O(b⁴) in the COINCIDENT and
    /// star bonds of the walk.
    ///
    /// `midpoint_occs` calls the case for each d node of the type 41 with an active first bond that does not
    /// `ignore`, and whose first end A (slot 282) is a point. With B the second end (slot 283), the case needs the
    /// line M through A and B (the static `line_through_points(A, B, &M, true)`) and more than one line through A and
    /// through B (`gather_lines_through`). Then, for a line through A outside the class of M that is the axis of a
    /// different star S1 (`store_all_bonds(41)`) with a point end P, the line N1 through A and P must exist, and the
    /// second end of S1 must be coincident to N1, and the two ends of S1 must have more than one active COINCIDENT
    /// each. The same is necessary at B with a star S2. Then the tests of the parallel lines through the ends give
    /// `prune(14)` (slot 58) of a COINCIDENT ([`Self::prune_midpoint_case_5_parallels`]).
    ///
    /// The lines through a point (`gather_lines_through`) and the stars of a line (`store_all_bonds(41)`) are read
    /// from the top of their stacks. Measured with `gdb` (task C.1gp): the case prunes two d nodes only in the CAD seed
    /// 29103 (size 30).
    fn prune_midpoint_case_5(&mut self, d: Id<DNode>) {
        let first = self.d_nodes[d].bonds[0];
        if self.d_nodes[d].kind.0 != SYMMETRY_STAR || self.bonds[first].passive || self.d_ignore(d) {
            return;
        }
        let star = self
            .symmetry_star_of_d(d)
            .expect("a d node of the type 41 is a star d node of a symmetry star");
        let (a, b) = (self.gact_node(star), self.goth_node(star));
        if self.geometry(a).kind != GeometryKind::POINT {
            return;
        }
        let Some(m) = self.line_through_points(a, b) else {
            return;
        };
        let lines = |g: Id<GNode>| -> Vec<Id<GNode>> {
            self.active_stack(g, ConstraintKind::COINCIDENT)
                .into_iter()
                .map(|h| self.other_node(h))
                .filter(|&l| self.geometry(l).kind == GeometryKind::LINE)
                .collect()
        };
        let (at_a, at_b) = (lines(a), lines(b));
        if at_a.len() <= 1 || at_b.len() <= 1 {
            return;
        }
        let class_m = self.g_nodes[m].identity_class;
        let outside_m = |s: &Self, l: Id<GNode>| {
            let class = s.g_nodes[l].identity_class;
            class <= 0 || class != class_m
        };
        // The stars of a line through `end`: the two ends (P, Q) of each star d node of the line, with P a point, a
        // line N through `end` and P, and Q coincident to N.
        let stars_through = |s: &Self, end: Id<GNode>, l: Id<GNode>| -> Vec<(Id<GNode>, Id<GNode>)> {
            s.all_bonds_stack(l, ConstraintKind(SYMMETRY_STAR))
                .into_iter()
                .filter_map(|h| {
                    let star = s
                        .symmetry_star_of_d(s.bonds[h].d_node)
                        .expect("a d node of the type 41 is a star d node of a symmetry star");
                    let (p, q) = (s.gact_node(star), s.goth_node(star));
                    let n = (s.geometry(p).kind == GeometryKind::POINT)
                        .then(|| s.line_through_points_all(end, p))
                        .flatten()?;
                    s.coincident_to(q, n).then_some((p, q))
                })
                .collect()
        };
        for &l1 in &at_a {
            if !outside_m(self, l1) {
                continue;
            }
            for (p1, q1) in stars_through(self, a, l1) {
                let at_p1 = self.active_stack(p1, ConstraintKind::COINCIDENT);
                let at_q1 = self.active_stack(q1, ConstraintKind::COINCIDENT);
                if at_p1.len() <= 1 || at_q1.len() <= 1 {
                    continue;
                }
                for &l2 in &at_b {
                    if !outside_m(self, l2) {
                        continue;
                    }
                    for (p2, q2) in stars_through(self, b, l2) {
                        self.prune_midpoint_case_5_parallels(m, (p2, q2), &at_p1, &at_q1);
                    }
                }
            }
        }
    }

    /// The parallel tests and the prune of `prune_midpoint_case_5` (0xa58a60) for the star S2 with the ends P2 and Q2
    /// at B. `at_p1` and `at_q1` are the active COINCIDENT bonds of the ends P1 and Q1 of the star S1 at A, in the read
    /// order of the original. O(b²) in the bonds.
    ///
    /// For each COINCIDENT of P1 (d node D1) to a line L1 parallel to M: if Q2 is coincident to L1 (the d node E1 of
    /// `coincident_to`), C is P2. Else if P2 is coincident to L1 (E1), C is Q2. Else the next bond. Then for each
    /// COINCIDENT of Q1 (d node D2) to a line L2 parallel to M with C coincident to L2 (the d node E2): the first d
    /// node of E2, E1, D2, and D1 with the bit 1 of +296 clear gets slot 58 with 14 (`prune(14)`). If the four d
    /// nodes have the bit, no prune occurs.
    fn prune_midpoint_case_5_parallels(
        &mut self,
        m: Id<GNode>,
        (p2, q2): (Id<GNode>, Id<GNode>),
        at_p1: &[Id<crate::system::nodes::Bond>],
        at_q1: &[Id<crate::system::nodes::Bond>],
    ) {
        const BIT_1: u32 = 2;
        for &h1 in at_p1 {
            let l1 = self.other_node(h1);
            if !self.g_parallel(l1, m) {
                continue;
            }
            let d1 = self.bonds[h1].d_node;
            let (c, e1) = if let Some(e) = self.coincident_d_node(q2, l1) {
                (p2, e)
            } else if let Some(e) = self.coincident_d_node(p2, l1) {
                (q2, e)
            } else {
                continue;
            };
            for &h2 in at_q1 {
                let l2 = self.other_node(h2);
                if !self.g_parallel(l2, m) {
                    continue;
                }
                let d2 = self.bonds[h2].d_node;
                let Some(e2) = self.coincident_d_node(c, l2) else {
                    continue;
                };
                let clear = |s: &Self, x: Id<DNode>| s.d_nodes[x].flags & BIT_1 == 0;
                let target = [e2, e1, d2, d1].into_iter().find(|&x| clear(self, x));
                if let Some(x) = target {
                    let _ = self.prune_d_node(x, NodeStatus::Pruned);
                }
            }
        }
    }

    /// `equal_distance_coincident_points_(list, null)` (0xa59750) on the d nodes `list` (from the head), in its prune
    /// form (the second argument is null). O(s·b²) for s symmetry star d nodes with b DISTANCE bonds at each end.
    ///
    /// 1. Each d node of the type 41 that does not `ignore` (0x40b290) and has an active first bond goes onto a
    ///    stack. The loop takes the stack from the top: the sequence is opposite to the list.
    /// 2. For a star d node S with the star geometries A (slot 282) and B (slot 283) and the g node X of its first
    ///    bond (+120): A must be a point, A and B must not have one identity class (+144, more than 0), A and B must
    ///    not be coincident to X (`coincident_to`, 0x5f2150), and the line L through A and B
    ///    (`line_through_points(B, null, null, true)`, 0x5f18d0) must exist.
    /// 3. The DISTANCE bonds of A (`store_all_active(0)`) from the top: an internal equal distance D1 to a point P
    ///    that is coincident to L and to X (with the second argument null, `!coincident_to(P, X)` must be `false`).
    ///    With c the class number of D1, the DISTANCE bonds of B from the top: an active bond (+52 is not 1) of an
    ///    internal equal distance D2 of the class c to a point Q with the identity class of P (more than 0). Then
    ///    slot 58 of D1 with 14 and `DCM2_prune_repeated_equal_distance(D1, D2, false)` (0x8e63f0), and the loop
    ///    goes to the next DISTANCE bond of A.
    ///
    /// The other form (a second argument that is not null) makes a COINCIDENT of X and P. No caller of the port uses
    /// it.
    pub(crate) fn equal_distance_coincident_points(&mut self, list: &[Id<DNode>]) {
        let stars: Vec<Id<DNode>> = list
            .iter()
            .copied()
            .filter(|&d| {
                self.d_nodes[d].kind.0 == SYMMETRY_STAR
                    && !self.d_ignore(d)
                    && !self.bonds[self.d_nodes[d].bonds[0]].passive
            })
            .collect();
        for &s in stars.iter().rev() {
            self.equal_distance_coincident_points_of(s);
        }
    }

    /// The steps 2 and 3 of [`Self::equal_distance_coincident_points`] for the symmetry star d node `s`. O(b²).
    fn equal_distance_coincident_points_of(&mut self, s: Id<DNode>) {
        let star = self
            .symmetry_star_of_d(s)
            .expect("a d node of the type 41 is a star d node of a symmetry star");
        let (a, b) = (self.gact_node(star), self.goth_node(star));
        if self.geometry(a).kind != GeometryKind::POINT {
            return;
        }
        let class = self.g_nodes[a].identity_class;
        if class > 0 && class == self.g_nodes[b].identity_class {
            return;
        }
        let x = self.bonds[self.d_nodes[s].bonds[0]].g_node;
        if self.coincident_to(a, x) || self.coincident_to(b, x) {
            return;
        }
        let Some(line) = self.line_through_points(a, b) else {
            return;
        };
        let at_a = self.active_stack(a, ConstraintKind::DISTANCE);
        let at_b = self.active_stack(b, ConstraintKind::DISTANCE);
        for h1 in at_a {
            let d1 = self.bonds[h1].d_node;
            if !self.an_internal_equal_distance(d1) {
                continue;
            }
            let point = self.other_node(h1);
            if self.geometry(point).kind != GeometryKind::POINT
                || !self.coincident_to(point, line)
                || !self.coincident_to(point, x)
            {
                continue;
            }
            let c = self.class_number(d1);
            let wanted = self.g_nodes[point].identity_class;
            let partner = at_b.iter().copied().find_map(|h2| {
                let d2 = self.bonds[h2].d_node;
                let q = self.other_node(h2);
                let same = !self.bonds[h2].passive
                    && self.an_internal_equal_distance(d2)
                    && c == self.class_number(d2)
                    && self.geometry(q).kind == GeometryKind::POINT
                    && self.g_nodes[q].identity_class > 0
                    && self.g_nodes[q].identity_class == wanted;
                same.then_some(d2)
            });
            if let Some(d2) = partner {
                let _ = self.prune_d_node(d1, NodeStatus::Pruned);
                self.prune_repeated_equal_distance_with_hits(d1, &[d2]);
            }
        }
    }
}
