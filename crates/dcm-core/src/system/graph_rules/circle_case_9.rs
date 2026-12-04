//! The line walk of `DCM2_prune_overconstrained_circle_and_ellipse_cases` (0xa41d80, 0xa4246d to 0xa42588) with
//! `prune_circle_case_9` (0xa2c690) and its static helpers `line_through_points` (0xa29e90) and
//! `store_all_active_or_marked` (0xa29c60).
//!
//! The case finds a line L with two TANGENT circles C and E of the same radius (one equal radius class, or two equal
//! distances of one class from the centres P and Q), with a line M through P and Q that is parallel to L. Then the
//! TANGENT of E to L follows from the other constraints, and the case prunes it.
//!
//! Measured with `gdb` (task C.1iz): after the half hotdog makes of `DCM2_imply_half_hotdogs` (0xa0e6c0), the case
//! prunes the TANGENT of the second circle in each evaluation, in the CAD model 31895 (after the EQUAL_RADIUS) and in
//! the COMSOL model 14899 (after the PARALLEL). In the two models, the three flagged arrays of the caller are empty
//! at each call, thus no node has the flag that `store_all_active_or_marked` reads.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::status::NodeStatus;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::type_classes::GComp;
use crate::system::{Partition, System};

/// The bit 0 of d +296: an identity d node (a COINCIDENT in one identity class).
const D_IDENTITY: u32 = 1;

/// `true` for the circle types 2 and 12.
const fn is_circle(kind: GeometryKind) -> bool {
    matches!(kind.0, 2 | 12)
}

/// The line M of `line_through_points` (0xa29e90) with its two bonds.
#[derive(Clone, Copy, Debug)]
struct ThroughLine {
    /// The line M
    line: Id<GNode>,
    /// The COINCIDENT bond of the first point to M (`*a4`)
    first: Id<Bond>,
    /// The COINCIDENT bond of the second point to M (`*a5`)
    second: Id<Bond>,
}

impl<F: Application> System<F> {
    /// The line walk of 0xa41d80 (0xa4246d to 0xa42588) for the partition `p`. The caller runs it if the
    /// EQUAL_RADIUS count (global data +56) or the EQUAL_DISTANCE count (+60) is more than 0. The result is `true` if
    /// a case prunes. O(n·b²) for n nodes and b bonds of a node, plus the prunes.
    ///
    /// Each line of `unknown_list` from the head, with no flag of `set_flag_on_identicals`, gets
    /// [`Self::prune_circle_case_9`], then `set_flag_on_identicals` ([`Self::flag_active_identicals`]). The flags go
    /// at the end of the walk.
    pub(crate) fn circle_case_9_walk(&mut self, p: Id<Partition>) -> bool {
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        let mut flagged = HashSet::new();
        let mut result = false;
        for g in nodes {
            if self.geometry(g).kind != GeometryKind::LINE || flagged.contains(&g) {
                continue;
            }
            result |= self.prune_circle_case_9(p, g);
            self.flag_active_identicals(g, &mut flagged);
        }
        result
    }

    /// `prune_circle_case_9(L, flag)` (0xa2c690) for the line `l`. The result is `true` if the case prunes. O(b²)
    /// for b TANGENT bonds of L, plus the prunes.
    ///
    /// S is `store_all_active(L, TANGENT)` ([`Self::active_stack`], from the top). Each bond of S, to a circle C with
    /// a centre P (`concentric_point(C, false)`), and whose d node does not have two passive bonds:
    ///
    /// 1. A stack T gets the d node of the bond.
    /// 2. Each bond of S below it, to a circle E with a centre Q, and whose d node does not have two passive bonds:
    ///    C and E must have one equal radius class (`equal_radius(E, C, false)`, 0x48d110), or the first equal
    ///    distances of P to C and of Q to E (`any_equal_distances`, 0x4649b0) must have the same class number. Then
    ///    M is `line_through_points(P, Q)` ([`Self::line_through_marked_points`]). If M is `parallel` to L, the
    ///    case makes a constraint loop "prune_circle_case_9" (with `collect_constraint_loops(0)`), and T gets the d
    ///    node of the bond of E.
    /// 3. The d nodes of T other than the first, in the sequence of the pushes, each with an active bond: `prune(14)`
    ///    (slot 58), `DCM2_prune_repeated_constraint(d, T, true)` (0x8e72d0), and
    ///    `DCM2_prune_repeated_equal_distance(d, T)` (0x8e62a0).
    ///
    /// # Panics
    ///
    /// For the panics of the prunes and of `class_number` (an EQUAL_DISTANCE d node, task B.4).
    pub(crate) fn prune_circle_case_9(&mut self, p: Id<Partition>, l: Id<GNode>) -> bool {
        let loops = self.collect_constraint_loops(p, 0);
        let tangents = self.active_stack(l, ConstraintKind::TANGENT);
        let mut result = false;
        for (at, &h) in tangents.iter().enumerate() {
            let d = self.bonds[h].d_node;
            let c = self.other_node(h);
            if self.two_passive_bonds(d) || !is_circle(self.geometry(c).kind) {
                continue;
            }
            let Some(centre) = self.concentric_point(c, false) else {
                continue;
            };
            let mut stack = vec![d];
            for &k in &tangents[at + 1..] {
                if let Some(other) = self.circle_case_9_partner(p, l, h, k, centre, loops) {
                    stack.push(other);
                }
            }
            for &x in &stack[1..] {
                if self.two_passive_bonds(x) {
                    continue;
                }
                let _ = self.prune_d_node(x, NodeStatus::Pruned);
                self.prune_repeated_constraint_of_stack(x, &stack, true);
                self.prune_repeated_equal_distance_of_used(x, &stack);
                result = true;
            }
        }
        result
    }

    /// The tests and the loop of step 2 of [`Self::prune_circle_case_9`] for the TANGENT bond `k` of L below the
    /// bond `h` of C, with P the centre `centre` of C. The result is the d node of `k` if T gets it. O(b²).
    fn circle_case_9_partner(
        &mut self,
        p: Id<Partition>,
        l: Id<GNode>,
        h: Id<Bond>,
        k: Id<Bond>,
        centre: Id<GNode>,
        loops: bool,
    ) -> Option<Id<DNode>> {
        let other = self.bonds[k].d_node;
        let e = self.other_node(k);
        if self.two_passive_bonds(other) || !is_circle(self.geometry(e).kind) {
            return None;
        }
        let q = self.concentric_point(e, false)?;
        let c = self.other_node(h);
        let distances = if self.equal_radius_classes(e, c) {
            None
        } else {
            let first = self.any_equal_distance(centre, c)?;
            let second = self.any_equal_distance(q, e)?;
            if self.class_number(first) != self.class_number(second) {
                return None;
            }
            Some((first, second))
        };
        let through = self.line_through_marked_points(centre, q, &HashSet::new())?;
        if !self.g_parallel(through.line, l) {
            return None;
        }
        if loops {
            let mut members = vec![
                self.bonds[h].d_node,
                other,
                self.bonds[through.first].d_node,
                self.bonds[through.second].d_node,
            ];
            members.extend(self.equivalence_path(c, centre, GComp::POSITION));
            members.extend(self.equivalence_path(e, q, GComp::POSITION));
            members.extend(self.equivalence_path(l, through.line, GComp::DIRECTION));
            if let Some((first, second)) = distances {
                members.extend([first, second]);
            } else if self.g_nodes[c].fixed.0 != 0 || self.g_nodes[e].fixed.0 != 0 {
                members.extend(self.equivalence_path(c, e, GComp(2)));
            }
            self.partitions[p].plan.circle_case_9_loops.push(members);
        }
        Some(other)
    }

    /// `true` if the first bond (d +120) and the other bond of the d node `d` are passive (+52 is 1). O(1).
    fn two_passive_bonds(&self, d: Id<DNode>) -> bool {
        let first = self.d_nodes[d].bonds[0];
        let pair = self.bonds[first].pair.expect("a bond of a d node has a pair");
        self.bonds[first].passive && self.bonds[pair].passive
    }

    /// `DCM2_g_node::any_equal_distances(b)` (0x4649b0) of `a`: the d node of the first bond of
    /// `store_all_active_equal_dist(a)` (from the top of the stack) to a node with the identity class (+144, more than
    /// 0) of `b`. O(b).
    fn any_equal_distance(&self, a: Id<GNode>, b: Id<GNode>) -> Option<Id<DNode>> {
        let class = self.g_nodes[b].identity_class;
        let mut stack = Vec::new();
        self.store_all_active_equal_dist(a, None, &mut stack);
        stack.iter().rev().find_map(|&h| {
            let other = self.g_nodes[self.other_node(h)].identity_class;
            (other > 0 && other == class).then_some(self.bonds[h].d_node)
        })
    }

    /// The static `line_through_points(a, b, flag, &h1, &h2)` (0xa29e90): the first line M (from the top of the
    /// stack of `a`) of a COINCIDENT bond h1 of `a`, with a COINCIDENT bond h2 of `b` (the first from the top) to a
    /// node with the identity class (+144, more than 0) of M. The two stacks are `store_all_active_or_marked(a, 6)`
    /// and `store_all_active_or_marked(b, 6)` ([`Self::store_all_active_or_marked`]) with the d nodes `marked` of
    /// the flag. O(b²).
    fn line_through_marked_points(
        &self,
        a: Id<GNode>,
        b: Id<GNode>,
        marked: &HashSet<Id<DNode>>,
    ) -> Option<ThroughLine> {
        let mut first = Vec::new();
        self.store_all_active_or_marked(a, ConstraintKind::COINCIDENT, marked, None, &mut first);
        let mut second = Vec::new();
        self.store_all_active_or_marked(b, ConstraintKind::COINCIDENT, marked, None, &mut second);
        first.iter().rev().find_map(|&h1| {
            let line = self.other_node(h1);
            if self.geometry(line).kind != GeometryKind::LINE {
                return None;
            }
            let class = self.g_nodes[line].identity_class;
            second.iter().rev().find_map(|&h2| {
                let other = self.g_nodes[self.other_node(h2)].identity_class;
                (other > 0 && other == class).then_some(ThroughLine {
                    line,
                    first: h1,
                    second: h2,
                })
            })
        })
    }

    /// The static `store_all_active_or_marked(g, kind, flag, stack, exclude)` (0xa29c60): push the bonds of `g` (all
    /// the bonds of the list +168, from the head) with the type `kind`, in the order of the list. O(n + b) in the
    /// identicals.
    ///
    /// A bond of the d node `exclude`, and a bond of a d node that `DCM2_d_node::ignore` (0x40b290) gives, are not
    /// pushed. A bond whose two ends are passive is pushed only if its d node has the flag (`marked`). An identity d
    /// node (bit 0 of +296) with an active end is not pushed: the function continues on the other node, without that
    /// d node. A bond to a node of the identity class (+144, more than 0) of `g` is not pushed.
    fn store_all_active_or_marked(
        &self,
        g: Id<GNode>,
        kind: ConstraintKind,
        marked: &HashSet<Id<DNode>>,
        exclude: Option<Id<DNode>>,
        out: &mut Vec<Id<Bond>>,
    ) {
        let class = self.g_nodes[g].identity_class;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if Some(d) == exclude || self.d_ignore(d) {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let other = self.bonds[pair].g_node;
            let passive = self.bonds[h].passive && self.bonds[pair].passive;
            if passive {
                if !marked.contains(&d) {
                    continue;
                }
            } else if self.d_nodes[d].flags & D_IDENTITY != 0 {
                self.store_all_active_or_marked(other, kind, marked, Some(d), out);
                continue;
            }
            if (class <= 0 || self.g_nodes[other].identity_class != class) && self.d_nodes[d].kind == kind {
                out.push(h);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::status::NodeStatus;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// The line L (y = 0, the geometry 1) with the TANGENT circles C (the centre P = (0, 1)) and E (the centre Q =
    /// (3, 1)), both with the radius 1 and one equal radius class, and the line M (y = 1) through P and Q, parallel to
    /// L. Return the system, L, and the two TANGENT d nodes.
    fn figure() -> (System<TestApp>, Id<GNode>, [Id<DNode>; 2]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.shapes.insert(2, Shape::Circle([0.0, 1.0], 1.0));
        app.shapes.insert(3, Shape::Circle([3.0, 1.0], 1.0));
        app.shapes.insert(4, Shape::Point([0.0, 1.0]));
        app.shapes.insert(5, Shape::Point([3.0, 1.0]));
        app.shapes.insert(6, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        for (id, kind) in [
            (21, DType::Concentric),
            (22, DType::Concentric),
            (23, DType::Coincident),
            (24, DType::Coincident),
            (25, DType::Tangent),
            (26, DType::Tangent),
        ] {
            app.dimensions.insert(id, (kind, 0.0));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let [l, c, e, p, q, m] = [1, 2, 3, 4, 5, 6].map(|id| s.add_g(AppPtr::from_addr(id)).expect("a geometry"));
        let mut tangents = Vec::new();
        for (id, a, b) in [(21, c, p), (22, e, q), (23, p, m), (24, q, m), (25, c, l), (26, e, l)] {
            let d = s.add_d(AppPtr::from_addr(id), a, b).expect("a constraint");
            s.activate(d);
            if id >= 25 {
                tangents.push(d);
            }
        }
        for (x, identity, parallel, radius) in [
            (l, 1, 5, 0),
            (c, 2, 0, 7),
            (e, 3, 0, 7),
            (p, 4, 0, 0),
            (q, 6, 0, 0),
            (m, 8, 5, 0),
        ] {
            s.g_nodes[x].identity_class = identity;
            s.g_nodes[x].classes[0] = parallel;
            s.g_nodes[x].classes[2] = radius;
        }
        (s, l, [tangents[0], tangents[1]])
    }

    /// The count of the pruned d nodes of `ds`.
    fn pruned(s: &System<TestApp>, ds: [Id<DNode>; 2]) -> usize {
        ds.iter()
            .filter(|&&d| s.d_status(d) == NodeStatus::Pruned as i32)
            .count()
    }

    /// One of the two TANGENT d nodes is redundant: the case prunes one, and a second call prunes no other.
    #[test]
    fn the_tangent_of_the_second_circle_of_the_same_radius_is_pruned() {
        let (mut s, l, tangents) = figure();
        let p = s.main;
        assert!(s.prune_circle_case_9(p, l));
        assert_eq!(pruned(&s, tangents), 1);
        assert!(!s.prune_circle_case_9(p, l), "the stack of L has one active TANGENT");
        assert_eq!(pruned(&s, tangents), 1);
    }

    /// Two radius classes, or a line M that is not parallel to L, give no prune.
    #[test]
    fn the_case_needs_one_radius_class_and_a_parallel_line_through_the_centres() {
        let (mut s, l, tangents) = figure();
        let p = s.main;
        // The first bond of the TANGENT 26 is on E.
        let e = s.bonds[s.d_nodes[tangents[1]].bonds[0]].g_node;
        s.g_nodes[e].classes[2] = 9;
        assert!(!s.prune_circle_case_9(p, l));
        s.g_nodes[e].classes[2] = 7;
        s.g_nodes[l].classes[0] = 4;
        assert!(!s.prune_circle_case_9(p, l));
        assert_eq!(pruned(&s, tangents), 0);
    }

    /// The walk of the lines calls the case for L.
    #[test]
    fn the_walk_of_the_lines_reaches_the_case() {
        let (mut s, _, tangents) = figure();
        let p = s.main;
        assert!(s.circle_case_9_walk(p));
        assert_eq!(pruned(&s, tangents), 1);
    }
}
