//! The lines that a chain of PARALLEL d nodes joins to a line (task G.7): slot 48 of a g node (`DCM2_g_node::parent`,
//! 0x269a90), `DCM2_g_node::store_all_par_or_perp` (0x5ff7c0) and its recursive walk `store_par_or_perp` (0x5ff4e0),
//! and the flag pass of `jiggle_resolved_list` (0x64be80) that reads them.
//!
//! Measured with `gdb` in `x2_comsol_polygon` (step 538, abort 2750): the split children cn 30 and cn 35 of the fixed
//! line cn 22 start the walk. The walk from cn 30 gives the stack [30, 31], and the walk from cn 35 gives
//! [35, 23, 36, 13, 1]. The seven lines then jiggle with no rotation. Without the pass, the port turned them, and the
//! under-defined bits of the angular child cn 23 got the bit 8 (refer to `check_solved_status` in
//! `resolve/split_angular.rs`).

use std::collections::BTreeSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::nodes::GNode;

/// Bit 0 of the d node flag word +296: the d node joins two identical geometries.
const D_IDENTITY: u32 = 1;

/// The depth limit of the walk in the flag pass of `jiggle_resolved_list` (the argument 2 at 0x64c283).
const JIGGLE_WALK_DEPTH: i32 = 2;

impl<F: Application> System<F> {
    /// `DCM2_g_node::parent()` (slot 48, 0x269a90): slot 3 of the node data at +112. A split child gives its parent
    /// (`DCM2_split_child_data::parent`, 0x5991b0: the data +24). The other node data gives null
    /// (`DCM2_split_parent_data::parent`, 0x9b05f0). O(log n) in the split children.
    ///
    /// An angular child and a radius child keep their parent in +528 and have no split child data, thus slot 48 gives
    /// null (measured with `gdb` for the angular child cn 23 of `x2_comsol_polygon`, step 538). The port makes no
    /// `DCM2_clone_g_node`, whose slot 48 (0x2f5fc0) gives +528.
    #[must_use]
    pub fn split_parent(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        self.split_nodes.parent.get(&g).copied()
    }

    /// `DCM2_g_node::store_all_par_or_perp(stack, push, limit, all)` (0x5ff7c0) of `g`. Return the stack from its
    /// bottom. O(n + b) in the lines and the bonds of the walk.
    ///
    /// A node that is not a line gives an empty stack. Else the walk has a new flag (`DCM2_auto_reset_flag`), and `g`
    /// gets the flag. With `push`, `g` goes onto the stack. Then the walk `store_par_or_perp` (0x5ff4e0) starts from
    /// `g` at the depth 0.
    #[must_use]
    pub fn store_all_par_or_perp(&self, g: Id<GNode>, push: bool, limit: i32, all: bool) -> Vec<Id<GNode>> {
        let mut stack = Vec::new();
        if self.geometry(g).kind != GeometryKind::LINE {
            return stack;
        }
        let mut flagged = BTreeSet::from([g]);
        if push {
            stack.push(g);
        }
        self.store_par_or_perp(g, &mut stack, push, &mut flagged, 0, limit, all);
        stack
    }

    /// `store_par_or_perp(g, stack, push, flag, depth, limit, all)` (0x5ff4e0), a depth-first walk. O(n + b) in the
    /// lines and the bonds of the walk.
    ///
    /// 1. The function returns if `limit` is not negative and less than `depth`, or if `g` is not a line.
    /// 2. The bonds of `g` from the head: the count +20 (also the passive bonds) with `all`, else the active count
    ///    +16.
    /// 3. A bond whose other end has the flag, or is not a line, goes to the next bond.
    /// 4. The type (+236) of the d node gives the push flag p of the other end: a PARALLEL gives `push`. A d node with
    ///    bit 0 of +296 (an identity) gives `push`, or the type 5 when `push` is false. A PERPENDICULAR with no
    ///    identity bit gives `!push`. Each other bond goes to the next bond.
    /// 5. With p, the other end goes onto the stack. It gets the flag, and the walk continues from it with p and the
    ///    depth + 1. Without p, the other end also gets the flag, and the walk continues from it with false.
    ///
    /// Thus the stack holds the lines that the PARALLEL d nodes join to `g` and the lines at an even number of
    /// PERPENDICULAR d nodes from `g` (with `push`). The flag stops a second visit. A line at the depth `limit` + 1 is
    /// on the stack, but the walk does not continue from it. Measured with `gdb` in `x2_comsol_polygon` (step 538):
    /// the PARALLEL and the identity type 6 (+296 = 0x101) with push, the flagged ends, and the depth 3 return.
    #[allow(clippy::too_many_arguments)]
    fn store_par_or_perp(
        &self,
        g: Id<GNode>,
        stack: &mut Vec<Id<GNode>>,
        push: bool,
        flagged: &mut BTreeSet<Id<GNode>>,
        depth: i32,
        limit: i32,
        all: bool,
    ) {
        if (limit >= 0 && limit < depth) || self.geometry(g).kind != GeometryKind::LINE {
            return;
        }
        let node = &self.g_nodes[g];
        let count = usize::try_from(node.bond_counts.0[usize::from(all)]).unwrap_or(0);
        for h in nodes_of(&self.bonds, &self.bond_lists, node.bonds)
            .into_iter()
            .take(count)
        {
            let other = self.other_node(h);
            if flagged.contains(&other) || self.geometry(other).kind != GeometryKind::LINE {
                continue;
            }
            let d = &self.d_nodes[self.bonds[h].d_node];
            // The original tests the identity bit before the type 5: an identity PERPENDICULAR always pushes.
            let pushed = if d.kind == ConstraintKind::PARALLEL {
                push
            } else if d.flags & D_IDENTITY != 0 {
                push || d.kind == ConstraintKind::PERPENDICULAR
            } else if d.kind == ConstraintKind::PERPENDICULAR {
                !push
            } else {
                continue;
            };
            if pushed {
                stack.push(other);
            }
            flagged.insert(other);
            self.store_par_or_perp(other, stack, pushed, flagged, depth + 1, limit, all);
        }
    }

    /// The flag pass of `jiggle_resolved_list` (0x64be80, decompiled lines 52 thru 112) on the resolved list `nodes`.
    /// Return the nodes with the flag of the pass: they jiggle with no rotation. O(n·(n + b)).
    ///
    /// For each node from the head: a node that is not fixed (+140 not 0), is a line, and has a parent (slot 48,
    /// [`Self::split_parent`]) that is fixed (+140 = 0) gives `store_all_par_or_perp(stack, true, 2, true)`
    /// ([`Self::store_all_par_or_perp`]). Each node of the stack gets the flag.
    #[must_use]
    pub fn lines_parallel_to_fixed_parents(&self, nodes: &[Id<GNode>]) -> BTreeSet<Id<GNode>> {
        let mut flagged = BTreeSet::new();
        for &g in nodes {
            if self.g_nodes[g].fixed.0 == 0 || self.geometry(g).kind != GeometryKind::LINE {
                continue;
            }
            let fixed_parent = self
                .split_parent(g)
                .is_some_and(|parent| self.g_nodes[parent].fixed.0 == 0);
            if fixed_parent {
                flagged.extend(self.store_all_par_or_perp(g, true, JIGGLE_WALK_DEPTH, true));
            }
        }
        flagged
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::{FixedState, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// Six lines (1 thru 6) and the d nodes `dims` (the application number, the type, and the indices of the two
    /// lines). The result is the system and the six lines.
    fn lines(dims: &[(usize, DType, usize, usize)]) -> (System<TestApp>, [Id<GNode>; 6]) {
        let mut app = TestApp::default();
        app.shapes.extend((1..=6).map(|a| {
            (
                a,
                Shape::Line([0.0, f64::from(u8::try_from(a).unwrap_or(0))], [1.0, 0.0]),
            )
        }));
        app.dimensions.extend(dims.iter().map(|&(a, t, _, _)| (a, (t, 0.0))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3, 4, 5, 6].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a line"));
        for &(a, _, i, j) in dims {
            s.add_d(AppPtr::from_addr(a), g[i], g[j]).expect("a d node");
        }
        (s, g)
    }

    #[test]
    fn the_walk_follows_the_parallels_to_the_depth_limit() {
        // A chain 1 - 2 - 3 - 4 - 5 of PARALLEL d nodes. The line 4 is at the depth 3: it is on the stack, but the
        // walk does not continue to the line 5.
        let dims = [
            (11, DType::Parallel, 0, 1),
            (12, DType::Parallel, 1, 2),
            (13, DType::Parallel, 2, 3),
            (14, DType::Parallel, 3, 4),
        ];
        let (s, g) = lines(&dims);
        assert_eq!(s.store_all_par_or_perp(g[0], true, 2, true), [g[0], g[1], g[2], g[3]]);
        // A PARALLEL keeps the push flag: with no push at the start, no line goes onto the stack.
        assert!(s.store_all_par_or_perp(g[0], false, 2, true).is_empty());
        assert_eq!(
            s.store_all_par_or_perp(g[0], true, -1, true),
            [g[0], g[1], g[2], g[3], g[4]]
        );
    }

    #[test]
    fn an_identity_joins_and_a_distance_does_not() {
        // The COINCIDENT 21 of the lines 1 and 2 has bit 0 of +296 (the identity of two lines), and it joins. The
        // DISTANCE 22 of the lines 1 and 3 has no bit, thus the walk does not go to the line 3.
        let dims = [(21, DType::Coincident, 0, 1), (22, DType::Distance, 0, 2)];
        let (mut s, g) = lines(&dims);
        let d21 = s.bonds[s.bond_lists[s.g_nodes[g[1]].bonds].head().expect("a bond")].d_node;
        assert_eq!(s.d_nodes[d21].flags & 1, 1);
        let d22 = s.bonds[s.bond_lists[s.g_nodes[g[2]].bonds].head().expect("a bond")].d_node;
        assert_eq!(s.d_nodes[d22].flags & 1, 0);
        assert_eq!(s.store_all_par_or_perp(g[0], true, 2, true), [g[0], g[1]]);
        // With no bit, the COINCIDENT does not join.
        s.d_nodes[d21].flags &= !1;
        assert_eq!(s.store_all_par_or_perp(g[0], true, 2, true), [g[0]]);
    }

    #[test]
    fn a_perpendicular_inverts_the_push_flag() {
        // The chain 1 - 2 - 3 of PERPENDICULAR d nodes and the PARALLEL 1 - 4. With push, the line 2 is flagged but
        // not pushed, and the line 3 (two PERPENDICULAR d nodes from the line 1) is pushed.
        let dims = [
            (31, DType::Perpendicular, 0, 1),
            (32, DType::Perpendicular, 1, 2),
            (33, DType::Parallel, 0, 3),
        ];
        let (mut s, g) = lines(&dims);
        // The newest bond (33) is at the head of the list of the line 1, thus the walk goes to the line 4 first.
        assert_eq!(s.store_all_par_or_perp(g[0], true, 2, true), [g[0], g[3], g[2]]);
        // With no push at the start, only the line 2 is pushed.
        assert_eq!(s.store_all_par_or_perp(g[0], false, 2, true), [g[1]]);
        // An identity bit on the PERPENDICULAR 31 pushes the line 2 also with push. Then the line 3 is not pushed.
        let ends =
            |s: &System<TestApp>, d: Id<crate::system::nodes::DNode>| s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node);
        let d31 = s
            .d_nodes
            .iter()
            .map(|(id, _)| id)
            .find(|&d| ends(&s, d) == [g[0], g[1]])
            .expect("the PERPENDICULAR 31");
        assert_eq!(s.d_nodes[d31].kind, crate::model::kinds::ConstraintKind::PERPENDICULAR);
        s.d_nodes[d31].flags |= 1;
        assert_eq!(s.store_all_par_or_perp(g[0], true, 2, true), [g[0], g[3], g[1]]);
    }

    #[test]
    fn only_a_split_child_of_a_fixed_line_starts_the_pass() {
        // The line 3 is a split child of the line 1, and the PARALLEL 41 joins it to the line 4.
        let (mut s, g) = lines(&[(41, DType::Parallel, 2, 3)]);
        assert_eq!(s.split_parent(g[2]), None);
        s.split_nodes.parent.insert(g[2], g[0]);
        assert_eq!(s.split_parent(g[2]), Some(g[0]));
        // The parent is not fixed: no flag.
        s.g_nodes[g[0]].fixed = FixedState(2);
        s.g_nodes[g[2]].fixed = FixedState(2);
        assert!(s.lines_parallel_to_fixed_parents(&g).is_empty());
        // The parent is fixed: the child and its parallel get the flag.
        s.g_nodes[g[0]].fixed = FixedState(0);
        let flagged: Vec<_> = s.lines_parallel_to_fixed_parents(&g).into_iter().collect();
        let mut expected = vec![g[2], g[3]];
        expected.sort();
        assert_eq!(flagged, expected);
        // A fixed child does not start the walk.
        s.g_nodes[g[2]].fixed = FixedState(0);
        assert!(s.lines_parallel_to_fixed_parents(&g).is_empty());
    }
}
