//! The static `imply_midpoints_from_equal_distances(unknown_list, system_dimension_list, count, global data)`
//! (0x8cdbd0) of `DCM2_constraints_implied_by_equal_distances` (0x8d03c0), and its `make_midpoint` (0x8cd990): a point
//! at equal distances from two points, on the line through them, is their midpoint (task C.1gt).
//!
//! Measured with `gdb` (the effect files of task C.1gk and the measure of task C.1gt): the rule makes a MIDPOINT d node
//! in 22 CAD models, 30 COMSOL models, and 5 `wide` models of `dcm-cases-40k`.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::{Bond, GNode};
use super::{Partition, System};
use crate::branch;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

impl<F: Application> System<F> {
    /// `imply_midpoints_from_equal_distances(unknown_list, system_dimension_list, count, global data)` (0x8cdbd0) for
    /// the partition `p`. The result is `true` if the rule makes a MIDPOINT d node. O(n·b²) in the points of the
    /// unknown list and their bonds.
    ///
    /// With a count (the EQUAL_DISTANCE count of the global data, +60) of 0 or less, the result is `false`. Else each
    /// point G of the unknown list from its head, with no flag (a flag on the identicals of each such point):
    ///
    /// 1. E is the list of the bonds of `store_all_active_equal_dist(G)` whose d node is an internal equal distance and
    ///    whose other node is a point, in the push sequence of the stack. With two bonds or less in the stack of the
    ///    store, or less than two in E, the point has no act.
    /// 2. E gets a selection sort by the class number of the d node (`DCM2_d_node::class_number`, ascending): for each
    ///    position i from 0, each later position j with a smaller class swaps with i.
    /// 3. Each group of bonds with one class number, from the start of E: a group of four or more has no act. A group
    ///    of three (to the points A, B, C) acts if A, B, and C have a fixed set and G has none: `make_midpoint(G, B,
    ///    C)` and then `make_midpoint(G, A, B)`. A group of two (to A and B) is [`Self::midpoint_pair`].
    ///
    /// The star g node of a new MIDPOINT goes to the head of the unknown list. The walk of the original stops at the
    /// head that it reads after each point, thus it does not read the new nodes: the port walks the list of the start.
    ///
    /// # Panics
    ///
    /// As [`Self::make_midpoint`] and [`Self::class_number`].
    pub(crate) fn imply_midpoints_from_equal_distances(&mut self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.equal_distances <= 0 {
            return false;
        }
        let mut flagged = HashSet::new();
        let mut result = false;
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if self.geometry(g).kind != GeometryKind::POINT || flagged.contains(&g) {
                continue;
            }
            self.flag_active_identicals(g, &mut flagged);
            let mut stack = Vec::new();
            self.store_all_active_equal_dist(g, None, &mut stack);
            if stack.len() <= 1 {
                continue;
            }
            stack.retain(|&h| {
                self.an_internal_equal_distance(self.bonds[h].d_node)
                    && self.geometry(self.other_node(h)).kind == GeometryKind::POINT
            });
            if stack.len() <= 1 {
                continue;
            }
            result |= self.midpoint_groups(p, g, &mut stack);
        }
        result
    }

    /// Steps 2 and 3 of [`Self::imply_midpoints_from_equal_distances`] for the point `g` and its bonds `e`. The
    /// result is `true` if a MIDPOINT d node is made. O(e²).
    fn midpoint_groups(&mut self, p: Id<Partition>, g: Id<GNode>, e: &mut [Id<Bond>]) -> bool {
        let class = |s: &Self, h: Id<Bond>| s.class_number(s.bonds[h].d_node);
        let n = e.len();
        for i in 1..n {
            for j in i..n {
                if class(self, e[j]) < class(self, e[i - 1]) {
                    e.swap(i - 1, j);
                }
            }
        }
        let mut acted = false;
        let mut i = 0;
        while i < n {
            let number = class(self, e[i]);
            let size = e[i..].iter().take_while(|&&h| class(self, h) == number).count();
            match size {
                1 => {}
                2 => {
                    let [a, b] = [e[i], e[i + 1]].map(|h| self.other_node(h));
                    acted |= self.midpoint_pair(p, g, a, b);
                }
                3 => {
                    let [a, b, c] = [e[i], e[i + 1], e[i + 2]].map(|h| self.other_node(h));
                    let fixed = |s: &Self, x: Id<GNode>| s.fixed_set_node(x, None).is_some();
                    if fixed(self, a) && fixed(self, b) && fixed(self, c) && !fixed(self, g) {
                        acted |= self.make_midpoint(p, g, b, c);
                        acted |= self.make_midpoint(p, g, a, b);
                    }
                }
                _ => {}
            }
            i += size;
        }
        acted
    }

    /// A group of two bonds from the point `g` to the points `a` and `b` in step 3 of
    /// [`Self::imply_midpoints_from_equal_distances`]. The result is `true` if a MIDPOINT d node is made. O(b) in the
    /// COINCIDENT bonds of `a` and `b`.
    ///
    /// 1. If `a` and `b` have one identity class (more than 0), no act.
    /// 2. If `a` and `b` have a fixed set, the side test of [`Self::midpoint_side`].
    /// 3. Else the line L through `g` and `a` and the line through `a` and `b` must have one identity class (more
    ///    than 0). The first line of the COINCIDENT stack of `a` (from the top) that is perpendicular to L and has a
    ///    fixed set is M. With no M, no act. Then the first such line N of the COINCIDENT stack of `b` (from the top):
    ///    with no N, or with M and N of one identity class (more than 0), no act. Else the side test.
    fn midpoint_pair(&mut self, p: Id<Partition>, g: Id<GNode>, a: Id<GNode>, b: Id<GNode>) -> bool {
        let class = |s: &Self, x: Id<GNode>| s.g_nodes[x].identity_class;
        if class(self, a) > 0 && class(self, a) == class(self, b) {
            return false;
        }
        let fixed = |s: &Self, x: Id<GNode>| s.fixed_set_node(x, None).is_some();
        if fixed(self, a) && fixed(self, b) {
            return self.midpoint_side(p, g, a, b);
        }
        let Some(l) = self.line_through_points(g, a) else {
            return false;
        };
        let Some(ab) = self.line_through_points(a, b) else {
            return false;
        };
        if class(self, l) <= 0 || class(self, l) != class(self, ab) {
            return false;
        }
        let Some(m) = self.fixed_perpendicular_line(a, l) else {
            return false;
        };
        let Some(n) = self.fixed_perpendicular_line(b, l) else {
            return false;
        };
        if class(self, m) > 0 && class(self, m) == class(self, n) {
            return false;
        }
        self.midpoint_side(p, g, a, b)
    }

    /// The first line of the active COINCIDENT bonds of the point `x` (from the top of `store_all_active(6)`) that
    /// is perpendicular to the line `l` (`DCM2_g_node::perpendicular`) and has a fixed set. O(b).
    fn fixed_perpendicular_line(&self, x: Id<GNode>, l: Id<GNode>) -> Option<Id<GNode>> {
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(x, ConstraintKind::COINCIDENT, None, &mut stack);
        stack.iter().rev().map(|&h| self.other_node(h)).find(|&y| {
            self.geometry(y).kind == GeometryKind::LINE
                && self.perpendicular(y, l)
                && self.fixed_set_node(y, None).is_some()
        })
    }

    /// The side test of `imply_midpoints_from_equal_distances` (0x8cdbd0, the label of the decompiled line 60): the
    /// positions G, A, and B of `g`, `a`, and `b` (geometry slot 50, `value(true)`, in this sequence). With the linear
    /// resolution r: r > |G − A| or r > |B − A| (`comisd` with `ja`) gives no act. Else if the dot product of the unit
    /// vectors of G − A and B − A is 0 or less (`jbe`, thus a NaN also), no act. Else `make_midpoint(g, a, b)`.
    fn midpoint_side(&mut self, p: Id<Partition>, g: Id<GNode>, a: Id<GNode>, b: Id<GNode>) -> bool {
        let view = self.bond_globals().view;
        let pg = self.bond_geometry(g).value(&view);
        let pa = self.bond_geometry(a).value(&view);
        let pb = self.bond_geometry(b).value(&view);
        let ab = pb - pa;
        let ag = pg - pa;
        let linear = self.globals.resolutions.linear;
        if linear > ag.length() || linear > ab.length() {
            return false;
        }
        if branch::jbe(ag.normalised().dot(ab.normalised()), 0.0) {
            return false;
        }
        self.make_midpoint(p, g, a, b)
    }

    /// The static `make_midpoint(g, a, b, system_dimension_list)` (0x8cd990): a MIDPOINT d node that puts the point `g`
    /// at the midpoint of `a` and `b`, if no constraint gives it. The result is `true` if the d node is made. O(b) in
    /// the bonds of `g`.
    ///
    /// 1. If `a` and `b` have one identity class (more than 0), the result is `false`.
    /// 2. If `DCM2_g_node::midpoint(a, b)` of `g` (0x5f5560) is true, the result is `false`: a MIDSTAR_CEN star d node
    ///    of `g` whose star has the ends of the identity classes of `a` and `b`, in one of the two sequences.
    /// 3. Each line of the active COINCIDENT bonds of `g` (from the top of `store_all_active(6)`), with no flag (a
    ///    flag on its identicals): if `DCM2_g_node::symmetric_with(b, line)` of `a` (0xade860) is true, the result is
    ///    `false`.
    /// 4. Else `DCM2_midpoint_d_node(null, a, b, g, list, null, false)` (0x6e5620): the d node at the head of the list
    ///    with its bonds on `a` and `b` and its third point `g` (the hx node +304, which adds no application d node,
    ///    because slot 129, `system`, is true). Then `just_constructed`, slot 51 (`initialise(0, true, false)`), and
    ///    slot 89 (`prepare_for_resolve(true)`), which makes the star.
    ///
    /// # Panics
    ///
    /// As [`System::prepare_midpoint_for_resolve`] and [`Self::update_type_classes_of_new_d`].
    fn make_midpoint(&mut self, p: Id<Partition>, g: Id<GNode>, a: Id<GNode>, b: Id<GNode>) -> bool {
        let class = |s: &Self, x: Id<GNode>| s.g_nodes[x].identity_class;
        if class(self, b) > 0 && class(self, a) == class(self, b) {
            return false;
        }
        if self.has_midpoint_star(g, a, b) {
            return false;
        }
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut stack);
        let mut flagged = HashSet::new();
        for &h in stack.iter().rev() {
            let line = self.other_node(h);
            if self.geometry(line).kind != GeometryKind::LINE || flagged.contains(&line) {
                continue;
            }
            self.flag_active_identicals(line, &mut flagged);
            if self.symmetric_with(a, b, line) {
                return false;
            }
        }
        let list = self.partitions[p].system_dimensions;
        let d = self.construct_plain_d_node(a, b, ConstraintKind::MIDPOINT, list);
        self.d_nodes[d].extra[0] = Some(g);
        self.set_n_constraints(d);
        self.just_constructed(d);
        self.initialise_new_d_node(d);
        self.update_type_classes_of_new_d(p, d);
        self.prepare_midpoint_for_resolve(d, true);
        true
    }

    /// `DCM2_g_node::midpoint(a, b)` (0x5f5560) of `g`: a MIDSTAR_CEN bond of `g` (`store_all_active(48)`) to a star
    /// g node (the type 15) whose two ends (`gact_node` and `goth_node`) have the identity classes of `a` and `b`, or of
    /// `b` and `a` (each class more than 0). O(b).
    fn has_midpoint_star(&self, g: Id<GNode>, a: Id<GNode>, b: Id<GNode>) -> bool {
        let class = |x: Id<GNode>| self.g_nodes[x].identity_class;
        let joined = |x: Id<GNode>, y: Id<GNode>| class(x) > 0 && class(x) == class(y);
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::MIDSTAR_CEN, None, &mut stack);
        stack.iter().rev().map(|&h| self.other_node(h)).any(|star| {
            if self.geometry(star).kind != GeometryKind::STAR_NODE {
                return false;
            }
            let (act, oth) = (self.gact_node(star), self.goth_node(star));
            (joined(a, act) && joined(b, oth)) || (joined(b, act) && joined(a, oth))
        })
    }
}
