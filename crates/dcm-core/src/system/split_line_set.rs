//! The slots of `DCM2_split_line_set` (vtable 0xd994b8) and the split of a set of parallel lines in
//! `DCM2_split_line_set::split_connected_component` (0x9c25e0) (task B.5, part d).
//!
//! # The split of a class of parallel lines
//!
//! For each parallel class with two lines or more, the line set object writes the class at its dword +5488. Then
//! it walks the start nodes from the top of their stack. A start node with no flag of the class object (v69) that is
//! not a line of the class gets the base split (`DCM2_split::split_connected_component`, 0x9c2310) with the slots of
//! the line set object. A line of the class is a blocking vertex: the walk does not go through it.
//!
//! # The slots
//!
//! The slots 4 to 14 of the line set object (measured in the vtable with `gdb`):
//!
//! | Slot | Function |
//! |---|---|
//! | 4 | `blocking` (0x9b4b50): the vertex is a line of the class +5488 |
//! | 5 | `lowpts_on_tree_arc` (0x9b65b0) |
//! | 6 | `lowpts_on_frond` (0x9b5d90) |
//! | 7 | `order_adjacency_vectors` (0x9b5a90) |
//! | 8 | `explore_the_tree` (0x9b4d30): an empty function |
//! | 9, 10, 11 | `pass_down_tree_arc` (0x9b4d40): an empty function in the three slots |
//! | 12 | `same_splitting_node` (0x9b6650) |
//! | 13 | `start_of_component` (0x9b4d60) |
//! | 14 | `split_articulation_pairs` (0x9bd1e0) |
//!
//! The empty slots 8 to 11 keep the numbers of the creation and an empty TSTACK. The vertex fields +72 and +80 have
//! a different function in the line set object: +72 is the lowest vertex that the subtree gets to, and +80 is a
//! blocking vertex that the subtree gets to.
//!
//! # The path of `k5_drag_line` (measured with `gdb`)
//!
//! The class of the dragged line and its drag partner has two lines. The fixed point 1 is the only start node that
//! is not a line. Its split makes the vertices A, B, the point, and the line, which blocks. The line set
//! `split_articulation_pairs(B, point)` stops at its test of the low point, and `split_at_articulation(A, B)` makes
//! one component of the type 2. Thus the split makes no split node, and no list, counter, or bond changes.

use std::collections::BTreeMap;

use dcm_frustum::app::Application;

use super::System;
use super::nodes::GNode;
use super::split::{Split, SplitFlags, VertexId};
use crate::model::arena::Id;

/// The geometry type 1: a line.
const LINE: i32 = 1;

/// The data of a geometry node that the slots of the line set object read: the geometry type (+208, +24) and the
/// parallel class (+148).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LineSetNode {
    /// The geometry type
    pub kind: i32,
    /// The parallel class
    pub class: i32,
    /// For a spline (type 5): `DCM2_g_node::splittable_geometry(true)` ([`System::split_splittable_geometry`])
    pub splittable_spline: bool,
}

/// Panic for a branch of the line set object that the scenarios of task B.5 do not take.
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) of DCM2_split_line_set comes with task B.5")
}

impl Split {
    /// The data of `g` for the line set slots. O(log n).
    ///
    /// # Panics
    ///
    /// If [`Split::line_set_nodes`] does not have `g`: the line set split fills it before the walk.
    fn line_set_node(&self, g: Id<GNode>) -> LineSetNode {
        *self
            .line_set_nodes
            .get(&g)
            .expect("the line set split has the data of each geometry node of the walk")
    }

    /// `DCM2_split_line_set::blocking(v)` (slot 4, 0x9b4b50): the geometry node of `v` is a line of the class +5488.
    /// O(log n).
    #[must_use]
    pub fn line_set_blocking(&self, v: VertexId) -> bool {
        let node = self.line_set_node(self.vertices[v].g);
        node.class == self.class && node.kind == LINE
    }

    /// `DCM2_split_line_set::lowpts_on_frond(v, w)` (slot 6, 0x9b5d90) for a frond from `v` to `w`. A blocking `w`
    /// goes to +80 of `v`. Else `w` goes to +72 of `v` if its number is less. O(log n).
    pub fn line_set_lowpts_on_frond(&mut self, v: VertexId, w: VertexId) {
        if self.line_set_blocking(w) {
            self.vertices[v].lowpt2 = w;
            return;
        }
        if self.number(w) < self.number(self.vertices[v].lowpt1) {
            self.vertices[v].lowpt1 = w;
        }
    }

    /// `DCM2_split_line_set::lowpts_on_tree_arc(v, c)` (slot 5, 0x9b65b0) for the tree arc from `v` to its child `c`.
    /// O(log n).
    ///
    /// A blocking `c` goes to +80 of `v`. Else +72 of `c` goes to +72 of `v` if its number is less. Then, if +80 of
    /// `v` is `v` and +80 of `c` is not `c`, +80 of `c` goes to +80 of `v`.
    pub fn line_set_lowpts_on_tree_arc(&mut self, v: VertexId, c: VertexId) {
        if self.line_set_blocking(c) {
            self.vertices[v].lowpt2 = c;
            return;
        }
        let low = self.vertices[c].lowpt1;
        if self.number(low) < self.number(self.vertices[v].lowpt1) {
            self.vertices[v].lowpt1 = low;
        }
        let block = self.vertices[c].lowpt2;
        if self.vertices[v].lowpt2 == v && block != c {
            self.vertices[v].lowpt2 = block;
        }
    }

    /// `DCM2_split_line_set::order_adjacency_vectors()` (slot 7, 0x9b5a90). O(n·d²) in the vertices and their
    /// degree d.
    ///
    /// For each vertex `v` from the head of the vertex list, three walks of the first +128 edges of the adjacency
    /// list:
    ///
    /// 1. Each edge to a blocking vertex goes to the head (`DCM2_node::move_to_head`), in the sequence of the walk.
    /// 2. Each edge to a vertex `w` that does not block goes to the head if the number of `v` is more than the
    ///    number of +72 of `w`.
    /// 3. Each tree arc to a vertex that does not block writes its target to +104 of `v`.
    ///
    /// Each walk keeps the next edge before a move, thus it sees each edge one time.
    pub fn line_set_order_adjacency_vectors(&mut self) {
        for v in self.vertex_list.clone() {
            let count = usize::try_from(self.vertices[v].adjacency_count).unwrap_or(0);
            if self.vertices[v].adjacency.is_empty() || count == 0 {
                continue;
            }
            let first: Vec<_> = self.vertices[v].adjacency.iter().copied().take(count).collect();
            for e in first {
                if self.line_set_blocking(self.edges[e].to) {
                    self.move_edge_to_head(v, e);
                }
            }
            let second: Vec<_> = self.vertices[v].adjacency.iter().copied().take(count).collect();
            for e in second {
                let w = self.edges[e].to;
                if !self.line_set_blocking(w) && self.number(v) > self.number(self.vertices[w].lowpt1) {
                    self.move_edge_to_head(v, e);
                }
            }
            let third: Vec<_> = self.vertices[v].adjacency.iter().copied().take(count).collect();
            for e in third {
                let (from, to) = (self.edges[e].from, self.edges[e].to);
                if self.number(from) < self.number(to) && !self.line_set_blocking(to) {
                    self.vertices[v].last_child = to;
                }
            }
        }
    }

    /// `DCM2_node::move_to_head` (0x730410) of the edge `e` in the adjacency list of `v`. O(d).
    fn move_edge_to_head(&mut self, v: VertexId, e: usize) {
        let adjacency = &mut self.vertices[v].adjacency;
        if let Some(i) = adjacency.iter().position(|&x| x == e) {
            adjacency.remove(i);
            adjacency.insert(0, e);
        }
    }

    /// `DCM2_split_line_set::same_splitting_node(v, w)` (slot 12, 0x9b6650): `v` and `w` block, and neither is a
    /// virtual vertex (+4400 and +4408). O(log n).
    #[must_use]
    pub fn line_set_same_splitting_node(&self, v: VertexId, w: VertexId) -> bool {
        if !self.line_set_blocking(v) || !self.line_set_blocking(w) {
            return false;
        }
        let virtual_vertex = |x: VertexId| self.fake.contains(&Some(x));
        !virtual_vertex(v) && !virtual_vertex(w)
    }

    /// `DCM2_split_line_set::start_of_component(v, w)` (slot 13, 0x9b4d60): the numbers of `v` and `w` are 1 and 2.
    /// O(1).
    #[must_use]
    pub fn line_set_start_of_component(&self, v: VertexId, w: VertexId) -> bool {
        self.number(v) == 1 && self.number(w) == 2
    }

    /// `DCM2_g_node::splittable_geometry(true)` (0x9b2ed0) for the line set object, which gives `true` to the
    /// argument (slot 2 is `DCM2_split::translation_only`, 0x9b4b30). O(log n).
    ///
    /// The types 0, 2, and 12 give `true`. With the argument `true`, the types 1, 3, 4, 10, 18, 20, and 21 get to the
    /// test of the argument and give `false`. A spline gives the result of [`System::split_splittable_geometry`],
    /// which [`System::line_set_nodes`] keeps. Each other type gives `false`.
    ///
    /// # Panics
    ///
    /// For a conic (type 6): `a_regenerated_parametric` of a conic comes with task B.3.
    #[must_use]
    pub fn line_set_splittable_geometry(&self, g: Id<GNode>) -> bool {
        let node = self.line_set_node(g);
        match node.kind {
            0 | 2 | 12 => true,
            5 => node.splittable_spline,
            6 => not_ported("splittable_geometry of a conic", 0x9b_2ed0),
            _ => false,
        }
    }

    /// `DCM2_split_line_set::split_articulation_pairs(v, w)` (slot 14, 0x9bd1e0) for the tree arc from `v` to `w`.
    /// O(e) in the edges that the pair takes from ESTACK.
    ///
    /// 1. The tests: the function stops if the geometry node of `v` is not splittable. If the number of `v` is 1, or
    ///    the father vertex of `v` blocks, it stops when +104 of `v` is `w`. Then it stops if the number of `v` is
    ///    more than the number of +72 of `w`, or if +80 of `w` (the blocking vertex b) is `w`.
    /// 2. A new polygon (type 1, split-off 1) gets the edges on the top of ESTACK whose start is in the subtree of
    ///    `w` or whose end is `w`, then the virtual edge from `v` to b (`make_virtual_pair(v, b, false)`). The degrees
    ///    do not change.
    /// 3. If the father of `v` blocks, has the number 1, and `v` has the number 2: +104 of `v` becomes `v`, and the
    ///    partner P of the virtual edge goes onto ESTACK. The same occurs for `v` with the number 1 and +104 at `v`.
    /// 4. An edge on the top of ESTACK from `v` to a blocking vertex goes into a new bond (type 1, split-off 0) with
    ///    P and a new virtual edge from `v` to b. P becomes the partner of the new edge.
    /// 5. If the father of `v` blocks, the tree arc of `v` becomes virtual in a new bond with P in the middle
    ///    ([`Split::virtual_tree_arc`]). Else P goes onto ESTACK.
    pub fn line_set_split_articulation_pairs(&mut self, v: VertexId, w: VertexId) {
        if !self.line_set_splittable_geometry(self.vertices[v].g) {
            return;
        }
        let father = self.father_vertex(v);
        let father_blocks = self.line_set_blocking(father);
        if (self.number(v) == 1 || father_blocks) && self.vertices[v].last_child == w {
            return;
        }
        if self.number(v) > self.number(self.vertices[w].lowpt1) || self.vertices[w].lowpt2 == w {
            return;
        }
        let polygon = self.new_pair_component(1);
        let (nw, size) = (self.number(w), self.vertices[w].descendants);
        while let Some(&e) = self.edge_stack.last() {
            let n = self.number(self.edges[e].from);
            if (n < nw || n >= nw + size) && self.edges[e].to != w {
                break;
            }
            self.edge_stack.pop();
            self.add_edge(polygon, e);
        }
        let block = self.vertices[w].lowpt2;
        let (first, mut partner) = self.make_virtual_pair(v, block, false);
        self.add_edge(polygon, first);
        let nv = self.number(v);
        if father_blocks && self.number(father) == 1 && nv == 2 {
            self.vertices[v].last_child = v;
            self.edge_stack.push(partner);
            return;
        }
        if nv == 1 && self.vertices[v].last_child == v {
            self.edge_stack.push(partner);
            return;
        }
        if let Some(&top) = self.edge_stack.last()
            && self.edges[top].from == v
            && self.line_set_blocking(self.edges[top].to)
        {
            self.edge_stack.pop();
            let bond = self.new_pair_component(0);
            self.add_edge(bond, top);
            self.add_edge(bond, partner);
            let (first, second) = self.make_virtual_pair(v, block, false);
            self.add_edge(bond, first);
            partner = second;
        }
        if father_blocks {
            let bond = self.new_pair_component(0);
            self.virtual_tree_arc(bond, v, Some(partner));
            return;
        }
        self.edge_stack.push(partner);
    }
}

impl<F: Application> System<F> {
    /// The data of each geometry node for the slots of the line set object ([`Split::line_set_nodes`]). O(n log n).
    #[must_use]
    pub fn line_set_nodes(&self) -> BTreeMap<Id<GNode>, LineSetNode> {
        self.g_nodes
            .iter()
            .map(|(g, node)| {
                let kind = self.geometry(g).kind.0;
                (
                    g,
                    LineSetNode {
                        kind,
                        class: node.classes[0],
                        splittable_spline: kind == 5 && self.split_splittable_geometry(g, true),
                    },
                )
            })
            .collect()
    }

    /// The flag copy of `DCM2_split::set_all_equivalent` (0x9b7760) with `a3`: the node `g` gets the flags of its
    /// splitting-equivalent node `e`. O(n) in the stacks.
    ///
    /// 1. For each flag object of the map +32 of the split (the class object v69, then the object of
    ///    `DCM2_split_reducible`, in the sequence of their addresses): if `e` has the flag, `g` goes on the object.
    /// 2. `DCM2_node::copy_flags` (slot 17): the flag word +32 of `g` becomes the word of `e`. Thus `g` loses a flag
    ///    that `e` does not have.
    ///
    /// The original keeps a node that loses the flag of the class object on the stack of that object. The port
    /// removes it from the stack. The two give the same result, because the stack of the class object only gets a
    /// `clear` and the flag tests.
    ///
    /// # Panics
    ///
    /// If `g` loses the flag of the object of `DCM2_split_reducible`: its stack goes to `reset_flags` (task B.5).
    pub fn split_copy_flags(&self, s: &mut Split, flags: &mut SplitFlags, g: Id<GNode>, e: Id<GNode>) {
        for object in [&mut *flags, &mut s.map_flags] {
            if object.contains(e) {
                object.push(g);
            }
        }
        if !flags.contains(e) {
            flags.stack.retain(|&x| x != g);
        }
        assert!(
            s.map_flags.contains(e) || !s.map_flags.contains(g),
            "the loss of the flag of DCM2_split_reducible in set_all_equivalent (0x9b7760) comes with task B.5"
        );
    }

    /// Step 4 of `DCM2_split_line_set::split_connected_component` (0x9c25e0): the split of each class with two lines
    /// or more. O(c·(n + e)) in the classes, the nodes, and the bonds.
    ///
    /// `starts` is the stack of the start nodes (the top last): the nodes that are not lines, then the start node
    /// if it is not on the top, then the fixed nodes from the top of their stack. The class object (v69) goes into the
    /// map +32 of the split, and `flags` is the object of `DCM2_split_reducible` in that map.
    ///
    /// For each class k from −m to m with two lines or more: k goes to +5488. Each start node from the top that has
    /// no flag of the class object and is not a line of the class k gets [`Self::split_connected_component`] with
    /// the class object. Then the class object clears its flags.
    pub fn split_line_set_classes(
        &mut self,
        s: &mut Split,
        starts: &[Id<GNode>],
        counts: &[i32],
        max: i32,
        flags: &mut SplitFlags,
    ) {
        s.map_flags = std::mem::take(flags);
        s.line_set_nodes = self.line_set_nodes();
        let mut class_flags = SplitFlags::default();
        for (k, &count) in (-max..=max).zip(counts) {
            if count <= 1 {
                continue;
            }
            s.class = k;
            for &g in starts.iter().rev() {
                // The slots read the fields of the g nodes when they run: an earlier walk can make split children,
                // thus the map gets the nodes of the system again before each walk.
                s.line_set_nodes = self.line_set_nodes();
                let node = s.line_set_nodes[&g];
                if (node.class == k && node.kind == LINE) || class_flags.contains(g) {
                    continue;
                }
                self.split_connected_component(s, g, &mut class_flags);
            }
            class_flags.stack.clear();
        }
        *flags = std::mem::take(&mut s.map_flags);
        s.line_set_nodes.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::split::{Edge, SplitKind};
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;

    /// A system with the point 1 and the line 2, and their geometry nodes.
    fn point_and_line() -> (System<TestApp>, Id<GNode>, Id<GNode>) {
        let mut app = TestApp::default();
        app.shapes
            .extend([(1, Shape::Point([0.0, 0.0])), (2, Shape::Line([0.0, 1.0], [1.0, 0.0]))]);
        let mut sys = System::new(app, 1.0e-8, 1000.0);
        let point = sys.add_g(AppPtr::from_addr(1)).expect("a point");
        let line = sys.add_g(AppPtr::from_addr(2)).expect("a line");
        (sys, point, line)
    }

    /// A split of the line set object with the vertices A, B, the point (P), and the line (L), as the walk of
    /// `k5_drag_line` makes them before `order_adjacency_vectors`: the tree arcs A → B → P → L and the frond P → A.
    /// The line is a line of the class 1.
    fn drag_line_split() -> Split {
        let (_, point, line) = point_and_line();
        let mut s = Split::new(SplitKind::LineSet);
        s.class = 1;
        s.line_set_nodes.insert(point, LineSetNode::default());
        s.line_set_nodes.insert(
            line,
            LineSetNode {
                kind: LINE,
                class: 1,
                ..LineSetNode::default()
            },
        );
        let a = s.new_vertex(point);
        let b = s.new_vertex(point);
        s.fake = [Some(a), Some(b)];
        let p = s.new_vertex(point);
        let l = s.new_vertex(line);
        s.new_edge(p, a, None);
        s.line_set_lowpts_on_frond(p, a);
        s.new_edge(p, l, None);
        s.line_set_lowpts_on_tree_arc(p, l);
        s.vertices[p].adjacency_count = 2;
        s.line_set_lowpts_on_tree_arc(b, p);
        s.new_edge(b, p, None);
        s.vertices[b].adjacency_count = 1;
        s.line_set_lowpts_on_tree_arc(a, b);
        s.new_edge(a, b, None);
        s.vertices[a].adjacency_count = 1;
        s
    }

    #[test]
    fn the_line_of_the_class_blocks_and_the_low_points_stop_at_it() {
        let s = drag_line_split();
        assert_eq!(
            [0, 1, 2, 3].map(|v| s.line_set_blocking(v)),
            [false, false, false, true]
        );
        // The point gets A as its lowest vertex and the line as its blocking vertex. B and A get them from the point.
        let lows: Vec<_> = s.vertices.iter().map(|v| (v.lowpt1, v.lowpt2)).collect();
        assert_eq!(lows, [(0, 3), (0, 3), (0, 3), (3, 3)]);
    }

    #[test]
    fn order_adjacency_vectors_puts_the_frond_first_and_writes_the_last_child() {
        let mut s = drag_line_split();
        s.line_set_order_adjacency_vectors();
        let ends = |s: &Split, v: usize| -> Vec<(usize, usize)> {
            s.vertices[v]
                .adjacency
                .iter()
                .map(|&e| {
                    let Edge { from, to, .. } = s.edges[e];
                    (from, to)
                })
                .collect()
        };
        // The edge to the line goes to the head first, then the frond to A goes before it.
        assert_eq!(ends(&s, 2), [(2, 0), (2, 3)]);
        let children: Vec<_> = s.vertices.iter().map(|v| v.last_child).collect();
        assert_eq!(children, [1, 2, 2, 3]);
    }

    #[test]
    fn the_slots_of_the_pairs_give_no_split() {
        let mut s = drag_line_split();
        assert!(!s.line_set_same_splitting_node(3, 0));
        assert!(!s.line_set_same_splitting_node(2, 3));
        assert!(s.line_set_same_splitting_node(3, 3));
        assert!(s.line_set_start_of_component(0, 1));
        assert!(!s.line_set_start_of_component(1, 2));
        assert!(s.line_set_splittable_geometry(s.vertices[1].g));
        assert!(!s.line_set_splittable_geometry(s.vertices[3].g));
        // The number of B (2) is more than the number of A (1), the lowest vertex of the point: no pair.
        let before = s.clone().components;
        s.line_set_split_articulation_pairs(1, 2);
        assert_eq!(s.components, before);
    }

    #[test]
    fn line_set_nodes_reads_the_type_and_the_parallel_class() {
        let (mut sys, point, line) = point_and_line();
        sys.g_nodes[line].classes[0] = 4;
        let nodes = sys.line_set_nodes();
        assert_eq!(nodes[&point], LineSetNode::default());
        assert_eq!(
            nodes[&line],
            LineSetNode {
                kind: LINE,
                class: 4,
                ..LineSetNode::default()
            }
        );
    }

    #[test]
    fn the_flag_copy_removes_the_class_flag_that_the_partner_does_not_have() {
        // Measured in `k5_drag_line`: the line has the class flag (8) and the flag of DCM2_split_reducible (2), and its
        // partner has only the flag 2. After the copy, the line has only the flag 2.
        let (sys, partner, line) = point_and_line();
        let mut s = Split::new(SplitKind::LineSet);
        s.map_flags.stack = vec![line, partner];
        let mut class_flags = SplitFlags { stack: vec![line] };
        sys.split_copy_flags(&mut s, &mut class_flags, line, partner);
        assert!(!class_flags.contains(line));
        assert_eq!(s.map_flags.stack, [line, partner]);
        // The copy in the other direction gives the flags of the line to the partner.
        let mut class_flags = SplitFlags { stack: vec![line] };
        s.map_flags.stack = vec![line];
        sys.split_copy_flags(&mut s, &mut class_flags, partner, line);
        assert_eq!(class_flags.stack, [line, partner]);
        assert_eq!(s.map_flags.stack, [line, partner]);
    }

    #[test]
    fn the_class_walk_skips_the_lines_of_the_class_and_gives_back_the_flags() {
        let (mut sys, point, line) = point_and_line();
        sys.g_nodes[line].classes[0] = 1;
        let mut s = Split::new(SplitKind::LineSet);
        let mut flags = SplitFlags { stack: vec![line] };
        // The class 1 has two lines. The walk from the point (the top) makes its vertex, and the line does not get a
        // walk.
        sys.split_line_set_classes(&mut s, &[line, point], &[0, 0, 2], 1, &mut flags);
        assert_eq!(s.class, 1);
        assert_eq!(flags.stack, [line]);
        assert!(s.map_flags.stack.is_empty() && s.line_set_nodes.is_empty());
        assert!(s.vertices.is_empty() && s.vertex_of.is_empty());
        // With one line in each class, no class gets a walk.
        let mut s = Split::new(SplitKind::LineSet);
        sys.split_line_set_classes(&mut s, &[line, point], &[1, 0, 1], 1, &mut flags);
        assert_eq!(s.class, 0);
    }

    #[test]
    #[should_panic(expected = "0x9b7760")]
    fn the_loss_of_the_flag_of_the_reducible_split_stops() {
        let (sys, partner, line) = point_and_line();
        let mut s = Split::new(SplitKind::LineSet);
        s.map_flags.stack = vec![line];
        sys.split_copy_flags(&mut s, &mut SplitFlags::default(), line, partner);
    }

    #[test]
    fn a_pair_of_the_line_set_object_makes_a_polygon_and_pushes_the_partner() {
        let mut s = drag_line_split();
        s.vertices[2].lowpt1 = 2;
        s.vertices[2].lowpt2 = 0;
        // The frond P → A, on ESTACK, starts in the subtree of P: it goes into the polygon.
        let frond = s.vertices[2].adjacency[1];
        assert_eq!((s.edges[frond].from, s.edges[frond].to), (2, 0));
        s.edge_stack = vec![frond];
        let before = s.components.len();
        s.line_set_split_articulation_pairs(1, 2);
        assert_eq!(s.components.len(), before + 1);
        let polygon = s.component_list[0];
        let c = &s.components[polygon];
        assert_eq!((c.kind, c.split_off), (1, 1));
        assert_eq!(c.edges.len(), 2);
        assert_eq!(c.edges[0], frond);
        // The virtual edge goes from B to the blocking vertex A of P, and its partner goes onto ESTACK.
        let first = c.edges[1];
        let partner = s.edges[first].partner.expect("a virtual edge");
        assert_eq!((s.edges[first].from, s.edges[first].to), (1, 0));
        assert_eq!((s.edges[partner].from, s.edges[partner].to), (1, 0));
        assert_eq!(s.edge_stack, [partner]);
    }

    #[test]
    fn the_tree_arc_of_a_vertex_with_a_blocking_father_becomes_virtual() {
        let mut s = drag_line_split();
        // The tree arcs L → Q → R from the line L (blocking) to two new point vertices. R has the blocking vertex A.
        let point = s.vertices[2].g;
        let q = s.new_vertex(point);
        let arc = s.new_edge(3, q, None);
        s.vertices[q].father = Some(arc);
        let r = s.new_vertex(point);
        let child = s.new_edge(q, r, None);
        s.vertices[r].father = Some(child);
        s.vertices[r].lowpt2 = 0;
        // The pair at the tree arc from Q to R: the father L of Q blocks, and it does not have the number 1.
        s.line_set_split_articulation_pairs(q, r);
        let bond = s.component_list[0];
        let c = s.components[bond].clone();
        assert_eq!((c.kind, c.split_off), (1, 0));
        // The bond has the copy of the tree arc, the partner of the virtual edge, and the reverse edge of the arc.
        assert_eq!(c.edges.len(), 3);
        let (copy, reverse) = (c.edges[0], c.edges[2]);
        assert_eq!((s.edges[copy].from, s.edges[copy].to), (3, q));
        assert_eq!(s.edges[arc].copy, Some(copy));
        assert_eq!(s.edges[arc].partner, Some(reverse));
        assert_eq!((s.edges[reverse].from, s.edges[reverse].to), (q, 3));
        assert!(s.edge_stack.is_empty());
    }
}
