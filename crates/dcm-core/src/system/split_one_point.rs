//! The one-point split-off of `DCM2_split` (task B.5, part h): `split_off_one_point` (0x9c16c0),
//! `DCM2_split_component::one_point_splittable` (0x9becd0), the marker `DCM2_one_point_marker` (constructor 0x9b26b0)
//! and its `verify` (slot 369, 0x9b1f80), and the move of the resolved nodes at the end of `DCM2_split_reducible`
//! (0x9c2ea0).
//!
//! # The one-point path of the original
//!
//! A component of the type 0 hangs on one cut vertex: the end of its top edge with the lower number. If the component
//! is splittable, the geometry node of that vertex gets a split child, and each bond of the component at that vertex
//! moves to the child. A `DCM2_one_point_marker` records the split. It has no renormalised d node, because the plain
//! node data has no offset node. Else the component merges ([`Split::merge`]).
//!
//! Measured in step 62 of `c8_over_defined_rectangle`: the object 1 splits a component of the type 0 with eight
//! edges at a fixed point. The marker passes the last `verify`, which moves the splitting equivalence classes of the
//! child and of the parent to the unknown list. `DCM2_split_reducible` then gives `true`.

use dcm_frustum::app::Application;

use super::nodes::{FixedState, GNode};
use super::split::{ComponentId, Split, SplitFlags, SplitKind};
use super::split_off::ParametricTest;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::list::{NodeList, move_to_list, nodes_of};

/// The type bits of the set geometries (`DCM2_set_g_node`): `reconnect_offset_tree` (0x9bfb50) acts on them.
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// A `DCM2_one_point_marker` (0x230 bytes, constructor 0x9b26b0): a g node of the type `NOT_GEOMETRY` in the
/// resolved list (split +128) that records one split of `split_off_one_point`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OnePointMarker {
    /// The split child of the node of the cut vertex (+544)
    pub child: Id<GNode>,
    /// The dword +532: the result of `translation_only` of the split object. The split of a rigid set gives its angle
    /// flag.
    pub kind: i32,
    /// The set (+536) of the split of a rigid set (`split_off_one_point`, 0x962460), or `None` for a split of
    /// `DCM2_split`. Only the export reads it.
    pub set: Option<Id<GNode>>,
}

/// Panic for a branch of the one-point split-off that the scenarios of task B.5 do not take.
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) of the one-point split-off comes with task B.5")
}

impl<F: Application> System<F> {
    /// `DCM2_split_component::one_point_splittable(translation, flag)` (0x9becd0) of the component `c`. O(e + n) in
    /// the edges of `c` and the class of the node of the cut vertex.
    ///
    /// The node g is the node of the end of the top edge with the lower number (the end +80 if the numbers are
    /// equal). The loops over the splines (global data +28) are an inline copy of the loops of
    /// [`Self::split_component_splittable`]: a `Reject` gives `false`. Then the result is `true` if `splittable_node(g,
    /// translation)` gives `true` and `dragged_parametric_point` of `c` and of its other component gives `false`. The
    /// other component is the component of the partner of the top edge for the type 1, else the component of the
    /// father edge.
    ///
    /// # Panics
    ///
    /// For a component with no edge or no other component (the original reads a null pointer), and where the called
    /// functions panic.
    #[must_use]
    pub fn split_one_point_splittable(&self, s: &Split, c: ComponentId, translation: bool) -> bool {
        let g = s.vertices[cut_vertex(s, c)].g;
        // The inline copy of the loops of `splittable` with the global data of g (+56). A direct drag goes on to the
        // tests that follow.
        let p = self.partition_of(g);
        if self.split_parametric_test(s, c, p, translation) == ParametricTest::Reject {
            return false;
        }
        if !self.split_splittable_node(g, translation) {
            return false;
        }
        let point_drag = |x: Id<GNode>| (self.geometry(x).kind.0 == 0).then(|| self.drag_status(x) != 0);
        let regenerated = |x: Id<GNode>| self.a_regenerated_parametric(x, false);
        if s.dragged_parametric_point(c, point_drag, regenerated) {
            return false;
        }
        let other = if s.components[c].kind == 1 {
            s.partner_component(c)
        } else {
            s.components[c].father.and_then(|e| s.edges[e].component)
        };
        let other = other.expect("the component of a one-point split has its other component (0x9becd0)");
        !s.dragged_parametric_point(other, point_drag, regenerated)
    }

    /// `DCM2_g_node::splittable_node(translation)` (0x9b33a0): [`Self::split_splittable_geometry`], no node of the
    /// class of `g` that is unsplittable for the splittable state 2, and not [`Self::split_never_splittable`]. O(n) in
    /// the class of `g`.
    #[must_use]
    pub fn split_splittable_node(&self, g: Id<GNode>, translation: bool) -> bool {
        self.split_splittable_geometry(g, translation)
            && !self.split_equivalent_to_unsplittable(g, false)
            && !self.split_never_splittable(g)
    }

    /// `DCM2_split::split_off_one_point(c)` (0x9c16c0) for the split object `s` of the partition `p`. O(e + b) in the
    /// edges of the component and the bonds of the class.
    ///
    /// 1. [`Self::split_one_point_splittable`] with the result of slot 2 (`translation_only`). A `false` result merges
    ///    the component ([`Split::merge`]), and nothing more occurs.
    /// 2. The node g of the cut vertex v gets its split children (`split_all_equivalent`).
    /// 3. Slot 13 of the node data of g (`DCM2_g_node_data::offset_base`, 0x2813f0, measured) gives g, thus the
    ///    split has no offset base and no renormalised d node. `reconnect_offset_tree` (0x9bfb50) acts only on a set
    ///    or a node with offsets, and for a set only with an edge to an offset node (`split_offset_at_cut`).
    ///    The bonds of the edges at a set are on its members, thus they move to the children of the members. A node g
    ///    with offsets and an edge of `c` to an offset node of its tree (`split_offset_of_cut`) gives its offset tree
    ///    to its split child (`reconnect_offset_tree_to`). Measured with `gdb` in the api session of the seed
    ///    259 (size 30): the offset ellipse (type 19) moves to the split child of the ellipse, and `restore_offset_tree`
    ///    of `clean_up_nodes` gives it back. Without the move, `resolvable` of the child gave 4 in place of 6
    ///    (`unresolved_offsets`), and the journal command number of the transmit file differed by 1.
    /// 4. Each edge of `c` goes off the stack from the top. An edge of the type 0 with a bond at v (the bond +56 if v
    ///    is the end +72, else the other bond +64 if v is the end +80) moves that bond to the split child of the node
    ///    that holds it (`DCM2_h_node::move_to_g_node`). `replace_cf_nodes` and `replace_ref` change nothing in the
    ///    port (refer to [`Self::split_off_two_point`]). A bond of the type 15 or 24 gets
    ///    [`Self::split_dependent_bond`] before its move.
    /// 5. Each dependent spline of step 4 gets [`Self::split_move_dependents`].
    /// 6. `check_split_equivalents` of g, then a [`OnePointMarker`] for the child of g goes to the head of the
    ///    resolved list and to the top of the marker stack.
    ///
    /// # Panics
    ///
    /// For a set with an edge to an offset node (`reconnect_offset_tree`), and where the called functions panic.
    pub fn split_off_one_point(&mut self, p: Id<Partition>, s: &mut Split, c: ComponentId, flags: &mut SplitFlags) {
        let translation = s.kind != SplitKind::WithAngles;
        if !self.split_one_point_splittable(s, c, translation) {
            s.merge(c);
            return;
        }
        let v = cut_vertex(s, c);
        let g = s.vertices[v].g;
        let g_new = s.g_new.expect("the split object has its list g_new (+88)");
        self.split_all_equivalent(p, g, g_new, flags);
        if self.geometry(g).type_bit & SET_TYPE_BITS != 0 && self.split_offset_at_cut(s, c, v) {
            not_ported("reconnect_offset_tree of a set with an offset", 0x9b_fb50);
        }
        if !self.g_nodes[g].offsets.is_empty() && self.split_offset_of_cut(s, c, v, g) {
            let child = self
                .split_child(g)
                .expect("the node of the cut vertex has a split child (reconnect_offset_tree, 0x9bfb50)");
            self.reconnect_offset_tree_to(g, child);
        }
        let mut pending = Vec::new();
        while let Some(e) = s.components[c].edges.pop() {
            let edge = &s.edges[e];
            let Some(h) = edge.bond.filter(|_| edge.kind == 0) else {
                continue;
            };
            let bond = if v == edge.from {
                h
            } else if v == edge.to {
                self.bonds[h]
                    .pair
                    .expect("a bond of a d node has the other bond of the d node (+64)")
            } else {
                continue;
            };
            self.split_dependent_bond(bond, &mut pending);
            let child = self
                .split_child(self.bonds[bond].g_node)
                .expect("the node of the cut vertex has a split child (split_off_one_point, 0x9c16c0)");
            self.move_bond_to_g_node(bond, child);
        }
        self.split_move_dependents(pending);
        self.check_split_equivalents(g);
        let child = self
            .split_child(g)
            .expect("the node of the cut vertex has a split child");
        let marker = self.new_marker_g_node(p);
        self.split_nodes.one_point_markers.insert(
            marker,
            OnePointMarker {
                child,
                kind: i32::from(translation),
                set: None,
            },
        );
        s.markers.push(marker);
    }

    /// The test of `DCM2_split::reconnect_offset_tree(v, c)` (0x9bfb50) for the node `g` with offsets at the cut vertex
    /// `v`: `true` if an edge of the component `c` (from the top of its stack) joins `v` to the vertex of an offset node
    /// (slot 12 of the node data) whose offset base (slot 13, [`Self::offset_root`]) has the vertex `v` (+280 of its
    /// graph node), that is the base is `g`. Each such edge pushes the base onto the stack of the bases, but the flag
    /// of the base keeps it one time. O(e) in the edges of `c`.
    fn split_offset_of_cut(&self, s: &Split, c: ComponentId, v: usize, g: Id<GNode>) -> bool {
        s.components[c].edges.iter().rev().any(|&e| {
            let (from, to) = (s.edges[e].from, s.edges[e].to);
            let offset_of_g = |x: usize| {
                let w = s.vertices[x].g;
                self.g_nodes[w].offset_parent.is_some() && self.offset_root(w) == g
            };
            (from == v && offset_of_g(to)) || (to == v && offset_of_g(from))
        })
    }

    /// The loop of the bases in `reconnect_offset_tree` (0x9bfb50) and the loop of `restore_offset_tree` (0x62f880)
    /// for the base `g` and the new base `to`: `gather_offset_tree(g, stack, true, false)` (0x76aa90), then each offset
    /// node of the stack from its top (the pre-order of [`Self::offset_tree`]) gets `reconnect_offset(to)`
    /// ([`Self::reconnect_offset`]). O(n·k) in the nodes of the tree and the offsets of a parent.
    pub(crate) fn reconnect_offset_tree_to(&mut self, g: Id<GNode>, to: Id<GNode>) {
        for o in self.offset_tree(g) {
            self.reconnect_offset(o, to);
        }
    }

    /// `DCM2_offset_g_node_data::reconnect_offset(to)` (0x76ae20) of the offset node `o`. O(k) in the offsets of the
    /// parent.
    ///
    /// With P the parent of `o` (+32 of the node data): a P that is no offset node (slot 15, `offset_parent`, of the node
    /// data of P gives P) loses `o` from its offset list (+192, the first entry from the head, `DCM2_offset_ref_node::
    /// erase`), `to` gets `o` at the head of its list (`add_offset`, 0x76a210), the parent of `o` becomes `to`, and the
    /// offset geometry gets `set_offset_g_data(geometry of to, geometry of to)` (slot 119, 0x5d6c10: the parent +400
    /// and the base +392). A P that is an offset node gives the geometry `set_offset_g_data(geometry of P, geometry of
    /// the offset base of P)`.
    fn reconnect_offset(&mut self, o: Id<GNode>, to: Id<GNode>) {
        let parent = self.g_nodes[o]
            .offset_parent
            .expect("reconnect_offset (0x76ae20) of an offset node reads its parent");
        let (new_parent, new_base) = if self.g_nodes[parent].offset_parent.is_none() {
            super::erase::remove_first(&mut self.g_nodes[parent].offsets, &o);
            self.g_nodes[to].offsets.push(o);
            self.g_nodes[o].offset_parent = Some(to);
            (self.g_nodes[to].geometry, self.g_nodes[to].geometry)
        } else {
            let root = self.offset_root(parent);
            (self.g_nodes[parent].geometry, self.g_nodes[root].geometry)
        };
        let geometry = self.g_nodes[o].geometry;
        let offset = self.geometries[geometry]
            .offset
            .as_mut()
            .expect("an offset node has an offset geometry (set_offset_g_data, 0x5d6c10)");
        offset.parent = new_parent;
        offset.base = new_base;
    }

    /// The test of `DCM2_split::reconnect_offset_tree(v, c)` (0x9bfb50) for a set at the cut vertex `v`: `true` if
    /// an edge of the component `c` joins `v` to the vertex of an offset node (slot 12 of the node data). Only such
    /// an edge makes the function change the graph: with no offset it takes a flag, reads the edges, and releases the
    /// flag. O(e) in the edges of `c`.
    fn split_offset_at_cut(&self, s: &Split, c: ComponentId, v: usize) -> bool {
        s.components[c].edges.iter().any(|&e| {
            let (from, to) = (s.edges[e].from, s.edges[e].to);
            let offset = |x: usize| self.g_nodes[s.vertices[x].g].offset_parent.is_some();
            (from == v && offset(to)) || (to == v && offset(from))
        })
    }

    /// `DCM2_one_point_marker::verify(list, sets)` (slot 369, 0x9b1f80) of `marker`. The sets are not used. O(n) for
    /// the resolve tests and the classes.
    ///
    /// The child c (+544) and its parent (slot 48) decide. If `a_regenerated_parametric(false)` of c or of its parent
    /// is `true` and one of the two is fixed (+140 is 0), the result is `false`. Else the result r is
    /// `resolvable_at_split(c, parent)`. With a list and r, the splitting equivalence classes of c and of its parent
    /// move to the list (`move_splitting_equivalent`, 0x9b1120). Slot 13 of the node data of c gives c, thus no more
    /// class moves.
    ///
    /// # Panics
    ///
    /// Where `a_regenerated_parametric` and `resolvable_at_split` panic.
    pub fn verify_one_point(&mut self, p: Id<Partition>, marker: Id<GNode>, list: Option<Id<NodeList<GNode>>>) -> bool {
        let child = self.split_nodes.one_point_markers[&marker].child;
        let parent = *self
            .split_nodes
            .parent
            .get(&child)
            .expect("the child of a one-point marker has its parent (slot 48)");
        let regenerated = self.a_regenerated_parametric(child, false) || self.a_regenerated_parametric(parent, false);
        let not_fixed = |g: Id<GNode>| self.g_nodes[g].fixed != FixedState::FIXED;
        if regenerated && !(not_fixed(child) && not_fixed(parent)) {
            return false;
        }
        let found = self.resolvable_at_split(p, child, parent);
        let Some(list) = list.filter(|_| found) else {
            return found;
        };
        self.move_splitting_equivalent(child, list);
        self.move_splitting_equivalent(parent, list);
        true
    }

    /// `move_splitting_equivalent(g, list)` (0x9b1120): each node of the splitting equivalence class of `g`, from the
    /// top of the stack of `get_splitting_equivalent`, loses the flag and moves to the head of `list` (slot 20). O(n) in
    /// the class.
    pub fn move_splitting_equivalent(&mut self, g: Id<GNode>, list: Id<NodeList<GNode>>) {
        for x in self.split_equivalent_class(g).into_iter().rev() {
            move_to_list(&mut self.g_nodes, &mut self.g_lists, x, Some(list), None);
        }
    }

    /// Step 5 of `clean_up_nodes` (0x640850) for a node of the split-off steps: slot 37 (`DCM2_g_node::clean_up`,
    /// 0x5fb440) erases a child of `make_split_child` and a marker (slot 21, `DCM2_g_node::erase`, 0x5fb5b0), because
    /// slot 55 gives 1. The result is `true` for such a node. O(log n).
    ///
    /// - `DCM2_g_node::system` (0x5e4610) of a child: slot 2 of its split data (`DCM2_split_child_data`, +112) is not
    ///   null.
    /// - `DCM2_split_marker_g_node::system` (0x9b0710) of a marker (slot 55 of the vtable 0xe18358) gives 1.
    /// - `DCM2_radius_freedom::system` (0x93deb0) of a radius freedom gives 1. Its slot 21
    ///   ([`Self::erase_radius_freedom`]) finds an empty hren list: step 2 erased its renormalise r nodes with the
    ///   system radius list.
    ///
    /// Step 3 of `clean_up_nodes` moved the bonds of the child back to the root of its parents. The child leaves the
    /// children of its parent. Step 2 erased the two renormalised d nodes of a two-point marker with the system
    /// dimension list. No `erasing` notice and no `erased_node` callback occur.
    ///
    /// Measured with `gdb` in step 87 of `c8_over_defined_rectangle`: the reset of `erase_node` erases the one-point
    /// child of the point 1 (the creation number 9) and then its marker (the creation number 0). In `x2_comsol_polygon`
    /// (the abort count 2928) the erase of each split child occurs with an empty bond list.
    ///
    /// A child with children keeps the list of its children until the erase of its last child, because each child
    /// keeps its parent (`DCM2_split_parent_data::remove_children`, 0x9ae2c0, frees only the array).
    ///
    /// # Panics
    ///
    /// For a two-point marker whose renormalised d nodes are still there, and for a node with a bond: task B.5.
    pub(crate) fn clean_up_split_node(&mut self, g: Id<GNode>) -> bool {
        if self.is_radius_freedom(g) {
            // `DCM2_radius_freedom::system` (0x93deb0) gives 1, thus slot 37 erases it (slot 21, 0x943d60). Step 2
            // erased its renormalise r nodes with the system radius list.
            self.erase_radius_freedom(g);
            return true;
        }
        if self.split_nodes.parent.contains_key(&g) {
            self.release_erased_split_child(g);
            self.erase_plain_g_node(g);
            return true;
        }
        if self.split_nodes.one_point_markers.remove(&g).is_some() {
            self.erase_plain_g_node(g);
            return true;
        }
        // An instance marker (`DCM2_marker_g_node`) has no bond, and the initialise of its relative transform node
        // clears the computing object (+304).
        if self.split_nodes.instance_markers.remove(&g).is_some() {
            self.erase_plain_g_node(g);
            return true;
        }
        if let Some(m) = self.split_nodes.markers.remove(&g) {
            // Step 2 of `clean_up_nodes` erased the two renormalised d nodes of the marker with the system dimension
            // list. The marker has no bond, and `DCM2_split_marker_g_node::system` (0x9b0710) gives 1.
            let partner = self.split_nodes.renormalised.get(&m.split).map(|r| r.partner);
            for d in [Some(m.split), partner].into_iter().flatten() {
                if self.d_nodes.contains(d) {
                    not_ported(
                        "DCM2_g_node::clean_up of a two-point marker with its d nodes",
                        0x5f_b440,
                    );
                }
                self.split_nodes.renormalised.remove(&d);
                self.split_nodes.renormalised_ends.remove(&d);
            }
            self.erase_plain_g_node(g);
            return true;
        }
        false
    }

    /// The split maps at the erase of the split child `g` in the clean up. O(c) in the children of the parent.
    ///
    /// `DCM2_split_parent_data::remove_children` (0x9ae2c0) of the erase only frees the array of the children: each
    /// child of `g` keeps `g` as its parent (+24). Thus the list of `g` stays until its last child goes. `g` leaves
    /// the children of its parent, and the erase of a parent before its children (a drag partner) leaves the list of a
    /// node that is gone, which goes with its last child.
    pub(crate) fn release_erased_split_child(&mut self, g: Id<GNode>) {
        if self.split_nodes.children.get(&g).is_some_and(Vec::is_empty) {
            self.split_nodes.children.remove(&g);
        }
        let Some(parent) = self.split_nodes.parent.remove(&g) else {
            return;
        };
        if let Some(children) = self.split_nodes.children.get_mut(&parent) {
            children.retain(|&x| x != g);
            if children.is_empty() && !self.g_nodes.contains(parent) {
                self.split_nodes.children.remove(&parent);
            }
        }
    }

    /// The end of `DCM2_split_reducible` (0x9c2ea0, decompiled lines 2190 to 2259) after a `true` result: slot 178
    /// (`mark_resolved(null, true, true)`, measured in the disassembly) on each node of `unresolved_list` from the
    /// head. A node with the result 1 to 4 or 6 goes on a stack. Then each node of the stack, from the top, moves to
    /// the head of the unknown list (slot 20). O(n) resolve tests.
    ///
    /// Measured in step 62 of `c8_over_defined_rectangle`: the four nodes give 0, and no node moves.
    pub fn split_move_resolved(&mut self, p: Id<Partition>) {
        let (unresolved, unknown) = (self.partitions[p].unresolved, self.partitions[p].unknown);
        let mut stack = Vec::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, unresolved) {
            let level = self.mark_resolved(p, g, true, true);
            if (1..=4).contains(&level) || level == 6 {
                stack.push(g);
            }
        }
        while let Some(g) = stack.pop() {
            move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(unknown), None);
        }
    }
}

/// The cut vertex of the component `c`: the end of the top edge with the lower number (+64), and the end +80 if the
/// numbers are equal (`split_off_one_point` and `one_point_splittable`). O(1).
///
/// # Panics
///
/// For a component with no edge: the original then reads an edge that it did not write.
fn cut_vertex(s: &Split, c: ComponentId) -> usize {
    let &top = s.components[c]
        .edges
        .last()
        .expect("a component of the one-point split has a top edge (0x9becd0)");
    let (from, to) = (s.edges[top].from, s.edges[top].to);
    if s.vertices[to].number <= s.vertices[from].number {
        to
    } else {
        from
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::{Split, SplitFlags, SplitKind};
    use crate::model::arena::Id;
    use crate::model::list::{NodeList, nodes_of};
    use crate::system::System;
    use crate::system::nodes::{Bond, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// Two triangles of points with the fixed point 1 as their common corner: 1, 2, 3 with the distances 10, 11, 12,
    /// and 1, 4, 5 with the distances 13, 14, 15. The point 1 is a cut vertex. The result is the system after
    /// `prepare_for_resolve` and the five points.
    pub(crate) fn bowtie() -> (System<TestApp>, [Id<GNode>; 5]) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Point([0.0, 0.0])),
            (2, Shape::Point([1.0, 0.0])),
            (3, Shape::Point([0.0, 1.0])),
            (4, Shape::Point([-1.0, 0.0])),
            (5, Shape::Point([0.0, -1.0])),
        ]);
        let dims = [(10, 1, 2), (11, 2, 3), (12, 3, 1), (13, 1, 4), (14, 4, 5), (15, 5, 1)];
        app.dimensions
            .extend(dims.iter().map(|&(a, _, _)| (a, (DType::Distance, 1.0))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=5)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        for &(a, g1, g2) in &dims {
            s.add_d(AppPtr::from_addr(a), g[g1 - 1], g[g2 - 1])
                .expect("a dimension");
        }
        s.fix(g[0]);
        let main = s.main;
        assert!(s.prepare(main, 6, false));
        assert!(s.prepare_for_resolve(main, &[]));
        (s, [g[0], g[1], g[2], g[3], g[4]])
    }

    /// The bond of the d node with the application pointer `app` on the node `g`. O(n).
    fn bond_of(s: &System<TestApp>, g: Id<GNode>, app: usize) -> Id<Bond> {
        nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g].bonds)
            .into_iter()
            .find(|&h| s.d_nodes[s.bonds[h].d_node].app.addr() == app)
            .expect("the bond of the dimension")
    }

    /// The application pointer of the d node of each bond of `g`, from the head. O(n).
    fn bond_apps(s: &System<TestApp>, g: Id<GNode>) -> Vec<usize> {
        nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g].bonds)
            .into_iter()
            .map(|h| s.d_nodes[s.bonds[h].d_node].app.addr())
            .collect()
    }

    /// The split graph of the bowtie for the object 1: the vertices 0 to 4 for the points 1 to 5. The tail (type 0)
    /// has the edges 5–1, 4–5, and 1–4 on its top. The head (type 2) has the edges 3–1, 2–3, and 1–2, and the edge
    /// 1–2 is the father edge of the tail. The split has its partition and its list g_new.
    pub(crate) fn bowtie_split(s: &mut System<TestApp>, p: [Id<GNode>; 5]) -> Split {
        let mut split = Split::new(SplitKind::WithAngles);
        for &g in &p {
            split.new_vertex(g);
        }
        let edge = |split: &mut Split, s: &System<TestApp>, from: usize, to: usize, app: usize| {
            split.new_edge(from, to, Some(bond_of(s, p[from], app)))
        };
        let tail_edges = [(4, 0, 15), (3, 4, 14), (0, 3, 13)].map(|(a, b, app)| edge(&mut split, s, a, b, app));
        let head_edges = [(2, 0, 12), (1, 2, 11), (0, 1, 10)].map(|(a, b, app)| edge(&mut split, s, a, b, app));
        let tail = split.new_component(0);
        let head = split.new_component(2);
        for e in tail_edges {
            split.add_edge(tail, e);
        }
        for e in head_edges {
            split.add_edge(head, e);
        }
        split.components[tail].father = Some(head_edges[2]);
        let main = s.main;
        split.partition = Some(main);
        let g_new = s.g_lists.insert(NodeList::new());
        s.owner.insert(g_new, main);
        split.g_new = Some(g_new);
        split
    }

    #[test]
    fn the_cut_vertex_gets_a_child_with_the_bonds_of_the_tail() {
        let (mut s, p) = bowtie();
        let mut split = bowtie_split(&mut s, p);
        assert_eq!(super::cut_vertex(&split, 0), 0);
        assert!(s.split_one_point_splittable(&split, 0, false));
        let mut flags = SplitFlags::default();
        s.split_off_components(&mut split, &mut flags);
        // The bonds of 13 and 15 at the point 1 move to the child. The point 1 keeps the bonds of the head.
        let child = s.split_child(p[0]).expect("a split child");
        let mut apps = bond_apps(&s, child);
        apps.sort_unstable();
        assert_eq!(apps, [13, 15]);
        assert!(bond_apps(&s, p[0]).iter().all(|a| [10, 12].contains(a)));
        assert!(split.components[0].edges.is_empty());
        // The marker has the child, no d node, and the type of the object 1. Its slot 370 gives 0.
        let &marker = split.markers.last().expect("a marker");
        let m = s.split_nodes.one_point_markers[&marker];
        assert_eq!((m.child, m.kind), (child, 0));
        assert_eq!(s.split_g_node(marker), (Some(child), None));
        assert_eq!(s.verify_double_bond(marker), 0);
        let resolved = s.partitions[s.main].resolved;
        assert_eq!(s.g_lists[resolved].head(), Some(marker));
        // The undo of the marker gives the bonds of the child back to the point 1, and erases the child and the marker.
        s.unsplit_and_erase(marker);
        assert!(!s.g_nodes.contains(child) && !s.g_nodes.contains(marker));
        assert!(s.split_nodes.parent.is_empty() && s.split_nodes.one_point_markers.is_empty());
        assert_eq!(s.split_child(p[0]), None);
        let mut apps = bond_apps(&s, p[0]);
        apps.sort_unstable();
        assert_eq!(apps, [10, 12, 13, 15]);
    }

    /// The clean up of a one-point split, as in step 87 of `c8_over_defined_rectangle`: step 3 of `clean_up_nodes`
    /// moves the bonds of the child back to the point 1, and step 5 erases the child and then the marker.
    #[test]
    fn the_clean_up_gives_the_bonds_back_and_erases_the_child_and_the_marker() {
        let (mut s, p) = bowtie();
        let mut split = bowtie_split(&mut s, p);
        s.split_off_components(&mut split, &mut SplitFlags::default());
        let &marker = split.markers.last().expect("a marker");
        let child = s.split_child(p[0]).expect("a split child");
        let main = s.main;
        let unknown = s.partitions[main].unknown;
        crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, child, Some(unknown), None);
        // A node that is not a node of the split gives `false`.
        assert!(!s.clean_up_split_node(p[1]));
        s.clean_up_nodes(main);
        assert!(!s.g_nodes.contains(child) && !s.g_nodes.contains(marker));
        assert!(s.split_nodes.parent.is_empty() && s.split_nodes.one_point_markers.is_empty());
        assert_eq!(s.split_child(p[0]), None);
        let mut apps = bond_apps(&s, p[0]);
        apps.sort_unstable();
        assert_eq!(apps, [10, 12, 13, 15]);
    }

    #[test]
    fn the_verify_with_a_list_moves_the_two_classes() {
        let (mut s, p) = bowtie();
        let mut split = bowtie_split(&mut s, p);
        s.split_off_components(&mut split, &mut SplitFlags::default());
        let &marker = split.markers.last().expect("a marker");
        let child = s.split_child(p[0]).expect("a split child");
        let main = s.main;
        // The observed result of the bowtie: the verify with no list gives `true`.
        assert!(s.verify_marker(main, marker, None, None));
        // With a list, the class of the child, then the class of its parent, go to the head.
        let list = s.g_lists.insert(NodeList::new());
        s.owner.insert(list, main);
        assert!(s.verify_marker(main, marker, Some(list), None));
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, list), [p[0], child]);
        s.move_splitting_equivalent(p[1], list);
        assert_eq!(s.g_lists[list].head(), Some(p[1]));
    }

    #[test]
    fn the_move_after_a_split_takes_the_resolved_nodes_to_the_unknown_list() {
        let (mut s, p) = bowtie();
        let main = s.main;
        let (unresolved, unknown) = (s.partitions[main].unresolved, s.partitions[main].unknown);
        // The walk goes from the head p5 to p1. The free points get the level 2 and go on the stack, and the fixed
        // point 1 gets 0 and stays. The stack goes to the unknown list from its top, thus p5 becomes the head.
        for g in p {
            crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(unresolved), None);
        }
        s.split_move_resolved(main);
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, unresolved), [p[0]]);
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, unknown), [p[4], p[3], p[2], p[1]]);
    }

    #[test]
    fn an_unsplittable_cut_vertex_merges_the_tail_into_the_head() {
        let (mut s, p) = bowtie();
        let mut split = bowtie_split(&mut s, p);
        let mut drag = crate::system::drag_plan::DragData::NEW;
        drag.splittable = 2;
        s.g_nodes[p[0]].drag = Some(drag);
        assert!(!s.split_splittable_node(p[0], false));
        s.split_off_components(&mut split, &mut SplitFlags::default());
        assert!(split.markers.is_empty() && s.split_child(p[0]).is_none());
        assert_eq!(split.component_list, [1]);
        assert_eq!((split.components[1].edges.len(), split.components[1].added), (6, 6));
    }
}
