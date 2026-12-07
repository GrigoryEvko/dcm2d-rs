//! The part children of `partition()`: the copy of a fixed line that two groups share (`DCM2_part_g_node`, task K.3).
//!
//! The flood fill of `partition()` does not go through a split node (a fixed line, refer to `is_split_node`). The
//! first group that reaches the line adds it. When `partition_nodes` (0x6ab700) finds that the line also has a
//! relation to a node of a different group, it makes a part child of the line for that first group:
//!
//! 1. The child is a `DCM2_part_g_node` (constructor 0x797040, 0x218 bytes) with a plain copy of the geometry of the
//!    line ([`Geometry::part_copy_of`]) and the creation number of the line. It goes just after the line in its list.
//! 2. The bonds, the pattern nodes, and the application d nodes of the first group go from the line to the child. A
//!    pattern node changes its reference to the child (`DCM2_pattern_node::replace_ref`, 0x79da50), and each d node
//!    of a permitted type changes its reference to the child (`DCM2_d_node::replace_ref`, 0x403150).
//! 3. The child is fixed, and it gets the walk flag and the number of the line. The line loses its walk flag and its
//!    number. Thus the next group that reaches the line adds it again.
//!
//! The child then goes into the partition of the first group, and the line into the partition of the last group.
//! The parent keeps its children (`DCM2_part_child_data` at +352). `undo_splits` (0x6a64a0) gives the bonds of each
//! child back to its parent when the two are in the same partition again.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::{NodeList, move_to_list, nodes_of};
use crate::system::erase::remove_first;
use crate::system::nodes::{DNode, FixedState, GNode, Geometry};
use crate::system::{Partition, System};

/// The types of `replace_ref` in `partition_nodes` (0x6ab700, the decompiled lines 558 thru 572): the types 0, 1, 2,
/// and 4 thru 9, and the types 13 thru 72 with a bit of the mask 0x820040002863BFF at the type minus 13.
#[must_use]
pub const fn replaces_ref(kind: i32) -> bool {
    match kind {
        0..=2 | 4..=9 => true,
        13..=72 => (0x0820_0400_0286_3BFF_u64 >> (kind - 13)) & 1 != 0,
        _ => false,
    }
}

impl<F: Application> System<F> {
    /// Slot 316 of a g node (`part_parent`): the parent of a part child (0x7974e0), else the node itself (0x277730).
    /// O(1).
    #[must_use]
    pub fn part_parent(&self, g: Id<GNode>) -> Id<GNode> {
        self.g_nodes[g].part_parent.unwrap_or(g)
    }

    /// The test of `partition_nodes` (0x6ab700, the decompiled lines 282 thru 332) for a split node `g` of the group
    /// with the number `k`: slot 163 of `g` with a new `DCM2_part_associated` adds the direct neighbours of `g`, and
    /// `output_nodes` gives them. The result is `true` if a neighbour has a number different from `k`. O(b) in the
    /// bonds and the v nodes of `g`.
    ///
    /// The neighbours (`DCM2_g_node_data::associated`, 0x6a8cc0): the application d nodes and r nodes of the origins,
    /// the g nodes of the origins (the pattern nodes of a reference, [`GNode::app_g_nodes`]), and the g node at the
    /// other end of each bond, if slot 55 (`system(false)`) of that node is false.
    fn shares_split_node(&self, g: Id<GNode>, k: i32) -> bool {
        let node = &self.g_nodes[g];
        node.app_d_nodes.iter().any(|&d| self.d_nodes[d].number != k)
            || node.app_r_nodes.iter().any(|&r| self.r_nodes[r].number != k)
            || node.app_g_nodes.iter().any(|&x| self.g_nodes[x].number != k)
            || nodes_of(&self.bonds, &self.bond_lists, node.bonds)
                .into_iter()
                .filter_map(|h| self.bonds[h].pair.map(|pair| self.bonds[pair].g_node))
                .any(|other| !self.system_node(other) && self.g_nodes[other].number != k)
    }

    /// The part child loop of `partition_nodes` (0x6ab700, the decompiled lines 282 thru 598) for one split node `g`
    /// of the g output stack of the group with the number `k`. Return the new part child, or `None` if no node of a
    /// different group has a relation to `g`. O(b) in the bonds and the v nodes of `g`.
    ///
    /// The steps after [`Self::new_part_g_node`]:
    ///
    /// 1. The bonds of `g` whose d node has the walk flag go on a stack, from the head of the bond list. Each pop
    ///    moves its bond to the child (`DCM2_h_node::move_to_g_node`). Thus the last bond moves first.
    /// 2. The g origins of `g` (`DCM2_g_node_origins::gnode`, the pattern nodes of a reference) with the walk flag
    ///    and with slot 55 (`system(false)`) false go on a stack, in the order of the origins. Each pop moves the
    ///    origin to the child ([`Self::move_g_origin`]). Measured with `gdb` in the CAD seed 28158: the linear
    ///    pattern node of a fixed line gets the part child as its reference (+528).
    /// 3. The application d nodes of `g` with the walk flag go on a stack, in the order of the origins. Each pop
    ///    removes the d node from the origins of `g`, adds it to the origins of the child, and calls `replace_ref`
    ///    for a type of [`replaces_ref`].
    /// 4. Slot 86 of the child (`DCM2_g_node::fix`, 0x5f74f0): the child is not its own part parent, thus the short
    ///    path writes +140 = 0. Slot 93 (`update_unmovable_status`) and `now_fixed` change no state of the port.
    /// 5. The child gets the walk flag and the number of `g`. Then `g` loses its walk flag, and its number becomes 0.
    ///
    /// # Panics
    ///
    /// If a moved d node has a type with no `replace_ref`: its reference (d +256 or +264) stays on `g`, which the port
    /// does not keep (refer to `clean_up_d_node`). Also for a moved bond of a d node that is not in the origins of `g`
    /// (refer to `assert_application_bonds`).
    pub(super) fn split_shared_node(&mut self, g: Id<GNode>, k: i32) -> Option<Id<GNode>> {
        if !self.shares_split_node(g, k) {
            return None;
        }
        let child = self.new_part_g_node(g);
        let bonds: Vec<_> = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .filter(|&h| self.d_nodes[self.bonds[h].d_node].walk)
            .collect();
        self.assert_application_bonds(g, &bonds);
        for &h in bonds.iter().rev() {
            self.move_bond_to_g_node(h, child);
        }
        let origins: Vec<_> = (self.g_nodes[g].app_g_nodes.iter().copied())
            .filter(|&x| self.g_nodes[x].walk && !self.system_node(x))
            .collect();
        for &x in origins.iter().rev() {
            self.move_g_origin(g, x, child);
        }
        let moved: Vec<_> = (self.g_nodes[g].app_d_nodes.iter().copied())
            .filter(|&d| self.d_nodes[d].walk)
            .collect();
        for &d in moved.iter().rev() {
            let origins = &mut self.g_nodes[g].app_d_nodes;
            if let Some(i) = origins.iter().position(|&x| x == d) {
                origins.remove(i);
            }
            let origins = &mut self.g_nodes[child].app_d_nodes;
            if !origins.contains(&d) {
                origins.push(d);
            }
            let kind = self.d_nodes[d].kind.0;
            assert!(
                replaces_ref(kind),
                "a part child of a d node of type {kind} keeps the reference to its parent (0x6ab700): task K.3"
            );
            self.replace_ref(d, g, child);
        }
        let number = self.g_nodes[g].number;
        let node = &mut self.g_nodes[child];
        node.fixed = FixedState::FIXED;
        node.walk = true;
        node.number = number;
        let parent = &mut self.g_nodes[g];
        parent.walk = false;
        parent.number = 0;
        Some(child)
    }

    /// The constructor `DCM2_part_g_node(P, L)` (0x797040) with the part parent P of `g` and the list L of `g`, then
    /// `add_part_child`, `DCM_remove_node`, and `DCM2_node::insert` before the next node of `g` (0x6ab9f2 thru
    /// 0x6aba2f). Return the child. O(1).
    ///
    /// 1. The geometry is a plain copy of the geometry of P ([`Geometry::part_copy_of`]).
    /// 2. The g node constructor (0x5e3ac0) gives the geometry the next creation number of manager +36. It does not
    ///    call `initialise`, and `construct` (0x5e38d0) writes +140 = 2.
    /// 3. The identity class (+144) of P, then the creation number of P (slot 22) into the geometry, then +528 = P.
    /// 4. The child goes into the part children of P, and then just after `g` in L.
    ///
    /// No state in the port: `store_in_cache` of the geometry (no positions cache), the split parent data (+112), and
    /// the node data (+120).
    fn new_part_g_node(&mut self, g: Id<GNode>) -> Id<GNode> {
        let parent = self.part_parent(g);
        let geometry = Geometry::part_copy_of(self.geometry(parent));
        let bonds = self.bond_lists.insert(NodeList::new());
        let child = self.insert_g_node(geometry, bonds);
        self.set_creation_number(child);
        let (identity, number) = (
            self.g_nodes[parent].identity_class,
            self.geometry(parent).creation_number,
        );
        self.g_nodes[child].identity_class = identity;
        self.geometry_mut(child).creation_number = number;
        self.g_nodes[child].part_parent = Some(parent);
        self.g_nodes[parent].part_children.push(child);
        let list = self.g_nodes[g].links.list_field();
        let next = self.g_nodes[g].links.next();
        move_to_list(&mut self.g_nodes, &mut self.g_lists, child, list, next);
        child
    }

    /// `DCM2_idim_sys_manager::undo_splits(P)` (0x6a64a0): give the bonds of each part child back to its parent, or to
    /// its first sibling, when the two are in the partition P. O(n) in the nodes of the unknown list of P, plus the
    /// bonds of the merged children.
    ///
    /// The walk goes from the head of the unknown list of P. For each node with a part parent R that has children and
    /// no flag of this call, R gets the flag, and its children leave R in their order:
    ///
    /// - The keeper is R if R is in P. A child that is not in P stays a child.
    /// - A child in P with a keeper gives its references to the keeper (`DCM2_g_node::move_refs`, 0x5f5be0), and goes
    ///   on the erase stack. A child in P with no keeper becomes the keeper, and stays a child.
    /// - The children that stay go back to R from the top of their stack: thus in the opposite order.
    ///
    /// At the end, `erase_node(P, c)` erases each child of the erase stack, from the top. The child is isolated, thus
    /// P keeps its solve state, and the child sends no `erased_node`.
    pub(crate) fn undo_splits(&mut self, p: Id<Partition>) {
        let mut flagged = Vec::new();
        let mut erase = Vec::new();
        for v in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            let parent = self.part_parent(v);
            if self.g_nodes[parent].part_children.is_empty() || flagged.contains(&parent) {
                continue;
            }
            flagged.push(parent);
            let mut keeper = (self.partition_of(parent) == p).then_some(parent);
            let children = std::mem::take(&mut self.g_nodes[parent].part_children);
            let mut keep = Vec::new();
            for c in children {
                if self.partition_of(c) != p {
                    keep.push(c);
                    continue;
                }
                match keeper {
                    Some(k) => {
                        self.move_refs(c, k);
                        erase.push(c);
                    }
                    None => {
                        keep.push(c);
                        keeper = Some(c);
                    }
                }
            }
            self.g_nodes[parent].part_children.extend(keep.into_iter().rev());
        }
        for c in erase.into_iter().rev() {
            self.erase_g_in(p, c);
        }
    }

    /// The guard of a move of the bonds `bonds` of `g` to a different node, before the `replace_ref` (0x403150) of the
    /// application d nodes of `g`. O(b · v) in the bonds and the origins of `g`.
    ///
    /// Only an application d node in the origins of `g` gets `replace_ref`. The reference (d +256 or +264) of a
    /// different d node stays on `g`, but the port uses the g node of the bond in its place.
    ///
    /// # Panics
    ///
    /// For a bond of a d node that is not in the origins of `g` (task K.3).
    fn assert_application_bonds(&self, g: Id<GNode>, bonds: &[Id<crate::system::nodes::Bond>]) {
        for &h in bonds {
            let d = self.bonds[h].d_node;
            assert!(
                self.g_nodes[g].app_d_nodes.contains(&d),
                "the bond of the d node {d:?} moves from the g node {g:?} with no DCM2_d_node::replace_ref (0x403150): \
                 its reference d +256 or +264 stays on {g:?}, task K.3"
            );
        }
    }

    /// `DCM2_g_node::move_refs(T)` (0x5f5be0) of the node `c`: each bond of `c`, from the head, moves to `t`. Then each
    /// application v node of `c`, from the first, leaves the origins of `c`, goes into the origins of `t`, and gets
    /// `replace_ref(c, t)` (slot 306, [`Self::replace_ref`]). Then each g origin of `c`, from the first, moves to `t`
    /// ([`Self::move_g_origin`]). O(b + v + k) in the bonds, the v nodes, and the g origins of `c`.
    ///
    /// # Panics
    ///
    /// For a bond of a d node that is not in the origins of `c` (refer to `assert_application_bonds`), and for an r
    /// node.
    pub(crate) fn move_refs(&mut self, c: Id<GNode>, t: Id<GNode>) {
        let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[c].bonds);
        self.assert_application_bonds(c, &bonds);
        while let Some(h) = self.bond_lists[self.g_nodes[c].bonds].head() {
            self.move_bond_to_g_node(h, t);
        }
        while !self.g_nodes[c].app_d_nodes.is_empty() {
            let d = self.g_nodes[c].app_d_nodes.remove(0);
            let origins = &mut self.g_nodes[t].app_d_nodes;
            if !origins.contains(&d) {
                origins.push(d);
            }
            self.replace_ref(d, c, t);
        }
        assert!(
            self.g_nodes[c].app_r_nodes.is_empty(),
            "move_refs (0x5f5be0) of a part child with an r node: a split node is a line, task K.3"
        );
        while let Some(&x) = self.g_nodes[c].app_g_nodes.first() {
            self.move_g_origin(c, x, t);
        }
    }

    /// Slot 306 of the d node `d` (`replace_ref(from, to)`): the references of `d` that are `from` become `to`. O(1),
    /// plus the read of a directed distance.
    ///
    /// The overrides, read in the vtables of the classes (slot 306, offset 0x990):
    ///
    /// - `DCM2_symmetric_d_node::replace_ref` (0x403370, SYMMETRIC): the axis g3 (+312, `extra[0]`)
    /// - `DCM2_equal_dimension_d_node::replace_ref` (0x4659e0, the classes of EQUAL_DISTANCE, of the equal angle, and
    ///   of the instance marker): g3 (+312) and g4 (+320), then `DCM2_dimension_data::replace_ref` (0x384a40) of the
    ///   internal data (+328), which writes a geometry pointer that the port does not keep. The hx node of g4 (+360,
    ///   slot 173) moves to `to`
    /// - `DCM2_midpoint_d_node::replace_ref` (0x6e3660, MIDPOINT): the third point (+320, `extra[0]`)
    /// - `DCM2_equal_parameter_d_node::replace_ref` (0x46aac0): g3 (+312) and g4 (+320) of [`EqualParameterD`]
    ///
    /// Each override then calls the base `DCM2_d_node::replace_ref` (0x403150), as each other class does. The base
    /// function writes the references +256 and +264, which the port keeps in the g node of the bond. For a d node of
    /// the type 0 or 38 that is not directed (slot 166), it reads `directed_distance` ([`Self::d_directed_distance`],
    /// which stops for a reference line). The dimension data and the hx node of g3 (+304, slot 172) also move. The
    /// port keeps an hx node as the d node in the application d nodes of its g node, and the caller moves them.
    ///
    /// [`EqualParameterD`]: crate::system::p_node::EqualParameterD
    pub(crate) fn replace_ref(&mut self, d: Id<DNode>, from: Id<GNode>, to: Id<GNode>) {
        let kind = self.d_nodes[d].kind;
        if let Some(equal) = self.p_nodes.equal_parameters.get_mut(&d) {
            for g in &mut equal.geometries {
                if *g == from {
                    *g = to;
                }
            }
        } else if matches!(
            kind,
            ConstraintKind::SYMMETRIC | ConstraintKind::EQUAL_DISTANCE | ConstraintKind::MIDPOINT
        ) {
            for g in &mut self.d_nodes[d].extra {
                if *g == Some(from) {
                    *g = Some(to);
                }
            }
        }
        if matches!(kind.0, 0 | 38) {
            let _ = self.d_directed_distance(d);
        }
    }

    /// The move of the g origin `x` from the node `from` to the node `to`, in `partition_nodes` (0x6ab700, the
    /// decompiled lines 534 thru 544) and in `DCM2_g_node::move_refs` (0x5f5be0). O(k) in the application g lists.
    ///
    /// 1. Slot 155 (`remove_application_g_node`, 0x5e7300) of `x` with `from`, and of `from` with `x`. Each removes the
    ///    first entry only.
    /// 2. Slot 154 (`add_application_g_node`, 0x5e7270) of `x` with `to`, and of `to` with `x`. Each adds the node at
    ///    the end if the list does not have it. Thus a pattern node gets `to` in its own application g list: `gdb`
    ///    measured this list in the CAD seed 28158 (the part child after `partition_nodes`, and the parent after
    ///    `move_refs`).
    /// 3. Slot 317 of `x` (`replace_ref(from, to)`): `DCM2_pattern_node::replace_ref` (0x79da50) writes `to` into the
    ///    reference (+528) if the reference is `from`. `DCM2_patt2d_g_node::replace_ref` (0x7a5b40) writes `to` into
    ///    each of the two references (+528, +536) that is `from`. Then slot 98 of its geometry (`patt2d`) gives the
    ///    `DCM2_patt2d`, whose two reference geometries (+416, +424) become the geometries of the two references. The
    ///    base function (0x277740) does nothing.
    fn move_g_origin(&mut self, from: Id<GNode>, x: Id<GNode>, to: Id<GNode>) {
        remove_first(&mut self.g_nodes[x].app_g_nodes, &from);
        remove_first(&mut self.g_nodes[from].app_g_nodes, &x);
        for (list, node) in [(x, to), (to, x)] {
            let origins = &mut self.g_nodes[list].app_g_nodes;
            if !origins.contains(&node) {
                origins.push(node);
            }
        }
        if let Some(data) = self.g_nodes[x].pattern_2d.as_deref_mut() {
            for reference in &mut data.references {
                if *reference == from {
                    *reference = to;
                }
            }
            let references = data.references;
            if let Some(geometry) = self.geometry_mut(x).pattern_2d.as_mut() {
                geometry.references = references;
            }
        }
        if let Some(data) = self.g_nodes[x].pattern.as_deref_mut()
            && data.reference == from
        {
            data.reference = to;
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::replaces_ref;
    use crate::model::kinds::ConstraintKind;
    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the circle 1 and the point 2, and an internal CONCENTRIC between them.
    fn circle_and_point() -> (
        System<TestApp>,
        [crate::model::arena::Id<crate::system::nodes::GNode>; 2],
    ) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        s.app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        let g = [1, 2].map(|x| s.add_g(AppPtr::from_addr(x)).expect("a geometry"));
        let list = s.partitions[s.main].system_dimensions;
        let d = s.make_unpruned_constraint(g[0], g[1], ConstraintKind::CONCENTRIC, list);
        s.activate(d);
        (s, g)
    }

    #[test]
    #[should_panic(expected = "with no DCM2_d_node::replace_ref (0x403150)")]
    fn the_bond_of_an_internal_d_node_does_not_move_to_a_different_node() {
        let (mut s, g) = circle_and_point();
        s.move_refs(g[0], g[1]);
    }

    /// The reference of a bond that `split_radius` moves to the split child stays on the circle.
    #[test]
    fn the_reference_of_a_bond_on_a_split_child_is_its_parent() {
        let (mut s, g) = circle_and_point();
        let d = s.d_lists[s.partitions[s.main].system_dimensions]
            .head()
            .expect("the CONCENTRIC");
        assert_eq!(s.reference_ends(d), g);
        let (main, unknown) = (s.main, s.partitions[s.main].unknown);
        let child = s.split_radius(main, g[0], unknown);
        let h = s.d_nodes[d].bonds[0];
        assert_eq!(s.bonds[h].g_node, child, "the bond is on the split child");
        assert_eq!(s.reference_ends(d), g);
    }

    #[test]
    fn the_types_of_replace_ref_agree_with_the_mask_of_partition_nodes() {
        let kinds: Vec<i32> = (0..80).filter(|&k| replaces_ref(k)).collect();
        // 0x820040002863BFF: the bits 0 thru 9, 11 thru 13, 17, 18, 23, 25, 42, 53, and 59 give the types minus 13.
        assert_eq!(
            kinds,
            [
                0, 1, 2, 4, 5, 6, 7, 8, 9, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 24, 25, 26, 30, 31, 36, 38, 55, 66,
                72
            ]
        );
    }
}
