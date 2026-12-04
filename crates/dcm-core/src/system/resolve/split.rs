//! The split of a circle in the node resolve (task G.7, notes section 108.1): `split_radius` (0x902ac0), the split
//! child (`DCM2_radius_g_node`, constructor 0x35f530) with its `DCM2_copy_geometry`, and the removal of the child in
//! `clean_up_nodes` (0x640850).
//!
//! The child holds a link to its parent (`DCM2_radius_g_node` +528), and its copy geometry holds a link to the
//! geometry of the parent (+392). The parent has no link to the child. The child stays in its list after the solve.
//! The next `clean_up_nodes` of the partition removes it in this order:
//!
//! 1. The erase of the system dimension list (+144) erases the CONCENTRIC between the parent and the child.
//! 2. `DCM2_d_node::clean_up` (0x414c90) of each d node of the dimension list moves its bonds back to their initial
//!    g nodes ([`System::clean_up_d_node`]).
//! 3. `DCM2_g_node::clean_up` (0x5fb440) of the child calls slot 21 (`DCM2_g_node::erase`, 0x5fb5b0), because slot 55
//!    (`DCM2_radius_g_node::system`, 0x35c7b0) gives 1 ([`System::erase_split_child`]).
//!
//! The order is important: `erase` erases each d node that is still on the bond list of the child.
//!
//! Step 2 also moves the bonds of a one-point child of `split_off_one_point` back to its parent. Then
//! [`System::clean_up_split_node`] erases that child and its marker.

use dcm_frustum::app::Application;

use super::not_in_slice;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list, move_to_tail};
use crate::system::nodes::{Bond, DNode, GNode, Geometry};
use crate::system::type_classes::{GComp, make};
use crate::system::{Partition, System};

impl<F: Application> System<F> {
    /// `DCM2_h_node::to_circle_centre()` (0x61dce0): `true` if the g node of the bond is not a circle (type 2).
    /// For a circle, slot 209 of the d node (`DCM2_d_node::to_circle_centre(g)`, 0x400d40) decides: `true` for a
    /// CONCENTRIC. O(1).
    ///
    /// The function is not `would_be_to_circle_centre` (0x61dd10): it has no alias point test.
    ///
    /// # Panics
    ///
    /// For the star types 40 to 64 of a circle, which read the table `CSWTCH_2298` (task B.4).
    #[must_use]
    pub fn to_circle_centre(&self, h: Id<Bond>) -> bool {
        let g = self.bonds[h].g_node;
        if self.geometry(g).kind != GeometryKind::CIRCLE {
            return true;
        }
        // Slot 209 of a renormalised d node (`DCM2_renormalise_d_node::to_circle_centre`, 0x3fe3d0) gives `true` for
        // the types 2 and 12.
        if self.split_nodes.renormalised.contains_key(&self.bonds[h].d_node) {
            return true;
        }
        match self.d_nodes[self.bonds[h].d_node].kind.0 {
            2 => true,
            40..=64 => not_in_slice("DCM2_d_node::to_circle_centre of a star type", 0x40_0d40, "B.4"),
            _ => false,
        }
    }

    /// `DCM2_h_node::move_to_g_node(g)` (0x61e3a0): move a bond to the bond list of `g`. O(1).
    ///
    /// The count of all bonds (+20) of the old list decreases by 1. An active bond also decreases the active count
    /// (+16) of the old list, goes to the head of the new list, and increases the two counts of the new list. A
    /// passive bond goes to the tail of the new list and increases only its count of all bonds. Thus the active bonds
    /// that move one after the other arrive in the opposite order.
    pub fn move_bond_to_g_node(&mut self, h: Id<Bond>, g: Id<GNode>) {
        let old = self.bonds[h].g_node;
        let target = self.g_nodes[g].bonds;
        let passive = self.bonds[h].passive;
        self.g_nodes[old].bond_counts.0[1] -= 1;
        if !passive {
            self.g_nodes[old].bond_counts.0[0] -= 1;
        }
        move_to_list(&mut self.bonds, &mut self.bond_lists, h, Some(target), None);
        self.bonds[h].g_node = g;
        if passive {
            move_to_tail(&mut self.bonds, &mut self.bond_lists, h);
        } else {
            self.g_nodes[g].bond_counts.0[0] += 1;
        }
        self.g_nodes[g].bond_counts.0[1] += 1;
        if passive {
            // The original calls `move_to_tail` again (LABEL_5). The bond is the tail already.
            move_to_tail(&mut self.bonds, &mut self.bond_lists, h);
        }
    }

    /// The constructor of `DCM2_radius_g_node(parent, U)` (0x35f530, 0x218 bytes): a split child of `parent` at the
    /// head of the list `unknown`. Return the child. O(1).
    ///
    /// 1. The g node constructor (0x5e4ee0) with a7 = 1 (measured at 0x35f578 and 0x5e4f89): `make_geometry_data`
    ///    (0x5e4750) makes a `DCM2_copy_geometry` around the geometry of the parent ([`Geometry::copy_of`]). Then
    ///    `set_creation_number` gives the copy the next number of manager +36.
    /// 2. +528 = `parent`, then `DCM2_g_node::initialise` (0x5fa9b0), which counts the geometry in the global data.
    /// 3. The concentric class (+152) of the parent. The identity class (+144) and the equal radius class (+156) get
    ///    the counters +2508 and +2512 of the partition after their increment.
    /// 4. The type nodes of the centre ([`Self::add_radius_type_nodes`]).
    /// 5. With the manager globals byte +19, the heap key (+264) and the depth (+272) of the parent.
    ///
    /// No state in the port: `verify_g_type_class_data` (the type nodes of the port are a map), `store_in_cache` (no
    /// positions cache), `set_graph_depth` (the port does not keep +448), the split parent data (+112), and the node
    /// data (+120).
    fn new_radius_g_node(&mut self, p: Id<Partition>, parent: Id<GNode>, unknown: Id<NodeList<GNode>>) -> Id<GNode> {
        let id = self.g_nodes[parent].geometry;
        let copy = Geometry::copy_of(&self.geometries[id], id);
        let bonds = self.bond_lists.insert(NodeList::new());
        let child = self.insert_g_node(copy, bonds);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, child, Some(unknown), None);
        self.set_creation_number(child);
        self.g_nodes[child].original = Some(parent);
        self.initialise_g_node(p, child);
        let plan = &mut self.partitions[p].plan;
        plan.identity_count += 1;
        plan.class_counts.0 += 1;
        let (identity, radius) = (plan.identity_count, plan.class_counts.0);
        let (concentric, heap_key, depth) = {
            let node = &self.g_nodes[parent];
            (node.classes[1], node.heap_key, node.depth)
        };
        let best_code = self.globals.use_best_code;
        let node = &mut self.g_nodes[child];
        node.classes[1] = concentric;
        node.identity_class = identity;
        node.classes[2] = radius;
        self.add_radius_type_nodes(p, parent, child);
        if best_code {
            let node = &mut self.g_nodes[child];
            node.heap_key = heap_key;
            node.depth = depth;
        }
        child
    }

    /// The type nodes of `g` leave the member lists of their classes, and the record of `g` goes. Interpretation, not
    /// measured and not read: the erase of a node deletes its g type class data (+440), and the destructor of each type
    /// node takes it from its class. The direction alignment nodes of `g` go the same way
    /// ([`Self::remove_direction_alignment_nodes`]). O(t·m) in the type nodes and the members of their classes.
    pub(crate) fn remove_type_nodes(&mut self, g: Id<GNode>) {
        let classes = &mut self.type_classes;
        classes.type_nodes.retain(|&(node, _, _), &mut class| {
            if node == g
                && let Some(c) = classes.classes.get_mut(class)
            {
                c.members.retain(|&m| m != g);
            }
            node != g
        });
        self.remove_direction_alignment_nodes(g);
    }

    /// The type nodes of the constructor 0x35f530 (decompiled lines 69 thru 81). O(m) in the members of the
    /// classes.
    ///
    /// c is `g_comp_centre` (0x27b2d0) of the parent: 512 (the position) if the mask of its type has the bit 0x200.
    /// Then a `DCM2_type_node` (0xb32440, [`Self::new_type_node`]) of the child goes into `type_class(c)` of the parent
    /// in the active tt (slot 334, 0xb31d80), and a second one into `type_class(c, 1)` (0xb39290), each if the class is
    /// not null. With the active tt 1, the two type nodes go into the same class.
    ///
    /// Measured with `gdb` in the CAD model of the seed 18860 (size 30): the radius child with the creation number 21
    /// gets one type node, in the position class of its parent (the creation number 14), which `point_class`
    /// (0xb37380) gives to `common_line_for_pp_pp_translate`.
    ///
    /// The type nodes are a part of the make of the classes, thus the reads do not check the tables
    /// (`type_class_unchecked`).
    ///
    /// # Panics
    ///
    /// As [`Self::new_type_node`].
    fn add_radius_type_nodes(&mut self, p: Id<Partition>, parent: Id<GNode>, child: Id<GNode>) {
        let centre = make::centre(GComp::of_kind(self.geometry(parent).kind));
        for tt in [self.active_tt(p), 1] {
            if let Some(class) = self.type_classes.type_class_unchecked(parent, centre, tt) {
                self.new_type_node(class, child, "a radius child");
            }
        }
    }

    /// `DCM2_g_node::split_radius(U, D)` (0x902ac0): make a split child of the circle `g` in `unknown`, move the bonds
    /// to the circle centre to it, and join the two with a CONCENTRIC in the system dimension list (+144) of `p`.
    /// Return the child. O(b) in the bonds of `g`.
    ///
    /// The loop reads the active count n of the bond list one time, at its start. It walks the first n bonds from the
    /// head, and reads the next bond before the move. Each bond for which [`Self::to_circle_centre`] is `true` goes to
    /// the child. Then `make_constraint(g, child, CONCENTRIC, D, null, 1, null, 1, NOT_SPECIFIED, 3, 0)` (0x5f0ff0).
    pub fn split_radius(&mut self, p: Id<Partition>, g: Id<GNode>, unknown: Id<NodeList<GNode>>) -> Id<GNode> {
        let child = self.new_radius_g_node(p, g, unknown);
        let n = self.g_nodes[g].bond_counts.0[0];
        let mut next = self.bond_lists[self.g_nodes[g].bonds].head();
        for _ in 0..n.max(0) {
            let Some(h) = next else { break };
            next = self.bonds[h].links.next();
            if self.to_circle_centre(h) {
                self.move_bond_to_g_node(h, child);
            }
        }
        let list = self.partitions[p].system_dimensions;
        self.make_constraint(g, child, ConstraintKind::CONCENTRIC, list);
        child
    }

    /// The g node of a bond at the construction of its d node (d +256 for the first bond, +264 for the second, written
    /// at 0x405aa5). A bond that `rearrange_between_fixed` (0x904700) moved has its reference in
    /// [`super::split_off::SplitNodes::moved_refs`]. Else only a split moves a bond in the slice, thus the initial
    /// node of a bond on a split child is the parent of the child: the parent of a radius child ([`GNode::original`]) or of a child of `make_split_child`
    /// (0x9c06d0, `split_nodes.parent`). O(1).
    ///
    /// Measured with `gdb` in step 87 of `c8_over_defined_rectangle`: the bonds on the one-point child of the point 1
    /// go back to the point 1. Measured with `gdb` on `DCM2_d_node::clean_up` in `x2_comsol_polygon` (the abort count
    /// 2928): the bond of a COINCIDENT on the child cn 40 of the child cn 26 of the point cn 3 has the reference cn 3.
    /// Thus the initial node of a bond on a child of a child is the root of the chain of parents. The chain can mix
    /// the two types of parents: a radius child of a one-point child has the reference of the parent of the one-point
    /// child (an application d node of the generated COMSOL model 61). O(d) in the depth.
    ///
    /// A renormalised d node of `add_renormalised_bond` (0x6001a0) has the references of its constructor (0x40e380):
    /// the two nodes that it gets, which can be split children ([`crate::system::split_off::SplitNodes::renormalised_ends`]).
    ///
    /// # Panics
    ///
    /// For a renormalised d node whose reference is a split child that the port erased (seen in the CAD model of the
    /// seed 15088 in `underdefined_dof_outputs`, not measured in the original, task B.5).
    pub(crate) fn initial_g_node(&self, h: Id<Bond>) -> Id<GNode> {
        if let Some(&reference) = self.split_nodes.moved_refs.get(&h) {
            return reference;
        }
        let g = self.bonds[h].g_node;
        let d = self.bonds[h].d_node;
        // A renormalised d node of the split-off has the references of its constructor (0x40e380): the two nodes of
        // `add_renormalised_bond`, which can be split children.
        if let Some(ends) = self.split_nodes.renormalised_ends.get(&d) {
            let end = if self.d_nodes[d].bonds[0] == h {
                ends[0]
            } else {
                ends[1]
            };
            assert!(
                self.g_nodes.get(end).is_some(),
                "the reference (d +256 or +264) of a renormalised d node to an erased split child comes with task B.5"
            );
            return end;
        }
        // The PARALLEL of `split_angular` (+544) has its bond on the angular child from its construction.
        if self.g_nodes[g]
            .angular
            .as_deref()
            .is_some_and(|data| data.parallel == Some(d))
        {
            return g;
        }
        // The same for the EQUAL_RADIUS of `split_position` (+536) on the position child.
        if self.g_nodes[g]
            .position
            .is_some_and(|data| data.equal_radius == Some(d))
        {
            return g;
        }
        // A nested split moves the bond again with no `replace_ref`, thus the reference is the root of the parents.
        let mut root = g;
        loop {
            if let Some(parent) = self.g_nodes[root].original {
                root = parent;
            } else if let Some(&parent) = self.split_nodes.parent.get(&root) {
                root = parent;
            } else {
                return root;
            }
        }
    }

    /// The references d +256 and +264 of `d`: the initial g nodes of its two bonds ([`Self::initial_g_node`]). O(1).
    ///
    /// The port does not keep the references. A bond on a split child has its reference on the parent, because
    /// `split_radius` and the one-point split move the bond with no `replace_ref` (0x403150). Step 62 of
    /// `c8_over_defined_rectangle` reads such a reference in `verify_support_statuses` (0x412cd0).
    ///
    /// # Panics
    ///
    /// As [`Self::initial_g_node`].
    #[must_use]
    pub(crate) fn reference_ends(&self, d: Id<DNode>) -> [Id<GNode>; 2] {
        self.d_nodes[d].bonds.map(|h| self.initial_g_node(h))
    }

    /// The bond part of `DCM2_d_node::clean_up` (slot 37, 0x414c90): each bond, the first bond first, goes back to its
    /// initial g node with [`Self::move_bond_to_g_node`] if it is on a different node. O(1).
    ///
    /// No state in the port: `DCM2_dimension_data::replace_ref` (0x384a40) writes the geometry of the initial node
    /// into the help point object of the dimension data, which the port does not keep. The d node of the slice has no
    /// p node (h +88) and no object at h +80. The types 9 and 13 have their own slot 37: refer to the code below.
    ///
    /// Slot 37 of MIDPOINT (`DCM2_midpoint_d_node::clean_up`, 0x6e3640) writes null into the star (+312) and into the
    /// 16 bytes at +328, and then runs this function. The erase of the star d nodes (step 2 of `clean_up_nodes`) and of
    /// the star g node (step 5) comes before or after it.
    pub(crate) fn clean_up_d_node(&mut self, d: Id<DNode>) {
        // `DCM2_symmetric_d_node::clean_up` (0x414e50) also writes null into +320 (the star) and into +328 and +336
        // (the internal equal radius constraints, `symmetric_equal_radii`), then calls the base function.
        // `DCM2_patterned_d_node::clean_up` (0x7bd940) writes null into +320 (the pattern star), +328, and +336.
        if matches!(self.d_nodes[d].kind.0, 9 | 14 | 16) {
            self.d_nodes[d].star = None;
            self.symmetric_equal_radii.remove(&d);
            // The MIDPOINT writes null into its SYMMETRIC (+328) and its COINCIDENT (+336). The SYMMETRIC keeps +344,
            // and the clean up of the nodes erases it from the system dimension list.
            if let Some(m) = self.midpoint_symmetries.remove(&d) {
                self.symmetric_midpoints.remove(&m.symmetric);
            }
        } else if self.d_nodes[d].kind == crate::model::kinds::ConstraintKind::EQUAL_DISTANCE {
            // `DCM2_equal_dimension_d_node::clean_up` (0x465510): null into +336, +344, and +352.
            self.d_nodes[d].equal = None;
        } else if let Some(external) = self.external_equal.get_mut(&d) {
            // `DCM2_external_equal_d_node::clean_up` (0x4be3e0): null into +320 (the internal d node).
            external.internal = None;
        } else if self.clean_up_patterned_2d(d) {
            // `DCM2_patt2d_ext_d_node::clean_up` (0x7a5c70): null into +320 (the star).
        } else if let Some(equal) = self.p_nodes.equal_parameters.get_mut(&d) {
            // `DCM2_equal_parameter_d_node::clean_up` (0x46a9a0): null into +344.
            equal.size = None;
        } else if let Some(crate::system::normal::NormalPart::Normal(class)) = &mut self.d_nodes[d].normal {
            // `DCM2_normal_d_node::clean_up` (0x7403c0): the support array (+312) goes, and +320 becomes the node
            // itself. The clean up of the nodes erases the support d nodes from the system dimension list.
            *class = crate::system::normal::NormalClass::default();
        } else if let Some(class) = &mut self.d_nodes[d].equal_derivative {
            // `DCM2_equal_derivative_d_node::clean_up` (0x45f5e0): null into the equal size (+320).
            class.equal_size = None;
        } else if self.is_arc_length(d) {
            self.clean_up_arc_length(d);
        } else if let Some(ert) = self.equal_relative_transforms.get_mut(&d) {
            // `DCM2_equal_relative_transform::clean_up` (0x94bb70): null into +336 and zero into +320 and +328 (the
            // star). The clean up of the nodes erases the star g node (`DCM2_equal_relative_transform_star::erase`,
            // 0x94b950, which writes null into +320 again) and its star d nodes from the system dimension list.
            ert.star = None;
            ert.qwords_328 = [0, 0];
        } else {
            self.stop_at_override(d, 37);
        }
        // The base function writes null into the directed d node of the chain (+272).
        if matches!(
            self.d_nodes[d].directed_class,
            Some(crate::system::directed::DirectedClass::Original { .. })
        ) {
            self.d_nodes[d].directed_class = None;
        }
        for h in self.d_nodes[d].bonds {
            let initial = self.initial_g_node(h);
            self.split_nodes.moved_refs.remove(&h);
            if initial != self.bonds[h].g_node {
                self.move_bond_to_g_node(h, initial);
            }
        }
        self.clean_up_p_nodes_of_d(d);
    }

    /// `DCM2_g_node::erase` (slot 21, 0x5fb5b0) of a split child, which `DCM2_g_node::clean_up` (0x5fb440) calls.
    /// O(b) in the bonds of the child.
    ///
    /// Slot 55 of the child gives 1, thus no `erasing` notice goes to the partition and no `erased_node` callback
    /// occurs. Each d node that is still on the bond list of the child is erased first. Then the child leaves its list,
    /// and the erase frees the bond list, the copy geometry (slot 2 of the copy, which does not touch the original),
    /// and the node. The child has no origins, no radius bonds, and no p list. The type nodes of an angular child
    /// leave the member lists of their classes. Interpretation, not measured and not read: the erase deletes the g
    /// type class data (+440), and the destructor of each type node takes it from its class. O(k) in the type nodes.
    ///
    /// # Panics
    ///
    /// If the node is not a split child, or if a d node of an application constraint is on its bond list (the erase
    /// of such a d node sends `erased_node`, which a split child of the slice does not reach).
    pub(crate) fn erase_split_child(&mut self, g: Id<GNode>) {
        assert!(
            self.g_nodes[g].original.is_some(),
            "erase_split_child (0x5fb5b0) of a node that is not a split child"
        );
        let list = self.g_nodes[g].bonds;
        while let Some(h) = self.bond_lists[list].head() {
            let d = self.bonds[h].d_node;
            assert!(
                self.d_nodes[d].app.is_null(),
                "the erase of an application d node on a split child (0x5fb5b0) comes with task G.7"
            );
            self.erase_between_fixed(d);
        }
        self.remove_type_nodes(g);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, None, None);
        let node = self.g_nodes.remove(g).expect("the split child is in the arena");
        self.bond_lists.remove(list);
        // The list of the radius bonds of a position child: the clean-up of the r nodes moved each bond back.
        if let Some(radius_list) = node.radius_bonds {
            assert!(
                self.radius_bond_lists[radius_list].is_empty(),
                "the erase of a split child with a radius bond (0x5fb5b0) comes with task G.7"
            );
            self.radius_bond_lists.remove(radius_list);
        }
        self.geometries.remove(node.geometry);
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::kinds::ConstraintKind;
    use crate::model::list::nodes_of;
    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    /// The model of `o4_concentric_radius`: the circles 1 and 2, the point 3, a CONCENTRIC (10) between 1 and 2, a
    /// radius (12) on 2, and a distance (13) between 3 and 2.
    fn system() -> System<TestApp> {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Circle([0.0, 0.0], 2.0)),
            (2, Shape::Circle([0.3, 0.2], 3.5)),
            (3, Shape::Point([6.0, 0.0])),
        ]);
        app.dimensions.insert(10, (DType::Concentric, 0.0));
        app.dimensions.insert(12, (DType::Radius, 4.0));
        app.dimensions.insert(13, (DType::Distance, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a concentric");
        s.add_r(AppPtr::from_addr(12), g[1]).expect("a radius");
        s.add_d(AppPtr::from_addr(13), g[2], g[1]).expect("a distance");
        s
    }

    #[test]
    fn split_radius_moves_the_concentric_bond_and_joins_the_child() {
        let mut s = system();
        let main = s.main;
        let unknown = s.partitions[main].unknown;
        let circle = s
            .g_nodes
            .iter()
            .map(|(g, _)| g)
            .find(|&g| s.geometry(g).app == AppPtr::from_addr(2))
            .expect("the circle 2");
        let counter = s.globals.geometry_counter;
        let child = s.split_radius(main, circle, unknown);
        // The child is at the head of U, with a copy geometry and the next creation number.
        assert_eq!(s.g_lists[unknown].head(), Some(child));
        assert_eq!(s.g_nodes[child].original, Some(circle));
        assert_eq!(s.geometry(child).original, Some(s.g_nodes[circle].geometry));
        assert_eq!(s.geometry(child).creation_number, counter + 1);
        assert_eq!(s.cached_value(child), s.cached_value(circle));
        // The child holds the CONCENTRIC 10 and the new CONCENTRIC. The parent keeps the distance 13.
        let app = |s: &System<TestApp>, g| -> Vec<usize> {
            nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g].bonds)
                .into_iter()
                .map(|h| s.d_nodes[s.bonds[h].d_node].app.addr())
                .collect()
        };
        assert_eq!(app(&s, child), [0, 10]);
        assert_eq!(app(&s, circle), [0, 13]);
        assert_eq!(
            (s.g_nodes[child].bond_counts.0, s.g_nodes[circle].bond_counts.0),
            ([2, 2], [2, 2])
        );
        let system_dimensions = s.partitions[main].system_dimensions;
        let d = s.d_lists[system_dimensions].head().expect("the new CONCENTRIC");
        assert_eq!(
            (s.d_nodes[d].kind, s.d_nodes[d].flags),
            (ConstraintKind::CONCENTRIC, 0x100)
        );
        // The removal: the erase of +144, the bond back to the parent, then the erase of the child.
        s.erase_system_dimensions(main);
        for d in nodes_of(&s.d_nodes, &s.d_lists, s.partitions[main].dimensions) {
            s.clean_up_d_node(d);
        }
        assert_eq!(app(&s, circle), [10, 13]);
        let copy = s.g_nodes[child].geometry;
        s.erase_split_child(child);
        assert!(!s.g_nodes.contains(child) && !s.geometries.contains(copy));
        assert!(s.app.take_log().iter().all(|line| !line.starts_with("erased_node")));
    }

    #[test]
    fn the_reset_removes_the_split_child_and_the_delete_sends_no_callback_for_it() {
        let mut s = system();
        let main = s.main;
        let unknown = s.partitions[main].unknown;
        let circle = nodes_of(&s.g_nodes, &s.g_lists, unknown)[1];
        let child = s.split_radius(main, circle, unknown);
        let geometries = s.geometries.len();
        // `clean_up_nodes` runs in the reset of a solved partition.
        s.partitions[main].e_status = 1;
        s.reset(main, false);
        assert!(!s.g_nodes.contains(child));
        assert_eq!(s.geometries.len(), geometries - 1);
        assert!(s.d_lists[s.partitions[main].system_dimensions].is_empty());
        // The bond 10 is back on the circle, at the head: the order of the bonds changes.
        let bonds: Vec<usize> = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[circle].bonds)
            .into_iter()
            .map(|h| s.d_nodes[s.bonds[h].d_node].app.addr())
            .collect();
        assert_eq!((bonds, s.g_nodes[circle].bond_counts.0), (vec![10, 13], [2, 2]));
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, unknown).len(), 3);
        s.app.take_log();
        let log = s.delete().take_log();
        assert_eq!(log.iter().filter(|line| line.starts_with("erased_node(0")).count(), 3);
    }
}
