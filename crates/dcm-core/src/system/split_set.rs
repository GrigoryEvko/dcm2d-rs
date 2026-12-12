//! The split child of a set g node (task B.5, part s): the set branch of `DCM2_g_node::make_split_child(r, g_new)`
//! (0x9c06d0), the set branch of the constructor `DCM2_split_child_data` (0x9ae470, the same code as
//! `DCM2_split_child_data::init_split_set`, 0x9af320), the split child of a member
//! (`DCM2_g_node::make_split_child(list)`, 0x73d1a0), and `DCM2_split_child_data::unsplit_set` (0x9af690).
//!
//! # The path of the original
//!
//! A set g node is a vertex of the split graph: the walks of `DCM2_split` go through the bonds of the members, and the
//! partner of a bond is its graph node, the set. When `split_off_one_point` (0x9c16c0) cuts the graph at a set, the
//! set gets a `DCM2_set_g_node` child. The constructor of its split data makes a split child of each member with a
//! really active bond, in the member list of the set child. Then the bonds of the component move from the members to
//! the children of the members. `unsplit_set` undoes the split: each member child goes back into its member with the
//! plain `unsplit` (0x9af9e0), and then the set child goes.
//!
//! Measured with `gdb` in the `wide` model of the seed 7868 (size 30, step 18): the cut vertex is the internal rigid
//! set of a spline with five control points. The set child gets the children of the spline (the DEPENDENCE to the
//! point 7) and of the control point 4 (the DISTANCE to the point 7), in the sequence of the member list. The two bonds
//! move to the two children. The one-point marker fails its `verify`, and `unsplit_and_erase` gives the two bonds back
//! to the spline and to the point 4, through `unsplit_set` and two calls of `unsplit`.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::nodes::{FixedState, GNode, Geometry};
use super::set_node::{SetKind, SetNodeData};
use super::type_classes::GComp;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_to_list, nodes_of};

/// Panic for a branch of the split child of a set that the scenarios of task B.5 do not take.
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) of the split child of a set comes with task B.5")
}

impl<F: Application> System<F> {
    /// The set branch of `make_split_child(r, g_new)` (0x9c06d0) for the set `g` (the type bits 0x4000380): a new
    /// `DCM2_set_g_node` at the head of `g_new`, and its split child data (`DCM2_split_child_data`, 0x9ae470). Return
    /// the child. O(m·b) in the members and their bonds.
    ///
    /// The g node constructor (`DCM2_set_g_node(geometry, g_new, type, gd, mg, system(false), true, false, true,
    /// true)`, 0x95edc0) copies the geometry (`DCM2_copy_geometry`), makes the member list "set_glist", and writes the
    /// byte +608 = slot 55 of `g` (`system(false)`). The class is always `DCM2_set_g_node`, also for a scalable set.
    ///
    /// The split child data of a parent that is a set (slot 228 of the parent is not null):
    ///
    /// 1. The child goes to the index 0 of the children of `g` (`add_child`, 0x9ae2e0).
    /// 2. Slot 194 (`initialise`) of the child. The child gets the classes +148 and +152, the identity class +144, the
    ///    depth +272, and the s index data (+256, `set_s_index`) of `g`.
    /// 3. Each member m of `g` from the head with a really active bond (`no_really_active(false)` gives `false`) or
    ///    with unresolved offsets gets its child in the member list of the child ([`Self::make_member_split_child`]).
    /// 4. `update_contains_fixed` and slot 92 (`update_unmovable_status`) of the child
    ///    ([`Self::set_initialise_after_constraints`]). `duplicate_between_fixed_bonds` (0x73a830) only reads the
    ///    lists.
    /// 5. A type node of the child for each class of `type_class(g, 0x30000, tt)` (0xb39290), first the tt 0 and then
    ///    the tt 1.
    ///
    /// # Panics
    ///
    /// For a scalable set (the types 7 thru 9: the port keeps the class of a set with its type), for a set with t nodes
    /// in use and more than one member (`duplicate_between_fixed_bonds`), and where
    /// [`Self::make_member_split_child`] and [`Self::new_type_node`] panic.
    pub(super) fn make_set_split_child(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        g_new: Id<NodeList<GNode>>,
    ) -> Id<GNode> {
        let kind = self.geometry(g).kind;
        if kind != GeometryKind(10) {
            not_ported(
                "make_split_child of a scalable set (DCM2_set_g_node, 0x9c08d0)",
                0x9c_06d0,
            );
        }
        let id = self.g_nodes[g].geometry;
        let copy = Geometry::copy_of(&self.geometries[id], id);
        let bonds = self.bond_lists.insert(NodeList::new());
        let child = self.insert_g_node(copy, bonds);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, child, Some(g_new), None);
        self.set_creation_number(child);
        let members = self.g_lists.insert(NodeList::new());
        self.set_lists.insert(members, child);
        let byte_608 = self.system_node(g);
        self.g_nodes[child].app_set = Some(Box::new(SetNodeData {
            kind: SetKind::Rigid,
            members,
            byte_608,
            mean: d3u::geom::Vec2::ZERO,
            unmovable: 0,
            fixed_members: 0,
            frozen_members: 0,
            fixed_member: None,
            scaling_centre: 1,
            scaling_centre_geometry: AppPtr::NULL,
            deduced_centre: None,
            direction: None,
            app_members: Vec::new(),
            passive: None,
        }));
        self.split_nodes.parent.insert(child, g);
        self.split_nodes.children.entry(g).or_default().insert(0, child);
        self.initialise_g_node(p, child);
        let parent = &self.g_nodes[g];
        let (identity, parallel, concentric, depth) = (
            parent.identity_class,
            parent.classes[0],
            parent.classes[1],
            parent.depth,
        );
        let (s_index, case) = (parent.s_index, parent.s_index_case);
        let node = &mut self.g_nodes[child];
        node.classes[0] = parallel;
        node.classes[1] = concentric;
        node.identity_class = identity;
        node.depth = depth;
        // `DCM2_g_node::set_s_index(data)` (0x901f30): the copy of the s index data of the parent, and the mask
        // 0x20000000 of +488.
        node.s_index = s_index;
        node.s_index_case = case;
        node.flags |= super::resolve::S_INDEX_SET;
        for m in self.set_members(g) {
            if !self.no_really_active(m) || self.unresolved_offsets(m) {
                self.make_member_split_child(p, m, members);
            }
        }
        self.set_initialise_after_constraints(child);
        if self.set_members(child).len() > 1 && self.use_t_nodes(p) {
            not_ported("duplicate_between_fixed_bonds with t nodes", 0x73_a830);
        }
        for tt in [0, 1] {
            if let Some(class) = self.type_classes.type_class_unchecked(g, GComp::RIGID_SET, tt) {
                self.new_type_node(class, child, "the split child of a set");
            }
        }
        child
    }

    /// `DCM2_g_node::make_split_child(list)` (0x73d1a0) of the set member `m`: a new child at the head of `list`, the
    /// member list of the split child of the set. Return the child. O(1).
    ///
    /// 1. A spline (type 5) gets a `DCM2_spline_g_node_data` ([`Self::split_spline_data`]), and a conic (type 6) and an
    ///    offset node (slot 12 of the node data) get the classes of their node data. Then the child gets the split
    ///    child data of a parent that is not a set ([`Self::make_split_child_of_copy`]).
    /// 2. A circle (type 2) or a fixed radius circle (type 12): the child becomes a fixed radius circle (`set_type`
    ///    and `set_degrees_of_freedom`, 0x591230). If `m` is not fixed (+140 is not 0), `m` also becomes a fixed radius
    ///    circle. The radius of a member of a rigid set does not change.
    /// 3. An ellipse (type 3) that is not fixed and not in a scalable set gets the renormalise r nodes of its two radii.
    ///
    /// # Panics
    ///
    /// For an offset node and an ellipse of step 3 (task B.5), and where [`Self::split_spline_data`] panics.
    pub(super) fn make_member_split_child(
        &mut self,
        p: Id<Partition>,
        m: Id<GNode>,
        list: Id<NodeList<GNode>>,
    ) -> Id<GNode> {
        let kind = self.geometry(m).kind;
        if self.g_nodes[m].offset_parent.is_some() {
            not_ported(
                "make_split_child(list) of an offset (DCM2_offset_g_node_data)",
                0x73_d1a0,
            );
        }
        let id = self.g_nodes[m].geometry;
        let mut copy = Geometry::copy_of(&self.geometries[id], id);
        match kind.0 {
            5 => copy.spline = Some(self.split_spline_data(m)),
            6 => copy.conic = Some(self.split_conic_data(m)),
            _ => {}
        }
        let child = self.make_split_child_of_copy(p, m, list, copy);
        match kind.0 {
            2 | 12 => {
                self.make_fixed_radius_circle(child);
                if self.g_nodes[m].fixed != FixedState::FIXED {
                    self.make_fixed_radius_circle(m);
                }
            }
            // `DCM2_g_node::in_scalable_set` (0x5f3d60): a set of the member that is not a rigid set (the type 10).
            3 if self.g_nodes[m].fixed != FixedState::FIXED
                && self.my_set(m).is_none_or(|s| self.geometry(s).kind.0 == 10) =>
            {
                not_ported("the radius freedoms of an ellipse in make_split_child(list)", 0x73_d1a0);
            }
            _ => {}
        }
        child
    }

    /// The node data of the split child of the spline `g`: the copy constructor `DCM2_spline_g_node_data(child, data)`
    /// (0x98bef0) with the node data of `g` (slot 58, `cast_spline_g_node_data`). O(n) in the control points.
    ///
    /// 1. The child gets the mask (+32), the rigidity (+36), the dependence (+40), the solving mode (+44), the
    ///    parameterisation (+48), and the words +56 and +64 of `g`. The interpolation conditions (+344), their order
    ///    (+360), and the fast spline solver (+384) start empty.
    /// 2. The child is not its own original (slot 62), thus the scale direction of the spline of `g` (slot 178) goes
    ///    to the copy geometry of the child (slot 80, `set_scale_direction(v, true)`). The copy gives it to its
    ///    original, the spline of `g`, which keeps the normalised direction: the port keeps no scale direction of a
    ///    spline. A rigidity of 2 or 4 also writes it into the geometry of the set of the child.
    /// 3. Each control point info i of `g` gives the control point info of the child: the g node `control_point(i)`
    ///    (0x987ec0, the other end of the bond +8, else the node +0), no bond, and the flag +16. The port keeps no
    ///    flag +16.
    ///
    /// The curve, the limits, and the other curves are the fields of the spline geometry of `g`. The copy geometry of
    /// the child reads them from its original, thus the child gets a copy of them.
    ///
    /// # Panics
    ///
    /// For the rigidity 2 or 4 (the scale direction of a scalable set).
    pub(super) fn split_spline_data(&self, g: Id<GNode>) -> Box<super::spline::SplineGeometry> {
        let parent = self.spline(g);
        if matches!(parent.rigidity, 2 | 4) {
            not_ported(
                "the scale direction of a scalable spline in DCM2_spline_g_node_data (0x98bef0)",
                0x98_bef0,
            );
        }
        let n = parent.control_nodes.len();
        let mut data = Box::new(parent.clone());
        data.control_nodes = (0..n).map(|i| self.control_point(g, i)).collect();
        data.control_bonds = vec![None; n];
        data.conditions.clear();
        data.condition_order.clear();
        data.fast_solver = None;
        data
    }

    /// The node data of the split child of the conic `g`: the copy constructor `DCM2_conic_g_node_data(child, data)`
    /// (0x30a2c0) with the node data of `g` (node data slot 69). O(n) in the control points.
    ///
    /// 1. The child gets the mask (+32), the rigidity (+36), the rho variable (+40), the scaling centre (+56), and the
    ///    code of the scaling centre (+64) of `g`.
    /// 2. The control points (+48): `n_control_points` and `control_point(i)` of the data of `g` are the functions of
    ///    the class, thus the child gets a copy of the array of the control g nodes of `g`.
    /// 3. The shape changer (+72) and the byte +80 of the update callout start at 0.
    ///
    /// The conic caches are the fields of the conic geometry of `g`. The copy geometry of the child reads them from
    /// its original, thus the child gets a copy of them, as the spline child of [`Self::split_spline_data`] does.
    pub(super) fn split_conic_data(&self, g: Id<GNode>) -> Box<super::conic::ConicGeometry> {
        let mut data = Box::new(self.conic(g).clone());
        data.in_update = false;
        data
    }

    /// `DCM2_geometry_base::set_type(FIXED_RADIUS_CIRCLE)` and `DCM2_g_node::set_degrees_of_freedom` (0x591230) of `g`.
    /// O(1).
    fn make_fixed_radius_circle(&mut self, g: Id<GNode>) {
        let kind = GeometryKind::FIXED_RADIUS_CIRCLE;
        self.geometry_mut(g).kind = kind;
        self.geometry_mut(g).type_bit = kind.type_bit();
        self.g_nodes[g].freedoms = kind.freedoms();
    }

    /// `DCM2_split_child_data::unsplit_set(parent)` (0x9af690) of the split child `child` of a set. O(m·b) in the
    /// members and their bonds.
    ///
    /// 1. If `parent` is not the parent of the child (the split data +24), the root of the parents of the child
    ///    (slot 48 until a node has no parent) and the root of `parent` must be the same node, else nothing occurs.
    /// 2. A frozen child (+140 is 1) with a free root of its parent freezes `parent` (`set_fixed_state(1)`).
    /// 3. Each bond of the child, from the head, moves to `parent` (`DCM2_h_node::move_to_g_node`).
    /// 4. The child leaves the children of its parent. Each child of the child (`child(k)` from the index 0) gets
    ///    `parent` as its parent (slot 4 of its split data) and goes to the index 0 of the children of `parent`.
    /// 5. Each member child at the head of the member list gets slot 253 (`DCM2_g_node::unsplit`) with its parent:
    ///    the plain `DCM2_split_child_data::unsplit` ([`Self::unsplit_child`]), which erases the member child.
    /// 6. Slot 21 of the child (`DCM2_set_g_node::erase`, 0x961d90): the member list is empty.
    ///
    /// # Panics
    ///
    /// For a frozen child, and for a member child that its `unsplit` does not erase (the loop of the original does not
    /// stop then).
    pub(super) fn unsplit_set(&mut self, child: Id<GNode>, parent: Id<GNode>) {
        let direct = self.split_nodes.parent[&child];
        if parent != direct && self.split_root(direct) != self.split_root(parent) {
            return;
        }
        if self.g_nodes[child].fixed == FixedState::FROZEN {
            not_ported("DCM2_split_child_data::unsplit_set of a frozen child", 0x9a_f690);
        }
        while let Some(h) = self.bond_lists[self.g_nodes[child].bonds].head() {
            self.move_bond_to_g_node(h, parent);
        }
        self.forget_split_child(child);
        for k in self.split_nodes.children.remove(&child).unwrap_or_default() {
            self.split_nodes.parent.insert(k, parent);
            self.split_nodes.children.entry(parent).or_default().insert(0, k);
        }
        let members = self.set_members_list(child);
        while let Some(m) = self.g_lists[members].head() {
            let member_parent = self.split_nodes.parent[&m];
            self.unsplit_child(m, member_parent);
            if self.g_nodes.contains(m) && self.my_set(m) == Some(child) {
                not_ported("unsplit_set with a member child that unsplit does not erase", 0x9a_f690);
            }
        }
        self.erase_set_split_child(child);
    }

    /// The root of the split parents of `g`: slot 48 (`parent`) until a node has no parent. O(d) in the depth.
    pub(super) fn split_root(&self, g: Id<GNode>) -> Id<GNode> {
        let mut x = g;
        while let Some(&parent) = self.split_nodes.parent.get(&x) {
            x = parent;
        }
        x
    }

    /// The split child `g` leaves the children of its parent, and the map of the parents. O(c) in the children.
    pub(super) fn forget_split_child(&mut self, g: Id<GNode>) {
        if let Some(parent) = self.split_nodes.parent.remove(&g)
            && let Some(children) = self.split_nodes.children.get_mut(&parent)
        {
            children.retain(|&x| x != g);
        }
    }

    /// `DCM2_set_g_node::erase()` (slot 21, 0x961d90) of the split child `g` of a set: the local types tables go first
    /// ([`Self::erase_local_tables`]). The direction alignment table and the passive repository have no state in the
    /// port. O(m) in the members.
    ///
    /// `remove_members_from_set` (0x72db10) calls `DCM2_g_node::remove_set` (0x5e73c0) of each member, which clears
    /// its set of the application. Then `DCM2_node_list::move_to_list` (0x730b20) moves each member, from the head,
    /// to the head of the list of `g`: the member list of a set child in `clean_up_nodes` holds only the originals
    /// that `restore_set_members` (0x95d290) put there, and they take the position of `g` in their sequence, as for an
    /// internal set. Then the base erase ([`Self::erase_plain_g_node`]) and the member list.
    pub(super) fn erase_set_split_child(&mut self, g: Id<GNode>) {
        self.erase_local_tables(g);
        let members = self.set_members_list(g);
        let list = self.g_nodes[g].links.list_field();
        for m in nodes_of(&self.g_nodes, &self.g_lists, members) {
            self.g_nodes[m].original_set = None;
            move_to_list(&mut self.g_nodes, &mut self.g_lists, m, list, None);
        }
        self.erase_plain_g_node(g);
        self.set_lists.remove(&members);
        self.g_lists.remove(members);
    }
}
