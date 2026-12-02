//! The radius drag (task K.5, part g): the drag type 2 (`DCM_DT_RADIUS`) of a circle (notes sections 6.7 and 72).
//!
//! # The path of `c8_radius_drag` (measured with `gdb`)
//!
//! COMSOL drags the radius of a circle with `DragCircleTransform`, which gives the type 2 and the target radius as
//! the drag value. The drag makes no drag partner. Then:
//!
//! 1. `prepare_drag` (0x436530) keeps the drag value, because `dragging_radius(2)` is true.
//! 2. The jiggle of `prepare_for_resolve` and the second jiggle of `resolve_geometries` add the jiggle offset to
//!    the radius of the circle (`then_offset_1(r + o − r)`).
//! 3. `apply_drag` (0x433fe0) calls [`System::set_drag_radius`]: a RADIUS r node with the value 0.0 and no
//!    application pointer joins the system radius list (+152) of the partition. Its radius bond is at the head of
//!    the list at circle +176. Then the flags 0x400000 and 0x800000 of circle +488.
//! 4. The resolve resolves the r node with the circle. Thus `unfix_radius_freedom` (0x42fa50) gives 0.
//! 5. The full compute: the jiggle gives the value r + o to `set_drag_transform` (0x430690), which writes it into the
//!    r node (`DCM2_r_node::set_value`, 0x93e830). The compute of the circle then applies the value of the r node.
//! 6. The incremental compute: `prepare_dragged_geometries_for_compute` gives the drag value (2.8, then 3.2 in the
//!    second drag, which uses the plan again) to the r node in the same way.
//!
//! The next `reset` erases the r node (`clean_up_nodes`, 0x640850).

use dcm_frustum::app::Application;

use super::nodes::{GNode, RNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list, nodes_of};
use dcm_types::AppPtr;

/// The drag type 2 (`DCM_DT_RADIUS`): COMSOL gives it for a circle (`DragCircleTransform`, notes section 6.7).
pub const DRAG_RADIUS: i32 = 2;

/// The bit of the g node flag word +488 that `set_drag_radius` (0x4329a0) sets.
pub const G_DRAG_RADIUS: u32 = 0x40_0000;

/// The bit of the g node flag word +488 that `apply_drag` (0x433fe0) sets after `set_drag_radius`, `set_drag_scale`,
/// and the `set_drag_position` of the type 8.
pub const G_DRAG_VALUE: u32 = 0x80_0000;

/// `DCM2_g_node::dragging_radius(type)` (0x42f270): `true` for the types 2, 3, 4, and 8. The compare is unsigned, thus a
/// negative type gives `false`.
#[must_use]
pub const fn dragging_radius(kind: i32) -> bool {
    matches!(kind, 2..=4 | 8)
}

/// `DCM2_g_node::drag_radius_type(type)` (0x42f2e0): the constraint type of the r node of a radius drag.
/// `MAJOR_RADIUS` for the type 3, `MINOR_RADIUS` for the type 4, else `RADIUS`.
#[must_use]
pub const fn drag_radius_type(kind: i32) -> ConstraintKind {
    match kind {
        3 => ConstraintKind::MAJOR_RADIUS,
        4 => ConstraintKind::MINOR_RADIUS,
        _ => ConstraintKind::RADIUS,
    }
}

impl<F: Application> System<F> {
    /// The system radius list (+152) of `p`. The port makes the list at its first use. O(1).
    pub fn system_radius_list(&mut self, p: Id<Partition>) -> Id<NodeList<RNode>> {
        if let Some(list) = self.partitions[p].system_radii {
            return list;
        }
        let list = self.r_lists.insert(NodeList::new());
        self.partitions[p].system_radii = Some(list);
        list
    }

    /// `DCM2_g_node::set_drag_radius(type)` (0x4329a0). The result is the new r node, or `None` for a node whose
    /// graph node has the geometry type 10. O(1).
    ///
    /// 1. A new `DCM2_dimension(drag_radius_type(type), 0.0, NON_RIGID)` is the internal source of a new r node at the
    ///    head of the system radius list (+152) of the partition, with a null application pointer
    ///    (`insert_r_node`). The radius bond goes to the head of the list at g node +176.
    /// 2. `DCM2_v_node::make_readout` (0xb853f0) is empty.
    /// 3. Slot 51 (`DCM2_r_node::initialise(false, true, false)`, 0x943780): the status steps of
    ///    `DCM2_v_node::initialise` (`initialise_r_node`), the dword +248 = 0, and `DCM2_r_node::activate(true)`
    ///    (0x943b30). The radius
    ///    bond of the port is active from its constructor, thus `DCM2_ap_node::activate` (0x61dab0) changes nothing,
    ///    and `count_dimension` of a RADIUS counts nothing. `update_type_classes(true)` (0x940350) acts only if the g
    ///    node has a type class and `modify_type_classes` is true (the internal freedoms), as slot 210 of a d node.
    ///    The port keeps no types tables.
    /// 4. The r node gets the drag construction bit (bit 1 of +248), and the g node gets the bit 0x400000 of +488.
    ///
    /// # Panics
    ///
    /// For the types 3 and 4 (an ellipse, task B.3).
    pub fn set_drag_radius(&mut self, g: Id<GNode>, kind: i32) -> Option<Id<RNode>> {
        if self.geometry(g).kind.0 == 10 {
            return None;
        }
        assert!(
            kind == DRAG_RADIUS,
            "set_drag_radius (0x4329a0) of the drag type {kind} (an ellipse) comes with task B.3"
        );
        let p = self.partition_of(g);
        let list = self.system_radius_list(p);
        let r = self.insert_r_node(list, AppPtr::NULL, g, drag_radius_type(kind), Some(0.0));
        self.initialise_r_node(r);
        self.r_nodes[r].drag_construction = true;
        self.g_nodes[g].flags |= G_DRAG_RADIUS;
        Some(r)
    }

    /// `DCM2_r_node::system(false)` (0x93de20): `true` if the r node is not in the radius list (+160) of its partition
    /// and not in the list +168, which the port does not have. O(1).
    #[must_use]
    pub fn r_system(&self, r: Id<RNode>) -> bool {
        let p = self.partition_of(self.r_nodes[r].g_node);
        self.r_nodes[r].links.list_field() != self.partitions[p].radii
    }

    /// `DCM2_s_node::resolved()` (0x9d6ff0) of an r node: the status of the state is 6 thru 15. O(1).
    #[must_use]
    pub fn r_resolved(&self, r: Id<RNode>) -> bool {
        let k = super::edit::status_slot(self.globals.apply_state.0);
        (6..=15).contains(&self.r_nodes[r].s_status[k])
    }

    /// `DCM2_g_node::drag_radius(t)` (0x42f820): the r node of a radius drag of `g` with the constraint type `t`. O(n·b)
    /// in the nodes of the walk and their bonds.
    ///
    /// The walk goes along the list at g node +176 from the head, also over the passive bonds. The result is the first
    /// r node that is a system r node (slot 129, [`Self::r_system`]), has no variable (+128), is not renormalised
    /// (slot 82), and has the type `t`. A renormalise r node of a split circle ([`Self::r_renormalised`]) does not
    /// count. `gdb` measured the `wide` model of the seed 10779: the internal RADIUS r node of an arc length is a
    /// system r node with a variable on the dragged circle. The function skips it and gives the r node of the drag.
    ///
    /// With no such r node (LABEL_3), a circle (the types 2 and 12) walks its active bonds (the count +16 of the list
    /// +168, read again after each slot 59 call) for an `EQUAL_RADIUS` (type 12) whose other end has slot 59
    /// (`position_only_partner`, [`Self::position_only_partner`]) equal to the node. That other end becomes the node,
    /// and the walk starts again with its list +176. An ellipse (the type 3) does the same with a d node of the type
    /// 44 for `t` 10, or of the type 45 for `t` 11. An ellipse with another `t`, the other geometry types, and a walk
    /// that finds no such bond give `None`.
    ///
    /// Measured with `gdb` (`cad_13417_30`): a circle with a fixed CONCENTRIC point has an internal `EQUAL_RADIUS` to
    /// its `DCM2_position_g_node`. The drag r node is on the position node, after the application r node.
    #[must_use]
    pub fn drag_radius(&self, g: Id<GNode>, t: ConstraintKind) -> Option<Id<RNode>> {
        let mut this = g;
        loop {
            if let Some(list) = self.g_nodes[this].radius_bonds {
                for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list) {
                    let r = self.radius_bonds[h].r_node;
                    let node = &self.r_nodes[r];
                    if self.r_system(r) && node.variable.is_none() && !self.r_renormalised(r) && node.kind == t {
                        return Some(r);
                    }
                }
            }
            let equal = match (self.geometry(this).kind, t.0) {
                (GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE, _) => ConstraintKind::EQUAL_RADIUS,
                (GeometryKind::ELLIPSE, 10) => ConstraintKind(44),
                (GeometryKind::ELLIPSE, 11) => ConstraintKind(45),
                _ => return None,
            };
            this = self.equal_radius_partner(this, equal)?;
        }
    }

    /// The walk of LABEL_3 in `drag_radius` (0x42f820): the other end of the first active bond of `g` with a d node of
    /// the type `equal` whose slot 59 (`position_only_partner`) is `g`. O(b) in the active bonds of `g`.
    ///
    /// The loop counts the bonds from the head of the list +168 up to the active count (+16). The original reads the
    /// count again only after a slot 59 call. Slot 59 does not change the count in the port, thus one read is
    /// sufficient.
    fn equal_radius_partner(&self, g: Id<GNode>, equal: ConstraintKind) -> Option<Id<GNode>> {
        let list = self.g_nodes[g].bonds;
        let mut next = self.bond_lists[list].head();
        let mut i = 0;
        while i < self.g_nodes[g].bond_counts.0[0] {
            let h = next?;
            if self.d_nodes[self.bonds[h].d_node].kind == equal {
                let other = self.bond_partner_g(h);
                if self.position_only_partner(other) == Some(g) {
                    return Some(other);
                }
            }
            next = self.bonds[h].links.next();
            i += 1;
        }
        None
    }

    /// `DCM2_g_node::unfix_radius_freedom(type, last, U)` (0x42fa50). The result is 0 or 2. O(n·b), as
    /// [`Self::drag_radius`].
    ///
    /// The r node of the drag ([`Self::drag_radius`] with [`drag_radius_type`]) that does not exist or that is
    /// resolved gives 0. Else:
    ///
    /// 1. `DCM2_hr_node::passify` (0x61e0d0) of its bond (+120, `passify_radius_bond`): the bond goes to the
    ///    tail of its list, and the active count decreases by 1.
    /// 2. Slot 20 (`move_to_list(U, null)`) of the graph node (`DCM2_g_node::graph_node`, the node itself in the port)
    ///    of the owner of the bond. The owner can be a `DCM2_position_g_node`, not `g`.
    /// 3. Slot 29 (`DCM2_r_node::set_status(11)`, 0x942a30) of the r node: the status 11 in the slot of the state.
    ///
    /// The result is 2. The arguments `type` 3 and 4 give the r node types 10 and 11, else 3.
    pub fn unfix_radius_freedom(&mut self, g: Id<GNode>, kind: i32, last: bool, unknown: Id<NodeList<GNode>>) -> i32 {
        let _ = last;
        let Some(r) = self.drag_radius(g, drag_radius_type(kind)) else {
            return 0;
        };
        if self.r_resolved(r) {
            return 0;
        }
        let bond = self.r_nodes[r].bond;
        self.passify_radius_bond(bond);
        let owner = self.radius_bonds[bond].g_node;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, owner, Some(unknown), None);
        let k = super::edit::status_slot(self.globals.apply_state.0);
        self.r_nodes[r].s_status[k] = 11;
        2
    }

    /// `DCM2_r_node::set_value(v)` (slot 166, 0x93e830). The result is `false` for an r node with a variable (+128)
    /// or with no internal source (an application r node). O(1).
    ///
    /// The value goes into the `DCM2_dimension` (its +16). Then slot 12 of the dimension data (`update_cache(true)`,
    /// 0x385740). Its alignment and rigidity reads call the frustum only with an application pointer (+24). The port
    /// does only the refresh of the cached value, which gets the value of the source. The rest of `update_cache`
    /// after the rigidity read is not read.
    pub fn set_r_value(&mut self, r: Id<RNode>, v: f64) -> bool {
        if self.r_nodes[r].variable.is_some() {
            return false;
        }
        let option_10430 = self.globals.options.flag(10430);
        let data = &mut self.r_nodes[r].data;
        let Some(source) = &mut data.internal_source else {
            return false;
        };
        *source = v;
        data.update_cached_value(true, option_10430, |_| {
            unreachable!("the dimension data of an internal source reads no application value")
        });
        true
    }

    /// `DCM2_v_node::reset_status()` (0xb861a0) of an r node: a not-consistent status (6 thru 9), the status 10, or the
    /// status 3 becomes 11. Then +216 becomes 0 if the state is 0, as [`Self::reset_d_status`]. O(1).
    pub fn reset_r_status(&mut self, r: Id<RNode>) {
        let k = super::edit::status_slot(self.globals.apply_state.0);
        let node = &mut self.r_nodes[r];
        if matches!(node.s_status[k], 3 | 6..=10) {
            node.s_status[k] = 11;
        }
        if k == 0 {
            node.status = 0;
        }
    }

    /// `DCM2_r_node_list::reset_status()` (0x72ed60) on the radius list (+160), the auto-dimension r list (+2920), and
    /// the system radius list (+152): [`Self::reset_r_status`] for each r node from the head. O(n).
    pub fn reset_r_statuses(&mut self, p: Id<Partition>) {
        let q = &self.partitions[p];
        for list in [q.radii, q.auto_radii, q.system_radii].into_iter().flatten() {
            for r in nodes_of(&self.r_nodes, &self.r_lists, list) {
                self.reset_r_status(r);
            }
        }
    }

    /// The erase of the system radius list (+152) in `clean_up_nodes` (0x640850): slot 21 (`DCM2_r_node::erase`,
    /// 0x9437e0) on the head until the list is empty. A system r node sends no `erased_node`. Slot 21 of a renormalise
    /// r node (0x9439f0) also takes its hren node out of the list of its radius freedom
    /// ([`Self::erase_renormalise_r_node`]). O(n).
    pub fn erase_system_radii(&mut self, p: Id<Partition>) {
        let Some(list) = self.partitions[p].system_radii else {
            return;
        };
        while let Some(r) = self.r_lists[list].head() {
            if self.r_renormalised(r) {
                self.erase_renormalise_r_node(r);
            } else {
                self.erase_r_node(r);
            }
        }
    }

    /// The radius part of `DCM2_g_node::set_drag_transform(type, T, value, a4)` (0x430690, LABEL_41) for the types 2
    /// thru 4 with a value. O(b), as [`Self::drag_radius`].
    ///
    /// The node gets only [`Self::mark_incremental`] (LABEL_48) in these conditions, in this order:
    ///
    /// 1. The r node of the drag exists, `set_value` (slot 166) gives `true`, and its radius bond is active (+52 is 0)
    ///    or slot 58 (`computing_object_type`) of the owner of the bond gives 1.
    /// 2. The node is in a set, has the type 12, or has a split parent (slot 48).
    ///
    /// Else the radius of the geometry changes to the value in the slot of the state: the r node type 3 reads slot 54
    /// (`circle_radius(true)`) and adds `value − radius` to the offset 1. The type 10 reads slot 57 and adds to the
    /// offset 1. The type 11 reads slot 58 and adds to the offset 2. `DCM2_geometry::transform` with the identity
    /// (LABEL_65) only reads the transform. Then `mark_incremental`.
    ///
    /// `set_value` writes the value also when the bond is passive: `unfix_radius_freedom` passifies the radius bond of
    /// an r node that the resolve did not resolve.
    pub fn set_drag_radius_value(&mut self, g: Id<GNode>, kind: i32, value: f64) {
        let t = drag_radius_type(kind);
        if let Some(r) = self.drag_radius(g, t)
            && self.set_r_value(r, value)
        {
            let bond = self.r_nodes[r].bond;
            if !self.radius_bonds[bond].passive || self.computing_object_type_1(self.radius_bonds[bond].g_node) {
                self.mark_incremental(g);
                return;
            }
        }
        if self.my_set(g).is_some()
            || self.geometry(g).kind == GeometryKind::FIXED_RADIUS_CIRCLE
            || self.split_parent(g).is_some()
        {
            self.mark_incremental(g);
            return;
        }
        match t.0 {
            10 => {
                let radius = self.ellipse_major_radius(g, true);
                self.then_offset_1(g, value - radius);
            }
            11 => {
                let radius = self.ellipse_minor_radius(g, true);
                self.then_offset_2(g, value - radius);
            }
            _ => {
                let view = self.bond_globals().view;
                let radius = self.bond_geometry(g).radius(&view);
                self.then_offset_1(g, value - radius);
            }
        }
        self.mark_incremental(g);
    }

    /// Slot 58 (`DCM2_g_node::computing_object_type`, 0x5e5380) of `g` is 1: the computing object (+304) is a
    /// scalable g node or a `DCM2_equal_dist_chain_g_node` (0x474ee0, not made in the port). O(k) in the chain of
    /// the computing objects.
    fn computing_object_type_1(&self, g: Id<GNode>) -> bool {
        self.lc_computing_object_type(g) == 1
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::enums::DType;

    /// The circle 2 at (0.05, 0) with the radius 2.4, and the radius 10 of the application on the circle 3. The
    /// application also has the point 4 and the CONCENTRIC 5, which the tests can add.
    fn system() -> (System<TestApp>, Id<GNode>, Id<GNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(2, Shape::Circle([0.05, 0.0], 2.4));
        app.shapes.insert(3, Shape::Circle([5.0, 0.0], 1.0));
        app.shapes.insert(4, Shape::Point([0.05, 0.0]));
        app.dimensions.insert(10, (DType::Radius, 1.5));
        app.dimensions.insert(5, (DType::Concentric, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let c = s.add_g(AppPtr::from_addr(2)).expect("a circle");
        let other = s.add_g(AppPtr::from_addr(3)).expect("a circle");
        (s, c, other)
    }

    #[test]
    fn the_radius_drag_types() {
        let radius: Vec<i32> = (-1..=10).filter(|&k| dragging_radius(k)).collect();
        assert_eq!(radius, [2, 3, 4, 8]);
        assert_eq!(drag_radius_type(2), ConstraintKind::RADIUS);
        assert_eq!(drag_radius_type(3), ConstraintKind::MAJOR_RADIUS);
        assert_eq!(drag_radius_type(4), ConstraintKind::MINOR_RADIUS);
        assert_eq!(drag_radius_type(8), ConstraintKind::RADIUS);
    }

    #[test]
    fn set_drag_radius_makes_a_system_r_node_with_the_value_0() {
        let (mut s, c, _) = system();
        let counter = s.globals.node_counter;
        let r = s.set_drag_radius(c, DRAG_RADIUS).expect("an r node");
        let p = s.partition_of(c);
        let list = s.partitions[p].system_radii.expect("a system radius list");
        assert_eq!(nodes_of(&s.r_nodes, &s.r_lists, list), [r]);
        assert_eq!(s.partitions[p].radii, None);
        let node = &s.r_nodes[r];
        assert_eq!(
            (node.kind, node.g_node, node.app),
            (ConstraintKind::RADIUS, c, AppPtr::NULL)
        );
        assert_eq!((node.data.internal_source, node.data.value()), (Some(0.0), 0.0));
        assert_eq!(node.creation_number, counter + 1);
        assert!(node.drag_construction && !node.data.has_app);
        assert_eq!(s.g_nodes[c].flags & G_DRAG_RADIUS, G_DRAG_RADIUS);
        assert_eq!(s.g_nodes[c].radius_bond_counts.0, [1, 1]);
        assert!(s.g_nodes[c].app_r_nodes.is_empty());
        assert!(s.r_system(r));
        assert_eq!(s.drag_radius(c, ConstraintKind::RADIUS), Some(r));
        assert_eq!(s.drag_radius(c, ConstraintKind::MAJOR_RADIUS), None);
    }

    #[test]
    fn drag_radius_ignores_an_application_r_node() {
        let (mut s, _, other) = system();
        let r = s.add_r(AppPtr::from_addr(10), other).expect("a radius");
        assert!(!s.r_system(r));
        assert_eq!(s.drag_radius(other, ConstraintKind::RADIUS), None);
        // An application r node has no internal source, thus `set_value` refuses it.
        assert!(!s.set_r_value(r, 2.0));
        assert_eq!(s.r_nodes[r].data.value(), 1.5);
    }

    #[test]
    fn drag_radius_ignores_an_r_node_with_a_variable() {
        let (mut s, c, other) = system();
        let first = s.set_drag_radius(c, DRAG_RADIUS).expect("an r node");
        let head = s.set_drag_radius(c, DRAG_RADIUS).expect("an r node");
        assert_eq!(s.drag_radius(c, ConstraintKind::RADIUS), Some(head));
        // The internal r node of an arc length has a variable (+128): the walk goes on to the next r node.
        s.r_nodes[head].variable = Some(other);
        assert_eq!(s.drag_radius(c, ConstraintKind::RADIUS), Some(first));
    }

    #[test]
    fn set_r_value_writes_the_source_and_the_cached_value() {
        let (mut s, c, _) = system();
        let r = s.set_drag_radius(c, DRAG_RADIUS).expect("an r node");
        assert!(s.set_r_value(r, 2.8));
        assert_eq!(
            (s.r_nodes[r].data.internal_source, s.r_nodes[r].data.value()),
            (Some(2.8), 2.8)
        );
        s.g_nodes[c].flags = 0;
        s.set_drag_radius_value(c, DRAG_RADIUS, 3.2);
        assert_eq!(s.r_nodes[r].data.value(), 3.2);
        assert_eq!(s.g_nodes[c].flags & crate::system::drag_compute::G_INCREMENTAL, 1);
    }

    #[test]
    fn unfix_radius_freedom_gives_0_for_a_resolved_r_node() {
        let (mut s, c, other) = system();
        let unknown = s.partitions[s.partition_of(c)].unknown;
        // No r node: 0.
        assert_eq!(s.unfix_radius_freedom(other, DRAG_RADIUS, true, unknown), 0);
        let r = s.set_drag_radius(c, DRAG_RADIUS).expect("an r node");
        let k = super::super::edit::status_slot(s.globals.apply_state.0);
        s.r_nodes[r].s_status[k] = 11;
        assert!(s.r_resolved(r));
        assert_eq!(s.unfix_radius_freedom(c, DRAG_RADIUS, true, unknown), 0);
    }

    /// The model of `cad_15739_30` (measured with `gdb`): an application r node and the r node of the drag on one
    /// circle. The drag bond is at the head with the active count 2. After the passify, it is at the tail with the
    /// count 1.
    #[test]
    fn unfix_radius_freedom_passifies_the_bond_of_an_unresolved_r_node() {
        let (mut s, _, c) = system();
        let p = s.partition_of(c);
        let unknown = s.partitions[p].unknown;
        let app_r = s.add_r(AppPtr::from_addr(10), c).expect("a radius");
        let r = s.set_drag_radius(c, DRAG_RADIUS).expect("an r node");
        let list = s.g_nodes[c].radius_bonds.expect("a radius bond list");
        let order = |s: &System<TestApp>| -> Vec<Id<RNode>> {
            nodes_of(&s.radius_bonds, &s.radius_bond_lists, list)
                .into_iter()
                .map(|h| s.radius_bonds[h].r_node)
                .collect()
        };
        assert_eq!((order(&s), s.g_nodes[c].radius_bond_counts.0), (vec![r, app_r], [2, 2]));
        assert_eq!(s.unfix_radius_freedom(c, DRAG_RADIUS, true, unknown), 2);
        assert_eq!((order(&s), s.g_nodes[c].radius_bond_counts.0), (vec![app_r, r], [1, 2]));
        assert!(s.radius_bonds[s.r_nodes[r].bond].passive);
        let k = super::super::edit::status_slot(s.globals.apply_state.0);
        assert_eq!(s.r_nodes[r].s_status[k], 11);
        assert_eq!(s.g_lists[unknown].head(), Some(c));
        // A passive drag bond: `set_value` writes the value, and the radius of the geometry changes.
        s.set_drag_radius_value(c, DRAG_RADIUS, 2.5);
        assert_eq!(s.r_nodes[r].data.value(), 2.5);
        let view = s.bond_globals().view;
        assert_eq!(s.bond_geometry(c).radius(&view), 2.5);
        // The erase of the passive bond keeps the active count of the application bond.
        s.erase_system_radii(p);
        assert_eq!((order(&s), s.g_nodes[c].radius_bond_counts.0), (vec![app_r], [1, 1]));
    }

    /// The model of `cad_13417_30`: a circle with a CONCENTRIC point and a split position child. The radius bonds are
    /// on the child, thus `drag_radius` of the circle walks the internal EQUAL_RADIUS to the child.
    #[test]
    fn drag_radius_walks_the_equal_radius_to_the_position_child() {
        let (mut s, c, _) = system();
        let point = s.add_g(AppPtr::from_addr(4)).expect("a point");
        s.add_d(AppPtr::from_addr(5), point, c).expect("a concentric");
        let app_r = s.add_r(AppPtr::from_addr(10), c).expect("a radius");
        let r = s.set_drag_radius(c, DRAG_RADIUS).expect("an r node");
        let p = s.partition_of(c);
        let (unknown, list) = (s.partitions[p].unknown, s.partitions[p].system_dimensions);
        let child = s.split_position(p, c, unknown, list, true);
        assert_eq!(s.radius_bonds[s.r_nodes[r].bond].g_node, child);
        assert_eq!(s.radius_bonds[s.r_nodes[app_r].bond].g_node, child);
        assert_eq!(s.drag_radius(c, ConstraintKind::RADIUS), Some(r));
        assert_eq!(s.drag_radius(child, ConstraintKind::RADIUS), Some(r));
        assert_eq!(s.drag_radius(c, ConstraintKind::MAJOR_RADIUS), None);
        // The passify acts on the list of the child, and the child goes to the head of `U`.
        assert_eq!(s.unfix_radius_freedom(c, DRAG_RADIUS, true, unknown), 2);
        assert_eq!(s.g_nodes[child].radius_bond_counts.0, [1, 2]);
        assert_eq!(s.g_lists[unknown].head(), Some(child));
    }

    #[test]
    fn reset_r_status_and_the_erase_of_the_system_radii() {
        let (mut s, c, _) = system();
        let r = s.set_drag_radius(c, DRAG_RADIUS).expect("an r node");
        let p = s.partition_of(c);
        let k = super::super::edit::status_slot(s.globals.apply_state.0);
        s.r_nodes[r].s_status[k] = 10;
        s.reset_r_statuses(p);
        assert_eq!(s.r_nodes[r].s_status[k], 11);
        s.erase_system_radii(p);
        assert!(!s.r_nodes.contains(r));
        assert_eq!(s.g_nodes[c].radius_bond_counts.0, [0, 0]);
        assert_eq!(s.drag_radius(c, ConstraintKind::RADIUS), None);
        // The erase of a system r node sends no `erased_node`.
        assert!(!s.app.take_log().iter().any(|line| line.starts_with("erased_node")));
    }
}
