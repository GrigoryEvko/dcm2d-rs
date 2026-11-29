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
use crate::model::list::{NodeList, nodes_of};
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

    /// `DCM2_g_node::drag_radius(t)` (0x42f820): the r node of a radius drag of `g` with the constraint type `t`. O(b)
    /// in the radius bonds of `g`, plus the active bonds of a circle with no such r node.
    ///
    /// The walk goes along the list at g node +176 from the head. The result is the first r node that is a system r
    /// node (slot 129, [`Self::r_system`]), has no variable (+128), is not renormalised (slot 82), and has the type
    /// `t`. The r nodes of the port have no variable. A renormalise r node of a split circle
    /// ([`Self::r_renormalised`]) does not count.
    ///
    /// With no such r node (LABEL_3), a circle (the types 2 and 12) walks its active bonds for an `EQUAL_RADIUS`, and
    /// an ellipse (the type 3) walks them for a d node of the type 44 with `t` 10, or of the type 45 with `t` 11. An
    /// ellipse with another `t`, and the other geometry types, give `None`.
    ///
    /// # Panics
    ///
    /// For a circle with an active `EQUAL_RADIUS` bond and for an ellipse with an active bond of the type 44 or 45:
    /// the walk to the other end of the bond (slot 59 of that node) comes with task K.5.
    #[must_use]
    pub fn drag_radius(&self, g: Id<GNode>, t: ConstraintKind) -> Option<Id<RNode>> {
        if let Some(list) = self.g_nodes[g].radius_bonds {
            for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list) {
                let r = self.radius_bonds[h].r_node;
                if self.r_system(r) && !self.r_renormalised(r) && self.r_nodes[r].kind == t {
                    return Some(r);
                }
            }
        }
        match self.geometry(g).kind {
            GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => {
                let equal = self
                    .active_bonds(g)
                    .into_iter()
                    .any(|h| self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::EQUAL_RADIUS);
                assert!(
                    !equal,
                    "the walk of drag_radius (0x42f820) through an EQUAL_RADIUS comes with task K.5"
                );
                None
            }
            GeometryKind::ELLIPSE => {
                let equal = match t.0 {
                    10 => ConstraintKind(44),
                    11 => ConstraintKind(45),
                    _ => return None,
                };
                let found = self
                    .active_bonds(g)
                    .into_iter()
                    .any(|h| self.d_nodes[self.bonds[h].d_node].kind == equal);
                assert!(
                    !found,
                    "the walk of drag_radius (0x42f820) of an ellipse through an equal radius of the type {} comes \
                     with task K.5",
                    equal.0
                );
                None
            }
            _ => None,
        }
    }

    /// `DCM2_g_node::unfix_radius_freedom(type, last, U)` (0x42fa50). The result is 0 or 2. O(b), as
    /// [`Self::drag_radius`].
    ///
    /// The r node of the drag ([`Self::drag_radius`] with [`drag_radius_type`]) that does not exist or that is
    /// resolved gives 0. Else `DCM2_hr_node::passify` of its bond, slot 20 (`move_to_list(U)`) of the graph node of the
    /// bond, slot 29 (`set_status(11)`) of the r node, and the result 2.
    ///
    /// # Panics
    ///
    /// For an r node that is not resolved: the passive radius bonds come with task K.5.
    pub fn unfix_radius_freedom(&mut self, g: Id<GNode>, kind: i32, last: bool, unknown: Id<NodeList<GNode>>) -> i32 {
        let _ = (last, unknown);
        let Some(r) = self.drag_radius(g, drag_radius_type(kind)) else {
            return 0;
        };
        assert!(
            self.r_resolved(r),
            "the passify of the radius bond in unfix_radius_freedom (0x42fa50) comes with task K.5"
        );
        0
    }

    /// `DCM2_r_node::set_value(v)` (slot 166, 0x93e830). The result is `false` for an r node with a variable (+128,
    /// none in the port) or with no internal source (an application r node). O(1).
    ///
    /// The value goes into the `DCM2_dimension` (its +16). Then slot 12 of the dimension data (`update_cache(true)`,
    /// 0x385740). Its alignment and rigidity reads call the frustum only with an application pointer (+24). The port
    /// does only the refresh of the cached value, which gets the value of the source. The rest of `update_cache`
    /// after the rigidity read is not read.
    pub fn set_r_value(&mut self, r: Id<RNode>, v: f64) -> bool {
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

    /// `DCM2_r_node_list::reset_status()` (0x72ed60) on the radius list (+160) and then the system radius list (+152):
    /// [`Self::reset_r_status`] for each r node from the head. O(n).
    pub fn reset_r_statuses(&mut self, p: Id<Partition>) {
        for list in [self.partitions[p].radii, self.partitions[p].system_radii]
            .into_iter()
            .flatten()
        {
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
    /// If the r node of the drag exists, `set_value` gives `true`, and its radius bond is active (+52 is 0), the node
    /// gets [`Self::mark_incremental`]. A radius bond of the port is always active, thus the test of
    /// `computing_object_type` does not run. A node in a set or of the type 12 also gets only `mark_incremental`.
    ///
    /// # Panics
    ///
    /// For a node with no r node of the drag: the change of the radius of the geometry (`then_offset_1` and
    /// `DCM2_geometry::transform` with the identity) comes with task K.5.
    pub fn set_drag_radius_value(&mut self, g: Id<GNode>, kind: i32, value: f64) {
        if let Some(r) = self.drag_radius(g, drag_radius_type(kind))
            && self.set_r_value(r, value)
        {
            self.mark_incremental(g);
            return;
        }
        assert!(
            self.my_set(g).is_some() || self.geometry(g).kind == GeometryKind::FIXED_RADIUS_CIRCLE,
            "the radius change of a geometry with no drag r node in set_drag_transform (0x430690) comes with task K.5"
        );
        self.mark_incremental(g);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::enums::DType;

    /// The circle 2 at (0.05, 0) with the radius 2.4, and the radius 10 of the application on the circle 3.
    fn system() -> (System<TestApp>, Id<GNode>, Id<GNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(2, Shape::Circle([0.05, 0.0], 2.4));
        app.shapes.insert(3, Shape::Circle([5.0, 0.0], 1.0));
        app.dimensions.insert(10, (DType::Radius, 1.5));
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

    #[test]
    #[should_panic(expected = "the passify of the radius bond in unfix_radius_freedom (0x42fa50)")]
    fn unfix_radius_freedom_of_an_unresolved_r_node_stops() {
        let (mut s, c, _) = system();
        let unknown = s.partitions[s.partition_of(c)].unknown;
        s.set_drag_radius(c, DRAG_RADIUS).expect("an r node");
        s.unfix_radius_freedom(c, DRAG_RADIUS, true, unknown);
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
