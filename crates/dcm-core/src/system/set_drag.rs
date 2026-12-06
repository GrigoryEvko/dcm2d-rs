//! The drag of a set g node (task C.1jc): the fixed rigid freedoms of a node and of a set (slot 90), the slot 95
//! `unmovable_without_dragged` of a set, and the helper geometries that the drag of a set makes in its member list.
//!
//! # The helpers of a dragged set
//!
//! A set has no geometry that a constraint can use. Thus the translation drag of a set makes internal members:
//!
//! 1. `make_trans_only_line` (0x4325c0) needs a directed member. With no angular member, `directed_node_in_set`
//!    (0x432170) makes a new internal line through (0, 0) with the direction (1, 0) in the member list.
//! 2. `set_drag_translate` (0x433e70) calls `make_drag_partner(POINT, true)` (0x432c20). For a set, the partner is a
//!    point outside the set, and a COINCIDENT joins it to a new internal point of the set (`make_point_in_set`,
//!    0x432070).
//!
//! The next `reset` erases these members as internal nodes with no application pointer.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::System;
use super::drag_partner::{D_PARTNER_BIT_19, D_PARTNER_BIT_20};
use super::drag_plan::DragData;
use super::nodes::{FixedState, GNode, Geometry};
use super::rigid_freedoms::{RigidFreedoms, rigid_type};
use super::set_node::SetKind;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list};
use crate::model::transform::Transform2d;

/// The drag status 5: an unmovable node that `set_drag_transform` moves.
const DRAG_STATUS_5: i32 = 5;

/// The drag status 6: the node has its drag transform.
const DRAG_STATUS_6: i32 = 6;

/// Bit 5 of the g node flag word +488, which `DCM2_set_g_node::set_drag_transform` (0x9641b0) sets on the members.
const G_FLAG_20: u32 = 0x20;

impl<F: Application> System<F> {
    /// Slot 90 of a g node (`fixed_rigid_freedoms(a1)`): the freedoms of the rigid body that the fixed parts of `g`
    /// remove. O(1) for a node, O(m) in the members of a set.
    ///
    /// - A set g node (`DCM2_set_g_node::fixed_rigid_freedoms`, 0x95c8d0, the same slot in each set class):
    ///   [`Self::set_fixed_rigid_freedoms`].
    /// - Each other node (`DCM2_g_node::fixed_rigid_freedoms`, 0x5e5520): [`Self::node_fixed_rigid_freedoms`].
    pub(crate) fn fixed_rigid_freedoms(&self, g: Id<GNode>, a1: bool) -> RigidFreedoms {
        if self.is_app_set(g) {
            self.set_fixed_rigid_freedoms(g, a1)
        } else {
            self.node_fixed_rigid_freedoms(g, a1)
        }
    }

    /// `DCM2_g_node::fixed_rigid_freedoms(a1)` (0x5e5520): the geometry of `g` (`DCM2_rigid_freedoms::add(geometry)`,
    /// [`Self::rigid_freedoms_add`]) if `g` counts as fixed, else no freedom. O(1), or O(m) through slot 95 of a set.
    ///
    /// - Without `a1`: `g` counts as fixed if slot 94 (`unmovable(null)`, [`Self::unmovable`]) gives `true`.
    /// - With `a1` and a node that is not dragged directly (`being_dragged_directly(false)`): a fixed node (+140 is
    ///   0) counts. A member of a set whose slot 95 ([`Self::unmovable_without_dragged`]) gives `true` also counts.
    /// - With `a1` and a node that is dragged directly: a node that [`Self::fixed_not_dragged`] accepts counts. Else
    ///   the slots 10 and 7 of its list give its set, and the node counts if slot 95 of the set gives `true`.
    pub(crate) fn node_fixed_rigid_freedoms(&self, g: Id<GNode>, a1: bool) -> RigidFreedoms {
        let mut rf = RigidFreedoms::new();
        let counts = if !a1 {
            self.unmovable(g)
        } else if !self.being_dragged_directly(g, false) {
            let graph = self.graph_node(g);
            self.g_nodes[g].fixed == FixedState::FIXED || (graph != g && self.unmovable_without_dragged(graph))
        } else if self.fixed_not_dragged(g) {
            true
        } else {
            self.my_set(g)
                .is_some_and(|set| set != g && self.unmovable_without_dragged(set))
        };
        if counts {
            self.rigid_freedoms_add(&mut rf, g);
        }
        rf
    }

    /// `DCM2_set_g_node::fixed_rigid_freedoms(a1)` (0x95c8d0). O(m) in the members.
    ///
    /// The geometry of the set itself ([`Self::rigid_freedoms_add`]) gives the freedoms in two cases: without `a1`
    /// or with a set that is not dragged directly, if the set is not free (+140 is 0 or 1, an unsigned compare), and
    /// with `a1` and a dragged set that [`Self::fixed_not_dragged`] accepts. Else each member, from the head of the
    /// member list, adds its slot 90 with the same `a1` (`DCM2_rigid_freedoms::add(freedoms)`, 0x92dae0). A change
    /// to a full body (the kind 4) stops the walk. A set with no member gives no freedom.
    pub(crate) fn set_fixed_rigid_freedoms(&self, set: Id<GNode>, a1: bool) -> RigidFreedoms {
        let mut rf = RigidFreedoms::new();
        let geometry = if !a1 || !self.being_dragged_directly(set, false) {
            u32::from_ne_bytes(self.g_nodes[set].fixed.0.to_ne_bytes()) <= 1
        } else {
            self.fixed_not_dragged(set)
        };
        if geometry {
            self.rigid_freedoms_add(&mut rf, set);
            return rf;
        }
        let (linear, angular) = (self.globals.resolutions.linear, self.globals.resolutions.angular);
        for m in self.set_members(set) {
            let member = self.fixed_rigid_freedoms(m, a1);
            if rf.add_freedoms(&member, linear, angular) && rf.kind == rigid_type::FULL {
                break;
            }
        }
        rf
    }

    /// `make_point_in_set(position, set, system)` (0x432070): a new internal `DCM2_point` at `position` with no
    /// application pointer. The g node constructor (a6 = 1) puts it at the head of the member list of the set, and
    /// the geometry takes the next creation number. Then `DCM2_g_node::initialise` (0x5fa9b0), the identity class
    /// +2508 + 1 (+144), and the concentric class +2512 + 1 (+152). `store_in_cache` has no positions cache in the
    /// port. O(1).
    fn make_point_in_set(&mut self, position: Vec2, set: Id<GNode>) -> Id<GNode> {
        let p = self.partition_of(set);
        let members = self.set_members_list(set);
        let point = self.new_internal_point_at(position, members);
        self.initialise_g_node(p, point);
        let plan = &mut self.partitions[p].plan;
        plan.identity_count += 1;
        plan.class_counts.0 += 1;
        let (identity, concentric) = (plan.identity_count, plan.class_counts.0);
        self.g_nodes[point].identity_class = identity;
        self.g_nodes[point].classes[1] = concentric;
        point
    }

    /// A new internal `DCM2_point` at `position` with no application pointer, at the head of `list`, with the next
    /// creation number: the point constructor and the g node constructor with a6 = 1. O(1).
    pub(super) fn new_internal_point_at(&mut self, position: Vec2, list: Id<NodeList<GNode>>) -> Id<GNode> {
        let mut geometry = Geometry::new(GeometryKind::POINT, AppPtr::NULL, true);
        geometry.internal = true;
        geometry.cached = Some(GeometryValue::Point { position });
        let bonds = self.bond_lists.insert(NodeList::new());
        let point = self.insert_g_node(geometry, bonds);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, point, Some(list), None);
        self.set_creation_number(point);
        point
    }

    /// `DCM2_g_node::make_drag_partner(POINT, true)` (0x432c20) of a set (the type bits 0x4000380). The result is the
    /// partner. O(1).
    ///
    /// 1. Not in a localised mode (`a_localised_solving_mode`, the modes 4 and 5): the position c is (0, 0), and
    ///    [`Self::make_point_in_set`] makes the point Q of the set at c (LABEL_26).
    /// 2. The partner P: a new internal point at c at the head of the unknown list (+56) of the partition, with the
    ///    next creation number (LABEL_6). Then slot 194 (`initialise`), `set_partner`, slot 86 (`fix`, the fixed
    ///    state 0), the depth (+272) of the set, and drag data with the drag type of the set (LABEL_7).
    /// 3. The cases 7 to 10 of the switch: `make_constraint(Q, P, COINCIDENT, +144, null, 0, null, 0, NOT_SPECIFIED,
    ///    3, 0)` (0x5f0ff0), the splittable state 2 of P, and the identity class (+144) and the concentric class
    ///    (+152) of Q for P. The COINCIDENT gets the drag construction bit, bit 19, slot 125, and bit 20 of +296.
    ///
    /// # Panics
    ///
    /// In a localised mode (the position from the boxes of the members and slot 184 of +3280, task B.5), and for a
    /// set with no drag data.
    pub(crate) fn make_set_drag_partner(&mut self, set: Id<GNode>) -> Id<GNode> {
        let p = self.partition_of(set);
        assert!(
            !matches!(self.partitions[p].mode, 4 | 5),
            "make_drag_partner (0x432c20) of a set in a localised mode comes with task B.5"
        );
        let drag_kind = self.g_nodes[set]
            .drag
            .expect("make_drag_partner (0x432c20) needs the drag data of the set")
            .kind;
        let centre = Vec2::ZERO;
        let point = self.make_point_in_set(centre, set);
        let (unknown, list) = (self.partitions[p].unknown, self.partitions[p].system_dimensions);
        let partner = self.new_internal_point_at(centre, unknown);
        self.initialise_g_node(p, partner);
        self.set_partner(set, Some(partner));
        self.set_fixed_state(partner, FixedState::FIXED, 0);
        self.g_nodes[partner].depth = self.g_nodes[set].depth;
        self.g_nodes[partner].drag.get_or_insert(DragData::NEW).kind = drag_kind;
        let coincident = self.make_unpruned_constraint(point, partner, ConstraintKind::COINCIDENT, list);
        self.set_splittable_state(partner, 2);
        self.g_nodes[partner].identity_class = self.g_nodes[point].identity_class;
        self.g_nodes[partner].classes[1] = self.g_nodes[point].classes[1];
        self.set_drag_construction(coincident);
        self.d_nodes[coincident].flags |= D_PARTNER_BIT_19 | D_PARTNER_BIT_20;
        partner
    }

    /// Slot 108 of a set g node (`set_drag_transform(type, T, value, a4)`). O(m) in the members.
    ///
    /// `DCM2_set_g_node::set_drag_transform` (0x9641b0) is the slot of the rigid set and of the uni- and the
    /// bi-scalable sets. `DCM2_scalable_set_g_node::set_drag_transform` (0x7311f0) calls it with `a4` true, and then
    /// only a scale drag with a value changes the radii of the set.
    ///
    /// 1. A set with drag data and a drag status other than 5 does not change.
    /// 2. A set that is not free (+140 is 0 or 1, an unsigned compare) with no fixed member (slot 87,
    ///    `contains_fixed`) gets slot 236 (`transform_geometry(T, false)`, [`Self::transform_geometry`]): its
    ///    members and itself move by T. The manager globals byte +33 is clear in the port, thus slot 238 does not run.
    /// 3. Else the drag partner gets T (`DCM2_geometry::set_transform_for_drag` writes the slot of the state) if the
    ///    byte +48 of the drag data is set or T is a translation (`am_i_translation_only`, manager globals +104).
    ///    The port does not keep the byte +48: the constructor of the drag data writes 1, and the port has no other
    ///    writer. For the drag types 0 and 9, the rotating line also gets T. `my_partial_resolve_node` (+464) is null
    ///    in the port.
    /// 4. An unmovable set (slot 94, [`Self::unmovable`]) gets the drag status 6.
    /// 5. With the byte +48 set, the test of the partner and the apply state (decompiled lines 162 thru 172) does not
    ///    give the status 6.
    /// 6. The fixed rigid freedoms of the set (slot 90 with `false`, [`Self::fixed_rigid_freedoms`]): for a position
    ///    or a line (the kinds 2 and 3), a copy of the geometry of the fixed member (+576) gets T. If the copy is not
    ///    identical to the member (`DCM2_geometry::identical`), the function returns.
    /// 7. Each member gets T in the slot of the state and bit 5 of +488. The geometry of the set gets T (its pattern
    ///    data +384 is null in the port, thus `pgm_transform_geometry_from_initial` does not run). Then the split
    ///    parent (slot 48, `parent`) of each member that has no set and is not fixed (+140 is not 0) gets
    ///    [`Self::set_forward_transform`] and bit 5 of +488. The set gets the drag status 6.
    ///
    /// # Panics
    ///
    /// For the scale drag of a scalable set (task K.5), and for the copy of a fixed member with a position or a line
    /// (task B.5).
    pub(crate) fn set_set_drag_transform(&mut self, set: Id<GNode>, kind: i32, t: &Transform2d, value: Option<f64>) {
        assert!(
            !(kind == 6 && value.is_some() && self.app_set_data(set).kind == SetKind::Scalable),
            "the scale drag of DCM2_scalable_set_g_node::set_drag_transform (0x7311f0) comes with task K.5"
        );
        if self.g_nodes[set].drag.is_some() && self.drag_status(set) != DRAG_STATUS_5 {
            return;
        }
        let not_free = u32::from_ne_bytes(self.g_nodes[set].fixed.0.to_ne_bytes()) <= 1;
        let contains_fixed = self.app_set_data(set).fixed_members > 0;
        if not_free && !contains_fixed {
            self.transform_geometry(set, t);
            return;
        }
        let k = self.globals.apply_state.slot();
        if let Some(partner) = self.drag_partner(set) {
            self.geometry_mut(partner).slots.slots[k] = *t;
        }
        if matches!(kind, 0 | 9)
            && let Some(line) = self.drag_rotating_line(set)
        {
            self.geometry_mut(line).slots.slots[k] = *t;
        }
        if self.unmovable(set) {
            self.set_drag_status(set, DRAG_STATUS_6);
            return;
        }
        let freedoms = self.fixed_rigid_freedoms(set, false);
        assert!(
            !matches!(freedoms.kind, rigid_type::POSITION | rigid_type::LINE),
            "the copy of the fixed member in DCM2_set_g_node::set_drag_transform (0x9641b0) comes with task B.5"
        );
        let members = self.set_members(set);
        for &m in &members {
            self.geometry_mut(m).slots.slots[k] = *t;
            self.g_nodes[m].flags |= G_FLAG_20;
        }
        self.geometry_mut(set).slots.slots[k] = *t;
        for &m in &members {
            let Some(parent) = self.split_parent(m) else {
                continue;
            };
            if self.my_set(parent).is_none() && self.g_nodes[parent].fixed != FixedState::FIXED {
                self.set_forward_transform(parent, t);
                self.g_nodes[parent].flags |= G_FLAG_20;
            }
        }
        self.set_drag_status(set, DRAG_STATUS_6);
    }

    /// `DCM2_set_g_node::unmovable_without_dragged()` (slot 95, 0x95d720, the same slot in each set class). O(m) in
    /// the members.
    ///
    /// 1. A set that is dragged directly gives `true` if [`Self::fixed_not_dragged`] accepts it. A set that is not
    ///    dragged directly gives `true` if its global fixed state is not 2.
    /// 2. A set with no fixed member (slot 87, `contains_fixed`: the count +568 is 0 or less) gives `false`.
    /// 3. Else each member that [`Self::fixed_not_dragged`] accepts, from the head of the member list, adds its geometry
    ///    to a `DCM2_rigid_freedoms` (`rigid_freedoms_add`). The result is `true` if the freedoms become a
    ///    full body (the kind 4).
    #[must_use]
    pub fn set_unmovable_without_dragged(&self, set: Id<GNode>) -> bool {
        if self.being_dragged_directly(set, false) {
            if self.fixed_not_dragged(set) {
                return true;
            }
        } else if self.global_fixed_state(set) != 2 {
            return true;
        }
        if self.app_set_data(set).fixed_members <= 0 {
            return false;
        }
        let mut rf = RigidFreedoms::new();
        for m in self.set_members(set) {
            if self.fixed_not_dragged(m) {
                self.rigid_freedoms_add(&mut rf, m);
                if rf.kind == rigid_type::FULL {
                    break;
                }
            }
        }
        rf.kind == rigid_type::FULL
    }

    /// `DCM2_g_node::unfix_set_translate(last, U)` (0x434bc0) of a set with the drag type 1. The result is 0, 1, or 2.
    /// O(b) in the bonds of the partner and of the translation-only line.
    ///
    /// C is the COINCIDENT of the partner ([`Self::drag_partner_bond`], also a resolved one), and B is the
    /// translation-only line bond (the walk of `trans_only_line_bond(true)`, inline in the original).
    ///
    /// 1. A resolved C gives 0. Else C goes (slot 21), and the graph node of its first bond (the set of the internal
    ///    point) goes to the head of `U`. With `last`, [`Self::add_minimum_constraint`] with the g node of the first
    ///    bond of C, and the result is 1. Without `last`, the step 3.
    /// 2. With no C, the DISTANCE of the partner. No DISTANCE: B that is not null and not resolved goes, the graph node
    ///    of its first bond and then the translation-only line go to the head of `U`, and the result is 2. Else 0. A
    ///    resolved DISTANCE gives 0. Else the DISTANCE goes, the graph node of its first bond goes to the head of `U`,
    ///    then the g node seed of the partner gets the set ([`Self::replace_depth_seed`]), and the step 3 follows.
    ///    `suspend_graph_depths` has no state in the port.
    /// 3. The partner goes to the head of `U`, and `g` has no partner (`set_partner(null)`). The result is 1 with B,
    ///    else 2.
    ///
    /// Measured with `gdb` in the `wide` model of the seed 8590: the first drag gives `last` and a COINCIDENT that is
    /// not resolved, thus the minimum DISTANCE.
    ///
    /// # Panics
    ///
    /// If `g` has no partner at the step 3, and where [`Self::add_minimum_constraint`] panics.
    pub fn unfix_set_translate(&mut self, g: Id<GNode>, last: bool, unknown: Id<NodeList<GNode>>) -> i32 {
        let coincident = self.drag_partner_bond(g, ConstraintKind::COINCIDENT);
        let line_bond = self.trans_only_line_bond(g, true);
        let release = |s: &mut Self, d: Id<super::nodes::DNode>| {
            let first = s.bonds[s.d_nodes[d].bonds[0]].g_node;
            let graph = s.graph_node(first);
            s.erase_between_fixed(d);
            move_to_list(&mut s.g_nodes, &mut s.g_lists, graph, Some(unknown), None);
            first
        };
        if let Some(d) = coincident {
            if self.d_resolved(d) {
                return 0;
            }
            let first = release(self, d);
            if last {
                self.add_minimum_constraint(g, first);
                return 1;
            }
        } else if let Some(d) = self.drag_partner_bond(g, ConstraintKind::DISTANCE) {
            if self.d_resolved(d) {
                return 0;
            }
            release(self, d);
            // 0x434d4b: `DCM2_depth_root_seed_list::replace(partner, set)` (`suspend_graph_depths` follows, which
            // acts only if `collection_of_partial_resolving_allowed`).
            let partner = self
                .drag_partner(g)
                .expect("unfix_set_translate (0x434bc0) needs the drag partner of the set");
            self.replace_depth_seed(self.partition_of(g), partner, g);
        } else {
            let Some(b) = line_bond.filter(|&b| !self.d_resolved(b)) else {
                return 0;
            };
            release(self, b);
            let line = self
                .drag_trans_only_line(g)
                .expect("a translation-only line bond has its line");
            move_to_list(&mut self.g_nodes, &mut self.g_lists, line, Some(unknown), None);
            return 2;
        }
        let partner = self
            .drag_partner(g)
            .expect("unfix_set_translate (0x434bc0) needs the drag partner of the set");
        move_to_list(&mut self.g_nodes, &mut self.g_lists, partner, Some(unknown), None);
        self.set_partner(g, None);
        if line_bond.is_some() { 1 } else { 2 }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::enums::GType;

    use super::*;
    use crate::model::list::nodes_of;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with one empty set of the type `kind` (app 1), and the set.
    fn empty_set(kind: GType) -> (System<TestApp>, Id<GNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Set(kind));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let set = s.add_g(AppPtr::from_addr(1)).expect("a set");
        (s, set)
    }

    #[test]
    fn a_free_empty_set_has_no_fixed_freedoms_and_a_frozen_rigid_set_is_a_full_body() {
        let (mut s, set) = empty_set(GType::Set);
        // A free set walks its members, and it has none.
        assert_eq!(s.fixed_rigid_freedoms(set, false).kind, rigid_type::NONE);
        assert!(!s.set_unmovable_without_dragged(set));
        // A frozen set that is not dragged gives the transform of its geometry, with the marker position.
        s.freeze(set);
        let rf = s.fixed_rigid_freedoms(set, true);
        assert_eq!(rf.kind, rigid_type::FULL);
        assert_eq!(rf.position, Vec2::new(-123.0, -456.0));
        assert!(rf.transform.is_some());
        // A dragged frozen set is not `fixed_not_dragged` (its state is 1), thus it walks its members again.
        s.init_drag(set, 1);
        s.set_drag_status(set, 5);
        assert_eq!(s.fixed_rigid_freedoms(set, true).kind, rigid_type::NONE);
    }

    #[test]
    fn the_directed_node_of_an_empty_set_is_a_new_free_line_in_the_set() {
        let (mut s, set) = empty_set(GType::Set);
        let counter = s.globals.geometry_counter;
        let line = s.directed_node(set, "a test");
        assert_eq!(s.set_members(set), [line]);
        assert_eq!(s.my_set(line), Some(set));
        let geometry = s.geometry(line);
        assert!(geometry.internal && geometry.app.is_null());
        assert_eq!(geometry.creation_number, counter + 1);
        assert_eq!(
            geometry.cached,
            Some(GeometryValue::Line {
                point: Vec2::ZERO,
                direction: Vec2::new(1.0, 0.0)
            })
        );
        assert_ne!(s.g_nodes[line].fixed, FixedState::FIXED);
        // The line is angular, thus the next call finds it.
        assert_eq!(s.directed_node(set, "a test"), line);
    }

    #[test]
    fn the_drag_partner_of_a_set_is_a_fixed_point_coincident_to_a_new_point_of_the_set() {
        let (mut s, set) = empty_set(GType::Set);
        let p = s.partition_of(set);
        s.init_drag(set, 1);
        s.set_drag_translate(set);
        let partner = s.drag_partner(set).expect("a point partner");
        let [point] = s.set_members(set)[..] else {
            panic!("one point in the set")
        };
        assert_eq!(s.geometry(point).kind, GeometryKind::POINT);
        assert_eq!(s.g_nodes[partner].fixed, FixedState::FIXED);
        assert_eq!(s.g_nodes[partner].identity_class, s.g_nodes[point].identity_class);
        assert_eq!(s.g_nodes[partner].classes[1], s.g_nodes[point].classes[1]);
        assert_eq!(s.g_nodes[partner].drag.map(|d| d.splittable), Some(0));
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unknown)[0], partner);
        let c = s
            .active_bonds(point)
            .into_iter()
            .map(|h| s.bonds[h].d_node)
            .find(|&d| s.d_nodes[d].kind == ConstraintKind::COINCIDENT)
            .expect("the COINCIDENT of the point and the partner");
        assert_eq!(s.other_node(s.d_nodes[c].bonds[0]), partner);
        assert_eq!(s.d_nodes[c].flags & 0x18_0000, 0x18_0000);
    }
}
