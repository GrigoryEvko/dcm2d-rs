//! The drag of an ellipse (task K.5): the rotating line (`make_rotating_line`, 0x4322c0, `drag_rotating_line`,
//! 0x42de40, and `rotating_line_bond`, 0x42fea0), `unfix_ellipse_translate` (0x434630), and `unfix_ellipse_rotate`
//! (0x434e20) (notes section 72).
//!
//! # The helpers of a dragged ellipse
//!
//! An ellipse has angular freedoms, thus `apply_drag` (0x433fe0) does not fix it:
//!
//! - The translation drag (type 1): step 2 of `prepare_for_resolve` gives the ellipse a translation-only line
//!   (refer to `drag_trans_only`). `set_drag_translate` (0x433e70) gives it a point partner at its centre and a
//!   CONCENTRIC to the partner (refer to `drag_partner`).
//! - The general drag (type 0): `set_drag_rotate` (0x433890) gives it the same point partner, and a rotating line: a
//!   fixed line with the direction of the major axis, with a PARALLEL to the ellipse.
//!
//! The compute moves the partner onto the centre of the ellipse at the target transform, and turns the two lines
//! onto the major axis (`set_drag_partner_transform`, 0x430220). The release goes in steps: first the CONCENTRIC of
//! the partner (with `last`, a concentric point and a minimum DISTANCE to the partner replace it), then the minimum
//! DISTANCE, and last the PARALLEL of the line. The next `reset` erases the helpers as internal nodes with no
//! application pointer (step 5 of `clean_up_nodes`).

use dcm_frustum::app::Application;

use super::System;
use super::drag_trans_only::DragLine;
use super::nodes::{DNode, GNode};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::{NodeList, move_to_list};

/// The bit of the d node flag word +296 that `trans_only_line_bond` and `rotating_line_bond` test: a PARALLEL with
/// this bit is not the bond of the line.
const D_FLAG_2: u32 = 2;

/// The type bits of the sets (`DCM2_set_g_node`).
const SET_TYPE_BITS: u32 = 0x0400_0380;

impl<F: Application> System<F> {
    /// `DCM2_g_node::drag_rotating_line()` (0x42de40): the rotating line of the drag data (+40), or `None` with no
    /// drag data. O(1).
    #[must_use]
    pub fn drag_rotating_line(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        self.g_nodes[g].drag.and_then(|d| d.rotating)
    }

    /// `DCM2_g_node::rotating_line_bond()` (0x42fea0): the first PARALLEL (+236 = 4) with bit 1 of +296 clear in the
    /// active bonds of the rotating line of `g` (the first n bonds of the list +168, with n the active count +16).
    /// O(b) in the bonds of the rotating line.
    #[must_use]
    pub fn rotating_line_bond(&self, g: Id<GNode>) -> Option<Id<DNode>> {
        let line = self.drag_rotating_line(g)?;
        self.active_bonds(line).into_iter().find_map(|h| {
            let d = self.bonds[h].d_node;
            (self.d_nodes[d].kind == ConstraintKind::PARALLEL && self.d_nodes[d].flags & D_FLAG_2 == 0).then_some(d)
        })
    }

    /// `DCM2_g_node::make_rotating_line(a1, a2)` (0x4322c0) for a node with no set: the rotating line of `g`, with
    /// the drag status 8 and the drag type 9, and its PARALLEL to `g` (refer to [`Self::make_drag_line`]). The result
    /// is the PARALLEL. O(1).
    ///
    /// The steps are the steps of `make_trans_only_line` (0x4325c0) after `fixed_set`, but the line gets no
    /// `DCM2_g_node::initialise`, only `DCM2_g_node::fix` (0x5f74f0).
    ///
    /// # Panics
    ///
    /// For a set (`directed_node_in_set`, task B.5), and where [`Self::make_drag_line`] panics.
    pub fn make_rotating_line(&mut self, g: Id<GNode>, a1: bool, a2: bool) -> Id<DNode> {
        assert!(
            self.geometry(g).type_bit & SET_TYPE_BITS == 0,
            "directed_node_in_set in make_rotating_line (0x4322c0) comes with task B.5"
        );
        self.make_drag_line(g, DragLine::Rotating, a1, a2)
    }

    /// `DCM2_g_node::unfix_ellipse_translate(last, U)` (0x434630). The result is 0, 1, or 2. O(b) in the bonds of the
    /// partner and of the translation-only line.
    ///
    /// B is the translation-only line bond (the walk of `trans_only_line_bond(true)`, inline in the original), read
    /// before the other steps.
    ///
    /// 1. A CONCENTRIC of the partner ([`Self::drag_partner_bond`]) that is not resolved goes (slot 21). With `last`:
    ///    [`Self::make_concentric_point`] of the g node E of its first bond (the ellipse), then
    ///    [`Self::add_minimum_constraint`] with that point, E goes to the head of `U`, and the result is 1. Without
    ///    `last`: the step 3 with E.
    /// 2. Else the DISTANCE of the partner (the minimum d node). No DISTANCE or a resolved DISTANCE: B that is not
    ///    null and not resolved goes, the g node of its first bond and then the translation-only line go to the head
    ///    of `U`, and the result is 2. Else the result is 0. A DISTANCE that is not resolved goes, and the step 3
    ///    runs with the g node of its first bond (the concentric point).
    /// 3. The node goes to the head of `U`, then the partner, and `g` has no partner (`set_partner(null)`). The result
    ///    is 1 with B, else 2.
    ///
    /// The DISTANCE path does not ask `is_renormalised` and `an_internal_equal_distance`, as
    /// `unfix_circle_position` (0x4344b0) does.
    ///
    /// # Panics
    ///
    /// If `g` has no partner at the step 3, and where [`Self::add_minimum_constraint`] panics.
    pub fn unfix_ellipse_translate(&mut self, g: Id<GNode>, last: bool, unknown: Id<NodeList<GNode>>) -> i32 {
        let line_bond = self.trans_only_line_bond(g, true);
        let node = if let Some(d) = self.unresolved_partner_bond(g, ConstraintKind::CONCENTRIC) {
            let ellipse = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            self.erase_between_fixed(d);
            if last {
                let list = self.partitions[self.partition_of(g)].system_dimensions;
                let point = self.make_concentric_point(ellipse, list);
                self.add_minimum_constraint(g, point);
                move_to_list(&mut self.g_nodes, &mut self.g_lists, ellipse, Some(unknown), None);
                return 1;
            }
            ellipse
        } else if let Some(d) = self.unresolved_partner_bond(g, ConstraintKind::DISTANCE) {
            let first = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            self.erase_between_fixed(d);
            first
        } else {
            let Some(b) = line_bond.filter(|&b| !self.d_resolved(b)) else {
                return 0;
            };
            let first = self.bonds[self.d_nodes[b].bonds[0]].g_node;
            self.erase_between_fixed(b);
            move_to_list(&mut self.g_nodes, &mut self.g_lists, first, Some(unknown), None);
            let line = self
                .drag_trans_only_line(g)
                .expect("a translation-only line bond has its line");
            move_to_list(&mut self.g_nodes, &mut self.g_lists, line, Some(unknown), None);
            return 2;
        };
        move_to_list(&mut self.g_nodes, &mut self.g_lists, node, Some(unknown), None);
        self.release_ellipse_partner(g, unknown);
        if line_bond.is_some() { 1 } else { 2 }
    }

    /// `DCM2_g_node::unfix_ellipse_rotate(last, U)` (0x434e20). The result is 0, 1, or 2. O(b) in the bonds of the
    /// partner and of the rotating line.
    ///
    /// R is [`Self::rotating_line_bond`] (inline in the original), read before the other steps.
    ///
    /// 1. A CONCENTRIC of the partner that is not resolved goes (slot 21), and the g node E of its first bond (the
    ///    ellipse) goes to the head of `U`. With `last`: [`Self::make_concentric_point`] of E and
    ///    [`Self::add_minimum_constraint`] with that point, and the result is 1. Without `last`: the step 3.
    /// 2. Else the DISTANCE of the partner. A DISTANCE that is not resolved goes, the g node of its first bond goes to
    ///    the head of `U`, and the step 3 follows. Else R that is not null and not resolved goes: the g node of its
    ///    first bond goes to the head of `U`, the rotating line gets the parallel class (+148) +2512 + 1 and goes to
    ///    the head of `U`, and the result is 2. Else the result is 0.
    /// 3. The partner goes to the head of `U`, and `g` has no partner (`set_partner(null)`). The result is 1 with R,
    ///    else 2.
    ///
    /// # Panics
    ///
    /// If `g` has no partner at the step 3, and where [`Self::add_minimum_constraint`] panics.
    pub fn unfix_ellipse_rotate(&mut self, g: Id<GNode>, last: bool, unknown: Id<NodeList<GNode>>) -> i32 {
        let line_bond = self.rotating_line_bond(g);
        if let Some(d) = self.unresolved_partner_bond(g, ConstraintKind::CONCENTRIC) {
            let ellipse = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            self.erase_between_fixed(d);
            move_to_list(&mut self.g_nodes, &mut self.g_lists, ellipse, Some(unknown), None);
            if last {
                let list = self.partitions[self.partition_of(g)].system_dimensions;
                let point = self.make_concentric_point(ellipse, list);
                self.add_minimum_constraint(g, point);
                return 1;
            }
        } else if let Some(d) = self.unresolved_partner_bond(g, ConstraintKind::DISTANCE) {
            let first = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            self.erase_between_fixed(d);
            move_to_list(&mut self.g_nodes, &mut self.g_lists, first, Some(unknown), None);
        } else {
            let Some(r) = line_bond.filter(|&r| !self.d_resolved(r)) else {
                return 0;
            };
            let first = self.bonds[self.d_nodes[r].bonds[0]].g_node;
            self.erase_between_fixed(r);
            move_to_list(&mut self.g_nodes, &mut self.g_lists, first, Some(unknown), None);
            let line = self.drag_rotating_line(g).expect("a rotating line bond has its line");
            let p = self.partition_of(g);
            self.partitions[p].plan.class_counts.0 += 1;
            self.g_nodes[line].classes[0] = self.partitions[p].plan.class_counts.0;
            move_to_list(&mut self.g_nodes, &mut self.g_lists, line, Some(unknown), None);
            return 2;
        }
        self.release_ellipse_partner(g, unknown);
        if line_bond.is_some() { 1 } else { 2 }
    }

    /// [`Self::drag_partner_bond`] of the type `kind`, if the resolve did not resolve it (`DCM2_s_node::resolved`,
    /// 0x9d6ff0). O(b) in the bonds of the partner.
    fn unresolved_partner_bond(&self, g: Id<GNode>, kind: ConstraintKind) -> Option<Id<DNode>> {
        self.drag_partner_bond(g, kind).filter(|&d| !self.d_resolved(d))
    }

    /// The last step of the two unfix functions of an ellipse: the partner goes to the head of `U` (slot 20), and `g`
    /// has no partner (`DCM2_drag_data::set_partner(null)`). O(1).
    fn release_ellipse_partner(&mut self, g: Id<GNode>, unknown: Id<NodeList<GNode>>) {
        let partner = self
            .drag_partner(g)
            .expect("the unfix of an ellipse (0x434630, 0x434e20) needs the drag partner of the ellipse");
        move_to_list(&mut self.g_nodes, &mut self.g_lists, partner, Some(unknown), None);
        self.set_partner(g, None);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::geometry::GeometryValue;
    use crate::model::kinds::GeometryKind;
    use crate::model::list::nodes_of;
    use crate::system::drag_plan::{DRAG_APPLIED, DRAG_GENERAL, DRAG_TRANSLATION};
    use crate::system::nodes::FixedState;
    use crate::system::test_app::{Shape, TestApp};
    use d3u::geom::Vec2;
    use dcm_types::AppPtr;

    /// The ellipse 9 of the CAD model of the seed 474 at the first drag, alone: the centre (−0.98…, 0.39…), the
    /// direction (0.70…, −0.71…), and the radii 0.70… and 0.34…. The ellipse has drag data with the type `kind` and
    /// the status 3.
    fn dragged_ellipse(kind: i32) -> (System<TestApp>, Id<GNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(
            9,
            Shape::Ellipse(
                [-0.981_744_946_734_849_6, 0.399_137_931_243_620_4],
                [0.702_690_014_202_198_6, -0.711_496_130_657_443_5],
                0.700_051_734_457_144_6,
                0.345_641_551_922_889_76,
            ),
        );
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let ellipse = s.add_g(AppPtr::from_addr(9)).expect("an ellipse");
        s.init_drag(ellipse, kind);
        s.set_drag_status(ellipse, DRAG_APPLIED);
        (s, ellipse)
    }

    /// The bits of the rotating line and of the partner that `gdb` reads at the return of `make_rotating_line` in the
    /// CAD model of the seed 474 (the classes 9 and 6 there): the line through the centre plus (4.35632246547·d)·L.
    #[test]
    fn set_drag_rotate_gives_an_ellipse_a_point_partner_and_a_rotating_line() {
        let (mut s, ellipse) = dragged_ellipse(DRAG_GENERAL);
        let p = s.partition_of(ellipse);
        let counter = s.globals.geometry_counter;
        s.set_drag_rotate(ellipse);
        assert_eq!(s.g_nodes[ellipse].fixed, FixedState::FREE);
        let partner = s.drag_partner(ellipse).expect("a point partner");
        let line = s.drag_rotating_line(ellipse).expect("a rotating line");
        assert_eq!(
            s.geometry(partner).cached,
            Some(GeometryValue::Point {
                position: Vec2::new(-0.981_744_946_734_849_6, 0.399_137_931_243_620_4)
            })
        );
        let Some(GeometryValue::Line { point, direction }) = s.geometry(line).cached else {
            panic!("the rotating line has a line value");
        };
        let d = Vec2::new(0.702_690_014_202_198_6, -0.711_496_130_657_443_5);
        assert_eq!(direction, d.normalised());
        let centre = Vec2::new(-0.981_744_946_734_849_6, 0.399_137_931_243_620_4);
        assert_eq!(
            point,
            centre + (direction * 4.356_322_465_47) * s.globals.resolutions.linear
        );
        assert_eq!(s.geometry(line).creation_number, counter + 2);
        let data = s.g_nodes[line].drag.expect("the drag data of the rotating line");
        assert_eq!((data.kind, data.status, data.splittable), (9, 8, 2));
        assert_eq!(s.g_nodes[line].fixed, FixedState::FIXED);
        // The rotating line is at the head of the unknown list, before the partner.
        let unknown = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unknown);
        assert_eq!(unknown[..2], [line, partner]);
        let bond = s
            .rotating_line_bond(ellipse)
            .expect("the PARALLEL of the rotating line");
        assert_eq!(s.d_nodes[bond].kind, ConstraintKind::PARALLEL);
        assert_ne!(
            s.d_nodes[bond].flags & super::super::drag_partner::D_DRAG_CONSTRUCTION,
            0
        );
        assert_eq!(s.bonds[s.d_nodes[bond].bonds[0]].g_node, ellipse);
        let concentric = s
            .drag_partner_bond(ellipse, ConstraintKind::CONCENTRIC)
            .expect("the CONCENTRIC of the partner");
        assert_eq!(s.bonds[s.d_nodes[concentric].bonds[0]].g_node, ellipse);
        // The case 3 of `make_drag_partner` gives the partner no splittable state.
        assert_eq!(s.g_nodes[partner].drag.map(|d| d.splittable), Some(0));
    }

    #[test]
    fn unfix_ellipse_rotate_releases_the_concentric_the_minimum_and_the_parallel() {
        let (mut s, ellipse) = dragged_ellipse(DRAG_GENERAL);
        let p = s.partition_of(ellipse);
        let unknown = s.partitions[p].unknown;
        s.set_drag_rotate(ellipse);
        let partner = s.drag_partner(ellipse).expect("a point partner");
        let line = s.drag_rotating_line(ellipse).expect("a rotating line");
        // The first call with `last`: a concentric point and a minimum DISTANCE replace the CONCENTRIC.
        assert_eq!(s.unfix_drag_freedom(ellipse, DRAG_GENERAL, true, unknown), 1);
        assert_eq!(s.drag_partner_bond(ellipse, ConstraintKind::CONCENTRIC), None);
        let minimum = s
            .drag_partner_bond(ellipse, ConstraintKind::DISTANCE)
            .expect("the minimum DISTANCE");
        assert!(s.is_a_minimum(minimum));
        let point = s.bonds[s.d_nodes[minimum].bonds[0]].g_node;
        assert_eq!(s.geometry(point).kind, GeometryKind::POINT);
        // The second call: the minimum DISTANCE goes, and the ellipse has no partner. The rotating line stays. A node
        // of the unknown list does not move (slot 20), thus the helpers go to the resolved list first.
        let resolved = s.partitions[p].resolved;
        for g in [partner, line] {
            move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(resolved), None);
        }
        let classes = s.partitions[p].plan.class_counts.0;
        assert_eq!(s.unfix_ellipse_rotate(ellipse, true, unknown), 1);
        assert_eq!(s.drag_partner(ellipse), None);
        assert!(!s.d_nodes.contains(minimum));
        assert_eq!(s.g_lists[unknown].head(), Some(partner));
        // The third call: the PARALLEL goes, and the rotating line gets a new parallel class.
        assert_eq!(s.unfix_ellipse_rotate(ellipse, true, unknown), 2);
        assert_eq!(s.rotating_line_bond(ellipse), None);
        assert_eq!(s.g_nodes[line].classes[0], classes + 1);
        assert_eq!(s.g_lists[unknown].head(), Some(line));
        assert_eq!(s.unfix_ellipse_rotate(ellipse, true, unknown), 0);
    }

    #[test]
    fn unfix_ellipse_translate_releases_the_partner_then_the_translation_only_line() {
        let (mut s, ellipse) = dragged_ellipse(DRAG_TRANSLATION);
        let p = s.partition_of(ellipse);
        let unknown = s.partitions[p].unknown;
        s.make_trans_only_line(ellipse, false, false)
            .expect("the PARALLEL of the translation-only line");
        s.apply_drag(ellipse, DRAG_TRANSLATION);
        assert_eq!(s.g_nodes[ellipse].fixed, FixedState::FREE);
        assert_eq!(s.g_nodes[ellipse].drag.map(|d| d.splittable), Some(2));
        let line = s.drag_trans_only_line(ellipse).expect("a translation-only line");
        assert!(s.drag_partner(ellipse).is_some());
        // Without `last`, the CONCENTRIC goes, and the ellipse has no partner. The line bond gives the result 1.
        assert_eq!(s.unfix_drag_freedom(ellipse, DRAG_TRANSLATION, false, unknown), 1);
        assert_eq!(s.drag_partner(ellipse), None);
        // The next call erases the PARALLEL of the translation-only line. A node of the unknown list does not move
        // (slot 20), thus the line goes to the resolved list first.
        let resolved = s.partitions[p].resolved;
        move_to_list(&mut s.g_nodes, &mut s.g_lists, line, Some(resolved), None);
        assert_eq!(s.unfix_ellipse_translate(ellipse, false, unknown), 2);
        assert_eq!(s.trans_only_line_bond(ellipse, true), None);
        assert_eq!(s.g_lists[unknown].head(), Some(line));
        assert_eq!(s.unfix_ellipse_translate(ellipse, false, unknown), 0);
    }

    #[test]
    fn the_reset_erases_the_helpers_of_an_ellipse() {
        let (mut s, ellipse) = dragged_ellipse(DRAG_GENERAL);
        let main = s.main;
        s.set_drag_rotate(ellipse);
        let partner = s.drag_partner(ellipse).expect("a point partner");
        let line = s.drag_rotating_line(ellipse).expect("a rotating line");
        s.reset_drag(ellipse, DRAG_GENERAL);
        assert!(s.active_bonds(line).is_empty() && s.active_bonds(partner).is_empty());
        s.reset_with(main, false, true, true, false);
        assert!(!s.g_nodes.contains(partner) && !s.g_nodes.contains(line));
        assert!(s.d_lists[s.partitions[main].system_dimensions].is_empty());
    }
}
