//! The translation drag of a line (task K.5): `DCM2_g_node::make_trans_only_line` (0x4325c0),
//! `set_drag_translate` (0x433e70), the translation-only line bond (0x42fe00 and 0x412c30), and
//! `unfix_line_translate` (0xb41a90) (notes section 72).
//!
//! # The helpers of a translated line
//!
//! A drag of the type 1 (`DCM_DT_TRANSLATION`) of a line that is not fixed gets two internal fixed helpers:
//!
//! 1. Step 2 of `prepare_for_resolve` (`DCM2_g_node::prepare_drag`, 0x432920) makes the translation-only line: a line
//!    with the direction of the dragged line, at the head of the unknown list, with the drag status 7. A PARALLEL
//!    in the system dimension list (+144) joins the dragged line to it. Thus the line keeps its direction.
//! 2. `apply_drag` (0x433fe0) calls `set_drag_translate`, which gives the line a point partner at its base point plus
//!    its unit direction. A COINCIDENT joins the line to the partner. The line itself stays free.
//!
//! `unfix_line_translate` then releases the helpers in steps: first the COINCIDENT of the partner, then the PARALLEL
//! of the translation-only line. The compute moves the partner along the normal of the line
//! (`set_drag_partner_transform`, 0x430220) and turns the translation-only line onto the line. The next `reset`
//! erases the two helpers as internal nodes with no application pointer (step 5 of `clean_up_nodes`).

use std::collections::HashSet;

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::System;
use super::drag_plan::DragData;
use super::nodes::{DNode, FixedState, GNode, Geometry};
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list, nodes_of};
use crate::model::view::ApplyState;

/// The factor of the offset of the translation-only line from the dragged line (the double at the call of
/// `operator*` in 0x4325c0).
const TRANS_ONLY_OFFSET: f64 = 4.356_322_465_47;

/// The type bits of the sets (`DCM2_set_g_node`).
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// The drag status 7 of a translation-only line.
const DRAG_STATUS_7: i32 = 7;

/// The drag status 8 of a rotating line.
const DRAG_STATUS_8: i32 = 8;

/// The drag type 9 that `make_rotating_line` (0x4322c0) writes into the drag data of a rotating line.
const DRAG_TYPE_9: i32 = 9;

/// The helper line of [`System::make_drag_line`].
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum DragLine {
    /// The translation-only line (drag data +24, `make_trans_only_line`, 0x4325c0)
    TransOnly,
    /// The rotating line (drag data +40, `make_rotating_line`, 0x4322c0)
    Rotating,
}

/// The splittable state 2 of the helpers.
const SPLITTABLE_2: i32 = 2;

/// The bond type 3 of `fixed_set` in `make_trans_only_line`: bit 3 of the property bits (+284) of a d node.
const BOND_TYPE_3: u32 = 3;

/// The alignment `DCM_ALIGNMENT_NOT_SPECIFIED`.
const NOT_SPECIFIED: i32 = 0;

impl<F: Application> System<F> {
    /// `DCM2_g_node::drag_trans_only_line()` (0x42de20): the translation-only line of the drag data (+24), or `None`
    /// with no drag data. O(1).
    #[must_use]
    pub fn drag_trans_only_line(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        self.g_nodes[g].drag.and_then(|d| d.trans_only)
    }

    /// `DCM2_g_node::trans_only_line_bond(a1)` (0x42fe00): the first PARALLEL (+236 = 4) with bit 1 of +296 clear on
    /// the bond list of the translation-only line of `g`, from the head. With `a1`, a passive bond (+52) stops the
    /// walk with `None`. Without `a1`, the walk reads each bond. O(b) in the bonds of the translation-only line.
    #[must_use]
    pub fn trans_only_line_bond(&self, g: Id<GNode>, a1: bool) -> Option<Id<DNode>> {
        let line = self.drag_trans_only_line(g)?;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[line].bonds) {
            if a1 && self.bonds[h].passive {
                return None;
            }
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind == ConstraintKind::PARALLEL && self.d_nodes[d].flags & 2 == 0 {
                return Some(d);
            }
        }
        None
    }

    /// `DCM2_d_node::a_trans_only_line_bond()` (0x412c30): `true` if the g node g1 of the first bond of `d` is
    /// dragged directly (`being_dragged_directly(false)`) and `d` is its translation-only line bond
    /// (`trans_only_line_bond(true)`). The second test of the original reads the original set of g1
    /// (`my_original_set`, 0x5e3d20), which is null in a partition with no set. O(b), as
    /// [`Self::trans_only_line_bond`].
    #[must_use]
    pub fn a_trans_only_line_bond(&self, d: Id<DNode>) -> bool {
        let g1 = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        self.being_dragged_directly(g1, false) && self.trans_only_line_bond(g1, true) == Some(d)
    }

    /// `DCM2_g_node::fixed_set(along, true)` (0x5fffe0) with `fixed_in_set(…, true, from)` (0x5ff2b0): the node if it
    /// is fixed (+140 is 0), else the first fixed node through the active bonds whose d node has bit `along` of the
    /// property bits (+284) or bit 0 of +296 (an identity). O(n + b) in the nodes of the walk.
    ///
    /// The form with `false` (bit `along` only) is `fixed_set_along` of the sets.
    #[must_use]
    pub fn fixed_set_with_identities(&self, g: Id<GNode>, along: u32) -> Option<Id<GNode>> {
        if self.g_nodes[g].fixed == FixedState::FIXED {
            return Some(g);
        }
        let mut flagged = HashSet::from([g]);
        self.active_bonds(g).into_iter().find_map(|h| {
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            self.identity_or_along(self.bonds[h].d_node, along)
                .then(|| self.fixed_in_set_with_identities(self.bonds[pair].g_node, along, &mut flagged, pair))
                .flatten()
        })
    }

    /// The test of the bonds of [`Self::fixed_set_with_identities`]: bit `along` of +284 or bit 0 of +296. O(1).
    fn identity_or_along(&self, d: Id<DNode>, along: u32) -> bool {
        let node = &self.d_nodes[d];
        (node.properties >> along) & 1 != 0 || node.flags & 1 != 0
    }

    /// `fixed_in_set(g, along, flag, true, from)` (0x5ff2b0): `g` if it is fixed, else the first fixed node through
    /// the active bonds of `g` other than `from` that pass [`Self::identity_or_along`]. A flagged node gives `None`.
    /// O(n + b) in the nodes of the walk.
    fn fixed_in_set_with_identities(
        &self,
        g: Id<GNode>,
        along: u32,
        flagged: &mut HashSet<Id<GNode>>,
        from: Id<super::nodes::Bond>,
    ) -> Option<Id<GNode>> {
        if flagged.contains(&g) {
            return None;
        }
        if self.g_nodes[g].fixed == FixedState::FIXED {
            return Some(g);
        }
        flagged.insert(g);
        for h in self.active_bonds(g) {
            if h == from || !self.identity_or_along(self.bonds[h].d_node, along) {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            if let Some(fixed) = self.fixed_in_set_with_identities(self.bonds[pair].g_node, along, flagged, pair) {
                return Some(fixed);
            }
        }
        None
    }

    /// `DCM2_g_node::make_trans_only_line(a1, a2)` (0x4325c0) with `a2` false: the translation-only line of the
    /// dragged node `g`. The result is the new PARALLEL, or `None`. O(n + b) in the walk of `fixed_set`.
    ///
    /// 1. The directed node N ([`Self::directed_node`]): a member of a set, or `g`.
    /// 2. `fixed_set(3, true)` of N ([`Self::fixed_set_with_identities`]). A result that is not null goes into the
    ///    drag data of `g` (+32), and the function stops with `None`. For a free node, the result is null if no fixed
    ///    node is in the walk.
    /// 3. [`Self::make_drag_line`] makes the line of N, with the drag status 7 and the drag type 1, and its PARALLEL
    ///    to N. A line and an ellipse take this path. The line of an ellipse has the direction of the major axis.
    ///
    /// # Panics
    ///
    /// For `a2` (the pruned `make_constraint`), and for a new PARALLEL that counts as alignment specified
    /// (`process_new_constraint`, task B.4). For a parametric curve (the types 4 to 6) with no fixed set: the drag of
    /// a parametric curve comes with task B.3.
    pub fn make_trans_only_line(&mut self, g: Id<GNode>, a1: bool, a2: bool) -> Option<Id<DNode>> {
        let node = self.directed_node(g, "make_trans_only_line (0x4325c0)");
        if let Some(set) = self.fixed_set_with_identities(node, BOND_TYPE_3) {
            if let Some(data) = &mut self.g_nodes[g].drag {
                data.fixed_set = Some(set);
            }
            return None;
        }
        let kind = self.geometry(node).kind.0;
        assert!(
            !(4..=6).contains(&kind),
            "the translation-only line of the parametric geometry type {kind} in make_trans_only_line (0x4325c0) \
             comes with task B.3"
        );
        Some(self.make_drag_line(g, node, DragLine::TransOnly, a1, a2))
    }

    /// The directed node of the dragged node `g` in `make_trans_only_line` (0x4325c0) and `make_rotating_line`
    /// (0x4322c0): for a set (the type bits 0x4000380 of +28), the static `directed_node_in_set(set, &g)`
    /// (0x432170), else `g`. O(m) in the members of a set.
    ///
    /// `directed_node_in_set` gives the first member of the member list of the set (slot 26, from the head) that is an
    /// angular geometry ([`Self::directed_node_in_set`]). With no such member, it makes a new internal line in the
    /// member list ([`Self::make_directed_line_in_set`]). Measured with `gdb` in the `wide` model 197 (task C.1iz):
    /// a uni-scalable set (the type 8) with no member takes that path (0x43227c).
    ///
    /// `caller` names the caller in the messages of the panics.
    pub fn directed_node(&mut self, g: Id<GNode>, caller: &str) -> Id<GNode> {
        let _ = caller;
        if self.geometry(g).type_bit & SET_TYPE_BITS == 0 {
            return g;
        }
        match self.directed_node_in_set(g) {
            Some(member) => member,
            None => self.make_directed_line_in_set(g),
        }
    }

    /// The walk of `directed_node_in_set` (0x432170): the first member of the member list of the set (slot 26, from
    /// the head) that is an angular geometry (`an_angular_geometry(false)`, the bit of the type in 0x3D007A). O(m) in
    /// the members.
    #[must_use]
    pub fn directed_node_in_set(&self, set: Id<GNode>) -> Option<Id<GNode>> {
        self.set_members(set).into_iter().find(|&m| self.an_angular_geometry(m))
    }

    /// The new line of `directed_node_in_set` (0x432170) for a set with no angular member: a new internal `DCM2_line`
    /// (0x5c9c10) through (0, 0) with the direction (1, 0), with no application pointer. The g node constructor
    /// (a6 = 1) puts it at the head of the member list of the set (slot 26), and the geometry takes the next creation
    /// number. Then `DCM2_g_node::initialise` (0x5fa9b0) and `store_in_cache`, which has no positions cache in the
    /// port. The line is not fixed. The next `reset` erases it as an internal node with no application pointer. O(1).
    pub fn make_directed_line_in_set(&mut self, set: Id<GNode>) -> Id<GNode> {
        self.assert_no_positions_cache("store_in_cache of make_directed_line_in_set");
        let p = self.partition_of(set);
        let members = self.set_members_list(set);
        let mut geometry = Geometry::new(GeometryKind::LINE, AppPtr::NULL, true);
        geometry.internal = true;
        geometry.cached = Some(GeometryValue::Line {
            point: d3u::geom::Vec2::ZERO,
            direction: d3u::geom::Vec2::new(1.0, 0.0),
        });
        let bonds = self.bond_lists.insert(NodeList::new());
        let line = self.insert_g_node(geometry, bonds);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, line, Some(members), None);
        self.set_creation_number(line);
        self.initialise_g_node(p, line);
        line
    }

    /// The common steps of `make_trans_only_line` (0x4325c0) and `make_rotating_line` (0x4322c0) for the dragged node
    /// `owner` and its directed node `g` (`owner` itself, or the node of `directed_node_in_set` for a set): the helper
    /// line and its PARALLEL to `g`. The drag data of `owner` gets the line, and the partition of `owner` gets the
    /// line and the PARALLEL. The result is the PARALLEL. O(1).
    ///
    /// 1. The point q = v + (4.35632246547·d)·L, with v slot 169 (`value(false)`), d slot 172 (`direction(false,
    ///    true)`), and L the linear resolution (manager globals +88). For an ellipse, v is the centre and d the
    ///    direction of the major axis. A new internal `DCM2_line` (0x5c9c10) through q with the direction d, with no
    ///    application pointer. The g node constructor (a6 = 1) puts it at the head of the unknown list (+56), and the
    ///    geometry takes the next creation number.
    /// 2. The translation-only line gets `DCM2_g_node::initialise` (0x5fa9b0) and slot 86 (`fix`). The rotating line
    ///    gets only `DCM2_g_node::fix` (0x5f74f0). The two calls write the fixed state 0.
    /// 3. New drag data with the splittable state 2. The translation-only line gets the drag status 7 and the drag
    ///    type 1, the rotating line the drag status 8 and the drag type 9. The graph depth (+448) of `g` is −1 in the
    ///    port, thus `set_graph_depth` does not run. `store_in_cache` has no positions cache in the port.
    /// 4. The drag data of `owner` gets the line (+24 or +40). Then `make_constraint(g, line, PARALLEL, +144, null, 0,
    ///    null, a2, NOT_SPECIFIED, 3, 0)` (0x5f0ff0) and the bit 0x200 of the v node flag word +228, which has no
    ///    state in the port (only the constraint loops read it). The initialise of the d node calls slot 258
    ///    (`set_alignment`).
    /// 5. With `a1`, the line gets the identity class +2508 + 1 and the parallel class of `g` (+148).
    ///
    /// # Panics
    ///
    /// For `a2` (the pruned `make_constraint`, task K.5), and for a new PARALLEL that counts as alignment specified
    /// (`process_new_constraint`, task B.4).
    pub fn make_drag_line(&mut self, owner: Id<GNode>, g: Id<GNode>, which: DragLine, a1: bool, a2: bool) -> Id<DNode> {
        self.assert_no_positions_cache("store_in_cache of make_drag_line");
        assert!(
            !a2,
            "make_trans_only_line (0x4325c0) and make_rotating_line (0x4322c0) with a2 (the pruned make_constraint) \
             come with task K.5"
        );
        let p = self.partition_of(owner);
        let (unknown, list) = (self.partitions[p].unknown, self.partitions[p].system_dimensions);
        let raw = crate::construct::geometry::ViewContext {
            state: ApplyState(0),
            ..self.bond_globals().view
        };
        let source = self.bond_geometry(g);
        let value = source.value(&raw);
        let direction = source.direction(&raw);
        let point = value + (direction * TRANS_ONLY_OFFSET) * self.globals.resolutions.linear;
        let mut geometry = Geometry::new(GeometryKind::LINE, AppPtr::NULL, true);
        geometry.internal = true;
        geometry.cached = Some(GeometryValue::Line { point, direction });
        let bonds = self.bond_lists.insert(NodeList::new());
        let line = self.insert_g_node(geometry, bonds);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, line, Some(unknown), None);
        self.set_creation_number(line);
        if which == DragLine::TransOnly {
            self.initialise_g_node(p, line);
        }
        self.set_fixed_state(line, FixedState::FIXED, 0);
        let data = self.g_nodes[line].drag.get_or_insert(DragData::NEW);
        data.splittable = SPLITTABLE_2;
        (data.status, data.kind) = match which {
            DragLine::TransOnly => (DRAG_STATUS_7, super::drag_plan::DRAG_TRANSLATION),
            DragLine::Rotating => (DRAG_STATUS_8, DRAG_TYPE_9),
        };
        if let Some(data) = &mut self.g_nodes[owner].drag {
            match which {
                DragLine::TransOnly => data.trans_only = Some(line),
                DragLine::Rotating => data.rotating = Some(line),
            }
        }
        let parallel = self.make_aligned_constraint(g, line, ConstraintKind::PARALLEL, list, NOT_SPECIFIED);
        assert!(
            !self.count_as_alignment_specified(parallel),
            "process_new_constraint (0x85d640) of the PARALLEL of a drag line comes with task B.4"
        );
        if a1 {
            self.partitions[p].plan.identity_count += 1;
            self.g_nodes[line].identity_class = self.partitions[p].plan.identity_count;
            self.g_nodes[line].classes[0] = self.g_nodes[g].classes[0];
        }
        parallel
    }

    /// `DCM2_g_node::set_drag_translate()` (0x433e70) for a line (the type 1). O(b), as [`Self::make_drag_partner`].
    ///
    /// The line gets a point partner (`make_drag_partner(POINT, true)`), then the splittable state 2. With the manager
    /// globals byte +245 (`DCM2_set_force_min_dist_drag`), `add_minimum_constraint(null)`
    /// ([`Self::add_minimum_constraint`]) takes the place of the partner.
    ///
    /// An ellipse (the type 3) gets a point partner (`make_drag_partner(POINT, true)`) and the splittable state 2.
    /// Then a new `DCM2_g_node_seed` of the partner goes into the seed list +2640 ([`Self::add_depth_seed`]).
    ///
    /// The types 7 to 10 (the sets) get a point partner (`make_set_drag_partner` in the module `set_drag`), and the
    /// partner gets the splittable state 0. Then `DCM2_depth_root_seed_list::replace(set, partner)` on the seed list
    /// +2640 ([`Self::replace_depth_seed`]).
    ///
    /// The other cases of the switch on the geometry type: the types 4 to 6 (the parametric curves) get a point
    /// partner with the splittable state 2 and a depth root seed. The types 0 and 2 do not change.
    ///
    /// # Panics
    ///
    /// For the types 4 to 6 (task B.3), and where `make_set_drag_partner` panics (a set in a localised mode).
    pub fn set_drag_translate(&mut self, g: Id<GNode>) {
        match self.geometry(g).kind.0 {
            1 if self.globals.backdoor.force_min_dist_drag => {
                self.add_minimum_constraint(g, g);
                self.set_splittable_state(g, SPLITTABLE_2);
            }
            1 => {
                self.make_drag_partner(g, GeometryKind::POINT, true);
                self.set_splittable_state(g, SPLITTABLE_2);
            }
            3 => {
                let partner = self.make_drag_partner(g, GeometryKind::POINT, true);
                self.set_splittable_state(g, SPLITTABLE_2);
                let p = self.partition_of(g);
                self.add_depth_seed(p, super::depth_propagation::DepthSeed::Node(partner));
            }
            7..=10 => {
                let partner = self.make_set_drag_partner(g);
                self.set_splittable_state(partner, 0);
                self.replace_depth_seed(self.partition_of(g), g, partner);
            }
            kind @ 4..=6 => panic!(
                "set_drag_translate (0x433e70) of the geometry type {kind} (make_drag_partner and the depth root seed) \
                 comes with task B.3"
            ),
            _ => {}
        }
    }

    /// `DCM2_g_node::unfix_line_translate(last, U)` (0xb41a90). The result is 0, 1, or 2. O(n + b) in the lines of
    /// the parallel walk.
    ///
    /// B is the translation-only line bond (`trans_only_line_bond(true)`), and C is the COINCIDENT of the drag
    /// partner ([`Self::drag_partner_bond`]).
    ///
    /// 1. With C: C goes (slot 21). The g node of its first bond (the line) and then the partner go to the head of
    ///    `U` (slot 20). With B, the result is 1. With no B, the line loses its partner (`set_partner(null)`), gets
    ///    the splittable state 0, and the result is 2.
    /// 2. Else with B that is not resolved and the translation-only line T with the splittable state 1: B goes, and
    ///    the g node of its first bond and then T go to the head of `U` (slot 20 does nothing for a node of `U`).
    ///    `release_trans_only_line` does the other steps, and the result is 2.
    /// 3. Else with B that is not resolved: T gets the splittable state 1, and the result is 1.
    /// 4. Else 0.
    ///
    /// `last` has no effect.
    ///
    /// # Panics
    ///
    /// Where `add_implied_parallel_slot` and `store_all_par_or_perp` panic.
    pub fn unfix_line_translate(&mut self, g: Id<GNode>, unknown: Id<NodeList<GNode>>) -> i32 {
        let bond = self.trans_only_line_bond(g, true);
        if let Some(c) = self.drag_partner_bond(g, ConstraintKind::COINCIDENT) {
            let first = self.bonds[self.d_nodes[c].bonds[0]].g_node;
            self.erase_between_fixed(c);
            move_to_list(&mut self.g_nodes, &mut self.g_lists, first, Some(unknown), None);
            let partner = self
                .drag_partner(g)
                .expect("unfix_line_translate (0xb41a90) needs the drag partner of the COINCIDENT");
            move_to_list(&mut self.g_nodes, &mut self.g_lists, partner, Some(unknown), None);
            if bond.is_some() {
                return 1;
            }
            self.set_partner(g, None);
            self.set_splittable_state(g, 0);
            return 2;
        }
        let Some(b) = bond.filter(|&b| !self.d_resolved(b)) else {
            return 0;
        };
        let line = self
            .drag_trans_only_line(g)
            .expect("a translation-only line bond has its line");
        let splittable = self.g_nodes[line].drag.map_or(0, |d| d.splittable);
        if splittable != 1 {
            self.set_splittable_state(line, 1);
            return 1;
        }
        let first = self.bonds[self.d_nodes[b].bonds[0]].g_node;
        self.erase_between_fixed(b);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, first, Some(unknown), None);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, line, Some(unknown), None);
        self.release_trans_only_line(g, first, line);
        2
    }

    /// The steps of `unfix_line_translate` (0xb41a90) after the erase of the translation-only line bond: `g` is the
    /// dragged line, `first` the g node of the first bond of the erased PARALLEL, and `line` the translation-only
    /// line. O(n + b) in the lines of the parallel walk.
    ///
    /// 1. The active bonds of `first`, from the head: the first identity bond (bit 0 of +296) whose other end has the
    ///    parallel class of `line` (`DCM2_g_node::parallel`, 0x48d0b0) gets slot 253
    ///    (`add_implied_parallel(D, true, null, true, NOT_SPECIFIED, false)`) with the system dimension list D.
    /// 2. The partner stays only if a bond of `g` (each bond of the list, not only the active bonds) that is not
    ///    passive at the two ends is a COINCIDENT whose other end has an original (slot 62) with an identity class
    ///    (+144) more than 0 and equal to the class of the partner. Else `set_partner(null)`.
    /// 3. `store_all_par_or_perp(stack, true, −1, false)` and then `store_all_par_or_perp(stack, false, −1, false)` of
    ///    `line` fill one stack. With c the parallel class of `g` (+148) and n the dword +2512, +2512 becomes n + 1.
    ///    Each node of the stack, from the top, that has no flag gets the flag and the parallel class n + 1 if its
    ///    class is c, else ¬n.
    ///
    /// # Panics
    ///
    /// Where `add_implied_parallel_slot` and `store_all_par_or_perp` panic.
    fn release_trans_only_line(&mut self, g: Id<GNode>, first: Id<GNode>, line: Id<GNode>) {
        let identity = self.active_bonds(first).into_iter().find(|&h| {
            let d = self.bonds[h].d_node;
            self.d_nodes[d].flags & 1 != 0 && self.same_parallel_class(self.other_node(h), line)
        });
        if let Some(h) = identity {
            let d = self.bonds[h].d_node;
            let p = self.partition_of_d(d);
            let list = self.partitions[p].system_dimensions;
            self.add_implied_parallel_slot(d, list, true, true, false);
        }
        if let Some(partner) = self.drag_partner(g) {
            let class = self.g_nodes[partner].identity_class;
            let keep = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
                .into_iter()
                .any(|h| {
                    let bond = &self.bonds[h];
                    let Some(pair) = bond.pair else { return false };
                    if (bond.passive && self.bonds[pair].passive)
                        || self.d_nodes[bond.d_node].kind != ConstraintKind::COINCIDENT
                    {
                        return false;
                    }
                    let other = self.g_nodes[self.split_original(self.bonds[pair].g_node)].identity_class;
                    other > 0 && other == class
                });
            if !keep {
                self.set_partner(g, None);
            }
        } else {
            self.set_partner(g, None);
        }
        let mut stack = self.store_all_par_or_perp(line, true, -1, false);
        stack.extend(self.store_all_par_or_perp(line, false, -1, false));
        let class = self.g_nodes[g].classes[0];
        let p = self.partition_of(g);
        let n = self.partitions[p].plan.class_counts.0;
        self.partitions[p].plan.class_counts.0 = n + 1;
        let mut flagged = HashSet::new();
        for x in stack.into_iter().rev() {
            if !flagged.insert(x) {
                continue;
            }
            let node = &mut self.g_nodes[x];
            node.classes[0] = if node.classes[0] == class { n + 1 } else { !n };
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::drag_plan::{DRAG_APPLIED, DRAG_TRANSLATION};
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::enums::DType;

    /// The model of the seed 5483 of the CAD profile: the point 1 at (3, 1), the line 2 through (3, 1) with the
    /// direction (0, −2), and the point 4 at (3, −1.5). The COINCIDENT 3 joins 1 and 2, the COINCIDENT 5 joins 4 and
    /// 2, and the DISTANCE 6 (2.5) joins 1 and 4. The line has drag data with the type 1.
    fn translated_line() -> (System<TestApp>, [Id<GNode>; 3]) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Point([3.0, 1.0])),
            (2, Shape::Line([3.0, 1.0], [0.0, -2.0])),
            (4, Shape::Point([3.0, -1.5])),
        ]);
        let dims = [
            (3, DType::Coincident, 0.0, 1, 2),
            (5, DType::Coincident, 0.0, 4, 2),
            (6, DType::Distance, 2.5, 1, 4),
        ];
        app.dimensions.extend(dims.iter().map(|&(a, t, v, _, _)| (a, (t, v))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let ids = [1, 2, 4];
        let g: Vec<Id<GNode>> = ids
            .iter()
            .map(|&a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let index = |a: usize| ids.iter().position(|&x| x == a).expect("an id");
        for &(a, _, _, g1, g2) in &dims {
            s.add_d(AppPtr::from_addr(a), g[index(g1)], g[index(g2)])
                .expect("a dimension");
        }
        s.init_drag(g[1], DRAG_TRANSLATION);
        (s, [g[0], g[1], g[2]])
    }

    #[test]
    fn the_translation_only_line_is_a_fixed_parallel_line_at_an_offset() {
        let (mut s, [_, line, _]) = translated_line();
        let p = s.partition_of(line);
        let counter = s.globals.geometry_counter;
        let parallel = s.make_trans_only_line(line, false, false).expect("a PARALLEL");
        let helper = s.drag_trans_only_line(line).expect("the translation-only line");
        let node = &s.g_nodes[helper];
        assert_eq!(node.fixed, FixedState::FIXED);
        let data = node.drag.expect("the drag data of the helper");
        assert_eq!((data.kind, data.status, data.splittable), (1, 7, 2));
        let geometry = s.geometry(helper);
        assert!(geometry.internal && geometry.app.is_null());
        assert_eq!(geometry.creation_number, counter + 1);
        let d = d3u::geom::Vec2::new(0.0, -1.0);
        let q = d3u::geom::Vec2::new(3.0, 1.0) + (d * TRANS_ONLY_OFFSET) * s.globals.resolutions.linear;
        assert_eq!(geometry.cached, Some(GeometryValue::Line { point: q, direction: d }));
        assert_eq!(s.g_lists[s.partitions[p].unknown].head(), Some(helper));
        assert_eq!(s.d_nodes[parallel].kind, ConstraintKind::PARALLEL);
        assert_eq!(s.bonds[s.d_nodes[parallel].bonds[0]].g_node, line);
        assert_eq!(s.trans_only_line_bond(line, true), Some(parallel));
        assert_eq!(s.trans_only_line_bond(line, false), Some(parallel));
        // The line is not dragged directly before `prepare_drag` writes a status.
        assert!(!s.a_trans_only_line_bond(parallel));
        s.set_drag_status(line, 2);
        assert!(s.a_trans_only_line_bond(parallel));
    }

    #[test]
    fn a_fixed_node_gives_its_fixed_set_and_no_line() {
        let (mut s, [_, line, _]) = translated_line();
        s.g_nodes[line].fixed = FixedState::FIXED;
        assert_eq!(s.make_trans_only_line(line, false, false), None);
        assert_eq!(s.g_nodes[line].drag.and_then(|d| d.fixed_set), Some(line));
        assert_eq!(s.drag_trans_only_line(line), None);
    }

    #[test]
    fn the_translated_line_gets_a_point_partner_at_its_base_point_plus_its_direction() {
        let (mut s, [_, line, _]) = translated_line();
        let p = s.partition_of(line);
        let identity = s.partitions[p].plan.identity_count;
        s.apply_drag(line, DRAG_TRANSLATION);
        assert_eq!(s.drag_status(line), DRAG_APPLIED);
        assert_eq!(s.g_nodes[line].fixed, FixedState::FREE);
        let partner = s.drag_partner(line).expect("a point partner");
        let view = s.bond_globals().view;
        assert_eq!(s.bond_geometry(partner).value(&view), d3u::geom::Vec2::new(3.0, 0.0));
        assert_eq!(s.g_nodes[partner].fixed, FixedState::FIXED);
        assert_eq!(s.g_nodes[partner].identity_class, identity + 1);
        assert_eq!(s.g_nodes[line].drag.map(|d| d.splittable), Some(2));
        let c = s
            .drag_partner_bond(line, ConstraintKind::COINCIDENT)
            .expect("the COINCIDENT of the partner");
        assert_eq!(s.d_nodes[c].flags & 0x18_0000, 0x18_0000);
    }

    #[test]
    fn unfix_line_translate_releases_the_coincident_then_the_parallel() {
        let (mut s, [_, line, _]) = translated_line();
        let p = s.partition_of(line);
        let unknown = s.partitions[p].unknown;
        s.make_trans_only_line(line, false, false);
        s.apply_drag(line, DRAG_TRANSLATION);
        let partner = s.drag_partner(line).expect("a point partner");
        let helper = s.drag_trans_only_line(line).expect("the translation-only line");
        // The nodes are in the unknown list already, thus the moves to the list do not change it.
        let before = nodes_of(&s.g_nodes, &s.g_lists, unknown);
        assert_eq!(before[..2], [partner, helper]);
        // The first call erases the COINCIDENT of the partner.
        assert_eq!(s.unfix_line_translate(line, unknown), 1);
        assert_eq!(s.drag_partner_bond(line, ConstraintKind::COINCIDENT), None);
        // The second call marks the translation-only line, and the third call erases its PARALLEL.
        assert_eq!(s.unfix_line_translate(line, unknown), 1);
        assert_eq!(s.g_nodes[helper].drag.map(|d| d.splittable), Some(1));
        assert_eq!(s.unfix_line_translate(line, unknown), 2);
        assert_eq!(s.trans_only_line_bond(line, true), None);
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, unknown), before);
        // The partner has no COINCIDENT on the line, thus the line loses it.
        assert_eq!(s.drag_partner(line), None);
        assert_eq!(s.unfix_line_translate(line, unknown), 0);
    }

    #[test]
    fn the_reset_erases_the_two_helpers() {
        let (mut s, [_, line, _]) = translated_line();
        let main = s.main;
        s.make_trans_only_line(line, false, false);
        s.apply_drag(line, DRAG_TRANSLATION);
        let partner = s.drag_partner(line).expect("a point partner");
        let helper = s.drag_trans_only_line(line).expect("the translation-only line");
        s.reset_with(main, false, true, true, false);
        assert!(!s.g_nodes.contains(partner) && !s.g_nodes.contains(helper));
        assert_eq!(s.drag_trans_only_line(line), None);
        assert!(s.d_lists[s.partitions[main].system_dimensions].is_empty());
    }

    #[test]
    fn the_abort_passifies_the_bonds_of_the_helpers() {
        let (mut s, [_, line, _]) = translated_line();
        s.make_trans_only_line(line, false, false);
        s.apply_drag(line, DRAG_TRANSLATION);
        let partner = s.drag_partner(line).expect("a point partner");
        s.reset_drag(line, DRAG_TRANSLATION);
        assert_eq!(s.drag_status(line), crate::system::drag_plan::DRAG_RESET);
        assert!(s.active_bonds(partner).is_empty());
        let helper = s.drag_trans_only_line(line).expect("the translation-only line");
        assert!(s.active_bonds(helper).is_empty());
    }
}
