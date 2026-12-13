//! The drag partner of a dragged line (task K.5, part c): `DCM2_g_node::make_drag_partner` (0x432c20), the walk of
//! `angle_to_fixed` (0x5e7c80), `drag_partner_bond` (0x42fcd0), and `unfix_line_rotate` (0xb41140) (notes section
//! 72).
//!
//! # The drag partner of a line
//!
//! `apply_drag` fixes a dragged line. If the first `resolve_more` of the drag does not resolve the line,
//! `unfix_line_rotate` releases it and makes its drag partner: an internal fixed line at the present position of the
//! line, at the head of the unknown list. A COINCIDENT and an implied PARALLEL in the system dimension list (+144)
//! join the line to the partner. The compute moves the partner to the target transform (`set_drag_partner_transform`,
//! 0x430220).
//!
//! The next calls of `unfix_line_rotate` release the partner in two steps. A COINCIDENT that the resolve did not
//! resolve goes first: the line then keeps only the angle of the target. Then a PARALLEL that the resolve did not
//! resolve goes, and the line has no partner. The next `reset` erases the PARALLEL (step 2 of `clean_up_nodes`) and
//! the partner (step 5).
//!
//! # The path of `k5_drag_line` and `k5_drag_line_comsol` (measured with `gdb`)
//!
//! Each drag of the two scenarios calls `unfix_line_rotate` three times:
//!
//! 1. The line is fixed and not resolved: the line goes to the head of the unknown list, `make_drag_partner(line,
//!    LINE, true)` makes the partner, and `angle_to_fixed` gives the partner. The result is 1. The unknown list is
//!    then [partner, line], and the system dimension list is [PARALLEL, COINCIDENT]. The line has the bonds
//!    [PARALLEL, COINCIDENT, DISTANCE, COINCIDENT (passive)], and the partner has [PARALLEL, COINCIDENT].
//! 2. After the second decomposition, the COINCIDENT is not resolved. `DCM2_d_node::erase` erases it, the line and the
//!    partner go to the unknown list, and the partner gets the identity class +2508 + 1. The result is 1.
//! 3. The resolve resolves the line (status 11). The bond of the partner is passive, thus `drag_partner_bond(4)`
//!    gives null. The result is 0.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::System;
use super::drag_plan::DragData;
use super::nodes::{DNode, FixedState, GNode, Geometry};
use crate::construct::geometry::BondGeometry;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list, nodes_of};

/// Bit 21 of the g node flag word +488: `DCM2_drag_data::set_partner` (0x42dd50) sets it on the partner and clears it
/// on the last partner.
pub const G_DRAG_PARTNER: u32 = 0x20_0000;

/// Bit 16 of the d node flag word +296: `DCM2_d_node::set_drag_construction` (0x412c20).
pub const D_DRAG_CONSTRUCTION: u32 = 0x1_0000;

/// Bit 19 of the d node flag word +296: `make_drag_partner` (0x432c20) sets it on the COINCIDENT before slot 125. The
/// reader is not known.
pub const D_PARTNER_BIT_19: u32 = 0x8_0000;

/// Bit 20 of the d node flag word +296: `make_drag_partner` (0x432c20) sets it on the COINCIDENT after slot 125. The
/// reader is not known.
pub const D_PARTNER_BIT_20: u32 = 0x10_0000;

/// The splittable state 2 that `make_drag_partner` (0x432c20) gives to the partner of a line.
const SPLITTABLE_2: i32 = 2;

/// The geometry types of `DCM2_g_node::an_angular_geometry(false)` (0x5913e0): bit t of 0x3D007A for t ≤ 21.
const ANGULAR_TYPES: u32 = 0x003D_007A;

impl<F: Application> System<F> {
    /// `DCM2_g_node::drag_partner()` (0x42de00): the partner in the drag data, or `None` with no drag data. O(1).
    #[must_use]
    pub fn drag_partner(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        self.g_nodes[g].drag.and_then(|d| d.partner)
    }

    /// `DCM2_drag_data::set_partner(partner)` (0x42dd50) on the drag data of `g`. The last partner loses bit 21 of
    /// +488, and the new partner gets it. O(1).
    ///
    /// # Panics
    ///
    /// If `g` has no drag data: the original writes through a null pointer.
    pub fn set_partner(&mut self, g: Id<GNode>, partner: Option<Id<GNode>>) {
        let data = self.g_nodes[g]
            .drag
            .as_mut()
            .expect("set_partner (0x42dd50) needs the drag data of the node");
        let last = std::mem::replace(&mut data.partner, partner);
        if let Some(last) = last {
            self.g_nodes[last].flags &= !G_DRAG_PARTNER;
        }
        if let Some(partner) = partner {
            self.g_nodes[partner].flags |= G_DRAG_PARTNER;
        }
    }

    /// `DCM2_g_node::set_splittable_state(s)` (0x42de70): the dword +16 of the drag data. A node with no drag data does
    /// not change. O(1).
    pub fn set_splittable_state(&mut self, g: Id<GNode>, state: i32) {
        if let Some(d) = &mut self.g_nodes[g].drag {
            d.splittable = state;
        }
    }

    /// `DCM2_g_node::set_pos_only_allowed(b)` (0x42de80): the byte +49 of the drag data. A node with no drag data does
    /// not change. O(1).
    pub fn set_pos_only_allowed(&mut self, g: Id<GNode>, allowed: bool) {
        if let Some(d) = &mut self.g_nodes[g].drag {
            d.pos_only_allowed = allowed;
        }
    }

    /// `DCM2_g_node::pos_only_allowed()` (0x42dde0): the byte +49 of the drag data, or `true` for a node with no drag
    /// data. O(1).
    #[must_use]
    pub fn pos_only_allowed(&self, g: Id<GNode>) -> bool {
        self.g_nodes[g].drag.is_none_or(|d| d.pos_only_allowed)
    }

    /// `DCM2_d_node::set_drag_construction()` (0x412c20): bit 16 of +296. O(1).
    pub fn set_drag_construction(&mut self, d: Id<DNode>) {
        self.d_nodes[d].flags |= D_DRAG_CONSTRUCTION;
    }

    /// `DCM2_g_node::make_drag_partner(type, a2)` (0x432c20) for a line with a line partner (the type 1), and for a
    /// line, a circle, or an ellipse with a point partner (the type 0), with `a2`. The result is the partner. O(b) in
    /// the bonds of the node.
    ///
    /// 1. The partner: a new `DCM2_line` (0x5c9c10) with slot 169 (`value(true)`) and slot 172 (`direction(true,
    ///    true)`) of the line, a new `DCM2_point` at slot 51 plus slot 52 (`line_base_point(true)` plus
    ///    `line_direction(true, true)`) of a line, or a new `DCM2_point` with slot 169 (the centre) of the circle or
    ///    the ellipse, in the present view. Its
    ///    geometry is internal (+32 is 0) and has no application pointer. The g node constructor (0x5e4ee0, a6 = 1)
    ///    puts the partner at the head of the unknown list (+56), and `make_geometry_data` takes the geometry with the
    ///    next creation number.
    /// 2. Slot 194 (`initialise`), `set_partner`, and slot 86 (`DCM2_g_node::fix`, 0x5f74f0). Slot 55 of the partner
    ///    gives 1, thus `fix` only writes the fixed state 0, as `set_fixed_state(0, 0)` does.
    /// 3. The depth (+272) of the node. The drag data of the partner with the drag type of the node.
    ///    `DCM2_geometry::store_in_cache` (0x8251c0) has no positions cache in the port. With `a2`, a graph depth
    ///    (+448) of the node that is more than 0 goes to the partner (`set_graph_depth`, 0x60ef40).
    /// 4. The switch on the type of the node: the case 1 for a line, and `concentric_drag_partner` (the cases 2 and 3)
    ///    for a circle and an ellipse.
    ///
    /// The case 1 of a line:
    ///
    /// 1. `make_constraint(line, partner, COINCIDENT, +144, null, 0, null, 0, NOT_SPECIFIED, 3, 0)` (0x5f0ff0), then
    ///    slot 253 of the COINCIDENT ([`Self::add_implied_parallel`]). The PARALLEL gets the drag construction bit and
    ///    slot 125.
    /// 2. For a line partner: the splittable state 2, and the identity class (+144) and the parallel class (+148) of
    ///    the line. For a point partner: the identity class +2508 + 1 and the concentric class (+152) +2512 + 1.
    /// 3. The COINCIDENT gets the drag construction bit, bit 19, slot 125, and bit 20 of +296.
    ///
    /// Slot 125 (`set_satisfied_and_exciting_caches`, 0x414b10) writes only the satisfied cache and the exciting cache
    /// (the bits 1 to 4 of the v node flag word +228). The port keeps no such cache, and no reader of the port reads
    /// them.
    ///
    /// The case 0 of a point (a point in a set from `set_drag_position`, 0x433db0): the partner is a point at the
    /// position of the point (slot 169), and `make_constraint(point, partner, COINCIDENT, +144, ...)` with no implied
    /// PARALLEL. The partner gets the splittable state 2, and the identity class (+144) and the concentric class
    /// (+152) of the point. The COINCIDENT gets the drag construction bit, bit 19, slot 125, and bit 20.
    ///
    /// With `a2` = `false` (the call of `add_minimum_constraint`, 0x433b70), the function stops after the step 3 and
    /// gives `point_in_set`, which is null for a node with no set. The port gives the partner (measured in
    /// `c8_over_defined`).
    ///
    /// # Panics
    ///
    /// For the other pairs of a geometry type and a partner type, and for a node with no drag data (task K.5).
    pub fn make_drag_partner(&mut self, g: Id<GNode>, kind: GeometryKind, a2: bool) -> Id<GNode> {
        let own = self.geometry(g).kind;
        let line = kind == GeometryKind::LINE && own == GeometryKind::LINE;
        assert!(
            line || (kind == GeometryKind::POINT
                && matches!(
                    own,
                    GeometryKind::CIRCLE | GeometryKind::ELLIPSE | GeometryKind::POINT | GeometryKind::LINE
                )),
            "make_drag_partner (0x432c20) of the geometry type {} with the partner type {} comes with task K.5",
            own.0,
            kind.0
        );
        let drag_kind = self.g_nodes[g]
            .drag
            .expect("make_drag_partner (0x432c20) needs the drag data of the node")
            .kind;
        let p = self.partition_of(g);
        let (unknown, list) = (self.partitions[p].unknown, self.partitions[p].system_dimensions);
        let view = self.bond_globals().view;
        let source = self.bond_geometry(g);
        let value = if line {
            let point = source.value(&view);
            GeometryValue::Line {
                point,
                direction: source.direction(&view),
            }
        } else if own == GeometryKind::LINE {
            // The point partner of a line: slot 52 (`line_direction(true, true)`), then slot 51
            // (`line_base_point(true)`), and the sum of the two.
            let direction = source.line_direction(&view, true, true);
            GeometryValue::Point {
                position: source.line_base_point(&view) + direction,
            }
        } else {
            GeometryValue::Point {
                position: source.value(&view),
            }
        };
        let mut geometry = Geometry::new(kind, AppPtr::NULL, true);
        geometry.internal = true;
        geometry.cached = Some(value);
        let bonds = self.bond_lists.insert(NodeList::new());
        let partner = self.insert_g_node(geometry, bonds);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, partner, Some(unknown), None);
        self.set_creation_number(partner);
        self.initialise_g_node(p, partner);
        self.set_partner(g, Some(partner));
        self.set_fixed_state(partner, FixedState::FIXED, 0);
        self.g_nodes[partner].depth = self.g_nodes[g].depth;
        self.g_nodes[partner].drag.get_or_insert(DragData::NEW).kind = drag_kind;
        // `DCM2_geometry::store_in_cache` (0x8251c0, decompiled line 298) of the partner: with the positions caches of
        // the PGM, the new geometry gets its entry.
        self.store_in_cache(partner);
        if !a2 {
            return partner;
        }
        // `set_graph_depth` (0x60ef40) of the partner with a graph depth (+448) of the node that is more than 0: the
        // graph depths of the localised modes.
        let graph_depth = self.g_nodes[g].graph_depth;
        if graph_depth > 0 {
            self.g_nodes[partner].graph_depth = graph_depth;
            self.add_graph_depth(partner);
        }
        if own == GeometryKind::POINT {
            // The case 0: a COINCIDENT of the point and its partner with no implied PARALLEL, the splittable state 2,
            // and the identity class (+144) and the concentric class (+152) of the point.
            let coincident = self.make_unpruned_constraint(g, partner, ConstraintKind::COINCIDENT, list);
            self.set_splittable_state(partner, SPLITTABLE_2);
            let (identity, concentric) = (self.g_nodes[g].identity_class, self.g_nodes[g].classes[1]);
            self.g_nodes[partner].identity_class = identity;
            self.g_nodes[partner].classes[1] = concentric;
            self.set_drag_construction(coincident);
            self.d_nodes[coincident].flags |= D_PARTNER_BIT_19 | D_PARTNER_BIT_20;
            return partner;
        }
        if own != GeometryKind::LINE {
            self.concentric_drag_partner(g, partner, list);
            return partner;
        }
        let coincident = self.make_unpruned_constraint(g, partner, ConstraintKind::COINCIDENT, list);
        if let Some(parallel) = self.add_implied_parallel(coincident, list) {
            self.set_drag_construction(parallel);
        }
        if line {
            self.set_splittable_state(partner, SPLITTABLE_2);
            let (identity, parallel_class) = (self.g_nodes[g].identity_class, self.g_nodes[g].classes[0]);
            self.g_nodes[partner].identity_class = identity;
            self.g_nodes[partner].classes[0] = parallel_class;
        } else {
            let plan = &mut self.partitions[p].plan;
            plan.identity_count += 1;
            plan.class_counts.0 += 1;
            let (identity, concentric) = (plan.identity_count, plan.class_counts.0);
            self.g_nodes[partner].identity_class = identity;
            self.g_nodes[partner].classes[1] = concentric;
        }
        self.set_drag_construction(coincident);
        self.d_nodes[coincident].flags |= D_PARTNER_BIT_19 | D_PARTNER_BIT_20;
        partner
    }

    /// The cases 2 and 3 of the switch of `make_drag_partner` (0x432c20, 0x433290 thru 0x4332c5 and LABEL_36): the
    /// point partner of a circle or an ellipse `g`. O(n + b) in the nodes and the bonds of
    /// [`Self::fixed_equivalence`].
    ///
    /// 1. If [`Self::fixed_equivalence`] of `g` is `true`: the partner gets the identity class (+144) +2508 + 1 and
    ///    the concentric class (+152) of `g`. No constraint occurs.
    /// 2. Else the partner of a circle gets the splittable state 2 (the case 3 of an ellipse jumps to LABEL_36 with no
    ///    splittable state). Then `make_constraint(g, partner, CONCENTRIC, +144, null, 0, null, 0, NOT_SPECIFIED, 3,
    ///    0)` (0x5f0ff0), the identity class +2508 + 1, and the concentric class of `g`. The CONCENTRIC gets the drag
    ///    construction bit, bit 19, slot 125, and bit 20 of +296.
    ///
    /// Measured in `c8_circle_tangent_lines`: `fixed_equivalence` gives 0, the partner has the classes (5, 0, 3), and
    /// the CONCENTRIC has the flag word 0x190100.
    fn concentric_drag_partner(&mut self, g: Id<GNode>, partner: Id<GNode>, list: Id<NodeList<DNode>>) {
        let p = self.partition_of(g);
        let concentric = if self.fixed_equivalence(g) {
            None
        } else {
            if self.geometry(g).kind == GeometryKind::CIRCLE {
                self.set_splittable_state(partner, SPLITTABLE_2);
            }
            Some(self.make_unpruned_constraint(g, partner, ConstraintKind::CONCENTRIC, list))
        };
        self.partitions[p].plan.identity_count += 1;
        self.g_nodes[partner].identity_class = self.partitions[p].plan.identity_count;
        self.g_nodes[partner].classes[1] = self.g_nodes[g].classes[1];
        if let Some(d) = concentric {
            self.set_drag_construction(d);
            self.d_nodes[d].flags |= D_PARTNER_BIT_19 | D_PARTNER_BIT_20;
        }
    }

    /// `fixed_equivalence(g, 2)` (0x42e230, a clone with the bond type 2). The result is `true` if a fixed node that
    /// is not dragged is equivalent to `g` through the d nodes with bit 1 of the property bits (+284). O(n + b) in the
    /// nodes and the bonds of the walk.
    ///
    /// 1. A fixed node (+140 is 0) with the drag status 0 gives `true`.
    /// 2. A partition with no fixed node (the global data +0, through the g node +56) gives `false`.
    /// 3. Else `find_fixed_equivalence` (0x42e0d0) with a new flag. The second walk of the original only clears the
    ///    flags.
    #[must_use]
    pub fn fixed_equivalence(&self, g: Id<GNode>) -> bool {
        if self.g_nodes[g].fixed == FixedState::FIXED && self.drag_status(g) == 0 {
            return true;
        }
        if self.partitions[self.partition_of(g)].global_data.fixed == 0 {
            return false;
        }
        let mut flagged = Vec::new();
        self.find_fixed_equivalence(g, &mut flagged)
    }

    /// `find_fixed_equivalence(g, 2, flag, true)` (0x42e0d0). The vector holds the nodes with the flag. O(n) for each
    /// flag test.
    ///
    /// A fixed node with the drag status 0 gives `true`. A node with the flag gives `false`. Else the node gets the
    /// flag, and the walk reads the active bonds (the count +16 of the bond list) from the head. Each bond with bit 1
    /// of the property bits of its d node goes to the node at the other end. The first `true` is the result.
    fn find_fixed_equivalence(&self, g: Id<GNode>, flagged: &mut Vec<Id<GNode>>) -> bool {
        if self.g_nodes[g].fixed == FixedState::FIXED && self.drag_status(g) == 0 {
            return true;
        }
        if flagged.contains(&g) {
            return false;
        }
        flagged.push(g);
        self.active_bonds(g).into_iter().any(|h| {
            self.d_nodes[self.bonds[h].d_node].properties & 2 != 0
                && self.find_fixed_equivalence(self.partner(h), flagged)
        })
    }

    /// `DCM2_d_node::add_implied_parallel(D, false, &out, false, NOT_SPECIFIED, false)` (slot 253, 0x408890) on the
    /// COINCIDENT `d` of two lines. The result is the new PARALLEL, or `None`. O(b) in the bonds of the first line.
    ///
    /// 1. An effective type that is not 0 (`DCM2_dm_effective_type`), an end that is not a line, or a PARALLEL between
    ///    the two lines ([`Self::parallel_as_well`]) gives `None`. The same parallel class (+148) of the two lines
    ///    ([`Self::same_parallel_class`]) also gives `None`.
    /// 2. `make_constraint(g1, g2, PARALLEL, D, null, 1, null, 0, NOT_SPECIFIED, 3, 0)` (0x5f0ff0). Bit 0 of +296 of a
    ///    PARALLEL is clear, thus `prune_identity_class` does not run. The initialise of the d node (0x414740) then
    ///    calls slot 258 (`set_alignment`). The type of `d` is not 0, thus the pp alignment of
    ///    `pp_alignment_from_half_space` does not apply.
    /// 3. `set_circle_root` (0x407160).
    /// 4. `collect_constraint_loops(2)` decides the constraint loop of the two d nodes.
    ///
    /// # Panics
    ///
    /// As [`Self::add_implied_parallel_as`].
    pub fn add_implied_parallel(&mut self, d: Id<DNode>, list: Id<NodeList<DNode>>) -> Option<Id<DNode>> {
        self.add_implied_parallel_as(d, list, false)
    }

    /// `DCM2_d_node::add_implied_parallel(D, a2, &out, false, NOT_SPECIFIED, false)` (slot 253, 0x408890). With
    /// `a2`, the test of the parallel class does not occur. Refer to [`Self::add_implied_parallel_with`]. O(b) in the
    /// bonds of the first line.
    ///
    /// The directed distance constructor (`add_directed_constraints`, 0x3bc450) calls this function, but the
    /// original gives the byte +137 of the constructor as `a4` (`movzx r8d, byte ptr [rbp+89h]` at 0x3bc598). The
    /// value of that byte and its update of the type classes are not measured.
    ///
    /// # Panics
    ///
    /// As [`Self::add_implied_parallel_with`].
    pub fn add_implied_parallel_as(&mut self, d: Id<DNode>, list: Id<NodeList<DNode>>, a2: bool) -> Option<Id<DNode>> {
        self.add_implied_parallel_with(d, list, a2, false)
    }

    /// `DCM2_d_node::add_implied_parallel(D, a2, &out, a4, NOT_SPECIFIED, false)` (slot 253, 0x408890). With `a2`,
    /// the test of the parallel class does not occur. O(b) in the bonds of the first line, plus the type classes.
    ///
    /// The steps are the steps of [`Self::add_implied_parallel`]. `make_constraint` (0x5f0ff0) gives `a4` to slot 51
    /// (`initialise(false, a4, false)`, 0x414740, measured: `edx` is 1 for the loop of slot 253 of the prune). In the
    /// initialise, slot 52 (`activate`), slot 258 (`set_alignment`), `process_new_constraint` (0x85d640) if the
    /// partition +2544 holds a handler, and with `a4` slot 210 (`update_type_classes(true, true)`,
    /// [`Self::update_type_classes_of_new_d`]) follow. `process_new_constraint` acts only for a d node that counts as
    /// alignment specified, which the new PARALLEL is not: its dimension flag 0x40 and bit 1 of +296 are clear. The
    /// alignment (dimension data +72) is `NOT_SPECIFIED` (0), thus `make_constraint` does not call
    /// `DCM2_pp_alignment_handler::add_constraint`.
    ///
    /// The type 0 of `d` and the alignment `NOT_SPECIFIED` call `pp_alignment_from_half_space` (0x417570): it gives 0
    /// if a half space (+92 or +96) of `d` is 0, and then `initialise_pp_alignment` does not occur. Another type of
    /// `d` (for example 6, measured in `x2_comsol_mirror`) does not call it.
    ///
    /// # Panics
    ///
    /// If `collect_constraint_loops(2)` gives `true`: the constraint loop (`DCM2_constraint_loop`, type 5) comes with
    /// task K.5. For a DISTANCE with two half spaces: `initialise_pp_alignment` comes with task B.4 (part p). For a
    /// new PARALLEL that counts as alignment specified: `process_new_constraint` comes with task B.4.
    pub fn add_implied_parallel_with(
        &mut self,
        d: Id<DNode>,
        list: Id<NodeList<DNode>>,
        a2: bool,
        a4: bool,
    ) -> Option<Id<DNode>> {
        self.add_implied_parallel_slot(d, list, a2, a4, false)
    }

    /// `DCM2_d_node::add_implied_parallel(D, a2, &out, a4, NOT_SPECIFIED, a6)` (slot 253, 0x408890): the steps of
    /// [`Self::add_implied_parallel_with`]. With `a6`, the function returns after `set_circle_root` (decompiled line
    /// 59), thus no `collect_constraint_loops(2)` and no constraint loop occur. O(b) in the bonds of the first line,
    /// plus the type classes.
    ///
    /// # Panics
    ///
    /// As [`Self::add_implied_parallel_with`], except the constraint loop with `a6`.
    pub fn add_implied_parallel_slot(
        &mut self,
        d: Id<DNode>,
        list: Id<NodeList<DNode>>,
        a2: bool,
        a4: bool,
        a6: bool,
    ) -> Option<Id<DNode>> {
        if self.d_effective_type(d) != ConstraintKind::DISTANCE {
            return None;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        if self.geometry(g1).kind != GeometryKind::LINE
            || self.geometry(g2).kind != GeometryKind::LINE
            || self.parallel_as_well(d).is_some()
            || (!a2 && self.same_parallel_class(g1, g2))
        {
            return None;
        }
        let parallel = self.make_constraint(g1, g2, ConstraintKind::PARALLEL, list);
        self.set_alignment(parallel);
        assert!(
            !self.count_as_alignment_specified(parallel),
            "process_new_constraint (0x85d640) of an implied PARALLEL with a specified alignment comes with task B.4"
        );
        if a4 {
            let p = self.partition_of_d(parallel);
            self.update_type_classes_of_new_d(p, parallel);
        }
        let [a, b] = self.d_nodes[d].data.half_spaces;
        assert!(
            self.d_nodes[d].kind != ConstraintKind::DISTANCE || a == 0 || b == 0,
            "initialise_pp_alignment of add_implied_parallel (0x408890) for two half spaces comes with task B.4 (part p)"
        );
        self.set_circle_root(parallel);
        if a6 {
            return Some(parallel);
        }
        let p = self.partition_of_d(d);
        assert!(
            !self.collect_constraint_loops(p, 2),
            "the constraint loop of add_implied_parallel (0x408890) comes with task K.5"
        );
        Some(parallel)
    }

    /// `DCM2_d_node::parallel_as_well(false)` (0x408770): if the two ends of `d` are angular geometries, the first d
    /// node other than `d` of the active bonds of the first end that is a PARALLEL to the second end. O(b) in the
    /// bonds of the first end.
    #[must_use]
    pub fn parallel_as_well(&self, d: Id<DNode>) -> Option<Id<DNode>> {
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        if !self.an_angular_geometry(g1) || !self.an_angular_geometry(g2) {
            return None;
        }
        self.active_bonds(g1).into_iter().find_map(|h| {
            let other = self.bonds[h].d_node;
            let pair = self.bonds[h].pair?;
            (other != d && self.bonds[pair].g_node == g2 && self.d_nodes[other].kind == ConstraintKind::PARALLEL)
                .then_some(other)
        })
    }

    /// `DCM2_g_node::an_angular_geometry(false)` (0x5913e0): bit t of 0x3D007A for the geometry type t ≤ 21. O(1).
    #[must_use]
    pub fn an_angular_geometry(&self, g: Id<GNode>) -> bool {
        u32::try_from(self.geometry(g).kind.0).is_ok_and(|t| t <= 21 && (ANGULAR_TYPES >> t) & 1 != 0)
    }

    /// `DCM2_g_node::parallel(other)` (0x48d0b0): the parallel class (+148) of `g1` is not 0, and `g2` has the same
    /// class. O(1).
    #[must_use]
    pub fn same_parallel_class(&self, g1: Id<GNode>, g2: Id<GNode>) -> bool {
        let class = self.g_nodes[g1].classes[0];
        class != 0 && self.g_nodes[g2].classes[0] == class
    }

    /// `DCM2_g_node::angle_to_fixed(null, false)` (0x5e7c80) with `angle_to_fixed_fl` (0x5e1bf0). The result is the
    /// first fixed node that angular constraints join to `g`, or `None`. O(n + b) in the nodes and the bonds of the
    /// walk.
    ///
    /// A fixed node (+140 is 0) is the result. Else the node gets the flag, and the walk reads its bond list from the
    /// head. A passive bond stops the walk of the node with `None`. A bond of an ANGLE, a PARALLEL, a PERPENDICULAR,
    /// or a d node with bit 0 of +296 goes to the node at its other end if that node has no flag. The first result
    /// that is not `None` is the result. The flags go at the end.
    #[must_use]
    pub fn angle_to_fixed(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        let mut flagged = Vec::new();
        self.angle_to_fixed_fl(g, &mut flagged, false)
    }

    /// `DCM2_g_node::angle_to_fixed(null, true)` (0x5e7c80): as [`Self::angle_to_fixed`], but each node of the walk
    /// first goes to its split parent (slot 48, [`Self::split_parent`]) if the parent has no flag. A result of that
    /// walk is the result, else the walk of the bonds of the node follows. O(n + b).
    #[must_use]
    pub fn angle_to_fixed_through_parents(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        let mut flagged = Vec::new();
        self.angle_to_fixed_fl(g, &mut flagged, true)
    }

    /// The recursion of [`Self::angle_to_fixed`] (`angle_to_fixed_fl`, 0x5e1bf0, with a4 null and a5 `parents`). The
    /// vector holds the nodes with the flag. O(n) for each flag test.
    fn angle_to_fixed_fl(&self, g: Id<GNode>, flagged: &mut Vec<Id<GNode>>, parents: bool) -> Option<Id<GNode>> {
        if self.g_nodes[g].fixed == FixedState::FIXED {
            return Some(g);
        }
        flagged.push(g);
        if parents
            && let Some(parent) = self.split_parent(g).filter(|p| !flagged.contains(p))
            && let Some(fixed) = self.angle_to_fixed_fl(parent, flagged, true)
        {
            return Some(fixed);
        }
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if self.bonds[h].passive {
                return None;
            }
            let d = &self.d_nodes[self.bonds[h].d_node];
            if !matches!(d.kind.0, 1 | 4 | 5) && d.flags & 1 == 0 {
                continue;
            }
            let Some(pair) = self.bonds[h].pair else { continue };
            let other = self.bonds[pair].g_node;
            if flagged.contains(&other) {
                continue;
            }
            if let Some(fixed) = self.angle_to_fixed_fl(other, flagged, parents) {
                return Some(fixed);
            }
        }
        None
    }

    /// `DCM2_g_node::drag_partner_bond(type, false)` (0x42fcd0): the first d node of the type `kind` on the active
    /// bonds of the drag partner of `g`, from the head. `None` with no partner, with no bond, or when a passive bond
    /// comes first. O(b) in the bonds of the partner.
    #[must_use]
    pub fn drag_partner_bond(&self, g: Id<GNode>, kind: ConstraintKind) -> Option<Id<DNode>> {
        let partner = self.drag_partner(g)?;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[partner].bonds) {
            if self.bonds[h].passive {
                return None;
            }
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind == kind {
                return Some(d);
            }
        }
        None
    }

    /// `DCM2_g_node::erase` (slot 21, 0x5fb5b0) of a drag partner, which `DCM2_g_node::clean_up` (0x5fb440) calls in
    /// step 5 of `clean_up_nodes`. O(n) in the g nodes.
    ///
    /// Slot 55 of the partner gives 1 (an internal geometry), thus no `erasing` notice goes to the partition and no
    /// callback occurs. Each d node that is still on the bond list of the partner is erased first (step 2 of
    /// `clean_up_nodes` erased the PARALLEL and the COINCIDENT of the system dimension list already). Then the
    /// partner leaves its list, and the erase frees the bond list, the geometry, and the node.
    ///
    /// The same function erases a translation-only line (`make_trans_only_line`, 0x4325c0) and a rotating line
    /// (`make_rotating_line`, 0x4322c0). The original keeps the pointer to the erased partner or line in the drag
    /// data of the dragged node until `initialise` deletes the data. The port removes that link, because an arena can
    /// give the id to a new node.
    ///
    /// # Panics
    ///
    /// If an application d node is on the bond list of the partner.
    pub(crate) fn erase_drag_partner(&mut self, g: Id<GNode>) {
        let list = self.g_nodes[g].bonds;
        while let Some(h) = self.bond_lists[list].head() {
            let d = self.bonds[h].d_node;
            assert!(
                self.d_nodes[d].app.is_null(),
                "an application d node on a drag partner (0x5fb5b0) is not possible"
            );
            self.erase_between_fixed(d);
        }
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, None, None);
        let node = self.g_nodes.remove(g).expect("the drag partner is in the arena");
        self.bond_lists.remove(list);
        self.geometries.remove(node.geometry);
        let linked: Vec<Id<GNode>> = self
            .g_nodes
            .iter()
            .filter(|(_, other)| {
                other
                    .drag
                    .is_some_and(|d| d.partner == Some(g) || d.trans_only == Some(g) || d.rotating == Some(g))
            })
            .map(|(x, _)| x)
            .collect();
        for x in linked {
            if let Some(data) = &mut self.g_nodes[x].drag {
                for link in [&mut data.partner, &mut data.trans_only, &mut data.rotating] {
                    if *link == Some(g) {
                        *link = None;
                    }
                }
            }
        }
    }

    /// `DCM2_s_node::resolved()` (0x9d6ff0) of a d node: the status of the state is 6 thru 15. O(1).
    pub(crate) fn d_resolved(&self, d: Id<DNode>) -> bool {
        (6..=15).contains(&self.d_status(d))
    }

    /// `DCM2_g_node::unfix_line_rotate(last, U)` (0xb41140). The result is 0, 1, or 2. O(b) in the bonds of the line
    /// and of its partner.
    ///
    /// A line that is not fixed (+140 is not 0) has a drag partner:
    ///
    /// 1. A COINCIDENT of the partner that is not resolved ([`Self::drag_partner_bond`]): the d node goes (slot 21,
    ///    `DCM2_d_node::erase` 0x414e70). The g node of its first bond (the line) goes to the head of `unknown`. The
    ///    partner gets the identity class (+144) +2508 + 1, and goes to the head of `unknown`. The result is 1.
    /// 2. Else a PARALLEL of the partner that is not resolved: the d node goes (slot 21). The g node of its first bond
    ///    goes to the head of `unknown`, then the partner. The line has no partner (`set_partner(null)`), and the
    ///    result is 2. The partner stays in the unknown list until the next `reset` erases it.
    /// 3. Else 0.
    ///
    /// A fixed line becomes free (`set_fixed_state(2, 0)`). A resolved line gives 0. Else the line goes to the head of
    /// `unknown`, [`Self::make_drag_partner`] makes the partner, and [`Self::angle_to_fixed`] runs. A result that is
    /// not `None` gives `set_pos_only_allowed(false)`. The result is 1.
    ///
    /// The graph node (`DCM2_g_node::graph_node`, 0x5e52e0) of a node of a partition list is the node itself.
    ///
    /// # Panics
    ///
    /// Where [`Self::make_drag_partner`] panics.
    pub fn unfix_line_rotate(&mut self, g: Id<GNode>, unknown: Id<NodeList<GNode>>) -> i32 {
        if self.g_nodes[g].fixed != FixedState::FIXED {
            if let Some(d) = self.drag_partner_bond(g, ConstraintKind::COINCIDENT)
                && !self.d_resolved(d)
            {
                let first = self.bonds[self.d_nodes[d].bonds[0]].g_node;
                self.erase_between_fixed(d);
                move_to_list(&mut self.g_nodes, &mut self.g_lists, first, Some(unknown), None);
                let partner = self
                    .drag_partner(g)
                    .expect("the drag partner of a line with a partner bond");
                let p = self.partition_of(g);
                self.partitions[p].plan.identity_count += 1;
                self.g_nodes[partner].identity_class = self.partitions[p].plan.identity_count;
                move_to_list(&mut self.g_nodes, &mut self.g_lists, partner, Some(unknown), None);
                return 1;
            }
            let Some(d) = self
                .drag_partner_bond(g, ConstraintKind::PARALLEL)
                .filter(|&d| !self.d_resolved(d))
            else {
                return 0;
            };
            let first = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            self.erase_between_fixed(d);
            move_to_list(&mut self.g_nodes, &mut self.g_lists, first, Some(unknown), None);
            let partner = self
                .drag_partner(g)
                .expect("the drag partner of a line with a partner bond");
            move_to_list(&mut self.g_nodes, &mut self.g_lists, partner, Some(unknown), None);
            self.set_partner(g, None);
            return 2;
        }
        self.set_fixed_state(g, FixedState::FREE, 0);
        if (6..=15).contains(&self.s_status(g)) {
            return 0;
        }
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(unknown), None);
        self.make_drag_partner(g, GeometryKind::LINE, true);
        if self.angle_to_fixed(g).is_some() {
            self.set_pos_only_allowed(g, false);
        }
        1
    }

    /// `DCM2_g_node::unfix_line_unspecified(last, U)` (0x433930): the release of a line with the drag type 9 of
    /// `old_transform_and_evaluate`. The result is 0, 1, or 2. O(b) in the bonds of the line and of its partner.
    ///
    /// A fixed line (+140 is 0) becomes free (`set_fixed_state(2, 0)`). With the internal status 11 the result is 0.
    /// Else the line goes to the head of `U`, [`Self::make_drag_partner`] makes a line partner, and the result is 1.
    /// The function does not call `angle_to_fixed`.
    ///
    /// A line that is not fixed:
    ///
    /// 1. A COINCIDENT of a point partner that is not resolved: the d node goes (slot 21). The g node of its first
    ///    bond goes to the head of `U`, then the partner. The line has no partner (`set_partner(null)`), and the
    ///    result is 2.
    /// 2. Else a PARALLEL of the partner that is not resolved goes in the same way, and the partner becomes a point
    ///    (`convert_line_to_point`, 0x42f5a0). Else the result is 0.
    ///
    /// # Panics
    ///
    /// For the step 2: `convert_line_to_point` (0x42f5a0) of the partner comes with task T.4. Also where
    /// [`Self::make_drag_partner`] panics.
    pub fn unfix_line_unspecified(&mut self, g: Id<GNode>, unknown: Id<NodeList<GNode>>) -> i32 {
        if self.g_nodes[g].fixed == FixedState::FIXED {
            self.set_fixed_state(g, FixedState::FREE, 0);
            if self.s_status(g) == 11 {
                return 0;
            }
            move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(unknown), None);
            self.make_drag_partner(g, GeometryKind::LINE, true);
            return 1;
        }
        let coincident = self.drag_partner_bond(g, ConstraintKind::COINCIDENT);
        if let Some(d) = coincident {
            let partner = self
                .drag_partner(g)
                .expect("the drag partner of a line with a partner bond");
            if self.geometry(partner).kind == GeometryKind::POINT && !self.d_resolved(d) {
                let first = self.bonds[self.d_nodes[d].bonds[0]].g_node;
                self.erase_between_fixed(d);
                move_to_list(&mut self.g_nodes, &mut self.g_lists, first, Some(unknown), None);
                move_to_list(&mut self.g_nodes, &mut self.g_lists, partner, Some(unknown), None);
                self.set_partner(g, None);
                return 2;
            }
        }
        let Some(parallel) = self
            .drag_partner_bond(g, ConstraintKind::PARALLEL)
            .filter(|&d| !self.d_resolved(d))
        else {
            return 0;
        };
        let first = self.bonds[self.d_nodes[parallel].bonds[0]].g_node;
        self.erase_between_fixed(parallel);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, first, Some(unknown), None);
        let partner = self
            .drag_partner(g)
            .expect("the drag partner of a line with a partner bond");
        move_to_list(&mut self.g_nodes, &mut self.g_lists, partner, Some(unknown), None);
        self.convert_line_to_point(partner);
        if let Some(d) = coincident {
            self.set_splittable_state(partner, 1);
            self.d_set_identity(d);
            return 1;
        }
        // `calculate_roots(this, null, 0, 1, 0)`, then the identity bit of a new COINCIDENT of the partner.
        self.calculate_roots(g, 1);
        if let Some(d) = self.drag_partner_bond(g, ConstraintKind::COINCIDENT) {
            self.d_set_identity(d);
        }
        2
    }

    /// `DCM2_g_node::convert_line_to_point()` (0x42f5a0): the line partner `g` of a drag becomes a point. O(b) in the
    /// bonds of `g`.
    ///
    /// 1. The position is slot 51 (`line_base_point(false)`) plus slot 52 (`line_direction(false, true)`) of the line,
    ///    with no transform of a state. The original reads slot 52 first.
    /// 2. The line geometry goes, and a new internal `DCM2_point` at that position takes its place.
    /// 3. The node gets the identity class +2508 + 1 (+144), the parallel class 0 (+148), and the concentric class
    ///    +2512 + 1 (+152), and the geometry gets the next creation number.
    /// 4. `DCM2_dimension_data::replace_ref` of the d node of each bond writes the new geometry into the end of the
    ///    dimension data. The port reads the geometry of an end through the bond, thus the step changes nothing.
    ///    `DCM2_geometry::store_in_cache` has no positions cache in the port.
    ///
    /// # Panics
    ///
    /// If `g` is not a line.
    pub fn convert_line_to_point(&mut self, g: Id<GNode>) {
        self.assert_no_positions_cache("store_in_cache of convert_line_to_point");
        let GeometryValue::Line { point, direction } = self.bond_geometry(g).value else {
            panic!("convert_line_to_point (0x42f5a0) of a g node that is not a line");
        };
        let position = point + direction.normalised();
        let mut geometry = Geometry::new(GeometryKind::POINT, AppPtr::NULL, true);
        geometry.internal = true;
        geometry.cached = Some(GeometryValue::Point { position });
        *self.geometry_mut(g) = geometry;
        let p = self.partition_of(g);
        let plan = &mut self.partitions[p].plan;
        plan.identity_count += 1;
        plan.class_counts.0 += 1;
        let (identity, concentric) = (plan.identity_count, plan.class_counts.0);
        let node = &mut self.g_nodes[g];
        node.identity_class = identity;
        node.classes[0] = 0;
        node.classes[1] = concentric;
        self.set_creation_number(g);
    }

    /// `DCM2_d_node::set_identity()` (0x4070c0) for a COINCIDENT (the type 6): bit 0 of the flag word +296 is 1 if
    /// slot 270 (`equal_dist`) of the two ends is not null, or if the geometry types of the two ends are the same
    /// (the type 12 counts as 2). Other types do not change. O(1).
    pub fn d_set_identity(&mut self, d: Id<DNode>) {
        if self.d_nodes[d].kind != ConstraintKind::COINCIDENT {
            return;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let class = |g: Id<GNode>| {
            let kind = self.geometry(self.graph_node(g)).kind.0;
            if kind == 12 { 2 } else { kind }
        };
        let same = (self.is_equal_dist(g1) && self.is_equal_dist(g2)) || class(g1) == class(g2);
        let node = &mut self.d_nodes[d];
        node.flags = (node.flags & !1) | u32::from(same);
    }

    /// `DCM2_g_node::set_drag_partner_transform(type, T)` (0x430220): the partner moves to the node in the present
    /// view, which has the target transform in the slot of the state. The result is `true` if the node has a partner.
    /// O(1).
    ///
    /// The switch reads the geometry type of the node (`this` +208, +24):
    ///
    /// - A point (the case 0): `DCM2_gm_make_identical(partner, point)` (0x5c6c10, [`Self::gm_make_identical`]). The
    ///   partner translates by the position of the point minus its own position. The case does not read the type of
    ///   the partner or the drag type.
    /// - A line with a line partner (the case 1): `DCM2_gm_make_identical(partner, line, 1, false)` (0x5c75b0,
    ///   [`Self::gm_make_identical_aligned`]). The drag type has no effect.
    /// - A line with a point partner: v = (b + u) − q, with q the position of the partner (slot 50), u slot 52
    ///   (`line_direction(true, true)`), and b slot 51 (`line_base_point(true)`), read in this order. For the drag
    ///   type 1, u is read again, and v becomes (v · n)·n with n = (u.y, −u.x). Then
    ///   `DCM2_geometry::then_translate(v, false)` (0x5ba830) moves the slot of the state of the partner. A line with
    ///   a partner of another type does not change.
    /// - A circle, an ellipse, and a fixed-radius circle (the cases 2, 3, and 12): `DCM2_gm_make_concentric(partner,
    ///   node)` (0x5c6d10). `DCM2_t_make_concentric` (0xb1f370) translates by slot 169 of the node minus slot 169 of
    ///   the partner, then geometry slot 38 applies the transform.
    /// - The other types do nothing.
    ///
    /// Then a translation-only line (refer to `drag_trans_only`) gets `DCM2_gm_make_parallel(line, node, 1)`
    /// (0x5c6800): `DCM2_t_make_parallel` with the root 1, then geometry slot 38. This step also runs for a node with
    /// no partner, and the result stays `false`. The rotating line of an ellipse (refer to `drag_ellipse`) gets the
    /// same step after the translation-only line.
    ///
    /// `my_partial_resolve_node` of the partner and of the lines is the g node +464, which is null in the port (the
    /// partial resolve is not permitted).
    ///
    /// Measured in `c8_arc` (the drag of a point on a circle): the first drag calls the function two times, first
    /// with the jiggle transform and then with the target. The node and the partner are points each time.
    ///
    /// # Panics
    ///
    /// For the types 4 to 6 (`DCM2_geometry::set_transform_for_drag`, 0x5b66c0, task B.3).
    pub fn set_drag_partner_transform(&mut self, g: Id<GNode>, kind: i32) -> bool {
        let mut result = false;
        if let Some(partner) = self.drag_partner(g) {
            let (own, other) = (self.geometry(g).kind, self.geometry(partner).kind);
            match (own.0, other.0) {
                (0, _) => self.gm_make_identical(partner, g),
                (1, 1) => self.gm_make_identical_aligned(partner, g, 1),
                (1, 0) => self.translate_point_partner_of_line(g, partner, kind),
                (2 | 3 | 12, _) => self.gm_make_concentric(partner, g),
                (4..=6, _) => panic!(
                    "set_transform_for_drag (0x5b66c0) of the partner of a parametric curve in \
                     set_drag_partner_transform (0x430220) comes with task B.3"
                ),
                _ => {}
            }
            result = true;
        }
        for line in [self.drag_trans_only_line(g), self.drag_rotating_line(g)]
            .into_iter()
            .flatten()
        {
            let mut t = crate::model::transform::Transform2d::IDENTITY;
            self.t_make_parallel(line, g, crate::numeric::identity::ParallelMode::Root(1), &mut t);
            self.gm_transform(line, &t);
        }
        result
    }

    /// The case of a line `g` with a point partner in `set_drag_partner_transform` (0x430220). O(1).
    fn translate_point_partner_of_line(&mut self, g: Id<GNode>, partner: Id<GNode>, kind: i32) {
        let view = self.bond_globals().view;
        let q = self.bond_geometry(partner).value(&view);
        let line = self.bond_geometry(g);
        let u = line.line_direction(&view, true, true);
        let b = line.line_base_point(&view);
        let mut v = (b + u) - q;
        if kind == super::drag_plan::DRAG_TRANSLATION {
            let u = line.line_direction(&view, true, true);
            let n = d3u::geom::Vec2::new(u.y, -u.x);
            v = n * v.dot(n);
        }
        let k = self.globals.apply_state.slot();
        self.geometry_mut(partner).slots.slots[k].then_translate(v);
    }

    /// `DCM2_gm_make_concentric(a, b)` (0x5c6d10): `DCM2_t_make_concentric(a, b, T)` (0xb1f370) from the identity,
    /// that is the translation by slot 169 of `b` minus slot 169 of `a` (read in the order a, b), then geometry slot
    /// 38 of `a`. O(1).
    pub fn gm_make_concentric(&mut self, a: Id<GNode>, b: Id<GNode>) {
        let view = self.bond_globals().view;
        let pa = self.bond_geometry(a).value(&view);
        let pb = self.bond_geometry(b).value(&view);
        let mut t = crate::model::transform::Transform2d::IDENTITY;
        t.then_translate(pb - pa);
        self.gm_transform(a, &t);
    }

    /// `DCM2_gm_make_identical(a, b, root, false)` (0x5c75b0) for a line `a` (the case 1): `DCM2_gm_make_parallel(a,
    /// b, root)` (0x5c6800) moves `a`. Then `a` reads its base point two times (slot 51), and
    /// `DCM2_geometry::then_translate(q − p, false)` (0x5ba830) moves the slot of the state, with q the projection of
    /// the base point onto `b` (`DCM2_gm_projected_point`). O(1).
    ///
    /// # Panics
    ///
    /// For a geometry `a` that is not a line.
    pub fn gm_make_identical_aligned(&mut self, a: Id<GNode>, b: Id<GNode>, root: i32) {
        let gb = self
            .bond_geometry(b)
            .detached("DCM2_gm_make_identical", 0x5c_75b0, "B.3");
        self.gm_make_identical_aligned_to(a, &gb, root);
    }

    /// [`Self::gm_make_identical_aligned`] with the geometry `gb` of `b` in the present view. The geometry can be a
    /// `DCM2_copy_geometry` that no g node has, for example the copy of `solve_geometry` (0x9eabd0). `b` does not
    /// move, thus its reads before and after the move of `a` are the same. O(1).
    ///
    /// # Panics
    ///
    /// For a geometry `a` that is not a line.
    pub fn gm_make_identical_aligned_to(&mut self, a: Id<GNode>, gb: &BondGeometry<'_>, root: i32) {
        assert!(
            self.geometry(a).kind == GeometryKind::LINE,
            "DCM2_gm_make_identical (0x5c75b0) of the type {} is not in the slice",
            self.geometry(a).kind.0
        );
        let mut t = crate::model::transform::Transform2d::IDENTITY;
        self.t_make_parallel_to(a, gb, crate::numeric::identity::ParallelMode::Root(root), &mut t);
        self.gm_transform(a, &t);
        let view = self.bond_globals().view;
        let ga = self.bond_geometry(a);
        let p = ga.line_base_point(&view);
        let base = ga.line_base_point(&view);
        let q = super::compute::ln_projected_point(base, gb, &view);
        let k = self.globals.apply_state.slot();
        self.geometry_mut(a).slots.slots[k].then_translate(q - p);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::enums::DType;

    /// The model of `k5_drag_line`: the fixed point 1 at (0, 0), the line 2 through (0, 2.5) with the direction (1, 0),
    /// and the point 3 at (1.5, 2.5). The DISTANCE 4 (2.5) joins 1 and 2, the COINCIDENT 5 joins 3 and 2, and the
    /// DISTANCE 6 (3.0) joins 1 and 3. The line has drag data with the type 0.
    fn drag_line() -> (System<TestApp>, [Id<GNode>; 3]) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Point([0.0, 0.0])),
            (2, Shape::Line([0.0, 2.5], [1.0, 0.0])),
            (3, Shape::Point([1.5, 2.5])),
        ]);
        let dims = [
            (4, DType::Distance, 2.5, 1, 2),
            (5, DType::Coincident, 0.0, 3, 2),
            (6, DType::Distance, 3.0, 1, 3),
        ];
        app.dimensions.extend(dims.iter().map(|&(a, t, v, _, _)| (a, (t, v))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        for &(a, _, _, g1, g2) in &dims {
            s.add_d(AppPtr::from_addr(a), g[g1 - 1], g[g2 - 1])
                .expect("a dimension");
        }
        s.fix(g[0]);
        s.init_drag(g[1], 0);
        (s, [g[0], g[1], g[2]])
    }

    /// A part of the model of `c8_circle_tangent_lines`: the fixed line 1 through (0, 0) with the direction (1, 0), and
    /// the circle 2 at (2, 0.9) with the radius 0.8. The TANGENT 3 joins 1 and 2. The circle has drag data with the
    /// type 1, and the global data has one fixed node.
    fn drag_circle() -> (System<TestApp>, [Id<GNode>; 2]) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (2, Shape::Circle([2.0, 0.9], 0.8)),
        ]);
        app.dimensions.insert(3, (DType::Tangent, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let line = s.add_g(AppPtr::from_addr(1)).expect("a line");
        let circle = s.add_g(AppPtr::from_addr(2)).expect("a circle");
        s.add_d(AppPtr::from_addr(3), line, circle).expect("a TANGENT");
        s.fix(line);
        s.init_drag(circle, 1);
        let p = s.partition_of(circle);
        s.partitions[p].global_data.fixed = 1;
        (s, [line, circle])
    }

    #[test]
    fn the_partner_of_a_circle_is_a_fixed_point_at_the_centre_with_a_concentric() {
        let (mut s, [_, circle]) = drag_circle();
        let p = s.partition_of(circle);
        s.g_nodes[circle].depth = 1;
        s.g_nodes[circle].classes[1] = 3;
        let identity = s.partitions[p].plan.identity_count;
        s.set_drag_status(circle, 3);
        let partner = s.make_drag_partner(circle, GeometryKind::POINT, true);
        // The values that `gdb` reads in `c8_circle_tangent_lines` after `apply_drag`.
        let node = &s.g_nodes[partner];
        assert_eq!(
            (
                node.fixed,
                node.depth,
                node.identity_class,
                node.classes[0],
                node.classes[1]
            ),
            (FixedState::FIXED, 1, identity + 1, 0, 3)
        );
        assert_eq!(node.flags, G_DRAG_PARTNER);
        let data = node.drag.expect("the drag data of the partner");
        assert_eq!((data.kind, data.splittable), (1, 2));
        let geometry = s.geometry(partner);
        assert_eq!(geometry.kind, GeometryKind::POINT);
        assert_eq!(
            geometry.cached,
            Some(GeometryValue::Point {
                position: d3u::geom::Vec2::new(2.0, 0.9)
            })
        );
        assert_eq!(s.g_lists[s.partitions[p].unknown].head(), Some(partner));
        assert_eq!(bond_kinds(&s, partner), [2]);
        let dims = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[p].system_dimensions);
        let flags: Vec<(i32, u32)> = dims
            .iter()
            .map(|&d| (s.d_nodes[d].kind.0, s.d_nodes[d].flags))
            .collect();
        assert_eq!(flags, [(2, 0x19_0100)]);
        assert_eq!(s.drag_partner_bond(circle, ConstraintKind::CONCENTRIC), Some(dims[0]));
    }

    #[test]
    fn the_partner_of_a_point_takes_its_classes_and_a_coincident() {
        // The case 0 of `make_drag_partner` (0x432c20), as `set_drag_position` (0x433db0) calls it for a point in a
        // set: a COINCIDENT with no implied PARALLEL, and the identity and concentric classes of the point.
        let (mut s, [_, _, point]) = drag_line();
        s.init_drag(point, 0);
        s.g_nodes[point].identity_class = 5;
        s.g_nodes[point].classes[1] = 4;
        let p = s.partition_of(point);
        let partner = s.make_drag_partner(point, GeometryKind::POINT, true);
        let node = &s.g_nodes[partner];
        assert_eq!(
            (node.fixed, node.identity_class, node.classes[1]),
            (FixedState::FIXED, 5, 4)
        );
        assert_eq!(node.drag.expect("the drag data of the partner").splittable, 2);
        assert_eq!(
            s.geometry(partner).cached,
            Some(GeometryValue::Point {
                position: d3u::geom::Vec2::new(1.5, 2.5)
            })
        );
        assert_eq!(bond_kinds(&s, partner), [6]);
        let d = s
            .drag_partner_bond(point, ConstraintKind::COINCIDENT)
            .expect("the COINCIDENT of the partner");
        assert_eq!(
            s.d_nodes[d].flags & (D_PARTNER_BIT_19 | D_PARTNER_BIT_20),
            D_PARTNER_BIT_19 | D_PARTNER_BIT_20
        );
        let dims = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[p].system_dimensions);
        assert_eq!(dims, [d]);
    }

    #[test]
    fn fixed_equivalence_walks_the_concentric_bonds_to_a_fixed_node() {
        let (mut s, [line, circle]) = drag_circle();
        // A fixed node with no drag gives `true` at once.
        assert!(s.fixed_equivalence(line));
        // A dragged circle with only a TANGENT gives `false`, also with no fixed count.
        s.set_drag_status(circle, 3);
        assert!(!s.fixed_equivalence(circle));
        // The CONCENTRIC to the fixed partner (with the drag status 0) gives `true`.
        let partner = s.make_drag_partner(circle, GeometryKind::POINT, true);
        assert_eq!(s.drag_status(partner), 0);
        assert!(s.fixed_equivalence(circle));
        let p = s.partition_of(circle);
        s.partitions[p].global_data.fixed = 0;
        assert!(!s.fixed_equivalence(circle));
    }

    /// The kinds of the d nodes on the bond list of `g`, from the head.
    fn bond_kinds(s: &System<TestApp>, g: Id<GNode>) -> Vec<i32> {
        nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g].bonds)
            .into_iter()
            .map(|h| s.d_nodes[s.bonds[h].d_node].kind.0)
            .collect()
    }

    #[test]
    fn make_drag_partner_makes_a_fixed_internal_line_with_two_constraints() {
        let (mut s, [_, line, _]) = drag_line();
        s.g_nodes[line].identity_class = 3;
        s.g_nodes[line].classes[0] = 3;
        let main = s.main;
        let counter = s.globals.geometry_counter;
        let partner = s.make_drag_partner(line, GeometryKind::LINE, true);
        // The values that `gdb` reads from the original at the return of 0x432c20 in `k5_drag_line`.
        let node = &s.g_nodes[partner];
        assert_eq!(
            (node.fixed, node.identity_class, node.classes[0]),
            (FixedState::FIXED, 3, 3)
        );
        assert_eq!(node.flags, G_DRAG_PARTNER);
        let data = node.drag.expect("the drag data of the partner");
        assert_eq!((data.kind, data.status, data.splittable, data.partner), (0, 0, 2, None));
        let geometry = s.geometry(partner);
        assert!(geometry.internal && geometry.app.is_null());
        assert_eq!(geometry.creation_number, counter + 1);
        assert_eq!(geometry.cached, s.geometry(line).cached);
        assert_eq!(s.drag_partner(line), Some(partner));
        assert_eq!(s.g_lists[s.partitions[main].unknown].head(), Some(partner));
        assert_eq!(bond_kinds(&s, line), [4, 6, 6, 0]);
        assert_eq!(bond_kinds(&s, partner), [4, 6]);
        let dims = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[main].system_dimensions);
        let flags: Vec<(i32, u32, i32, i32)> = dims
            .iter()
            .map(|&d| {
                let n = &s.d_nodes[d];
                (n.kind.0, n.flags, n.rows, n.properties)
            })
            .collect();
        assert_eq!(flags, [(4, 0x1_0000, 1, 8), (6, 0x19_0101, 1, 5)]);
        // The creation numbers (v node +148) after the three application d nodes: 4 for the COINCIDENT, 5 for the
        // PARALLEL, as `gdb` reads them.
        let numbers: Vec<i32> = dims.iter().map(|&d| s.d_nodes[d].creation_number).collect();
        assert_eq!(numbers, [5, 4]);
    }

    /// The subdiagram of the dragged line of `k5_drag_line` (measured with `gdb`): the member line, and the fixed
    /// point 1 and the partner. The query of the partner gives the flag, and `remove_equivalences` gives the two
    /// components of the line to the partner, +80 the partner, and +178 the value 1.
    #[test]
    fn the_dragged_line_becomes_identical_to_its_partner() {
        let (mut s, [point, line, _]) = drag_line();
        s.g_nodes[line].identity_class = 3;
        s.g_nodes[line].classes[0] = 3;
        let partner = s.make_drag_partner(line, GeometryKind::LINE, true);
        let mut sub = crate::numeric::subdiagram::Subdiagram::new(line, false);
        s.collect_members(&mut sub);
        sub.g.retain(|r| r.node == line);
        let ends = |s: &System<TestApp>, v: &crate::numeric::subdiagram::NumericV| match v.node {
            super::super::nodes::VNode::D(d) => s.d_nodes[d].bonds.iter().any(|&h| s.bonds[h].g_node == line),
            super::super::nodes::VNode::R(_) => false,
        };
        let v: Vec<_> = sub.v.iter().filter(|r| ends(&s, r)).cloned().collect();
        sub.v = v;
        sub.fixed.retain(|r| r.node == point || r.node == partner);
        assert_eq!(sub.fixed.len(), 2);
        s.estimate_size(&mut sub);
        s.init_numerics(&mut sub);
        let crate::numeric::children::Record::Fixed(j) = s.use_numericg(&sub, partner) else {
            panic!("the partner is a fixed neighbour")
        };
        let index = sub.fixed[j].index;
        let (flag, value) = s.remove_equivalence_with(&mut sub, crate::numeric::children::Record::Fixed(j), 0, true);
        assert!(flag);
        assert_eq!(value.abs(), 0.0);
        s.remove_equivalences(&mut sub);
        assert_eq!(sub.g[0].owners, [index, index]);
        assert_eq!(sub.g[0].owned, [false, false]);
        assert_eq!(sub.g[0].identical, index);
        assert!(sub.modified);
    }

    #[test]
    fn the_target_transform_of_a_line_moves_its_partner_onto_the_target() {
        let (mut s, [point, line, _]) = drag_line();
        assert!(!s.set_drag_partner_transform(point, 0));
        let partner = s.make_drag_partner(line, GeometryKind::LINE, true);
        let mut t = crate::model::transform::Transform2d::IDENTITY;
        t.then_rotate(d3u::geom::Vec2::ZERO, 0.6, 0.8);
        t.then_translate(d3u::geom::Vec2::new(0.2, 0.3));
        let k = s.globals.apply_state.slot();
        let saved = s.geometry(line).slots.slots[k];
        s.set_drag_transform(line, 0, &t, None, true);
        // The line keeps its slot, and the partner goes onto the line moved by T.
        assert_eq!(s.geometry(line).slots.slots[k], saved);
        s.geometry_mut(line).slots.slots[k] = t;
        let view = s.bond_globals().view;
        let (target, moved) = (s.bond_geometry(line), s.bond_geometry(partner));
        let d = target.direction(&view);
        assert!(d.cross(moved.direction(&view)).abs() < 1.0e-12);
        assert!(d.dot(moved.direction(&view)) > 0.0);
        let gap = moved.line_base_point(&view) - target.line_base_point(&view);
        assert!(gap.cross(d).abs() < 1.0e-12);
    }

    /// The partner of a point goes onto the point (`DCM2_gm_make_identical`, 0x5c6c10), as the drag of the point 3
    /// of `c8_rectangle`.
    #[test]
    fn the_partner_of_a_point_goes_onto_the_point() {
        let (mut s, [point, ..]) = drag_line();
        s.init_drag(point, 0);
        let partner = s.make_drag_partner(point, GeometryKind::POINT, false);
        s.globals.apply_state = crate::model::view::ApplyState(4);
        let view = s.bond_globals().view;
        let start = s.bond_geometry(partner).value(&view);
        let target = start + d3u::geom::Vec2::new(0.5, -0.25);
        s.geometry_mut(point).cached = Some(crate::model::geometry::GeometryValue::Point { position: target });
        assert!(s.set_drag_partner_transform(point, 0));
        assert_eq!(s.bond_geometry(partner).value(&view), target);
    }

    /// The case 0 of 0x430220, as in `c8_arc`: the point keeps its slot, and its point partner goes to the target.
    #[test]
    fn the_target_transform_of_a_point_moves_its_point_partner_onto_the_target() {
        let (mut s, [_, _, point]) = drag_line();
        s.init_drag(point, 1);
        let partner = s.make_drag_partner(point, GeometryKind::POINT, false);
        // The incremental compute of a drag that does not undo is in the state 1. The state 0 reads no slot.
        s.globals.apply_state = crate::model::view::ApplyState(1);
        let mut t = crate::model::transform::Transform2d::IDENTITY;
        t.then_translate(d3u::geom::Vec2::new(-0.3, 0.2));
        let k = s.globals.apply_state.slot();
        let saved = s.geometry(point).slots.slots[k];
        s.set_drag_transform(point, 1, &t, None, true);
        assert_eq!(s.geometry(point).slots.slots[k], saved);
        let view = s.bond_globals().view;
        let moved = s.bond_geometry(partner).value(&view);
        // The translation of the partner is (p + t) − p. For these values, the position of the partner is p + t.
        let target = d3u::geom::Vec2::new(1.5, 2.5) + d3u::geom::Vec2::new(-0.3, 0.2);
        assert_eq!((moved.x, moved.y), (target.x, target.y));
    }

    /// The point partner of a translated line moves only along the normal of the line, onto the line.
    #[test]
    fn the_point_partner_of_a_line_moves_along_the_normal() {
        let (mut s, [_, line, _]) = drag_line();
        s.init_drag(line, 1);
        let partner = s.make_drag_partner(line, GeometryKind::POINT, true);
        s.globals.apply_state = crate::model::view::ApplyState(1);
        let view = s.bond_globals().view;
        assert_eq!(s.bond_geometry(partner).value(&view), d3u::geom::Vec2::new(1.0, 2.5));
        s.geometry_mut(line).cached = Some(GeometryValue::Line {
            point: d3u::geom::Vec2::new(3.0, 3.0),
            direction: d3u::geom::Vec2::new(1.0, 0.0),
        });
        assert!(s.set_drag_partner_transform(line, 1));
        assert_eq!(s.bond_geometry(partner).value(&view), d3u::geom::Vec2::new(1.0, 3.0));
        // The type 0 moves the partner to the base point plus the direction.
        assert!(s.set_drag_partner_transform(line, 0));
        assert_eq!(s.bond_geometry(partner).value(&view), d3u::geom::Vec2::new(4.0, 3.0));
    }

    /// The point partner of a circle goes onto the centre (`DCM2_gm_make_concentric`, 0x5c6d10).
    #[test]
    fn the_point_partner_of_a_circle_goes_onto_the_centre() {
        let (mut s, [_, circle]) = drag_circle();
        let partner = s.make_drag_partner(circle, GeometryKind::POINT, true);
        s.globals.apply_state = crate::model::view::ApplyState(1);
        let view = s.bond_globals().view;
        let target = d3u::geom::Vec2::new(2.5, 1.5);
        s.geometry_mut(circle).cached = Some(GeometryValue::Circle {
            centre: target,
            radius: 0.8,
        });
        assert!(s.set_drag_partner_transform(circle, 1));
        assert_eq!(s.bond_geometry(partner).value(&view), target);
    }

    #[test]
    fn the_reset_after_the_drag_erases_the_partner_and_its_constraints() {
        let (mut s, [_, line, _]) = drag_line();
        let main = s.main;
        let bonds_before = bond_kinds(&s, line);
        let partner = s.make_drag_partner(line, GeometryKind::LINE, true);
        // `clean_up_nodes` runs for a reset with a2.
        s.reset_with(main, false, true, true, false);
        assert!(!s.g_nodes.contains(partner));
        assert_eq!(s.drag_partner(line), None);
        assert_eq!(bond_kinds(&s, line), bonds_before);
        assert!(s.d_lists[s.partitions[main].system_dimensions].is_empty());
        assert!(!nodes_of(&s.g_nodes, &s.g_lists, s.partitions[main].unknown).contains(&partner));
    }

    #[test]
    fn angle_to_fixed_goes_through_the_parallel_to_the_partner() {
        let (mut s, [_, line, point]) = drag_line();
        // With no angular bond, the walk finds no fixed node.
        assert_eq!(s.angle_to_fixed(line), None);
        let partner = s.make_drag_partner(line, GeometryKind::LINE, true);
        assert_eq!(s.angle_to_fixed(line), Some(partner));
        assert_eq!(s.angle_to_fixed(partner), Some(partner));
        assert_eq!(s.angle_to_fixed(point), None);
    }

    #[test]
    fn unfix_line_rotate_makes_the_partner_then_erases_the_coincident() {
        let (mut s, [_, line, _]) = drag_line();
        let main = s.main;
        let unknown = s.partitions[main].unknown;
        s.g_nodes[line].fixed = FixedState::FIXED;
        // The constructor of the drag data writes 1 into +49.
        assert!(s.g_nodes[line].drag.is_some() && s.pos_only_allowed(line));
        assert_eq!(s.unfix_line_rotate(line, unknown), 1);
        let partner = s.drag_partner(line).expect("a partner");
        assert_eq!(s.g_nodes[line].fixed, FixedState::FREE);
        assert_eq!(s.g_nodes[line].drag.map(|d| d.pos_only_allowed), Some(false));
        assert!(!s.pos_only_allowed(line));
        // A node with no drag data gives `true`.
        assert!(s.g_nodes[partner].drag.is_some_and(|d| d.pos_only_allowed));
        let fresh = s.g_nodes[line].drag.take();
        assert!(s.pos_only_allowed(line));
        s.g_nodes[line].drag = fresh;
        let coincident = s.drag_partner_bond(line, ConstraintKind::COINCIDENT);
        assert!(coincident.is_some());
        // The second call erases the COINCIDENT, which is not resolved.
        let identity = s.partitions[main].plan.identity_count;
        assert_eq!(s.unfix_line_rotate(line, unknown), 1);
        assert_eq!(s.drag_partner_bond(line, ConstraintKind::COINCIDENT), None);
        assert_eq!(s.g_nodes[partner].identity_class, identity + 1);
        assert_eq!(s.g_lists[unknown].head(), Some(partner));
        assert_eq!(bond_kinds(&s, partner), [4]);
        // A passive PARALLEL bond of the partner gives the result 0.
        let h = s.bond_lists[s.g_nodes[partner].bonds].head().expect("a bond");
        s.bonds[h].passive = true;
        assert_eq!(s.drag_partner_bond(line, ConstraintKind::PARALLEL), None);
        assert_eq!(s.unfix_line_rotate(line, unknown), 0);
    }

    /// The third call of the drag of a line with a locked direction (the CAD model of the seed 218, measured with
    /// `gdb`: the results 1, 1, and 2): the PARALLEL of the partner is not resolved, thus it goes, and the line has no
    /// partner.
    #[test]
    fn unfix_line_rotate_erases_the_parallel_and_releases_the_partner() {
        let (mut s, [_, line, _]) = drag_line();
        let main = s.main;
        let unknown = s.partitions[main].unknown;
        s.g_nodes[line].fixed = FixedState::FIXED;
        assert_eq!(s.unfix_line_rotate(line, unknown), 1);
        assert_eq!(s.unfix_line_rotate(line, unknown), 1);
        let partner = s.drag_partner(line).expect("a partner");
        let resolved = s.partitions[main].resolved;
        for g in [partner, line] {
            move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(resolved), None);
        }
        let parallel = s
            .drag_partner_bond(line, ConstraintKind::PARALLEL)
            .expect("the PARALLEL of the partner");
        assert_eq!(s.bonds[s.d_nodes[parallel].bonds[0]].g_node, line);
        assert_eq!(s.unfix_line_rotate(line, unknown), 2);
        assert_eq!(s.drag_partner(line), None);
        assert_eq!(s.g_nodes[partner].flags & G_DRAG_PARTNER, 0);
        assert!(bond_kinds(&s, partner).is_empty());
        assert!(s.d_lists[s.partitions[main].system_dimensions].is_empty());
        // The line and then the partner go to the head of the unknown list.
        let order = nodes_of(&s.g_nodes, &s.g_lists, unknown);
        assert_eq!(order[..2], [partner, line]);
        assert_eq!(s.unfix_line_rotate(line, unknown), 0);
    }

    /// The drag type 9 of `old_transform_and_evaluate`: the first call frees the line and makes a line partner with no
    /// `angle_to_fixed`. The second call erases the PARALLEL of the partner, and the partner becomes a point.
    #[test]
    fn unfix_line_unspecified_converts_the_partner_to_a_point() {
        let (mut s, [_, line, _]) = drag_line();
        let main = s.main;
        let unknown = s.partitions[main].unknown;
        s.g_nodes[line].fixed = FixedState::FIXED;
        assert_eq!(s.unfix_line_unspecified(line, unknown), 1);
        assert_eq!(s.g_nodes[line].fixed, FixedState::FREE);
        assert!(s.pos_only_allowed(line));
        let partner = s.drag_partner(line).expect("a partner");
        let coincident = s
            .drag_partner_bond(line, ConstraintKind::COINCIDENT)
            .expect("the COINCIDENT of the partner");
        let (identity, concentric) = (
            s.partitions[main].plan.identity_count,
            s.partitions[main].plan.class_counts.0,
        );
        assert_eq!(s.unfix_line_unspecified(line, unknown), 1);
        assert_eq!(s.drag_partner_bond(line, ConstraintKind::PARALLEL), None);
        assert_eq!(s.geometry(partner).kind, GeometryKind::POINT);
        let view = s.bond_globals().view;
        assert_eq!(s.bond_geometry(partner).value(&view), d3u::geom::Vec2::new(1.0, 2.5));
        assert_eq!(s.g_nodes[partner].identity_class, identity + 1);
        assert_eq!(s.g_nodes[partner].classes[..2], [0, concentric + 1]);
        assert_eq!(s.g_nodes[partner].drag.map(|d| d.splittable), Some(1));
        // A line and a point are not identical.
        assert_eq!(s.d_nodes[coincident].flags & 1, 0);
        assert_eq!(s.g_lists[unknown].head(), Some(partner));
    }

    #[test]
    fn set_partner_moves_the_partner_bit() {
        let (mut s, [p1, line, p3]) = drag_line();
        s.set_partner(line, Some(p1));
        assert_ne!(s.g_nodes[p1].flags & G_DRAG_PARTNER, 0);
        s.set_partner(line, Some(p3));
        assert_eq!(s.g_nodes[p1].flags & G_DRAG_PARTNER, 0);
        assert_ne!(s.g_nodes[p3].flags & G_DRAG_PARTNER, 0);
        s.set_partner(line, None);
        assert_eq!(s.g_nodes[p3].flags & G_DRAG_PARTNER, 0);
    }
}
