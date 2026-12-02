//! The pattern construction of a directed distance with a dd alignment (task B.4, part t):
//! `DCM2_directed_distance_constructor::add_pattern_constraints` (0x3bdbb0) and its parts.
//!
//! With a dd alignment that is not 0 and option 10440 (`FDIRECTED_DISTANCE_MODE`) off, slot 2 of the constructor
//! (`constrain_dd_alignment`, 0x3be880) prunes the directed d node. Then the distance becomes a linear pattern: the
//! line L2 is the line L1 moved along the fixed line F by the value of the original DISTANCE. The construction
//! makes, in this sequence:
//!
//! - An internal linear pattern node P with the direction of F and the reference F, at the head of `unknown_list`.
//! - The PARALLEL of P and F with the alignment `ALIGN`.
//! - An internal PATTERNED d node between L1 and L2 with the pattern node P and the multiplier 1. Its initialise makes
//!   the pattern star and its three star d nodes ([`System::prepare_patterned_for_resolve`]).
//! - A `DCM2_directed_r_node` on P: a PATTERN_VALUE with the value of the original DISTANCE.
//!
//! Measured with `gdb` in `x2_comsol_pattern` at step 1219 (the directed DISTANCE nodes c172 and c171 of the solve 6,
//! the dd alignment 1). For c172: the directed d node c265, the supports c266 and c267, the PERPENDICULAR of F and L1
//! c268, the pattern node g72, the PARALLEL c269, the PATTERNED d node c270 (2 rows, the internal statuses 15, 1,
//! 1), the star d nodes c271, c272, and c273 (2 rows each), and the r node c274 (the type 27, the value
//! 0x3fe6666666666666). The counter of the d nodes goes from 268 to 274. c171 gives the same sequence, c275 to c284 and
//! g75, with the value 0.0.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::{Constructor, DirectedClass, not_ported};
use crate::model::arena::Id;
use crate::model::dimension::{DimensionData, flags};
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::NodeList;
use crate::system::System;
use crate::system::nodes::{DNode, GNode, Geometry, RNode};
use crate::system::patterns::PatternGeometry;

/// `DCM_ALIGNMENT_ALIGN`: the alignment of the PARALLEL of the pattern node and F (`r8d` = 2 at 0x3bdcb2).
const ALIGN: i32 = 2;

/// The multiplier of the internal PATTERNED d node: the argument a3 = 1 of `make_pattern_constraint` (0x7a4d00) in
/// `add_pattern_constraint` (0x3ba200), which goes to +28 of the `DCM2_patterned_dimension`.
const MULTIPLIER: i32 = 1;

/// The slots that `DCM2_directed_r_node` (vtable 0xe110f8) replaces in the vtable of `DCM2_r_node` (0xe0fa80), read
/// with `gdb` in the loaded library: (slot, name, address). The destructors (slots 0 and 1) are not in the table. The
/// vtable of an r node has the slots 0 to 173.
pub const DIRECTED_R_OVERRIDES: [(u16, &str, u32); 8] = [
    (72, "DCM2_directed_r_node::originating", 0x94_4750),
    (74, "DCM2_directed_r_node::original_vn", 0x94_4740),
    (95, "DCM2_directed_r_node::solved_value", 0x93_ecd0),
    (117, "DCM2_directed_r_node::set_dimension_value", 0x93_ed70),
    (150, "DCM2_directed_r_node::export_class", 0x92_ca00),
    (151, "DCM2_directed_r_node::export_name", 0x94_4760),
    (158, "DCM2_directed_r_node::effective_value", 0x93_ec10),
    (170, "DCM2_directed_r_node::from_directed", 0x94_4730),
];

impl<F: Application> System<F> {
    /// `DCM2_directed_distance_constructor::add_pattern_constraints(L1, L2, F, s1, s2)` (0x3bdbb0). The result is the
    /// third star d node of the pattern star. O(1) plus the star of the PATTERNED d node.
    ///
    /// 1. A null support s1 would get the COINCIDENT of g1 and L1 (`make_constraint`, 0x5f0ff0, with the type 6 and
    ///    the star component 3), and a null s2 the COINCIDENT of g2 and L2. `add_directed_constraints` makes the two
    ///    supports before slot 2, thus the port has no argument for them.
    /// 2. The r node list is the system radius list (+152). The direction d of F is slot 172 of its geometry
    ///    (`direction(true, true)`).
    /// 3. [`Self::new_internal_linear_pattern_node`] makes the node P, and P goes onto the g stack. Then the
    ///    non-virtual `DCM2_g_node::initialise` (0x5fa9b0, [`Self::initialise_base_g_node`]): slot 194 of a pattern
    ///    node (0x79f7b0) does not run.
    /// 4. `make_constraint(P, F, PARALLEL, list, ALIGN, +137)` (0x6003f0, [`Self::make_aligned_constraint`]) goes onto
    ///    the d stack.
    /// 5. Slot 211 of the geometry of P: [`Self::initialise_pattern_value`] with `DCM2_dimension_data::value` of the
    ///    original data. The application does not supply the value of P (slot 105, `app_supplies_value`, is the base
    ///    0x34bf00), and the manager globals byte +33 (the PGM path) is 0 (measured), thus only +392 changes.
    /// 6. Slot 4 (`add_pattern_constraint`, 0x3ba200): [`Self::make_internal_pattern_constraint`] of L1, L2, and P.
    /// 7. Slot 291 of the PATTERNED d node (`pattern_star`, 0x3bea90) gives the star (+320). The star goes onto the g
    ///    stack, and the PATTERNED d node, the star d node +528, and the star d node +536 go onto the third stack.
    /// 8. The data (slot 40) of the star d node +544 gets bit 29 (`NOT_NEGATIVE`) of the original data.
    /// 9. In a localising mode (`solving_mode_localising`), the value of the pattern becomes (q2 − q1) · d for the
    ///    base points q1 and q2 of the two ends of the PATTERNED d node.
    /// 10. [`Self::make_directed_r`] on P, with the original DISTANCE, goes onto the fourth stack. Then
    ///     `DCM2_geometry::store_in_cache` of the geometry of P, which does nothing with no node information cache.
    ///
    /// Measured with `gdb` in `x2_comsol_pattern`: the two supports are not null, slot 211 is 0x5b1430, slot 4 is
    /// 0x3ba200, and the mode is not localising in each of the 18 calls.
    ///
    /// # Panics
    ///
    /// For a localising mode: task B.4 (part t). Also as the called functions.
    pub(super) fn add_pattern_constraints(
        &mut self,
        c: &mut Constructor,
        lines: [Id<GNode>; 2],
        fixed: Id<GNode>,
    ) -> Id<DNode> {
        let [l1, l2] = lines;
        let r_list = self.system_radius_list(c.p);
        let view = self.bond_globals().view;
        let direction = self.bond_geometry(fixed).direction(&view);
        let node = self.new_internal_linear_pattern_node(c.p, direction, fixed);
        c.g_stack.push(node);
        self.initialise_base_g_node(c.p, node);
        let parallel = self.make_aligned_constraint(node, fixed, ConstraintKind::PARALLEL, c.list, ALIGN);
        c.d_stack.push(parallel);
        let value = self.d_nodes[c.d].data.value();
        self.initialise_pattern_value(node, value);
        let patterned = self.make_internal_pattern_constraint([l1, l2], node, c.list);
        let star = self.d_nodes[patterned]
            .star
            .expect("the initialise of a PATTERNED d node makes its star");
        let [d1, d2, d3] = self.star_d_nodes(star);
        c.g_stack.push(star);
        c.patterned.extend([patterned, d1, d2]);
        let sign = self.d_nodes[c.d].data.flags & flags::NOT_NEGATIVE;
        let data = &mut self.d_nodes[d3].data;
        data.flags = (data.flags & !flags::NOT_NEGATIVE) | sign;
        if self.solving_mode_localising(c.p) {
            not_ported(
                "the pattern value of a localising mode in add_pattern_constraints",
                0x3b_dbb0,
                "B.4 (part t)",
            );
        }
        let readout = self.make_directed_r(node, r_list, c.d);
        c.readouts.push(readout);
        d3
    }

    /// The internal linear pattern node of [`Self::add_pattern_constraints`]: `DCM2_linear_pattern(null, d, g2, mg,
    /// true)` (0x5bdd80) with the direction `direction`, then `DCM2_linear_pattern_node(geometry, reference,
    /// unknown_list, null)` (0x7a0980, [`Self::insert_pattern_node`]). O(1).
    ///
    /// The geometry has the type 16, no application pointer, +32 = 0 (internal), the value (+392) 0.0, and the axis
    /// (+408) `direction`. The node gets the next geometry creation number (measured: g72 after g71).
    fn new_internal_linear_pattern_node(
        &mut self,
        p: Id<crate::system::Partition>,
        direction: d3u::geom::Vec2,
        reference: Id<GNode>,
    ) -> Id<GNode> {
        let mut geometry = Geometry::new(GeometryKind::LINEAR_PATTERN, AppPtr::NULL, false);
        geometry.internal = true;
        geometry.pattern = Some(PatternGeometry::linear(direction));
        self.insert_pattern_node(p, geometry, reference)
    }

    /// `DCM2_g_node::make_pattern_constraint(L1, L2, P, 1, list, null, true)` (0x7a4d00) of `add_pattern_constraint`
    /// (slot 4 of the constructor, 0x3ba200): an internal PATTERNED d node. O(1) plus the star.
    ///
    /// 1. A `DCM2_patterned_dimension` (the vtable 0xd8da88): `DCM2_dimension(16, 0.0, NON_RIGID)` with the multiplier 1
    ///    at +28.
    /// 2. `DCM2_patterned_d_node(dimension, L1, L2, P, list, null, false)` (0x7be650): the d node constructor at the
    ///    head of `list` with the next creation number ([`Self::construct_plain_d_node`]), the
    ///    `DCM2_patterned_dimension_data` with the dimension, and the hx node of P. The d node is in the system
    ///    dimension list, thus `DCM2_d_node::system` is true, and P does not get the d node as an application d node.
    ///    Then the data of [`Self::init_patterned_d_node`] and the multiplier 1 of the dimension.
    /// 3. Slot 39 (`just_constructed`), slot 50 (`update_cache(true)`, 0x4080d0, [`Self::update_d_cache`]: the
    ///    multiplier comes from the dimension and the pp alignment from its slot 24, with no callback), and slot 51
    ///    (`initialise(false, true, false)`, the base 0x414740). The activate of that initialise (slot 52, 0x7bda10)
    ///    calls `prepare_for_resolve` (0x7bda80) because the d node has no star.
    /// 4. +344 gets the argument a5, which is null.
    ///
    /// Measured with `gdb` in `x2_comsol_pattern`: the vtable slot 24 of the dimension is the base `pp_alignment`
    /// (0x388dc0), slot 27 is 0x37f8e0, slot 50 is 0x4080d0, and the data after slot 51 has the flags 0x22000000, the
    /// roots 1, 1, 0, the alignments 0, 2, 3, 3, and the multiplier 1. The d node has the internal statuses 15, 1, 1
    /// and the flag word +296 = 0.
    fn make_internal_pattern_constraint(
        &mut self,
        lines: [Id<GNode>; 2],
        pattern: Id<GNode>,
        list: Id<NodeList<DNode>>,
    ) -> Id<DNode> {
        let [l1, l2] = lines;
        let d = self.construct_plain_d_node(l1, l2, ConstraintKind::PATTERNED, list);
        let kinds = (self.geometry(l1).kind, self.geometry(l2).kind);
        let mut data = DimensionData::new(ConstraintKind::PATTERNED, false, 0.0, 0, Some(0.0), Some(kinds));
        self.constructor_sign(&mut data, 0.0);
        self.d_nodes[d].data = data;
        self.d_nodes[d].extra[0] = Some(pattern);
        self.init_patterned_d_node(d, pattern);
        if let Some(patterned) = self.patterned.get_mut(&d) {
            patterned.internal_multiplier = Some(MULTIPLIER);
            patterned.multiplier = MULTIPLIER;
        }
        self.just_constructed(d);
        self.update_d_cache(d, true);
        self.initialise_d_node_with(d, Some(false));
        d
    }

    /// `DCM2_g_node::make_directed_r(list, d)` (0x3bdac0) on the pattern node `node` for the original DISTANCE `d`.
    /// O(1).
    ///
    /// 1. v = slot 95 of `d` (`solved_value`, 0x400f60, [`Self::solved_value`]), and the rigidity is bit 0 of +232.
    /// 2. `DCM2_dimension(27, v, rigidity)` and `DCM2_directed_r_node(d, dimension, node, list)` (0x941ac0): the r
    ///    node constructor at the head of `list` with the next creation number, the data of the dimension,
    ///    `set_dimension_properties`, the radius bond at the head of the list +176 of `node`, and +256 = `d`.
    /// 3. `DCM2_v_node::make_readout` (0xb853f0) is empty.
    /// 4. `DCM2_v_node::variable_g` of `d` is null (else `replace_variable_v` with the r node).
    /// 5. Slot 51 (`DCM2_r_node::initialise(false, true, false)`, 0x943780, [`Self::initialise_r_node`]).
    /// 6. `replaced_by(d)` (the chain +272) gives the directed d node, and its slot 80 (`directed_d_node`, 0x416d90)
    ///    gives that node again. Its +336 gets the r node.
    ///
    /// Measured with `gdb` in `x2_comsol_pattern`: slot 95 is 0x400f60, the r node is in the system radius list, its
    /// data has the value of the original and the flags 0x30000001, and after slot 51 its internal statuses are 1, 1, 1.
    ///
    /// # Panics
    ///
    /// For a variable of `d`, and if `d` has no directed d node: task B.4 (part t).
    fn make_directed_r(&mut self, node: Id<GNode>, list: Id<NodeList<RNode>>, d: Id<DNode>) -> Id<RNode> {
        if self.dimension_has_variable(d) {
            not_ported("replace_variable_v in make_directed_r", 0x3b_dac0, "B.4 (part t)");
        }
        let value = self.solved_value(d);
        let rigidity = i32::from(self.d_nodes[d].rigid);
        let r = self.insert_r_node(list, AppPtr::NULL, node, ConstraintKind::PATTERN_VALUE, Some(value));
        let readout = &mut self.r_nodes[r];
        readout.data.rigidity = rigidity;
        readout.directed = Some(d);
        self.initialise_r_node(r);
        let Some(directed) = self.directed_d_node_of(d) else {
            not_ported(
                "make_directed_r of a d node with no directed d node",
                0x3b_dac0,
                "B.4 (part t)",
            );
        };
        if let Some(DirectedClass::Directed { readout, .. }) = &mut self.d_nodes[directed].directed_class {
            *readout = Some(r);
        }
        r
    }

    /// The value of slot 158 of the r node `r` (`effective_value(null, &v)`). O(1).
    ///
    /// - A plain r node (`DCM2_r_node::effective_value`, 0x93e070): the value of its dimension data.
    /// - A `DCM2_directed_r_node` (0x93ec10): `DCM2_dimension_data::value` of the data (slot 40) of the original d
    ///   node (`from_directed`, +256). The value is negated if bit 29 (`NOT_NEGATIVE`, the bit 0x20 of the byte +123)
    ///   of that data is clear.
    /// - A `DCM2_int_patt_val_r_node` (0x7a6650): [`Self::int_patt_val_value`].
    #[must_use]
    pub(crate) fn r_effective_value(&self, r: Id<RNode>) -> f64 {
        if let Some(value) = self.int_patt_val_value(r, false) {
            return value;
        }
        let node = &self.r_nodes[r];
        let Some(original) = node.directed else {
            return node.data.value();
        };
        let data = &self.d_nodes[original].data;
        let value = data.value();
        let negated = data.flags & flags::NOT_NEGATIVE == 0;
        if negated { -value } else { value }
    }

    /// The stop of a ported function of the base class `DCM2_r_node` (slot `slot`) for a `DCM2_directed_r_node`, with
    /// the table [`DIRECTED_R_OVERRIDES`], and for a `DCM2_int_patt_val_r_node`, with the table
    /// [`crate::system::patterns::INT_PATT_VAL_R_OVERRIDES`]. O(k) in the rows of the tables.
    ///
    /// # Panics
    ///
    /// If `r` is a directed r node and its class replaces `slot`: task B.4 (part t). If `r` is an int patt val r node
    /// and its class replaces `slot` with a function that the port does not have: task C.1gk.
    pub(crate) fn stop_at_directed_r_override(&self, r: Id<RNode>, slot: u16) {
        if self.r_nodes[r].int_patt_val.is_some()
            && let Some(&(_, name, address)) = crate::system::patterns::INT_PATT_VAL_R_OVERRIDES
                .iter()
                .find(|o| o.0 == slot)
        {
            not_ported(&format!("{name} (slot {slot})"), address, "C.1gk");
        }
        if self.r_nodes[r].directed.is_none() {
            return;
        }
        if let Some(&(_, name, address)) = DIRECTED_R_OVERRIDES.iter().find(|o| o.0 == slot) {
            not_ported(&format!("{name} (slot {slot})"), address, "B.4 (part t)");
        }
    }
}
