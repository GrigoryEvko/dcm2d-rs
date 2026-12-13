//! The symmetry star of a SYMMETRIC (9) d node (task B.4, part f).
//!
//! Slot 89 (`prepare_for_resolve`, 0x413700) of a SYMMETRIC d node makes a star with `make_star` (0x40e0a0): one star
//! g node (`DCM2_symmetry_star`, 0x238 bytes, vtable 0xe1e4e8) and three star d nodes (`DCM2_symmetry_d_node`, 0x138
//! bytes, vtable 0xe1da40). These classes are subclasses of `DCM2_rigid_star_node` (vtable 0xe0ee28) and of
//! `DCM2_rigid_star_d_node` (vtable 0xe1b6d8). The first bonds of the star d nodes are on g1 and g2 (the type 40,
//! `SYMMETRY`) and on the axis (the type 41, `AXIS_SYMMETRY`). The second bonds are on the star g node.
//!
//! The SYMMETRIC d node stays in the dimension list with passive bonds and the status 15. The loader of a star d node
//! (slot 326, 0x682c30) puts the dimension data of the SYMMETRIC d node into the bond (slot 298,
//! `original_dimension_data`), thus a root function writes that data.
//!
//! [`SYMMETRY_D_OVERRIDES`] and [`SYMMETRY_STAR_G_SLOTS`] give the slots of the two classes that differ from the base
//! classes, measured with `gdb` in the vtables of the loaded library.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::System;
use super::nodes::{DNode, GNode, Geometry};
use super::star::{StarData, StarKind};
use crate::construct::bond::BondData;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::move_to_list;

/// The slots of the primary d node vtable (2 to 331) that `DCM2_symmetry_d_node` (0xe1da40) overrides: the slot, the
/// function, and its address. The base is the vtable of `DCM2_d_node` (0xdb7590). Slot 60 is not in the table: the
/// class uses the base `set_root_number` (0x4013c0), which has a branch for a star d node.
pub const SYMMETRY_D_OVERRIDES: &[(u16, &str, u32)] = &[
    (51, "DCM2_rigid_star_d_node::initialise", 0x9c_cbf0),
    (58, "DCM2_star_d_node::prune", 0x9c_af90),
    (61, "DCM2_star_d_node::free_subgraph", 0x9c_ad50),
    (63, "DCM2_star_d_node::move_dependent", 0x9c_ada0),
    (72, "DCM2_star_d_node::originating", 0x9c_aff0),
    (93, "DCM2_star_d_node::measure_dimension", 0x9c_ad40),
    (99, "DCM2_star_d_node::numerical_resolve", 0x9c_b290),
    (100, "DCM2_star_d_node::numerical_passify_all_active", 0x9c_b360),
    (101, "DCM2_star_d_node::numerical_move_dependent", 0x6f_05c0),
    (102, "DCM2_star_d_node::numerical_move_supports", 0x9c_b130),
    (119, "DCM2_star_d_node::ok_for_last_chance_subdiag", 0x6f_05b0),
    (126, "DCM2_star_d_node::satisfied_cached", 0x79_9710),
    (127, "DCM2_star_d_node::satisfied_to_lower_res_cached", 0x79_97d0),
    (130, "DCM2_symmetry_d_node::application_partner", 0xad_df80),
    (132, "DCM2_symmetry_d_node::allocate_foa_data", 0x53_e650),
    (147, "DCM2_star_d_node::between_rigid", 0x9c_bfe0),
    (151, "DCM2_symmetry_d_node::export_name", 0xad_e050),
    (156, "DCM2_symmetry_d_node::effective_value", 0xad_dd60),
    (185, "DCM2_star_d_node::pre_resolve_and_passify", 0x86_1720),
    (204, "DCM2_rigid_star_d_node::angle", 0x9c_b970),
    (210, "DCM2_rigid_star_d_node::update_type_classes", 0x27_d350),
    (221, "DCM2_symmetry_d_node::symmetry_d_node", 0xad_e040),
    (263, "DCM2_star_d_node::within_set", 0x9c_ba10),
    (267, "DCM2_rigid_star_d_node::prune_centre_component", 0x9c_b710),
    (268, "DCM2_rigid_star_d_node::prune_angle_component", 0x9c_b610),
    (269, "DCM2_rigid_star_d_node::prune_non_angle_component", 0x9c_b690),
    (276, "DCM2_star_d_node::constraint_solvability_state", 0x9c_b1e0),
    (277, "DCM2_star_d_node::star_partner", 0x9c_aef0),
    (278, "DCM2_star_d_node::star_partner_h", 0x9c_af40),
    (279, "DCM2_star_d_node::star_node", 0x9c_ad20),
    (280, "DCM2_rigid_star_d_node::rigid_star_node", 0x9c_b060),
    (281, "DCM2_star_d_node::star_third_node", 0x9c_ae90),
    (282, "DCM2_star_d_node::star_orig_gact", 0x9c_adf0),
    (283, "DCM2_star_d_node::star_orig_goth", 0x9c_ae40),
    (288, "DCM2_symmetry_d_node::symmetry_star", 0xad_ded0),
    (291, "DCM2_rigid_star_d_node::pattern_star", 0x9c_b8d0),
    (296, "DCM2_rigid_star_d_node::equal_relative_transform_star", 0x9c_b790),
    (298, "DCM2_symmetry_d_node::original_dimension_data", 0xad_df10),
    (299, "DCM2_symmetry_d_node::original_dimension_data", 0xad_df10),
    (303, "DCM2_rigid_star_d_node::active_angle_component", 0x9c_b510),
    (304, "DCM2_rigid_star_d_node::active_centre_component", 0x9c_b590),
    (324, "DCM2_rigid_star_d_node::rigid_star_d_node", 0x9c_ad00),
    (325, "DCM2_rigid_star_d_node::rigid_star_d_node", 0x9c_ad00),
    (326, "DCM2_star_d_node::load_into_bond", 0x68_2c30),
    (328, "DCM2_rigid_star_d_node::n_angular_constraints", 0x9c_c8f0),
    (329, "DCM2_rigid_star_d_node::n_positional_constraints", 0x9c_c470),
    (330, "DCM2_rigid_star_d_node::n_internal_freedom_constraints", 0x9c_bbd0),
];

/// The slots of `DCM2_symmetry_star` (0xe1e4e8): the overrides of the g node vtable `DCM2_g_node` (0xe0cb18, slots 2
/// to 366), without the export functions (358, 361, 362, 363), and then the slots 367 to 374 of the star classes. The
/// base g node vtable ends at slot 366.
pub const SYMMETRY_STAR_G_SLOTS: &[(u16, &str, u32)] = &[
    (130, "DCM2_star_node::star_node", 0x59_91e0),
    (131, "DCM2_rigid_star_node::rigid_star_node", 0x7a_5a40),
    (132, "DCM2_symmetry_star::symmetry_star", 0xae_21f0),
    (165, "DCM2_star_node::resolvable", 0x9c_cd10),
    (174, "DCM2_symmetry_star::resolve", 0xae_23e0),
    (178, "DCM2_star_node::mark_resolved", 0x9c_cdb0),
    (185, "DCM2_star_node::compute", 0x9c_cd40),
    (220, "DCM2_star_node::lc_stack_as_support", 0x67_4fc0),
    (318, "DCM2_star_node::generate_foa_data", 0x53_4220),
    (367, "DCM2_rigid_star_node::prune_whole", 0x93_1c50),
    (368, "DCM2_symmetry_star::originating", 0xae_24a0),
    (369, "DCM2_symmetry_star::ext", 0xae_2490),
    (370, "DCM2_rigid_star_node::tc_third", 0x93_1720),
    (371, "DCM2_star_node::ted_star", 0x39_a4b0),
    (372, "DCM2_star_node::t_star", 0x39_a4c0),
    (373, "DCM2_rigid_star_node::satisfied", 0x93_16b0),
    (374, "DCM2_symmetry_star::component_satisfied", 0xae_2240),
];

/// `DCM2_star_component` 3: the two components (the centre and the angle) are active.
const BOTH_COMPONENTS: i32 = 3;
/// The status `REDUNDANT` that slot 29 writes into the SYMMETRIC d node (`mov esi, 0Fh` at 0x4137fe).
const REDUNDANT: i32 = 15;
/// The bit of the dimension flags (+120) that `prepare_for_resolve` (0x413700) clears.
const FLAG_800000: u32 = 0x80_0000;
/// The bit of the dimension flags (+120) that the star loader copies into the byte +242 of the bond.
const FLAG_40: u32 = 0x40;

/// The data of a `DCM2_rigid_star_node` (+552).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct RigidStarData {
    /// The active components (+552, `DCM2_star_component`): 1 the centre, 2 the angle, 3 the two. The constructor
    /// (0x931860) writes the argument, which is 3 for `DCM2_symmetry_star` (0xae2450).
    pub component: i32,
}

impl RigidStarData {
    /// `DCM2_rigid_star_node::active_angle()` (0x9318f0): the component is 2 or 3. O(1).
    #[must_use]
    pub const fn active_angle(self) -> bool {
        matches!(self.component, 2 | 3)
    }

    /// `DCM2_rigid_star_node::active_centre()` (0x9319d0): the component without bit 1 is 1. O(1).
    #[must_use]
    pub const fn active_centre(self) -> bool {
        self.component & !2 == 1
    }
}

impl<F: Application> System<F> {
    /// Return the star g node of a star d node of a symmetry star (slot 279 with the class `DCM2_symmetry_star`), or
    /// `None` for another d node. O(1).
    #[must_use]
    pub fn symmetry_star_of_d(&self, d: Id<DNode>) -> Option<Id<GNode>> {
        let star = self.star_of_d(d)?;
        let kind = self.g_nodes[star].star.as_ref()?.kind;
        (kind == StarKind::Symmetry).then_some(star)
    }

    /// The three star d nodes of a star g node (+528, +536, +544). O(1).
    ///
    /// # Panics
    ///
    /// If `star` is not a star g node with its three d nodes.
    #[must_use]
    pub fn star_d_nodes(&self, star: Id<GNode>) -> [Id<DNode>; 3] {
        self.g_nodes[star]
            .star
            .as_ref()
            .expect("a star g node has its data")
            .d_nodes
            .map(|x| x.expect("a star g node has three star d nodes"))
    }

    /// The d node that holds the data that the loader of `d` uses: the SYMMETRIC d node for a star d node of a
    /// symmetry star (slot 298, `original_dimension_data`, 0xaddf10), and `d` for each other d node. O(1).
    #[must_use]
    pub fn original_data_owner(&self, d: Id<DNode>) -> Id<DNode> {
        self.symmetry_star_of_d(d).map_or(d, |star| {
            self.g_nodes[star]
                .star
                .as_ref()
                .expect("a star g node has its data")
                .origin
        })
    }

    /// `DCM2_symmetric_d_node::prepare_for_resolve(a1, null, null)` (slot 89, 0x413700). O(1).
    ///
    /// 1. `make_star(true)` (0x40e0a0): refer to [`Self::make_symmetry_star`].
    /// 2. Slot 51 (`DCM2_rigid_star_d_node::initialise(false, a1, false)`, 0x9ccbf0) of d1, d2, and d3: refer to
    ///    [`Self::initialise_rigid_star_d_node`].
    /// 3. `collect_constraint_loops(0)` (0x316130): it is true with the default options. Then the original makes a
    ///    `DCM2_constraint_loop(this, ...)` (0x317620, the kind 2) with this SYMMETRIC d node and adds d3. Step 8 adds
    ///    the new equal radius d nodes, then `loop_complete` (0x316910). The loop goes into the loop list of the
    ///    partition (+256), and it changes only the over-defined statuses (`process_statuses`): the port keeps the
    ///    members in [`super::plan::PlanState::symmetry_star_loops`].
    /// 4. `DCM2_h_node::passify` (0x61dbb0) of the two bonds, then slot 29 `set_status(REDUNDANT, 0)`.
    /// 5. The bit 0x800000 of the dimension flags (slot 40, `dimension_data`) goes.
    /// 6. Slot 258 (`DCM2_d_node::set_alignment(null)`, 0x3ff6b0).
    /// 7. `prune_unintended_symmetric_components` (0x40e250): the switch on +352 does nothing for the component 3.
    ///    `add_d` (0x642db0) always gives the component 3 to a new SYMMETRIC d node.
    /// 8. Two circles get the internal EQUAL_RADIUS in `system_dimension_list`: refer to
    ///    `make_symmetric_equal_radii`.
    ///
    /// # Panics
    ///
    /// For two circles, if slot 276 with the bond members 1 ([`Self::ends_solvability_state`]) does not give 4, and for
    /// two ellipses: task B.4.
    pub fn prepare_symmetric_for_resolve(&mut self, d: Id<DNode>, a1: bool) {
        let star = self.make_symmetry_star(d, true);
        let star_d_nodes = self.star_d_nodes(star);
        for x in star_d_nodes {
            self.initialise_rigid_star_d_node(x, a1);
        }
        let p = self.partition_of_d(d);
        let looped = self.collect_constraint_loops(p, 0);
        self.make_passive(d);
        self.set_d_status(d, REDUNDANT);
        self.d_nodes[d].data.flags &= !FLAG_800000;
        self.set_alignment(d);
        let radii = self.make_symmetric_equal_radii(d, a1);
        if looped {
            let mut members = vec![d, star_d_nodes[2]];
            members.extend(radii);
            self.partitions[p].plan.symmetry_star_loops.push(members);
        }
    }

    /// Step 8 of [`Self::prepare_symmetric_for_resolve`] (0x413850 thru 0x413a80): the internal equal radius d nodes
    /// of a SYMMETRIC d node of two circles. O(1).
    ///
    /// 1. If g1 (the g node of the first bond) is not a circle (2), an ellipse (3), or a fixed-radius circle (12),
    ///    the function makes nothing.
    /// 2. Slot 276 of this (`constraint_solvability_state(1, 0, 0)`, 0x3ffe90): refer to
    ///    [`Self::ends_solvability_state`]. The states 2 and 4 go to the make. The states 0 and 1 go to the make only
    ///    if `DCM2_equal_radii(g1, g2, L)` (0x5c0600, L the linear resolution of the manager globals +88) is false.
    ///    The other states make nothing.
    /// 3. Two circles (the types 2 and 12): `make_constraint(g1, g2, EQUAL_RADIUS, system_dimension_list, null, false,
    ///    null, a1, NOT_SPECIFIED, 3, false)` (0x5f0ff0) goes to +328 ([`System::symmetric_equal_radii`]). The
    ///    argument a5 is false (`r9d` = 0), thus `prune_identity_class` does not occur: refer to
    ///    `make_unpruned_constraint`. Two ellipses get EQUAL_MAJOR_RADIUS (44) at +328 and EQUAL_MINOR_RADIUS
    ///    (45) at +336.
    /// 4. If the constraint loop of step 3 of [`Self::prepare_symmetric_for_resolve`] exists, the new d nodes go into
    ///    it, then `loop_complete` (0x316910). The result is the new d nodes in the sequence of the adds to the loop
    ///    (the major radius first), which the caller adds to the loop.
    ///
    /// The argument a1 goes to slot 51 of the new d node (`initialise(0, a1, 0)`, 0x414740). There, a1 lets slot 210
    /// (`update_type_classes`) run, and that slot returns at once because `modify_type_classes` is false (measured).
    ///
    /// Measured with `gdb` in each of the eight solves of `x2_comsol_mirror`: the SYMMETRIC d node of the two circles
    /// has a null +288, its two circles are free (+140 = 2), and slot 276 gives 4. The new EQUAL_RADIUS has the
    /// creation number 92 in the first solve and 139 in the second, 1 row, and the flag word +296 = 0. It is the head
    /// of `system_dimension_list`. `process_new_constraint` (0x85d640) does not occur. The type 12 goes to the same
    /// block as the type 2 (0x413930): the port of the type 12 is from the disassembly only.
    ///
    /// # Panics
    ///
    /// For a1 false, and for a state other than 4: task B.4. No scenario gives them.
    fn make_symmetric_equal_radii(&mut self, d: Id<DNode>, a1: bool) -> Vec<Id<DNode>> {
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let kind = self.geometry(g1).kind.0;
        if !matches!(kind, 2 | 3 | 12) {
            return Vec::new();
        }
        match self.ends_solvability_state(d, 0) {
            4 => {}
            state @ (0 | 1) => panic!(
                "DCM2_equal_radii (0x5c0600) of symmetric_d_node::prepare_for_resolve (0x413700) with the \
                 solvability state {state} comes with task B.4"
            ),
            2 => panic!(
                "the solvability state 2 (a frozen end) of symmetric_d_node::prepare_for_resolve (0x413700) comes \
                 with task B.4"
            ),
            state => panic!(
                "the solvability state {state} of symmetric_d_node::prepare_for_resolve (0x413700), which makes no \
                 equal radius, comes with task B.4"
            ),
        }
        assert!(
            a1,
            "the EQUAL_RADIUS of symmetric_d_node::prepare_for_resolve (0x413700) with a1 false comes with task B.4"
        );
        let list = self.partitions[self.partition_of_d(d)].system_dimensions;
        if kind == 3 {
            // Two ellipses: EQUAL_MAJOR_RADIUS (44) at +328, then EQUAL_MINOR_RADIUS (45) at +336, with the same
            // arguments.
            let major = self.make_unpruned_constraint(g1, g2, ConstraintKind::EQUAL_MAJOR_RADIUS, list);
            let minor = self.make_unpruned_constraint(g1, g2, ConstraintKind::EQUAL_MINOR_RADIUS, list);
            self.symmetric_equal_radii.insert(d, [Some(major), Some(minor)]);
            return vec![major, minor];
        }
        let radius = self.make_unpruned_constraint(g1, g2, ConstraintKind::EQUAL_RADIUS, list);
        self.symmetric_equal_radii.insert(d, [Some(radius), None]);
        vec![radius]
    }

    /// `DCM2_d_node::constraint_solvability_state(1, graph, false)` (slot 276, 0x3ffe90) with the bond members 1: the
    /// solvability state of the two ends of `d`. O(1).
    ///
    /// The computer (0x540420) holds g1 (+1016) and g2 (+1008). Only the bond members 0 and 2 (`(a2 & ~2) == 0` at
    /// line 79 of the decompiled constructor) add the third node (slot 172), the fourth node (slot 173), the variable,
    /// and the node of slot 77, and only the members 0 add the t nodes. Thus the axis of a SYMMETRIC d node does not
    /// count. The states of the two ends give the result as for [`Self::constraint_solvability_state`].
    ///
    /// # Panics
    ///
    /// For a star d node (slot 276 of its class, 0x9cb1e0) and for a d node with the equal distance handler (+288,
    /// whose slot 8 can give 4): task B.4.
    #[must_use]
    pub fn ends_solvability_state(&self, d: Id<DNode>, graph: i32) -> i32 {
        assert!(
            self.star_of_d(d).is_none() && self.d_nodes[d].equal.is_none(),
            "constraint_solvability_state(1, {graph}, false) (0x3ffe90) of a star d node or of a d node with +288 \
             comes with task B.4"
        );
        let [h1, h2] = self.d_nodes[d].bonds;
        let states = [self.bonds[h2].g_node, self.bonds[h1].g_node].map(|g| self.solvability_global_state(g, graph));
        Self::solvability_of_states(&states)
    }

    /// `DCM2_symmetric_d_node::make_star(a1)` (0x40e0a0). The result is the star g node. O(1).
    ///
    /// 1. The star g node: `DCM2_symmetry_star(this, unknown_list, global data, globals)` (0xae2450). The constructor
    ///    of `DCM2_rigid_star_node` (0x931860) calls the star constructor (0x9cce20) with the type 15 (`STAR_NODE`),
    ///    which puts the node at the head of `unknown_list`. Then +552 = 3 (the component), +136 (the freedoms) = 0,
    ///    and +144 (the identity class) = −1. The symmetry star keeps this at +560. Then +320 of this = the star.
    /// 2. With `a1`: slot 194 of the star (`DCM2_g_node::initialise`, 0x5fa9b0).
    /// 3. The three star d nodes `DCM2_symmetry_d_node(type, g, star, system_dimension_list)` (0xade020): the type 40
    ///    on g1, the type 40 on g2, and the type 41 on the axis (+312). The constructor is the d node constructor
    ///    with no dimension, as [`Self::new_star_d_node`].
    /// 4. `set_star(d1, d2, d3)` (0x9ccec0), and slot 39 (`just_constructed`, 0x412f50) of d1, d2, and d3.
    ///
    /// # Panics
    ///
    /// If the d node has no axis.
    pub fn make_symmetry_star(&mut self, d: Id<DNode>, a1: bool) -> Id<GNode> {
        let p = self.partition_of_d(d);
        let mut geometry = Geometry::new(GeometryKind::STAR_NODE, AppPtr::NULL, false);
        geometry.internal = true;
        let bonds = self.bond_lists.insert(crate::model::list::NodeList::new());
        let star = self.insert_g_node(geometry, bonds);
        let unknown = self.partitions[p].unknown;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, star, Some(unknown), None);
        let node = &mut self.g_nodes[star];
        node.freedoms = 0;
        node.identity_class = -1;
        node.star = Some(Box::new(StarData {
            kind: StarKind::Symmetry,
            d_nodes: [None; 3],
            origin: d,
            aligned: true,
        }));
        node.rigid_star = Some(RigidStarData {
            component: BOTH_COMPONENTS,
        });
        self.d_nodes[d].star = Some(star);
        if a1 {
            self.initialise_g_node(p, star);
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let axis = self.d_nodes[d].extra[0].expect("a SYMMETRIC d node has its axis at +312");
        let list = self.partitions[p].system_dimensions;
        let d1 = self.new_star_d_node(list, ConstraintKind::SYMMETRY, g1, star);
        let d2 = self.new_star_d_node(list, ConstraintKind::SYMMETRY, g2, star);
        let d3 = self.new_star_d_node(list, ConstraintKind::AXIS_SYMMETRY, axis, star);
        self.g_nodes[star].star.as_mut().expect("the star has its data").d_nodes = [Some(d1), Some(d2), Some(d3)];
        for x in [d1, d2, d3] {
            self.just_constructed(x);
        }
        star
    }

    /// `DCM2_rigid_star_d_node::initialise(a1, a2, a3)` (slot 51, 0x9ccbf0) with `(false, a2, false)`. O(1).
    ///
    /// 1. `DCM2_star_d_node::initialise` (0x9cca40): refer to [`Self::initialise_star_d_node`]. Its activate calls
    ///    slot 60, the base `set_root_number` (0x4013c0) with its star branch: refer to
    ///    [`Self::set_star_root_number`]. Slot 210 (`update_type_classes`, 0x27d350) acts only on d1 and only if
    ///    `modify_type_classes` is true: it makes the `DCM2_tc_rigid_star_h_node` type classes, which the port does
    ///    not keep.
    /// 2. If the third node of the star (slot 281) is the g node of the first bond, the rows (+248) become slot 64
    ///    (`n_constraints`) of d1.
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a symmetry star.
    pub fn initialise_rigid_star_d_node(&mut self, d: Id<DNode>, a2: bool) {
        self.initialise_star_d_node(d, a2);
        let star = self
            .symmetry_star_of_d(d)
            .expect("a rigid star d node has its symmetry star at its second bond");
        let [d1, _, d3] = self.star_d_nodes(star);
        let third = self.bonds[self.d_nodes[d3].bonds[0]].g_node;
        if third == self.bonds[self.d_nodes[d].bonds[0]].g_node {
            self.d_nodes[d].rows = self.d_nodes[d1].rows;
        }
    }

    /// The base `DCM2_d_node::set_root_number(0)` (slot 60, 0x4013c0) of a star d node of a symmetry star: refer to
    /// [`Self::set_star_branch_root_number`]. The root function writes the data of the SYMMETRIC d node. O(1).
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a symmetry star.
    pub fn set_star_root_number(&mut self, d: Id<DNode>) {
        let star = self
            .symmetry_star_of_d(d)
            .expect("the star branch of set_root_number (0x4013c0) needs a star");
        self.set_star_branch_root_number(d, star, 0);
    }

    /// `DCM2_star_d_node::load_into_bond(b, h, null, with_value)` (slot 326, 0x682c30) of a star d node of a symmetry
    /// star. The result is the bond data and `true`. O(1).
    ///
    /// The data of the bond is a copy of the data of the SYMMETRIC d node (slot 298). With T the third node (the
    /// axis), A the first end (`gact_node`), and O the second end (`goth_node`):
    ///
    /// - The star d node of T: `DCM2_bond_data(T, A, O, data)` (0x2bc3c0). The order (+40) is `true`.
    /// - The star d node of an end E: `DCM2_bond_data(E, partner(E), T, data)`, with slot 277 (`star_partner`,
    ///   `DCM2_star_node::partner`) for the partner. The order is `true` if E is A.
    ///
    /// The constructor 0x2bc3c0 writes the same fields as 0x2bbcb0 with the value 0.0. Then the rows go to +124, slot
    /// 304 (`active_centre_component`) to +121, slot 303 (`active_angle_component`) to +122, 0 to +241, the type of
    /// the star d node to +92, and 0.0 to +64. Slot 132 of the star (`symmetry_star`) is not null, thus +242 is bit
    /// 0x40 of the flags of the data.
    ///
    /// With `with_value`, a type other than 40 asks slot 156 (`DCM2_symmetry_d_node::effective_value`, 0xaddd60)
    /// first: it gives the type of the d node, the value 0.0, and `true`. The value goes to +64, thus the bond is the
    /// same as without `with_value`.
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a symmetry star.
    #[must_use]
    pub fn load_symmetry_star_into_bond(
        &self,
        h: Id<crate::system::nodes::Bond>,
        with_value: bool,
    ) -> (BondData<'_>, bool) {
        let _ = with_value;
        let d = self.bonds[h].d_node;
        let node = &self.d_nodes[d];
        let star = self
            .symmetry_star_of_d(d)
            .expect("the star loader (0x682c30) needs a symmetry star");
        let (first, second, third) = (self.gact_node(star), self.goth_node(star), self.star_third_node(star));
        let mine = self.bonds[node.bonds[0]].g_node;
        let data = self.d_nodes[self.original_data_owner(d)].data;
        let globals = self.bond_globals();
        let geometry = |g: Id<GNode>| Some(self.bond_geometry(g));
        let mut b = if third == mine {
            BondData::new(
                geometry(third),
                geometry(first),
                Some(data),
                true,
                0.0,
                geometry(second),
                globals,
            )
        } else {
            let partner = self
                .star_partner_of(star, mine)
                .expect("an end of a symmetry star has a partner (slot 277)");
            let mut b = BondData::new(
                geometry(mine),
                geometry(partner),
                Some(data),
                true,
                0.0,
                geometry(third),
                globals,
            );
            b.order = first == mine;
            b
        };
        let rigid = self.g_nodes[star].rigid_star.expect("a symmetry star is a rigid star");
        b.n_constraints = node.rows;
        b.distance_part = rigid.active_centre();
        b.angle_part = rigid.active_angle();
        b.offset_offset = false;
        b.kind = node.kind;
        b.value = 0.0;
        b.byte_242 = data.flags & FLAG_40 != 0;
        (b, true)
    }

    /// `DCM2_star_d_node::constraint_solvability_state(0, graph, false)` (slot 276, 0x9cb1e0) of a star d node. O(1).
    ///
    /// The computer of a star (0x53fd60) holds `gact_node`, `goth_node`, and the g node of the first bond of d3 (the
    /// third node), and the variable of d3, which is null in the port. Then the states of the three nodes give the
    /// result as for a plain d node ([`Self::solvability_of_states`]).
    #[must_use]
    pub fn star_solvability_state(&self, d: Id<DNode>, graph: i32) -> i32 {
        let star = self
            .star_of_d(d)
            .expect("slot 276 of a star d node (0x9cb1e0) needs a star");
        let nodes = [self.gact_node(star), self.goth_node(star), self.star_third_node(star)];
        let states = nodes.map(|g| self.solvability_global_state(g, graph));
        Self::solvability_of_states(&states)
    }

    /// `true` if the original has the constraint loop of a symmetry star in the loop list of `p` (+256): a SYMMETRIC
    /// d node of the dimension list has its star, and `collect_constraint_loops(0)` is true (step 3 of
    /// [`Self::prepare_symmetric_for_resolve`]). O(d) in the d nodes.
    #[must_use]
    pub fn symmetry_star_loop(&self, p: Id<crate::system::Partition>) -> bool {
        let list = self.partitions[p].dimensions;
        let star = crate::model::list::nodes_of(&self.d_nodes, &self.d_lists, list)
            .into_iter()
            .any(|d| self.d_nodes[d].kind == ConstraintKind::SYMMETRIC && self.d_nodes[d].star.is_some());
        star && self.collect_constraint_loops(p, 0)
    }

    /// The star partners of `DCM2_g_node::resolve_level` with one bond (0x915f33 thru 0x915fb2, read in the
    /// disassembly): the level of a node `g` whose one bond has the star d node `d` with the rows of the freedoms of
    /// `g`. O(1).
    ///
    /// A partner with a resolving bias that comes before the bias of `g` (`DCM2_g_node_util::resolving_bias_compare`,
    /// 0x6077c0, with the linear resolution) gives 3. Else the level is 4. The partners are:
    ///
    /// - The types 40, 42, and 64: the star partner of the bond (`DCM2_h_node::star_partner`).
    /// - The types 41 and 65: gact, then goth of the star of slot 279 (`star_node`). The test of goth occurs only if
    ///   gact does not give 3.
    ///
    /// # Panics
    ///
    /// For the types 42, 64, and 65, and for a star that is not a symmetry star: task B.4.
    #[must_use]
    pub fn level_star_partners(&self, g: Id<GNode>, d: Id<DNode>) -> i32 {
        let kind = self.d_nodes[d].kind.0;
        let star = self
            .symmetry_star_of_d(d)
            .filter(|_| matches!(kind, 40 | 41))
            .unwrap_or_else(|| {
                panic!("the star partners of resolve_level (0x915f33) of the type {kind} come with task B.4")
            });
        let own = self.bias_of(g);
        let tol = self.globals.resolutions.linear;
        let before = |x: Id<GNode>| own.compare(&self.bias_of(x), tol) < 0;
        let behind = if kind == 40 {
            let partner = self
                .star_partner_of(star, g)
                .expect("an end of a symmetry star has a partner (DCM2_h_node::star_partner)");
            before(partner)
        } else {
            before(self.gact_node(star)) || before(self.goth_node(star))
        };
        if behind { 3 } else { 4 }
    }

    /// `DCM2_d_node::satisfied(1, 0, 0)` (slot 107, 0x40f150) of a star d node: the midpoint test of
    /// [`Self::midstar_satisfied`] for the types 47 and 48, [`Self::symmetry_star_satisfied`] for the types 40
    /// and 41, and [`Self::patt2d_star_satisfied`] for the type 62. O(1).
    ///
    /// The type 64 (decompiled lines 1820 to 1828) reads slot 282 (`star_orig_gact`), slot 283 (`star_orig_goth`),
    /// slot 295, and slot 95 (`solved_value`), and goes to `LABEL_20`: the result is `true`. The reads have no side
    /// effect. The type 65 is [`Self::ert_centre_satisfied`].
    ///
    /// # Panics
    ///
    /// For a star d node of a different type.
    #[must_use]
    pub fn star_d_node_satisfied(&self, d: Id<DNode>) -> bool {
        if let Some(star) = self.ted_star_of(d) {
            // Slot 107 of `DCM2_ted_star_d_node` (0xaf3a00).
            return self.ted_star_satisfied(star);
        }
        match self.d_nodes[d].kind.0 {
            40 | 41 => self.symmetry_star_satisfied(d),
            62 => self.patt2d_star_satisfied(d),
            64 => true,
            65 => self.ert_centre_satisfied(d),
            // Slot 107 of `DCM2_t_star_d_node` (0xb2d620).
            71 => self.t_star_satisfied(d),
            _ => self.midstar_satisfied(d),
        }
    }

    /// `DCM2_d_node::satisfied(1, 0, 0)` (slot 107, 0x40f150) of a star d node of a symmetry star (decompiled lines
    /// 1466 to 1564). O(1).
    ///
    /// The three geometries: for the type 40, the end of the d node (A), its star partner (B, slot 277), and the axis
    /// (slot 287, `symmetry_axis`, which gives slot 281 for a star d node). For the type 41, `star_orig_gact` (A,
    /// slot 282), `star_orig_goth` (B, slot 283), and the axis of the d node. A of the type 4 gives `true`. The read of
    /// slot 95 (`solved_value`) has no side effect.
    ///
    /// With the two components (slots 304 and 303) and A a point, the result is `L > |r|` with `r =
    /// DCM2_gm_reflect(A, axis) − B` (`comisd` with `seta`, thus a NaN gives `false`) and L the linear resolution
    /// (manager globals +88).
    ///
    /// With the two components, A not a point, and the manager globals byte +19 clear, the function calls
    /// [`geometries_centre_symmetric`] with L, then [`geometries_angle_symmetric`] with the angular resolution
    /// (manager globals +96) and the linear accuracy. For two lines, these are [`geometries_centre_symmetric_lines`]
    /// and [`geometries_angle_symmetric_lines`]. The original calls the second function also when the first gives
    /// `false` (decompiled lines 1504 to 1559). The result is the AND of the two.
    ///
    /// With one component (`LABEL_258`): `false` if the centre component is active and
    /// [`geometries_centre_symmetric`] with L gives `false`. Else the result is [`geometries_angle_symmetric`] with A
    /// and the linear accuracy if the angle component is active, and `true` if not.
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a symmetry star, for a star with one component and the byte +19, and for an end
    /// that is not a point with the byte +19: task B.4.
    #[must_use]
    pub fn symmetry_star_satisfied(&self, d: Id<DNode>) -> bool {
        let star = self
            .symmetry_star_of_d(d)
            .expect("satisfied (0x40f150) of a star d node of a symmetry star needs the star");
        let mine = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        let (a, b, axis) = if self.d_nodes[d].kind == ConstraintKind::SYMMETRY {
            let partner = self
                .star_partner_of(star, mine)
                .expect("an end of a symmetry star has a partner (slot 277)");
            (mine, partner, self.star_third_node(star))
        } else {
            (self.gact_node(star), self.goth_node(star), mine)
        };
        if self.geometry(a).kind.0 == 4 {
            return true;
        }
        let rigid = self.g_nodes[star].rigid_star.expect("a symmetry star is a rigid star");
        let view = self.bond_globals().view;
        let (ga, gb, gx) = (self.bond_geometry(a), self.bond_geometry(b), self.bond_geometry(axis));
        let resolutions = self.globals.resolutions;
        let (centre, angle) = (rigid.active_centre(), rigid.active_angle());
        if !(centre && angle) {
            // `LABEL_258` (decompiled lines 1542 thru 1564) with the manager globals byte +19 clear.
            assert!(
                !self.globals.use_best_code,
                "satisfied (0x40f150) of a symmetry star with one component and the manager globals byte +19 comes \
                 with task B.4"
            );
            let accuracy = self.globals.linear_accuracy;
            let angle_symmetric = || geometries_angle_symmetric(&ga, &gb, &gx, resolutions.angular, accuracy, &view);
            if centre && !geometries_centre_symmetric(&ga, &gb, &gx, resolutions.linear, &view) {
                // The original also reads the angle test, and the AND with `false` gives `false`.
                if angle {
                    let _ = angle_symmetric();
                }
                return false;
            }
            return !angle || angle_symmetric();
        }
        if self.geometry(a).kind == GeometryKind::POINT {
            let reflected = gm_reflect(ga.value(&view), &gx, &view);
            let r = reflected - gb.value(&view);
            return resolutions.linear > r.length().abs();
        }
        assert!(
            !self.globals.use_best_code,
            "satisfied (0x40f150) of a symmetry star of two geometries that are not points with the manager globals \
             byte +19 comes with task B.4"
        );
        // Decompiled lines 1501 thru 1513 and LABEL_261: the angle test also runs when the centre test gives `false`.
        let centre = geometries_centre_symmetric(&ga, &gb, &gx, resolutions.linear, &view);
        let angle = geometries_angle_symmetric(&ga, &gb, &gx, resolutions.angular, self.globals.linear_accuracy, &view);
        centre & angle
    }
}

/// `DCM2_geometries_centre_symmetric(a, b, axis, L, A)` (0x5c84b0): the switch on the type of `a` (an unsigned
/// compare with 12). O(1).
///
/// - A point, a circle, or a fixed radius circle: with p the base point of the axis (slot 51), u its direction (slot
///   52 with `(true, true)`), and the positions of `a` and `b` (slot 169, in this sequence): `L + L > |(b − p) * u +
///   (a − p) * u|` (the cross products, `comisd` with `seta`).
/// - A line: [`geometries_centre_symmetric_lines`].
/// - An ellipse: with the centres of `b` and `a` (slot 55, in this sequence): `L + L > |r − c(b)|` with r the
///   reflection of the centre of `a`.
/// - The types 5 and 6: `true`. Each other type: `false`.
#[must_use]
pub fn geometries_centre_symmetric(
    a: &crate::construct::geometry::BondGeometry,
    b: &crate::construct::geometry::BondGeometry,
    axis: &crate::construct::geometry::BondGeometry,
    linear: f64,
    view: &crate::construct::geometry::ViewContext,
) -> bool {
    match a.kind.0 {
        0 | 2 | 12 => {
            let p = axis.line_base_point(view);
            let u = axis.line_direction(view, true, true);
            let first = (a.value(view) - p).cross(u);
            let second = (b.value(view) - p).cross(u);
            linear + linear > (second + first).abs()
        }
        1 => geometries_centre_symmetric_lines(a, b, axis, linear, view),
        3 => {
            let cb = b.ellipse_centre(view, true);
            let reflected = gm_reflect(a.ellipse_centre(view, true), axis, view);
            linear + linear > (reflected - cb).length().abs()
        }
        5 | 6 => true,
        _ => false,
    }
}

/// `DCM2_geometries_angle_symmetric(a, b, axis, A)` (0x5c17a0), with the bit of the type of `a` (an unsigned compare
/// with 12). The direction u of the axis (slot 172 with `(1, 1)`) is the first read. `accuracy` is the linear accuracy
/// of the g2 globals (+88). O(1).
///
/// - A point, a circle, or a fixed radius circle (the mask 0x1005): with the positions of `b` and `a` (slot 169, in
///   this sequence) and v = a − b: `true` if the accuracy is more than |v| (`comisd` with `ja`). Else `A > |(v / |v|)
///   % u|` (the scalar product, a division of each component).
/// - The types 5 and 6 (the mask 0x60): `true`.
/// - A line or an ellipse (the mask 0xA): [`geometries_angle_symmetric_lines`].
/// - Each other type: `false`.
#[must_use]
pub fn geometries_angle_symmetric(
    a: &crate::construct::geometry::BondGeometry,
    b: &crate::construct::geometry::BondGeometry,
    axis: &crate::construct::geometry::BondGeometry,
    angular: f64,
    accuracy: f64,
    view: &crate::construct::geometry::ViewContext,
) -> bool {
    match u32::try_from(a.kind.0).unwrap_or(u32::MAX) {
        0 | 2 | 12 => {
            let u = axis.direction(view);
            let vb = b.value(view);
            let v = a.value(view) - vb;
            let length = v.length();
            if accuracy > length {
                return true;
            }
            let unit = d3u::geom::Vec2::new(v.x / length, v.y / length);
            angular > unit.dot(u).abs()
        }
        5 | 6 => true,
        1 | 3 => geometries_angle_symmetric_lines(a, b, axis, angular, view),
        _ => false,
    }
}

/// `DCM2_geometries_centre_symmetric(a, b, axis, L, A)` (0x5c84b0) for a line `a` (the type 1). O(1).
///
/// With v the direction of `b` (slot 172 with `(1, 1)`), q the base point of `b` (slot 51), and p the base point of
/// `a`: the result is `L > |(DCM2_gm_reflect(p, axis) − q) * v|` (the cross product, `comisd` with `seta`, thus a NaN
/// gives `false`). The function reads in this sequence: v, q, p.
#[must_use]
pub fn geometries_centre_symmetric_lines(
    a: &crate::construct::geometry::BondGeometry,
    b: &crate::construct::geometry::BondGeometry,
    axis: &crate::construct::geometry::BondGeometry,
    linear: f64,
    view: &crate::construct::geometry::ViewContext,
) -> bool {
    let v = b.direction(view);
    let q = b.line_base_point(view);
    let p = a.line_base_point(view);
    let r = gm_reflect(p, axis, view) - q;
    linear > r.cross(v).abs()
}

/// `DCM2_geometries_angle_symmetric(a, b, axis, A)` (0x5c17a0) for a line `a` (the types 1 and 3 of the mask 0xA).
/// O(1).
///
/// With u the direction of the axis, w the direction of `b`, and v the direction of `a` (slot 172 with `(1, 1)`, read
/// in this sequence): the result is `A > |DCM2_gm_reflect_dir(v, u) * w|` (the cross product, `comisd` with `seta`).
/// The reflection is `(v % u)·u − (v * u)·n` with `n = (u.y, −u.x)`: refer to
/// [`crate::construct::three_ended::reflect_dir`].
#[must_use]
pub fn geometries_angle_symmetric_lines(
    a: &crate::construct::geometry::BondGeometry,
    b: &crate::construct::geometry::BondGeometry,
    axis: &crate::construct::geometry::BondGeometry,
    angular: f64,
    view: &crate::construct::geometry::ViewContext,
) -> bool {
    let u = axis.direction(view);
    let w = b.direction(view);
    let v = a.direction(view);
    let reflected = crate::construct::three_ended::reflect_dir(v, u);
    angular > reflected.cross(w).abs()
}

/// `DCM2_gm_reflect(p, axis)` (0x5c83e0): the reflection of the point `p` in the line `axis`. O(1).
///
/// With `u` the direction of the axis (slot 52 with `(true, true)`), `n = (u.y, −u.x)`, and `b` the base point (slot
/// 51): `p + (s + s)·n` with `s = (b − p) % n`.
#[must_use]
pub fn gm_reflect(
    p: d3u::geom::Vec2,
    axis: &crate::construct::geometry::BondGeometry,
    view: &crate::construct::geometry::ViewContext,
) -> d3u::geom::Vec2 {
    let u = axis.line_direction(view, true, true);
    let n = d3u::geom::Vec2::new(u.y, -u.x);
    let s = (axis.line_base_point(view) - p).dot(n);
    let k = s + s;
    p + d3u::geom::Vec2::new(k * n.x, k * n.y)
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::model::list::nodes_of;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the points 1 and 2, the fixed line 3 (the x axis), and a SYMMETRIC d node of the three.
    fn symmetric_points() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.5, 1.0]));
        s.app.shapes.insert(2, Shape::Point([1.0, -1.5]));
        s.app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.dimensions.insert(10, (DType::Symmetric, 0.0));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d = s
            .add_d3(AppPtr::from_addr(10), g[0], g[1], g[2])
            .expect("two points and an axis");
        (s, g, d)
    }

    /// A system with the circles 1 and 2, the line 3 (the x axis), and a SYMMETRIC d node of the three.
    fn symmetric_circles() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Circle([0.5, 1.0], 0.25));
        s.app.shapes.insert(2, Shape::Circle([0.5, -1.0], 0.3));
        s.app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.dimensions.insert(10, (DType::Symmetric, 0.0));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d = s
            .add_d3(AppPtr::from_addr(10), g[0], g[1], g[2])
            .expect("two circles and an axis");
        (s, g, d)
    }

    #[test]
    fn the_symmetry_of_two_circles_gets_an_internal_equal_radius_until_the_clean_up() {
        let (mut s, g, d) = symmetric_circles();
        let p = s.partition_of_d(d);
        s.prepare_symmetric_for_resolve(d, true);
        let [radius, minor] = s.symmetric_equal_radii[&d];
        let radius = radius.expect("two free circles get the EQUAL_RADIUS at +328");
        assert_eq!(minor, None, "+336 is only for two ellipses");
        let node = &s.d_nodes[radius];
        assert_eq!((node.kind, node.rows, node.flags), (ConstraintKind::EQUAL_RADIUS, 1, 0));
        assert_eq!(node.bonds.map(|h| s.bonds[h].g_node), [g[0], g[1]]);
        let system = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[p].system_dimensions);
        assert_eq!(system.len(), 4, "the three star d nodes and the EQUAL_RADIUS");
        assert_eq!(system.first(), Some(&radius), "make_constraint puts it at the head");
        s.clean_up_nodes(p);
        assert!(
            s.symmetric_equal_radii.is_empty(),
            "0x414e50 writes null into +328 and +336"
        );
        assert!(
            s.d_nodes.get(radius).is_none(),
            "step 2 of the clean up erases the system d nodes"
        );
    }

    /// The AXIS_SYMMETRY (41) bond of the axis: slot 303 (`active_angle_component`, 0x9cb510) is `true` for the
    /// component 3, thus `count_active` (0x923070) of the line counts it in Ac and its other rows in D, as `gdb`
    /// measured in the seed 19491 (D = 1 and Ac = 2 with a PARALLEL).
    #[test]
    fn the_axis_bond_of_a_symmetry_star_counts_one_angle_row() {
        let (mut s, g, d) = symmetric_points();
        s.prepare_symmetric_for_resolve(d, true);
        let axis_bonds: Vec<_> = s
            .active_bonds(g[2])
            .into_iter()
            .map(|h| s.bonds[h].d_node)
            .filter(|&x| s.d_nodes[x].kind.0 == 41)
            .collect();
        let [axis] = axis_bonds[..] else {
            panic!("the axis has one active AXIS_SYMMETRY bond: {axis_bonds:?}");
        };
        let star = s.star_of_d(axis).expect("the star at the other end");
        assert_eq!(s.g_nodes[star].rigid_star.map(|r| r.component), Some(3));
        assert!(s.active_angle_component(axis));
        assert!(!s.slot_204_angle(axis), "the component 3 is not the angle only");
        let rows = s.d_nodes[axis].rows;
        let u = s.resolving_util(g[2]);
        assert_eq!((u.ac, u.d), (1, rows - 1));
        if let Some(rigid) = s.g_nodes[star].rigid_star.as_mut() {
            rigid.component = 2;
        }
        assert!(s.slot_204_angle(axis), "the angle only, and the axis is a line");
        let u = s.resolving_util(g[2]);
        assert_eq!((u.ac, u.d), (1, 0));
        if let Some(rigid) = s.g_nodes[star].rigid_star.as_mut() {
            rigid.component = 1;
        }
        assert!(
            !s.active_angle_component(axis) && !s.slot_204_angle(axis),
            "the centre only"
        );
        let u = s.resolving_util(g[2]);
        assert_eq!((u.ac, u.d), (0, rows));
    }

    #[test]
    fn two_points_get_no_equal_radius() {
        let (mut s, _, d) = symmetric_points();
        s.prepare_symmetric_for_resolve(d, true);
        assert!(!s.symmetric_equal_radii.contains_key(&d));
    }

    #[test]
    fn the_solvability_state_of_the_ends_does_not_read_the_axis() {
        let (mut s, g, d) = symmetric_points();
        assert_eq!(s.ends_solvability_state(d, 0), 4, "two free points");
        s.fix(g[0]);
        s.fix(g[1]);
        assert_eq!(s.ends_solvability_state(d, 0), 1, "two fixed points and no lock");
        assert_eq!(
            s.constraint_solvability_state(d, 0),
            4,
            "the bond members 0 add the free axis"
        );
    }

    #[test]
    #[should_panic(expected = "DCM2_equal_radii (0x5c0600) of symmetric_d_node::prepare_for_resolve (0x413700)")]
    fn two_fixed_circles_stop_at_the_test_of_the_radii() {
        let (mut s, g, d) = symmetric_circles();
        s.fix(g[0]);
        s.fix(g[1]);
        s.prepare_symmetric_for_resolve(d, true);
    }

    #[test]
    fn the_output_status_of_a_symmetry_of_two_circles_takes_the_status_of_its_equal_radius() {
        let (mut s, _, d) = symmetric_circles();
        s.prepare_symmetric_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the star");
        s.g_nodes[star].s_status = [13; 3];
        let radius = s.symmetric_equal_radii[&d][0].expect("the EQUAL_RADIUS");
        s.d_nodes[radius].s_status = [13; 3];
        assert_eq!(s.symmetric_compute_output_status(d, 11), 11);
        s.d_nodes[radius].s_status = [6; 3];
        assert_eq!(
            s.symmetric_compute_output_status(d, 11),
            6,
            "NOT_CONSISTENT of the EQUAL_RADIUS is worse"
        );
    }

    #[test]
    fn the_symmetry_star_has_two_end_nodes_and_an_axis_node() {
        let (mut s, g, d) = symmetric_points();
        let p = s.partition_of_d(d);
        s.prepare_symmetric_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the SYMMETRIC d node has its star");
        let ds = s.star_d_nodes(star);
        let kinds = ds.map(|x| s.d_nodes[x].kind);
        assert_eq!(
            kinds,
            [
                ConstraintKind::SYMMETRY,
                ConstraintKind::SYMMETRY,
                ConstraintKind::AXIS_SYMMETRY
            ]
        );
        assert_eq!(vec![s.gact_node(star), s.goth_node(star), s.star_third_node(star)], g);
        assert!(ds.iter().all(|&x| s.symmetry_star_of_d(x) == Some(star)));
        assert_eq!(ds.map(|x| s.d_nodes[x].rows), [2, 2, 2], "d3 takes the rows of d1");
        let system = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[p].system_dimensions);
        assert_eq!(system, [ds[2], ds[1], ds[0]]);
        assert_eq!(
            nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unknown).first(),
            Some(&star)
        );
        let [h1, h2] = s.d_nodes[d].bonds;
        assert!(s.bonds[h1].passive && s.bonds[h2].passive);
        assert_eq!(s.d_status(d), REDUNDANT);
        assert_eq!(s.g_nodes[star].rigid_star.map(|r| r.component), Some(3));
        assert_eq!(s.original_data_owner(ds[0]), d);
        assert_eq!(s.original_data_owner(d), d);
    }

    #[test]
    fn the_root_of_the_axis_node_goes_into_the_data_of_the_symmetric_d_node() {
        let (mut s, _, d) = symmetric_points();
        s.d_nodes[d].data.dword_108 = 7;
        s.prepare_symmetric_for_resolve(d, true);
        // The axis (1, 0) and !(g1 − g2) = !((−0.5, 2.5)) = (2.5, 0.5): the scalar product is more than 0.
        assert_eq!(s.d_nodes[d].data.dword_108, 1);
    }

    #[test]
    fn the_loader_of_the_star_gives_the_two_orders_and_the_axis_bond() {
        let (mut s, g, d) = symmetric_points();
        s.prepare_symmetric_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the star");
        let ds = s.star_d_nodes(star);
        let load = |x: Id<DNode>| s.load_into_bond(s.d_nodes[x].bonds[0], false).0;
        let (b1, b2, b3) = (load(ds[0]), load(ds[1]), load(ds[2]));
        assert!(b1.order && !b2.order && b3.order);
        assert_eq!(
            [b1.kind, b3.kind],
            [ConstraintKind::SYMMETRY, ConstraintKind::AXIS_SYMMETRY]
        );
        assert_eq!(b3.moving_kind, GeometryKind::LINE);
        assert!(b1.third.is_some_and(|t| t.kind == GeometryKind::LINE));
        assert!(b1.distance_part && b1.angle_part);
        assert_eq!(b1.dimension.map(|x| x.kind), Some(ConstraintKind::SYMMETRIC));
        assert_eq!(s.star_solvability_state(ds[2], 1), 4, "the two points are free");
        for &x in &g {
            s.fix(x);
        }
        assert_eq!(s.star_solvability_state(ds[0], 1), 1, "three fixed nodes with no lock");
        assert_eq!(s.constraint_solvability_state(ds[0], 1), 1);
    }

    #[test]
    fn the_star_d_nodes_are_satisfied_only_for_two_mirror_points() {
        let (mut s, g, d) = symmetric_points();
        s.prepare_symmetric_for_resolve(d, true);
        let ds = s.star_d_nodes(s.d_nodes[d].star.expect("the star"));
        assert!(ds.iter().all(|&x| !s.star_d_node_satisfied(x)));
        s.geometry_mut(g[0]).cached = Some(crate::model::geometry::GeometryValue::Point {
            position: d3u::geom::Vec2::new(1.0, 1.5),
        });
        assert!(ds.iter().all(|&x| s.star_d_node_satisfied(x)));
    }

    #[test]
    fn two_mirror_lines_are_centre_and_angle_symmetric() {
        use crate::construct::bond::tests::{globals, line};
        let view = globals().view;
        let axis = line((0.0, 0.0), (1.0, 0.0));
        let a = line((0.0, 1.0), (0.6, 0.8));
        // The line a meets the axis at (−0.75, 0).
        let mirror = line((-0.75, 0.0), (0.6, -0.8));
        assert!(geometries_centre_symmetric_lines(&a, &mirror, &axis, 1.0e-8, &view));
        assert!(geometries_angle_symmetric_lines(&a, &mirror, &axis, 1.0e-8, &view));
        let shifted = line((-0.75, 0.5), (0.6, -0.8));
        assert!(!geometries_centre_symmetric_lines(&a, &shifted, &axis, 1.0e-8, &view));
        assert!(geometries_angle_symmetric_lines(&a, &shifted, &axis, 1.0e-8, &view));
        let turned = line((0.0, -1.0), (0.8, -0.6));
        assert!(!geometries_angle_symmetric_lines(&a, &turned, &axis, 1.0e-8, &view));
    }

    #[test]
    fn the_star_d_nodes_of_two_lines_are_satisfied_only_for_two_mirror_lines() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 1.0], [0.6, 0.8]));
        s.app.shapes.insert(2, Shape::Line([0.0, -1.0], [0.8, -0.6]));
        s.app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.dimensions.insert(10, (DType::Symmetric, 0.0));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d = s
            .add_d3(AppPtr::from_addr(10), g[0], g[1], g[2])
            .expect("two lines and an axis");
        s.prepare_symmetric_for_resolve(d, true);
        let ds = s.star_d_nodes(s.d_nodes[d].star.expect("the star"));
        assert!(ds.iter().all(|&x| !s.star_d_node_satisfied(x)));
        assert!(!s.symmetric_satisfied(d));
        s.geometry_mut(g[1]).cached = Some(crate::model::geometry::GeometryValue::Line {
            point: d3u::geom::Vec2::new(-0.75, 0.0),
            direction: d3u::geom::Vec2::new(0.6, -0.8),
        });
        assert!(ds.iter().all(|&x| s.star_d_node_satisfied(x)));
        assert!(s.symmetric_satisfied(d));
        // Slot 107 of the star d nodes (the types 40 and 41) is the same test for each option.
        assert!(
            ds.iter()
                .all(|&x| s.d_node_satisfied(x) && s.d_node_satisfied_option(x, 1))
        );
    }

    #[test]
    fn the_reflection_of_a_point_in_a_line_through_the_origin() {
        use crate::construct::bond::tests::{globals, line};
        let view = globals().view;
        let r = gm_reflect(d3u::geom::Vec2::new(2.0, 3.0), &line((0.0, 1.0), (1.0, 0.0)), &view);
        assert_eq!((r.x, r.y), (2.0, -1.0));
    }

    #[test]
    fn the_clean_up_erases_the_star_and_a_new_activate_makes_a_new_star() {
        let (mut s, _, d) = symmetric_points();
        let p = s.partition_of_d(d);
        s.activate(d);
        let star = s.d_nodes[d].star.expect("the first star");
        assert!(
            s.symmetry_star_loop(p),
            "the default options collect the loops of the kind 0"
        );
        s.clean_up_nodes(p);
        assert_eq!(s.d_nodes[d].star, None, "0x414e50 writes null into +320");
        assert!(s.g_nodes.get(star).is_none(), "step 5 erases the star g node");
        assert!(nodes_of(&s.d_nodes, &s.d_lists, s.partitions[p].system_dimensions).is_empty());
        assert!(!s.symmetry_star_loop(p));
        s.activate(d);
        let again = s.d_nodes[d].star.expect("a new star");
        assert_eq!(s.star_d_nodes(again).len(), 3);
    }

    #[test]
    #[should_panic(expected = "DCM2_star_d_node::between_rigid (0x9cbfe0, slot 147 of a symmetry star d node")]
    fn a_ported_base_function_stops_at_a_slot_of_the_symmetry_d_node() {
        let (mut s, _, d) = symmetric_points();
        s.prepare_symmetric_for_resolve(d, true);
        let d1 = s.star_d_nodes(s.d_nodes[d].star.expect("the star"))[0];
        s.stop_at_override(d1, 60);
        s.stop_at_override(d1, 147);
    }

    #[test]
    fn the_level_of_a_star_bond_compares_the_biases_of_the_partners() {
        let (mut s, g, d) = symmetric_points();
        s.prepare_symmetric_for_resolve(d, true);
        let ds = s.star_d_nodes(s.d_nodes[d].star.expect("the star"));
        assert_eq!(s.level_star_partners(g[0], ds[0]), 4, "no bias: a tie");
        assert_eq!(s.level_star_partners(g[2], ds[2]), 4);
        s.g_nodes[g[0]].active_bias = Some((2, 0.0));
        s.g_nodes[g[1]].active_bias = Some((1, 0.0));
        assert_eq!(s.level_star_partners(g[0], ds[0]), 3, "the partner 2 comes first");
        s.g_nodes[g[2]].active_bias = Some((2, 0.0));
        assert_eq!(s.level_star_partners(g[2], ds[2]), 3, "goth comes first");
        let (bond, ok) = s.load_into_bond(s.d_nodes[ds[2]].bonds[0], true);
        assert!(ok, "the effective value of a symmetry d node (0xaddd60) is valid");
        assert_eq!(bond.value.to_bits(), 0.0_f64.to_bits());
    }

    #[test]
    fn the_component_three_gives_the_angle_and_the_centre() {
        let both = RigidStarData { component: 3 };
        assert!(both.active_angle() && both.active_centre());
        let centre = RigidStarData { component: 1 };
        assert!(!centre.active_angle() && centre.active_centre());
        let angle = RigidStarData { component: 2 };
        assert!(angle.active_angle() && !angle.active_centre());
    }

    #[test]
    fn the_tables_go_by_slot() {
        assert!(SYMMETRY_D_OVERRIDES.windows(2).all(|w| w[0].0 < w[1].0));
        assert!(SYMMETRY_STAR_G_SLOTS.windows(2).all(|w| w[0].0 < w[1].0));
        assert!(!SYMMETRY_D_OVERRIDES.iter().any(|o| o.0 == 60 || o.0 == 52));
        assert!(SYMMETRY_D_OVERRIDES.iter().any(|o| o.0 == 326 && o.2 == 0x68_2c30));
    }
}
