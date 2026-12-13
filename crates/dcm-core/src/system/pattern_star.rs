//! The pattern star of a PATTERNED (16) d node (task B.4, part m).
//!
//! Slot 89 (`prepare_for_resolve`, 0x7bda80) of a PATTERNED d node makes a star: one star g node
//! (`DCM2_pattern_star`, 0x238 bytes, vtable 0xdffba0) and three star d nodes (`DCM2_pattern_d_node`, 0x138 bytes,
//! vtable 0xe049e8). These classes are subclasses of `DCM2_rigid_star_node` (vtable 0xe0ee28) and of
//! `DCM2_rigid_star_d_node` (vtable 0xe1b6d8), as the symmetry star of [`super::rigid_star`]. The first bonds of the
//! three star d nodes (the type 42) are on g1, g2, and the pattern node (+312). The second bonds are on the star g
//! node.
//!
//! The PATTERNED d node stays in the dimension list with passive bonds and the status 15. The loader of a star d node
//! (slot 326, 0x682e60) puts the dimension data of the PATTERNED d node into the bond (slot 298,
//! `original_dimension_data`, 0x7be140), thus a root function writes that data.
//!
//! [`PATTERN_D_OVERRIDES`] and [`PATTERN_STAR_G_SLOTS`] give the slots of the two classes that differ from the base
//! classes, measured with `gdb` in the vtables of the loaded library. The pattern star differs from the symmetry star
//! only in the slots 132, 134, 174, 368, 369, and 374 (and the export slots 362 and 363).

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::System;
use super::nodes::{Bond, DNode, GNode, Geometry};
use super::rigid_star::RigidStarData;
use super::star::{StarData, StarKind};
use crate::construct::bond::BondData;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list};
use crate::model::status::NodeStatus;

/// The slots of the primary d node vtable (2 to 331) that `DCM2_pattern_d_node` (0xe049e8) overrides: the slot, the
/// function, and its address. The base is the vtable of `DCM2_d_node` (0xdb7590), measured with `gdb`. Slot 60 is not
/// in the table: the class uses the base `set_root_number` (0x4013c0), which has a branch for a star d node.
pub const PATTERN_D_OVERRIDES: &[(u16, &str, u32)] = &[
    (43, "DCM2_pattern_d_node::set_output_status", 0x7b_e0a0),
    (51, "DCM2_rigid_star_d_node::initialise", 0x9c_cbf0),
    (58, "DCM2_star_d_node::prune", 0x9c_af90),
    (61, "DCM2_star_d_node::free_subgraph", 0x9c_ad50),
    (63, "DCM2_star_d_node::move_dependent", 0x9c_ada0),
    (72, "DCM2_star_d_node::originating", 0x9c_aff0),
    (91, "DCM2_pattern_d_node::resolve_as_variable_dimension", 0x7b_e1f0),
    (93, "DCM2_star_d_node::measure_dimension", 0x9c_ad40),
    (99, "DCM2_star_d_node::numerical_resolve", 0x9c_b290),
    (100, "DCM2_star_d_node::numerical_passify_all_active", 0x9c_b360),
    (101, "DCM2_star_d_node::numerical_move_dependent", 0x6f_05c0),
    (102, "DCM2_star_d_node::numerical_move_supports", 0x9c_b130),
    (119, "DCM2_star_d_node::ok_for_last_chance_subdiag", 0x6f_05b0),
    (126, "DCM2_star_d_node::satisfied_cached", 0x79_9710),
    (127, "DCM2_star_d_node::satisfied_to_lower_res_cached", 0x79_97d0),
    (130, "DCM2_pattern_d_node::application_partner", 0x7b_e190),
    (132, "DCM2_pattern_d_node::allocate_foa_data", 0x53_e770),
    (133, "DCM2_pattern_d_node::construct_and_store", 0x53_ef90),
    (147, "DCM2_star_d_node::between_rigid", 0x9c_bfe0),
    (151, "DCM2_pattern_d_node::export_name", 0x7b_ee90),
    (156, "DCM2_pattern_d_node::effective_value", 0x7b_d870),
    (185, "DCM2_star_d_node::pre_resolve_and_passify", 0x86_1720),
    (204, "DCM2_rigid_star_d_node::angle", 0x9c_b970),
    (210, "DCM2_rigid_star_d_node::update_type_classes", 0x27_d350),
    (220, "DCM2_pattern_d_node::pattern_d_node", 0x7b_ee80),
    (253, "DCM2_pattern_d_node::add_implied_parallel", 0x7b_e2d0),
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
    (288, "DCM2_rigid_star_d_node::symmetry_star", 0x9c_b830),
    (289, "DCM2_pattern_d_node::pin_hub", 0x7b_d900),
    (290, "DCM2_pattern_d_node::pattern_node", 0x7b_d890),
    (291, "DCM2_pattern_d_node::pattern_star", 0x7b_d8e0),
    (292, "DCM2_pattern_d_node::pattern_multiplier", 0x7b_e520),
    (293, "DCM2_pattern_d_node::pattern_multiplier", 0x7b_e5b0),
    (294, "DCM2_pattern_d_node::pin_multiplier", 0x7b_ef20),
    (296, "DCM2_rigid_star_d_node::equal_relative_transform_star", 0x9c_b790),
    (298, "DCM2_pattern_d_node::original_dimension_data", 0x7b_e140),
    (300, "DCM2_pattern_d_node::original_dimension_data", 0x7b_e140),
    (303, "DCM2_rigid_star_d_node::active_angle_component", 0x9c_b510),
    (304, "DCM2_rigid_star_d_node::active_centre_component", 0x9c_b590),
    (324, "DCM2_rigid_star_d_node::rigid_star_d_node", 0x9c_ad00),
    (325, "DCM2_rigid_star_d_node::rigid_star_d_node", 0x9c_ad00),
    (326, "DCM2_pattern_d_node::load_into_bond", 0x68_2e60),
    (328, "DCM2_rigid_star_d_node::n_angular_constraints", 0x9c_c8f0),
    (329, "DCM2_rigid_star_d_node::n_positional_constraints", 0x9c_c470),
    (330, "DCM2_rigid_star_d_node::n_internal_freedom_constraints", 0x9c_bbd0),
];

/// The slots of `DCM2_pattern_star` (0xdffba0): the overrides of the g node vtable `DCM2_g_node` (0xe0cb18, slots 2 to
/// 366), without the export functions (358, 361, 362, 363), and then the slots 367 to 374 of the star classes,
/// measured with `gdb`.
pub const PATTERN_STAR_G_SLOTS: &[(u16, &str, u32)] = &[
    (130, "DCM2_star_node::star_node", 0x59_91e0),
    (131, "DCM2_rigid_star_node::rigid_star_node", 0x7a_5a40),
    (134, "DCM2_pattern_star::pattern_star", 0x7a_5a50),
    (165, "DCM2_star_node::resolvable", 0x9c_cd10),
    (174, "DCM2_pattern_star::resolve", 0x7a_5990),
    (178, "DCM2_star_node::mark_resolved", 0x9c_cdb0),
    (185, "DCM2_star_node::compute", 0x9c_cd40),
    (220, "DCM2_star_node::lc_stack_as_support", 0x67_4fc0),
    (318, "DCM2_star_node::generate_foa_data", 0x53_4220),
    (367, "DCM2_rigid_star_node::prune_whole", 0x93_1c50),
    (368, "DCM2_pattern_star::originating", 0x7a_5750),
    (369, "DCM2_pattern_star::ext", 0x7a_5a60),
    (370, "DCM2_rigid_star_node::tc_third", 0x93_1720),
    (371, "DCM2_star_node::ted_star", 0x39_a4b0),
    (372, "DCM2_star_node::t_star", 0x39_a4c0),
    (373, "DCM2_rigid_star_node::satisfied", 0x93_16b0),
    (374, "DCM2_pattern_star::component_satisfied", 0x7a_5760),
];

/// The type of the three star d nodes of a pattern star (no name in the text function of the original).
pub const PATTERN_STAR_D: ConstraintKind = ConstraintKind(42);
/// `DCM2_star_component` 3: the centre and the angle are active.
const BOTH_COMPONENTS: i32 = 3;
/// The status `REDUNDANT` that slot 29 writes into the PATTERNED d node (0x7bda80).
const REDUNDANT: i32 = 15;
/// The bit of the dimension flags (+120) that `prepare_for_resolve` (0x7bda80) clears.
const FLAG_800000: u32 = 0x80_0000;

impl<F: Application> System<F> {
    /// Return the star g node of a star d node of a pattern star (slot 291, `pattern_star`, 0x7bd8e0), or `None` for
    /// another d node. O(1).
    #[must_use]
    pub fn pattern_star_of_d(&self, d: Id<DNode>) -> Option<Id<GNode>> {
        let star = self.star_of_d(d)?;
        let kind = self.g_nodes[star].star.as_ref()?.kind;
        (kind == StarKind::Pattern).then_some(star)
    }

    /// `DCM2_pattern_d_node::add_implied_parallel(list, false, null, true, NOT_SPECIFIED, false)` (slot 253, 0x7be2d0)
    /// of the star d node `d`, as the loop of slot 253 of `prune_overconstrained` (0x644410) calls it. The result is
    /// `true` if the function makes a PARALLEL. O(b) in the bonds of the first end of `d`.
    ///
    /// 1. The pattern node P (slot 290, `pattern_node`: the g node of the first bond of the star d node +544) must be
    ///    a linear pattern (the type 16), and it must be the g node of the first bond of `d`.
    /// 2. A = `star_orig_gact` (slot 282) must be an angular geometry (`an_angular_geometry(true)`,
    ///    `an_angular_geometry_strict`: `false` for a regenerated parametric and for an offset curve). The
    ///    `matrix` session of the seed 1017 has a linear pattern of splines: the original makes no PARALLEL of its
    ///    star (measured with `gdb`: 0x7be2d0 calls no `make_constraint`), and with the test `an_angular_geometry(false)`
    ///    the port made one.
    /// 3. With a2 false: `parallel_as_well(d)` ([`Self::parallel_as_well`]) must be null, B = `star_orig_goth`
    ///    (slot 283) must be an angular geometry, and A and B must not be in one parallel class
    ///    ([`Self::same_parallel_class`]).
    /// 4. `make_constraint(A, B, PARALLEL, list, null, true, null, true, NOT_SPECIFIED, 3, false)` (0x5f0ff0) with
    ///    slot 210 of its initialise ([`Self::update_type_classes_of_new_d`]), then `set_circle_root`.
    /// 5. a6 is false: `collect_constraint_loops(2)` would add the PARALLEL to a new `DCM2_constraint_loop`.
    ///
    /// # Panics
    ///
    /// If `collect_constraint_loops(2)` is true (the loop "pattern_d_node::add_implied_parallel", task K.5).
    pub fn pattern_add_implied_parallel(&mut self, d: Id<DNode>, list: Id<NodeList<DNode>>) -> bool {
        let Some((a, b)) = self.pattern_implied_parallel_ends(d) else {
            return false;
        };
        let parallel = self.make_constraint(a, b, ConstraintKind::PARALLEL, list);
        let p = self.partition_of_d(parallel);
        self.update_type_classes_of_new_d(p, parallel);
        self.set_circle_root(parallel);
        assert!(
            !self.collect_constraint_loops(p, 2),
            "the constraint loop of pattern_d_node::add_implied_parallel (0x7be2d0) comes with task K.5"
        );
        true
    }

    /// The tests of the steps 1 to 3 of [`Self::pattern_add_implied_parallel`] (slot 253, 0x7be2d0) with a2 false: the
    /// two ends A and B of the PARALLEL that the function makes, or `None` if it makes no PARALLEL. O(b) in the bonds
    /// of the first end of `d`.
    #[must_use]
    pub(crate) fn pattern_implied_parallel_ends(&self, d: Id<DNode>) -> Option<(Id<GNode>, Id<GNode>)> {
        let star = self.pattern_star_of_d(d)?;
        let pattern = self.star_third_node(star);
        let first = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        if self.geometry(pattern).kind != GeometryKind::LINEAR_PATTERN || pattern != first {
            return None;
        }
        let (a, b) = (self.gact_node(star), self.goth_node(star));
        let makes = self.an_angular_geometry_strict(a)
            && self.parallel_as_well(d).is_none()
            && self.an_angular_geometry_strict(b)
            && !self.same_parallel_class(a, b);
        makes.then_some((a, b))
    }

    /// `DCM2_rigid_star_node::prune_angle_component()` (0x931c70) of the rigid star `star`, which slot 268 of its star
    /// d nodes (`DCM2_rigid_star_d_node::prune_angle_component`, 0x9cb610) calls. The result is `true` if the angle
    /// component goes. O(1).
    ///
    /// The query `an_angular_geometry(false)` of the star has no effect. The component +552 goes from 3 to 1. With
    /// the component 2, `prune_whole(PRUNED)` (slot 367, `prune_star_whole`) follows. With the component 0 or 1, the
    /// result is `false`. Else the rows (+248, slot 64 `n_constraints`) of the three star d nodes decrease by 1.
    ///
    /// # Panics
    ///
    /// If `star` is not a rigid star, and for the panics of `prune_star_whole`.
    pub fn prune_rigid_star_angle_component(&mut self, star: Id<GNode>) -> bool {
        match self.rigid_component(star, "prune_angle_component (0x931c70) of a rigid star") {
            3 => self.set_rigid_component(star, 1),
            2 => {
                self.prune_star_whole(star, NodeStatus::Pruned);
            }
            _ => return false,
        }
        for d in self.star_d_nodes(star) {
            self.d_nodes[d].rows -= 1;
        }
        true
    }

    /// `DCM2_rigid_star_node::prune_non_angle_component()` (0x931de0) of the rigid star `star`, which slot 269 of its
    /// star d nodes (`DCM2_rigid_star_d_node::prune_non_angle_component`, 0x9cb690) calls. The result is `true` if the
    /// centre component goes, or if gact has no centre rows. O(1).
    ///
    /// The type of gact (an unsigned compare) gives the rows: 2 for an ellipse, 1 for a point, a line, a circle, and a
    /// fixed radius circle (the types 0 thru 2 and 12). Each other type gives `true` with no change. The component
    /// +552 goes from 3 to 2. With the component 1, `prune_whole(PRUNED)` (slot 367, `prune_star_whole`) follows.
    /// With another component, the result is `false`. Then the rows (+248) of the three star d nodes decrease, and the
    /// result is `true`.
    ///
    /// # Panics
    ///
    /// If `star` is not a rigid star, and for the panics of `prune_star_whole`.
    pub fn prune_rigid_star_non_angle_component(&mut self, star: Id<GNode>) -> bool {
        let rows = match u32::try_from(self.geometry(self.gact_node(star)).kind.0).unwrap_or(u32::MAX) {
            3 => 2,
            0..=2 | 12 => 1,
            _ => return true,
        };
        match self.rigid_component(star, "prune_non_angle_component (0x931de0) of a rigid star") {
            3 => self.set_rigid_component(star, 2),
            1 => {
                self.prune_star_whole(star, NodeStatus::Pruned);
            }
            _ => return false,
        }
        for d in self.star_d_nodes(star) {
            self.d_nodes[d].rows -= rows;
        }
        true
    }

    /// The component +552 of the rigid star `star`. O(1).
    ///
    /// # Panics
    ///
    /// If `star` is not a rigid star, with the message `what`.
    fn rigid_component(&self, star: Id<GNode>, what: &str) -> i32 {
        self.g_nodes[star].rigid_star.as_ref().expect(what).component
    }

    /// Write `component` into the component +552 of the rigid star `star`. O(1).
    ///
    /// # Panics
    ///
    /// If `star` is not a rigid star.
    fn set_rigid_component(&mut self, star: Id<GNode>, component: i32) {
        self.g_nodes[star]
            .rigid_star
            .as_mut()
            .expect("the component (+552) of a rigid star")
            .component = component;
    }

    /// Slot 367 (`prune_whole(status)`) of the star `star`. The result is `true` if the three star d nodes are
    /// pruned. O(1), plus the moves of the bonds.
    ///
    /// `DCM2_star_node::prune_whole` (0x9cd370): `DCM2_d_node::prune(status)` (0x4145f0, [`Self::prune_d_node`]) of
    /// the star d nodes +528, +536, and +544, in this sequence. If a prune fails, the d nodes before it get
    /// `DCM2_d_node::unprune` (0x413ab0, [`Self::unprune_d_node_any`]) and the result is `false`. A rigid star has
    /// `DCM2_rigid_star_node::prune_whole` (0x931c50): after a `true` result, its component becomes 0.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::prune_d_node`].
    pub(crate) fn prune_star_whole(&mut self, star: Id<GNode>, status: NodeStatus) -> bool {
        let nodes = self.star_d_nodes(star);
        for (k, &d) in nodes.iter().enumerate() {
            if !self.prune_d_node(d, status) {
                for &x in &nodes[..k] {
                    self.unprune_d_node_any(x);
                }
                return false;
            }
        }
        if let Some(rigid) = self.g_nodes[star].rigid_star.as_mut() {
            rigid.component = 0;
        }
        true
    }

    /// `DCM2_rigid_star_node::prune_centre_component()` (0x932080) of the rigid star `star`, which slot 267 of its star
    /// d nodes calls. The result is `true` if the centre component goes. O(1).
    ///
    /// The type of gact selects the rows: 1 for a line, 2 for an ellipse. Then the component +552 goes from 3 to 2
    /// (with the component 1, `prune_whole(PRUNED)` follows, with another component the result is `false`), and the
    /// rows (+248, slot 64 `n_constraints`) of the three star d nodes decrease by the rows. For a point or a circle
    /// (`LABEL_17`), only the components 1 and 3 go, with `prune_whole`, and the result is `true`. Each other type
    /// gives `false`.
    ///
    /// # Panics
    ///
    /// If `star` is not a rigid star, and for the panics of `prune_star_whole`.
    pub fn prune_rigid_star_centre_component(&mut self, star: Id<GNode>) -> bool {
        let kind = self.geometry(self.gact_node(star)).kind.0;
        let component = self.rigid_component(star, "prune_centre_component (0x932080) of a rigid star");
        let rows = match kind {
            1 => 1,
            3 => 2,
            // `LABEL_17`: the components 1 and 3 give `prune_whole`, and the result is `true` after it.
            0 | 2 => {
                if component & !2 != 1 {
                    return false;
                }
                self.prune_star_whole(star, NodeStatus::Pruned);
                return true;
            }
            _ => return false,
        };
        match component {
            3 => self.set_rigid_component(star, 2),
            1 => {
                self.prune_star_whole(star, NodeStatus::Pruned);
            }
            _ => return false,
        }
        for d in self.star_d_nodes(star) {
            self.d_nodes[d].rows -= rows;
        }
        true
    }

    /// `DCM2_h_node::pattern_node()` (0x61ddd0) of the bond `h`: `None` if the d node of `h` is not of the type 42.
    /// Else the g node of `h` if it is a pattern node (the types 16 and 17), or the pattern node of the star at the
    /// other end: slot 134 of the star (`pattern_star`, 0x7a5a50, the star itself), its star d node +544, and the g
    /// node of the first bond of that d node. O(1).
    ///
    /// # Panics
    ///
    /// If the other end of a bond of the type 42 that is not on a pattern node is not a pattern star.
    #[must_use]
    pub fn bond_pattern_node(&self, h: Id<Bond>) -> Option<Id<GNode>> {
        let d = self.bonds[h].d_node;
        if self.d_nodes[d].kind != PATTERN_STAR_D {
            return None;
        }
        let g = self.bonds[h].g_node;
        if matches!(self.geometry(g).kind.0, 16 | 17) {
            return Some(g);
        }
        let star = self
            .pattern_star_of_d(d)
            .unwrap_or_else(|| panic!("pattern_node (0x61ddd0) of a bond of the type 42 with no pattern star"));
        let third = self.star_d_nodes(star)[2];
        Some(self.bonds[self.d_nodes[third].bonds[0]].g_node)
    }

    /// The PATTERNED d node of a star d node of a pattern star: slot 368 of the star (`originating`, 0x7a5750), which
    /// is +560. `None` for another d node. O(1).
    #[must_use]
    pub fn pattern_star_origin(&self, d: Id<DNode>) -> Option<Id<DNode>> {
        let star = self.pattern_star_of_d(d)?;
        self.g_nodes[star].star.as_ref().map(|data| data.origin)
    }

    /// `DCM2_patterned_d_node::prepare_for_resolve(a1, null, null)` (slot 89, 0x7bda80). O(1).
    ///
    /// 1. The star g node: refer to `make_pattern_star`. Then slot 194 of the star (`DCM2_g_node::initialise`,
    ///    0x5fa9b0), always.
    /// 2. The three star d nodes `DCM2_rigid_star_d_node(42, g, star, system_dimension_list)` with the vtable 0xe049e8:
    ///    on g1 (the g node of the first bond), on g2, and on the pattern node (+312). Refer to
    ///    [`Self::new_star_d_node`].
    /// 3. `set_star(d1, d2, d3)` (0x9ccec0), slot 39 (`just_constructed`) of d1, d2, and d3, then slot 51
    ///    (`DCM2_rigid_star_d_node::initialise(false, a1, false)`, 0x9ccbf0) of d1, d2, and d3: refer to
    ///    [`Self::initialise_pattern_d_node`].
    /// 4. `collect_constraint_loops(0)` (0x316130). If it is true, the original makes a `DCM2_constraint_loop(this,
    ///    ...)` (0x317620, the kind 2) with this PATTERNED d node and `add` of the star (0x317ed0, the third star d
    ///    node +544). The port keeps the members in [`super::plan::PlanState::symmetry_star_loops`]. Measured with
    ///    `gdb` in `cad_348_30`: the loop has the PATTERNED d node and the star d node of the type 42.
    /// 5. `DCM2_d_node::make_passive` (0x4077b0) of this, slot 29 `set_status(REDUNDANT, 0)`, the bit 0x800000 of the
    ///    dimension flags goes, and slot 258 (`set_alignment(null)`).
    /// 6. Two circles (the types 2 and 12) get an internal EQUAL_RADIUS at +328, in `system_dimension_list`: refer to
    ///    `make_patterned_equal_radii`.
    ///
    /// # Panics
    ///
    /// For two ellipses (task B.4), and if the d node is not a PATTERNED d node.
    pub fn prepare_patterned_for_resolve(&mut self, d: Id<DNode>, a1: bool) {
        let star = self.make_pattern_star(d);
        let ds = self.star_d_nodes(star);
        for x in ds {
            self.just_constructed(x);
        }
        for x in ds {
            self.initialise_pattern_d_node(x, a1);
        }
        let p = self.partition_of_d(d);
        let looped = self.collect_constraint_loops(p, 0);
        self.make_passive(d);
        self.set_d_status(d, REDUNDANT);
        self.d_nodes[d].data.flags &= !FLAG_800000;
        self.set_alignment(d);
        let g1 = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        let circles = matches!(self.geometry(g1).kind.0, 2 | 3 | 12);
        self.make_patterned_equal_radii(d);
        if looped {
            let mut members = vec![d, ds[2]];
            if circles && self.collect_constraint_loops(p, 2) {
                members.extend(self.symmetric_equal_radii.get(&d).into_iter().flatten().flatten());
            }
            self.partitions[p].plan.symmetry_star_loops.push(members);
        }
    }

    /// Step 6 of [`Self::prepare_patterned_for_resolve`] (0x7bdd3e thru 0x7bde04): the internal equal radius d nodes
    /// of a PATTERNED d node of two circles. The d nodes go to +328 and +336 ([`System::symmetric_equal_radii`], the
    /// same offsets as in a SYMMETRIC d node). O(1).
    ///
    /// 1. If g1 (the g node of the first bond) is not a circle (2), an ellipse (3), or a fixed-radius circle (12),
    ///    the function makes nothing. Different from the SYMMETRIC d node (0x413700), no solvability state is read.
    /// 2. Two circles (the types 2 and 12, 0x7bdd90): `make_constraint(g1, g2, EQUAL_RADIUS, system_dimension_list,
    ///    null, true, null, true, NOT_SPECIFIED, 3, false)` (0x5f0ff0, `r9d` = 1 and the pushes 0, 1, 0, 3, 0) goes to
    ///    +328. Its slot 51 (`initialise(0, true, false)`, 0x414740) calls slot 210 (`update_type_classes(true,
    ///    true)`, 0x2802a0): refer to [`Self::update_type_classes_of_new_d`]. The argument a5 is true, thus
    ///    [`Self::make_constraint`] has the prune of the identity. Only the type 6 sets bit 0 of +296, thus the prune
    ///    does nothing for an EQUAL_RADIUS, and the sequence of the prune and slot 210 does not change the result.
    /// 3. Two ellipses (0x7bde80) get EQUAL_MAJOR_RADIUS (44) at +328 and EQUAL_MINOR_RADIUS (45) at +336.
    /// 4. `collect_constraint_loops(2)` (0x316130): if it is true, the new d nodes go into the constraint loop of the
    ///    star. Then `loop_complete` (0x316910) if the loop exists. The caller adds the d node to the loop.
    ///
    /// Measured with `gdb` in `x2_comsol_pattern` at step 1219 (the sixth `re_evaluate`): of eight PATTERNED d nodes,
    /// only the eighth (c157, the circles c9 and c59 of the type 2) gets an EQUAL_RADIUS. It has the creation number
    /// 263, 1 row, the flag word +296 = 0, and the internal statuses 1, 1, 1. Slot 210 runs with (1, 1), and
    /// `modify_type_classes` (0xb32240) gives false. `prune_identity_class` (0x48d470) and `process_new_constraint`
    /// (0x85d640) do not occur. `collect_constraint_loops(2)` gives false, and the loop of step 4 of
    /// [`Self::prepare_patterned_for_resolve`] is not null. The solves 7 to 10 give the same path (c394, c551, c678).
    /// The type 12 goes to the same block as the type 2: the port of the type 12 and of two ellipses is from the
    /// decompiled code only.
    fn make_patterned_equal_radii(&mut self, d: Id<DNode>) {
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let kind = self.geometry(g1).kind.0;
        if !matches!(kind, 2 | 3 | 12) {
            return;
        }
        let p = self.partition_of_d(d);
        let list = self.partitions[p].system_dimensions;
        if kind == 3 {
            // Two ellipses (0x7bde80): EQUAL_MAJOR_RADIUS at +328, then EQUAL_MINOR_RADIUS at +336, each with the
            // arguments of the EQUAL_RADIUS.
            let major = self.make_constraint(g1, g2, ConstraintKind::EQUAL_MAJOR_RADIUS, list);
            self.update_type_classes_of_new_d(p, major);
            let minor = self.make_constraint(g1, g2, ConstraintKind::EQUAL_MINOR_RADIUS, list);
            self.update_type_classes_of_new_d(p, minor);
            self.symmetric_equal_radii.insert(d, [Some(major), Some(minor)]);
            return;
        }
        let radius = self.make_constraint(g1, g2, ConstraintKind::EQUAL_RADIUS, list);
        self.update_type_classes_of_new_d(p, radius);
        self.symmetric_equal_radii.insert(d, [Some(radius), None]);
    }

    /// The star of [`Self::prepare_patterned_for_resolve`]: `DCM2_pattern_star(this, unknown_list, global data,
    /// globals)` (0x7a59f0) and its three star d nodes. The result is the star g node. O(1).
    ///
    /// The constructor of `DCM2_rigid_star_node` (0x931860) calls the star constructor (0x9cce20) with the type 15
    /// (`STAR_NODE`), which puts the node at the head of `unknown_list`. Then +552 = 3 (the component), +136 (the
    /// freedoms) = 0, and +144 (the identity class) = −1. The pattern star keeps this at +560, and +320 of this gets
    /// the star.
    fn make_pattern_star(&mut self, d: Id<DNode>) -> Id<GNode> {
        let pattern = self
            .patterned_d(d)
            .unwrap_or_else(|| panic!("prepare_for_resolve (0x7bda80) of the d node {d:?}, which is not PATTERNED"))
            .pattern;
        let p = self.partition_of_d(d);
        let mut geometry = Geometry::new(GeometryKind::STAR_NODE, AppPtr::NULL, false);
        geometry.internal = true;
        let bonds = self.bond_lists.insert(NodeList::new());
        let star = self.insert_g_node(geometry, bonds);
        let unknown = self.partitions[p].unknown;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, star, Some(unknown), None);
        let node = &mut self.g_nodes[star];
        node.freedoms = 0;
        node.identity_class = -1;
        node.star = Some(Box::new(StarData {
            kind: StarKind::Pattern,
            d_nodes: [None; 3],
            origin: d,
            aligned: true,
        }));
        node.rigid_star = Some(RigidStarData {
            component: BOTH_COMPONENTS,
        });
        self.d_nodes[d].star = Some(star);
        self.initialise_g_node(p, star);
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let list = self.partitions[p].system_dimensions;
        let d1 = self.new_star_d_node(list, PATTERN_STAR_D, g1, star);
        let d2 = self.new_star_d_node(list, PATTERN_STAR_D, g2, star);
        let d3 = self.new_star_d_node(list, PATTERN_STAR_D, pattern, star);
        self.g_nodes[star].star.as_mut().expect("the star has its data").d_nodes = [Some(d1), Some(d2), Some(d3)];
        star
    }

    /// `DCM2_rigid_star_d_node::initialise(false, a2, false)` (slot 51, 0x9ccbf0) of a star d node of a pattern star.
    /// O(1).
    ///
    /// 1. `DCM2_star_d_node::initialise` (0x9cca40): refer to [`Self::initialise_star_d_node`]. Its activate calls
    ///    slot 60, the base `set_root_number` (0x4013c0) with its star branch: refer to
    ///    [`Self::set_pattern_star_root_number`].
    /// 2. If the third node of the star (slot 281) is the g node of the first bond, the rows (+248) become slot 64
    ///    (`n_constraints`) of d1.
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a pattern star.
    pub fn initialise_pattern_d_node(&mut self, d: Id<DNode>, a2: bool) {
        self.initialise_star_d_node(d, a2);
        let star = self
            .pattern_star_of_d(d)
            .expect("a pattern d node has its pattern star at its second bond");
        let [d1, _, d3] = self.star_d_nodes(star);
        let third = self.bonds[self.d_nodes[d3].bonds[0]].g_node;
        if third == self.bonds[self.d_nodes[d].bonds[0]].g_node {
            self.d_nodes[d].rows = self.d_nodes[d1].rows;
        }
    }

    /// The base `DCM2_d_node::set_root_number(0)` (slot 60, 0x4013c0) of a star d node of a pattern star: refer to
    /// [`Self::set_star_branch_root_number`]. The type 42 is in the mask of `DCM2_g_g_root`, thus
    /// `DCM2_rigid_set_g_root` uses the loader of the pattern d node (0x682e60). The root function writes the data of
    /// the PATTERNED d node. O(1).
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a pattern star.
    pub fn set_pattern_star_root_number(&mut self, d: Id<DNode>) {
        let star = self
            .pattern_star_of_d(d)
            .expect("the star branch of set_root_number (0x4013c0) needs a pattern star");
        self.set_star_branch_root_number(d, star, 0);
    }

    /// `DCM2_pattern_d_node::load_into_bond(b, h, null, with_value)` (slot 326, 0x682e60) of a star d node of a
    /// pattern star. The result is the bond data and `true`. O(1).
    ///
    /// 1. `DCM2_star_d_node::load_into_bond` (0x682c30): the bond holds a copy of the data of the PATTERNED d node
    ///    (slot 298, 0x7be140). With T the third node (the pattern node), A the first end (`gact_node`), and O the
    ///    second end (`goth_node`), the star d node of T gets `DCM2_bond_data(T, A, O, data)` (0x2bc3c0) with the
    ///    order `true`. The star d node of an end E gets `DCM2_bond_data(E, partner(E), T, data)` (slot 277 for the
    ///    partner), with the order `true` if E is A. Then the rows go to +124, slot 304 to +121, slot 303 to +122, 0
    ///    to +241, the type 42 to +92, and 0.0 to +64. Slot 132 of the star (`symmetry_star`) is null, thus +242 does
    ///    not change.
    /// 2. With `with_value`, slot 156 (`effective_value`, 0x7bd870) gives the type 42, the value 0.0, and `true`.
    ///    Thus the bond is the same as without `with_value`.
    /// 3. If the g node of the first bond is a circular pattern node (slot 138) with +540 not 0, the bond +132 becomes
    ///    0 ([`crate::construct::bond::BondData::open_pattern`] is `false`).
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a pattern star.
    #[must_use]
    pub fn load_pattern_star_into_bond(&self, h: Id<Bond>, with_value: bool) -> (BondData<'_>, bool) {
        let _ = with_value;
        let d = self.bonds[h].d_node;
        let node = &self.d_nodes[d];
        let star = self
            .pattern_star_of_d(d)
            .expect("the loader of a pattern d node (0x682e60) needs a pattern star");
        let origin = self.pattern_star_origin(d).expect("a pattern star has its origin");
        let (first, second, third) = (self.gact_node(star), self.goth_node(star), self.star_third_node(star));
        let mine = self.bonds[node.bonds[0]].g_node;
        let data = self.d_nodes[origin].data;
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
                .expect("an end of a pattern star has a partner (slot 277)");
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
        let rigid = self.g_nodes[star].rigid_star.expect("a pattern star is a rigid star");
        b.n_constraints = node.rows;
        b.distance_part = rigid.active_centre();
        b.angle_part = rigid.active_angle();
        b.offset_offset = false;
        b.kind = node.kind;
        b.value = 0.0;
        let partner = if third == mine {
            first
        } else {
            self.star_partner_of(star, mine)
                .expect("an end of a pattern star has a partner")
        };
        b.pattern_multiplier = self.signed_pattern_multiplier(origin, partner, mine);
        let end = if third == mine { second } else { third };
        b.ends_multiplier = self.signed_pattern_multiplier(origin, partner, end);
        let int_540 = self.g_nodes[mine].pattern.as_ref().map_or(0, |data| data.int_540);
        if self.geometry(mine).kind == GeometryKind::CIRCULAR_PATTERN && int_540 != 0 {
            b.open_pattern = false;
        }
        (b, true)
    }

    /// `DCM2_d_node::satisfied(1, 0, 0)` (slot 107, 0x40f150) of a star d node: the case 42 of
    /// [`Self::pattern_star_satisfied`] for a pattern star, else [`Self::star_d_node_satisfied`]. O(1).
    #[must_use]
    pub fn star_satisfied(&self, d: Id<DNode>) -> bool {
        if self.pattern_star_of_d(d).is_some() {
            self.pattern_star_satisfied(d)
        } else {
            self.star_d_node_satisfied(d)
        }
    }

    /// The case 42 of `DCM2_d_node::satisfied(1, 0, 0)` (slot 107, 0x40f150, decompiled lines 1565 to 1648): a star
    /// d node of a pattern star. O(1).
    ///
    /// The geometries: A of `star_orig_gact` (slot 282), B of `star_orig_goth` (slot 283), and P of the pattern node
    /// (slot 290). m is slot 292 (`pattern_multiplier()`, 0x7be520), the cached multiplier (+144) of the data of the
    /// PATTERNED d node, because the manager globals byte +146 is 0. L and A are the linear and the angular
    /// resolutions (manager globals +88 and +96).
    ///
    /// 1. With the centre component (slot 304): `DCM2_geometries_centre_patterned(A, B, P, m, L, A)` (0x5c1bf0), that
    ///    is 0 for m = 0, else slot 180 of P. Refer to `centre_patterned`.
    /// 2. If the centre test is true (or the component is off): with the angle component (slot 303),
    ///    `DCM2_geometries_angle_patterned` (0x5c1bc0, slot 179 of P) must be true, else the result is `false`. Then
    ///    the result is `true`.
    /// 3. If the centre test is false: the angle test runs for its side effect, and the result is `false`.
    ///
    /// The ends can be two points, two lines (for example of a linear pattern, the PATTERNED d node of a directed
    /// distance with a dd alignment, refer to `add_pattern_constraints`), two circles (the types 2 and 12), or two
    /// ellipses.
    ///
    /// [`Self::d_node_satisfied_option`] uses this function for each option: the case 42 is in the first switch of
    /// 0x40f150, before the code that reads the option. Measured with `gdb` in the CAD models of the seeds 2514 (34
    /// calls) and 10517 (49 calls), from `passify_unusable_dimensions` (the return address 0x630c85, the option 1) and
    /// `failing_constraints` (0x435a7d, the option 1 and a2 = 1): two points of a linear pattern, m = 3 and 2, L =
    /// 1e-8 (0x3e45798ee2308c3a), and A = 1e-11 (0x3da5fd7fe1796496). Each call tests the centre (0x5c3080), then the
    /// angle (0x5bdf60). The centre and angle results of the first 29 calls of the seed 10517 are the same in the port.
    ///
    /// # Panics
    ///
    /// For an end of the types 4 to 6 or an offset node (the parametric path, `parametric_pattern_satisfied`), for
    /// other ends, and for the alignment flag 0x40 of the data of the star d node
    /// (`DCM2_check_alignment_against_bit_1_of_root`): task B.4.
    #[must_use]
    pub fn pattern_star_satisfied(&self, d: Id<DNode>) -> bool {
        let star = self
            .pattern_star_of_d(d)
            .expect("satisfied (0x40f150) of the type 42 needs a pattern star");
        let origin = self.pattern_star_origin(d).expect("a pattern star has its origin");
        let (a, b, p) = (self.gact_node(star), self.goth_node(star), self.star_third_node(star));
        let kinds = [a, b].map(|g| self.geometry(g).kind);
        let pattern = matches!(
            self.geometry(p).kind,
            GeometryKind::LINEAR_PATTERN | GeometryKind::CIRCULAR_PATTERN
        );
        let circles = kinds.iter().all(|&k| matches!(k.0, 2 | 12));
        assert!(
            kinds == [GeometryKind::POINT; 2]
                || (pattern && (circles || kinds == [GeometryKind::LINE; 2] || kinds == [GeometryKind::ELLIPSE; 2])),
            "satisfied (0x40f150) of a pattern star of the geometry types {} and {} comes with task B.4",
            kinds[0].0,
            kinds[1].0
        );
        let m = self.patterned_d(origin).map_or(0, |data| data.multiplier);
        let rigid = self.g_nodes[star].rigid_star.expect("a pattern star is a rigid star");
        let angle = |s: &Self| m != 0 && s.angle_patterned(a, b, p, m, true);
        if !rigid.active_centre() || (m != 0 && self.centre_patterned(a, b, p, m)) {
            if rigid.active_angle() && !angle(self) {
                return false;
            }
            assert!(
                self.d_nodes[d].data.flags & crate::model::dimension::flags::ALIGNMENT_SPECIFIED == 0,
                "DCM2_check_alignment_against_bit_1_of_root of a pattern d node (0x40f150) comes with task B.4"
            );
            return true;
        }
        if rigid.active_angle() {
            let _ = angle(self);
        }
        false
    }

    /// Slot 180 of a pattern geometry for two points or two lines `a` and `b` and the multiplier `m`:
    /// `centre_patterned(a, b, m, L, A)`. O(1).
    ///
    /// - A linear pattern (0x5c3080 and `positions_centre_patterned`, 0x5be240) of two points: `L > |((b − a) % u) −
    ///   m·v|`, with v = `pattern_value(true)` and u the normalised direction of the present view.
    /// - A linear pattern of two lines (the type 1, decompiled lines 94 thru 114): `L > DCM2_gm_distance_to_point(q,
    ///   b)` with q = value(a) + u·(m·v). The value of a line (slot 169) is its base point.
    /// - A circular pattern (0x5c4d60): `L > ||a − c| − |b − c||`, with c = `pattern_centre(true)` (0x5b77e0).
    /// - A circular pattern of two lines (the case 1 of 0x5c4d60): qa and qb are the projections of c onto the lines
    ///   (`DCM2_gm_projected_point`). The result is `false` unless `L > ||qa − c| − |qb − c||` (`comisd` with `jbe`).
    ///   Then [`circular_positions_angle_patterned`] of qa and qb, with L and the angle π/2 (the double at 0xb879b0).
    /// - A circular pattern of two ellipses (the case 3 of 0x5c4d60): the same test of the centres of `a` and then
    ///   `b`, then [`circular_positions_angle_patterned`] of the centres with L and the angular resolution A.
    ///
    /// The values of the points are slot 169 (`value(true)`). A circle (the types 2 and 12) and an ellipse in a linear
    /// pattern take the path of two points (the mask 0x100D of 0x5c3080). Each compare is `>`, thus a NaN gives
    /// `false`.
    pub(crate) fn centre_patterned(&self, a: Id<GNode>, b: Id<GNode>, p: Id<GNode>, m: i32) -> bool {
        let view = self.bond_globals().view;
        let l = self.globals.resolutions.linear;
        let pattern = self.bond_geometry(p);
        if pattern.kind == GeometryKind::LINEAR_PATTERN && self.geometry(a).kind == GeometryKind::LINE {
            let v = self.pattern_value(p, true);
            let u = pattern.pattern_direction(&view, true, true);
            let q = self.bond_geometry(a).value(&view) + u * (f64::from(m) * v);
            return l > super::star::gm_distance_to_point(q, &self.bond_geometry(b), &view);
        }
        if self.geometry(a).kind == GeometryKind::LINE {
            let c = self.pattern_centre(p);
            let qa = crate::system::compute::ln_projected_point(c, &self.bond_geometry(a), &view);
            let qb = crate::system::compute::ln_projected_point(c, &self.bond_geometry(b), &view);
            if crate::branch::jbe(l, ((qa - c).length() - (qb - c).length()).abs()) {
                return false;
            }
            let r = self.globals.resolutions;
            return circular_positions_angle_patterned(
                &self.circular_pattern(p),
                qa,
                qb,
                m,
                l,
                std::f64::consts::FRAC_PI_2,
                r.relative,
            );
        }
        if pattern.kind == GeometryKind::CIRCULAR_PATTERN && self.geometry(a).kind == GeometryKind::ELLIPSE {
            // The case 3 of 0x5c4d60: the centres of `a` and then `b`, the distance test (`comisd` with `jbe`), then
            // the angle of the two centres with the angular resolution.
            let pa = self.bond_geometry(a).value(&view);
            let pb = self.bond_geometry(b).value(&view);
            let c = self.pattern_centre(p);
            if crate::branch::jbe(l, ((pa - c).length() - (pb - c).length()).abs()) {
                return false;
            }
            let r = self.globals.resolutions;
            return circular_positions_angle_patterned(&self.circular_pattern(p), pa, pb, m, l, r.angular, r.relative);
        }
        let pb = self.bond_geometry(b).value(&view);
        let pa = self.bond_geometry(a).value(&view);
        if pattern.kind == GeometryKind::LINEAR_PATTERN {
            let v = self.pattern_value(p, true);
            let u = pattern.pattern_direction(&view, true, true);
            return l > ((pb - pa).dot(u) - f64::from(m) * v).abs();
        }
        let c = self.pattern_centre(p);
        l > ((pa - c).length() - (pb - c).length()).abs()
    }

    /// Slot 179 of a pattern geometry for two points or two lines `a` and `b` and the multiplier `m`:
    /// `angle_patterned(a, b, m, L, A, flag)`. With `flag`, the caller gives a flag, which gets 1 first. The caller
    /// reads it only with the alignment flag 0x40, which [`Self::pattern_star_satisfied`] does not port. The analysis
    /// of step 2 gives a null flag. O(1).
    ///
    /// - A linear pattern (0x5bdf60 and `positions_angle_patterned`, 0x5bde40) of two points: `L > |(a − b) % n|`,
    ///   with n = (u.y, −u.x) and u the normalised direction of the present view.
    /// - A linear pattern of two lines or two ellipses (the mask 0xA, decompiled lines 92 thru 106): `A > |d(a) ×
    ///   d(b)|` with d the
    ///   direction (slot 172, `direction(true, true)`), read for `b` and then `a`. With the flag, the directions are
    ///   read again, and the flag becomes `normalised(d(a)) % d(b) > A`.
    /// - A circular pattern (0x5be9a0 and `positions_angle_patterned`, 0x5be620): refer to
    ///   [`circular_positions_angle_patterned`].
    /// - A circular pattern of two lines or two ellipses (the mask 0xA of 0x5be9a0): x = (−m)·(s·v) with the sense s
    ///   (+424) and v = `pattern_value(true)`, and (c, s') = `sincos(x)` (`DCM2_transform_2d::set_rotation`). The
    ///   direction d(a) turns to w = (d.y·s' + d.x·c, d.y·c + d.x·(−s')) (`addpd`). The result is `|w × d(b)| ≤ A`
    ///   (`setbe`, thus a NaN gives `true`). With the flag and that result, d(b) is read again, and the flag becomes
    ///   `normalised(w) % d(b) > A`.
    pub(crate) fn angle_patterned(&self, a: Id<GNode>, b: Id<GNode>, p: Id<GNode>, m: i32, flag: bool) -> bool {
        self.angle_patterned_flag(a, b, p, m, flag).0
    }

    /// [`Self::angle_patterned`] with the flag of the caller: the result and the flag. The flag is 1 (`true`), except
    /// for two lines of a linear pattern with `flag`, where it is `normalised(d(a)) % d(b) > A`. The values of two
    /// points are read for `b` and then `a`, as the original does. O(1).
    pub(crate) fn angle_patterned_flag(
        &self,
        a: Id<GNode>,
        b: Id<GNode>,
        p: Id<GNode>,
        m: i32,
        flag: bool,
    ) -> (bool, bool) {
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        let pattern = self.bond_geometry(p);
        if pattern.kind == GeometryKind::LINEAR_PATTERN
            && matches!(self.geometry(a).kind, GeometryKind::LINE | GeometryKind::ELLIPSE)
        {
            let (ga, gb) = (self.bond_geometry(a), self.bond_geometry(b));
            let db = gb.direction(&view);
            let da = ga.direction(&view);
            let result = r.angular > da.cross(db).abs();
            if !flag {
                return (result, true);
            }
            let da = ga.direction(&view);
            let db = gb.direction(&view);
            return (result, da.normalised().dot(db) > r.angular);
        }
        if pattern.kind == GeometryKind::CIRCULAR_PATTERN
            && matches!(self.geometry(a).kind, GeometryKind::LINE | GeometryKind::ELLIPSE)
        {
            let circle = self.circular_pattern(p);
            let (ga, gb) = (self.bond_geometry(a), self.bond_geometry(b));
            let d = ga.direction(&view);
            let x = f64::from(m.wrapping_neg()) * (f64::from(circle.sense) * circle.value);
            let (s, c) = d3u::maths::sincos(x);
            let w = d3u::geom::Vec2::new((d.y * s) + (d.x * c), (d.y * c) + (d.x * -s));
            let result = crate::branch::jbe(w.cross(gb.direction(&view)).abs(), r.angular);
            if !(flag && result) {
                return (result, true);
            }
            return (result, w.normalised().dot(gb.direction(&view)) > r.angular);
        }
        let pb = self.bond_geometry(b).value(&view);
        let pa = self.bond_geometry(a).value(&view);
        if pattern.kind == GeometryKind::LINEAR_PATTERN {
            let u = pattern.pattern_direction(&view, true, true);
            let n = d3u::geom::Vec2::new(u.y, -u.x);
            return (r.linear > (pa - pb).dot(n).abs(), true);
        }
        let result =
            circular_positions_angle_patterned(&self.circular_pattern(p), pa, pb, m, r.linear, r.angular, r.relative);
        (result, true)
    }

    /// The values of the circular pattern node `p` that its tests read: the centre (slot 95), `pattern_value(true)`
    /// (slot 86), and the sense (+424). O(1).
    fn circular_pattern(&self, p: Id<GNode>) -> CircularPattern {
        CircularPattern {
            centre: self.pattern_centre(p),
            value: self.pattern_value(p, true),
            sense: self.geometry(p).pattern.map_or(1, |data| data.int_424),
        }
    }

    /// `DCM2_circular_pattern::pattern_centre(true)` (slot 95, 0x5b77e0): the centre (+408) with the transform of the
    /// present state (`apply_transform_to`). O(1).
    pub(crate) fn pattern_centre(&self, p: Id<GNode>) -> d3u::geom::Vec2 {
        let axis = self
            .geometry(p)
            .pattern
            .unwrap_or_else(|| panic!("pattern_centre (slot 95) of the g node {p:?}, which is not a pattern"))
            .axis;
        self.transformed_position(p, axis)
    }

    /// The star partner of `resolve_level` with one bond (0x915f33 thru 0x915fb2, read in the disassembly) for the
    /// type 42: the level of a node `g` whose one bond has the star d node `d`. O(1).
    ///
    /// The types 40 and 42 (`and edx, 0FFFFFFFDh` with `cmp edx, 28h`) take the star partner of the bond
    /// (`DCM2_h_node::star_partner`, 0x61dd70, then `DCM2_star_node::partner`, 0x9ccee0). If
    /// `DCM2_g_node_util::resolving_bias_compare(g, partner)` (0x6077c0, with the linear resolution) is negative,
    /// the level is 3. Else it is 4.
    ///
    /// # Panics
    ///
    /// If `g` has no star partner: the pattern node of the star. The original then reads the bias of a null node.
    #[must_use]
    pub fn level_pattern_star_partner(&self, g: Id<GNode>, d: Id<DNode>) -> i32 {
        let star = self
            .pattern_star_of_d(d)
            .expect("the star partner of resolve_level (0x915f33) needs a pattern star");
        let partner = self
            .star_partner_of(star, g)
            .unwrap_or_else(|| panic!("the null star partner of resolve_level (0x916047) for the g node {g:?}"));
        let tol = self.globals.resolutions.linear;
        if self.bias_of(g).compare(&self.bias_of(partner), tol) < 0 {
            3
        } else {
            4
        }
    }

    /// `true` if `d` is the internal PARALLEL or CONCENTRIC of a pattern node: the d node of the initialise of the
    /// pattern node (0x79f7b0 or 0x79f910), with no application pointer, from the pattern node to its reference. O(1).
    #[must_use]
    pub fn pattern_internal_constraint(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        let [h1, h2] = node.bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        node.app.is_null()
            && matches!(node.kind, ConstraintKind::PARALLEL | ConstraintKind::CONCENTRIC)
            && self.g_nodes[g1]
                .pattern
                .as_ref()
                .is_some_and(|data| data.reference == g2)
    }

    /// The case 4 of `passify_unusable_dimensions` with `a3` (0x6305b0, decompiled lines 266 to 305) for the internal
    /// constraint of a pattern node. The d node does not change. O(1).
    ///
    /// Slot 254 (`an_interp_d_node`) gives 0. If slot 107 (`satisfied(1, 0, 0)`, 0x40f150, [`Self::d_node_satisfied`])
    /// is false, the d node does not change (`LABEL_27`). Else the two calls of slot 276 with the graphs 2 and 0
    /// follow. The measure with `gdb` of the two scenarios of the patterns gives `satisfied` true and the states 4 and
    /// 4 (a free pattern node), thus no change.
    ///
    /// `satisfied` of the internal PARALLEL measures |d(g) × d(r)| with slot 172 (`direction(true, true)`) of the
    /// linear pattern (its axis) and of the line, and then compares A with it. The internal CONCENTRIC measures
    /// |c(r) − c(g)| with slot 169 (`value(true)`) of the point and of the circular pattern (its centre, slot 95), and
    /// then compares L with it. Slot 152 (`a_circular_conic`) of the two ends is 0.
    ///
    /// # Panics
    ///
    /// The graph 2 of a node that is not free is task L.3. Also for the panics of [`Self::d_node_satisfied`].
    pub fn passify_pattern_internal(&self, d: Id<DNode>) {
        let [h1, _] = self.d_nodes[d].bonds;
        let g = self.bonds[h1].g_node;
        if !self.d_node_satisfied(d) {
            return;
        }
        let node = &self.g_nodes[g];
        assert!(
            node.flags & 0x800_0000 == 0 && node.flags_492 & 8 == 0 && node.fixed == super::nodes::FixedState::FREE,
            "the graph 2 (0x5e63a0) of the internal constraint of a pattern node that is not free comes with task L.3"
        );
    }

    /// `DCM2_patterned_d_node::compute_output_status(s)` (slot 42, 0x7bdf70). The result is the new public status
    /// (+216). O(1).
    ///
    /// 1. The base `DCM2_v_node::compute_output_status` (0xb85600): `DCM2_worse_d_node_status(+216, s)`.
    /// 2. The worse of that and `DCM2_star_node::d_status` of the pattern star (+320), or of `D_UNKNOWN` (0) with no
    ///    star.
    /// 3. The internal equal radius d nodes at +328 and then +336 ([`System::symmetric_equal_radii`], refer to
    ///    `make_patterned_equal_radii`) add their `dcm_status` ([`Self::d_dcm_status`]).
    #[must_use]
    pub fn patterned_compute_output_status(&self, d: Id<DNode>, s: i32) -> i32 {
        let base = super::statuses::worse_d_node_status(self.d_nodes[d].status, s);
        let star = self.d_nodes[d]
            .star
            .map_or(0, |star| super::symmetric::star_d_status(self.s_status(star)));
        let mut status = super::statuses::worse_d_node_status(star, base);
        let radii = self.symmetric_equal_radii.get(&d).copied().unwrap_or_default();
        for radius in radii.into_iter().flatten() {
            status = super::statuses::worse_d_node_status(self.d_dcm_status(radius), status);
        }
        status
    }

    /// Slot 43 (`set_output_status(s, flagged)`) of a PATTERNED d node (0x7bd960) and of a star d node of a pattern
    /// star (0x7be0a0). The result is `false` for each other d node, and then nothing changes. O(1).
    ///
    /// - The PATTERNED d node: `DCM2_v_node::set_output_status` (0xb854d0) with its slot 42,
    ///   [`Self::patterned_compute_output_status`]. The d node at +344 is null in the port.
    /// - A pattern d node: `DCM2_v_node::set_output_status` with the base slot 42 (`worse(+216, s)`), then slot 43 of
    ///   the PATTERNED d node (slot 368 of the star), as above.
    pub fn set_pattern_output_status(&mut self, d: Id<DNode>, s: i32) -> bool {
        let origin = if self.patterned.contains_key(&d) {
            d
        } else if let Some(origin) = self.pattern_star_origin(d) {
            let node = &mut self.d_nodes[d];
            node.status = super::statuses::worse_d_node_status(node.status, s);
            origin
        } else {
            return false;
        };
        self.d_nodes[origin].status = self.patterned_compute_output_status(origin, s);
        true
    }

    /// `DCM2_patterned_dimension_data::pattern_multiplier(a, b)` (slot 22, 0x3801e0) of the PATTERNED d node
    /// `origin`: the cached multiplier m (+144), because the manager globals byte +146 is 0. O(1).
    ///
    /// The function compares slot 177 (`original`) of the geometries of `a` and `b` with slot 177 of the geometries of
    /// the two ends (+32, +40). The result is m for the same sequence, −m for the opposite sequence, and 0 for each
    /// other pair. The original then writes the internal warning "Pattern multiplier on unknown geometries", which
    /// makes no callback.
    ///
    /// Slot 177 of a `DCM2_copy_geometry` (0x5b06e0) gives its original (+392), and slot 177 of each other geometry
    /// (0x5b0640) gives the geometry itself. Measured with `gdb` in the CAD model of the seed 10517: 7 of the 211
    /// calls have a copy geometry (the vtable 0xdaa5f8) as `a`, the geometry of a split child of an end. Its original
    /// is the geometry of the end, thus the result is not 0.
    #[must_use]
    pub fn signed_pattern_multiplier(&self, origin: Id<DNode>, a: Id<GNode>, b: Id<GNode>) -> i32 {
        let m = self.patterned_d(origin).map_or(0, |data| data.multiplier);
        let [h1, h2] = self.d_nodes[origin].bonds;
        let original = |g: Id<GNode>| {
            let geometry = self.g_nodes[g].geometry;
            self.geometries[geometry].original.unwrap_or(geometry)
        };
        let (a, b) = (original(a), original(b));
        let (g1, g2) = (original(self.bonds[h1].g_node), original(self.bonds[h2].g_node));
        if (a, b) == (g1, g2) {
            m
        } else if (a, b) == (g2, g1) {
            m.wrapping_neg()
        } else {
            0
        }
    }

    /// The stop of `stop_at_override` for a star d node of a pattern star (the type 42), with the table
    /// [`PATTERN_D_OVERRIDES`]. O(k) in the rows of the table.
    ///
    /// # Panics
    ///
    /// If the class `DCM2_pattern_d_node` overrides `slot`.
    pub(crate) fn stop_at_pattern_star_override(&self, d: Id<DNode>, slot: u16) {
        if self.pattern_star_of_d(d).is_none() {
            return;
        }
        if let Some(&(_, name, address)) = PATTERN_D_OVERRIDES.iter().find(|o| o.0 == slot) {
            panic!("{name} ({address:#x}, slot {slot} of a pattern d node) comes with task B.4");
        }
    }
}

/// The values of a circular pattern that its angle test reads.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct CircularPattern {
    /// `pattern_centre(true)` (slot 95)
    pub centre: d3u::geom::Vec2,
    /// `pattern_value(true)` (slot 86)
    pub value: f64,
    /// The sense (+424): −1 negates the angle
    pub sense: i32,
}

/// The full turn 2π (the double 6.283185307179586 of 0x5be620).
const TWO_PI: f64 = std::f64::consts::TAU;

/// `DCM2_circular_pattern::positions_angle_patterned(a, b, m, l, angular)` (0x5be620): `true` if the angle from `a`
/// to `b` around the centre is m times the value, modulo 2π. O(1).
///
/// 1. If `l > |a − c|` and `l > |b − c|`, the result is `true`.
/// 2. The angle of b − c with `atan2` in [0, 2π), or 0 if E (`relative`, the manager globals +104) is more than the
///    two coordinates. If E is not more than a coordinate of a − c, the angle of a − c in [0, 2π) is subtracted.
/// 3. The sense −1 negates the difference. Then `fmod` with 2π gives t in [0, 2π), and `fmod(m·v, 2π)` gives s in [0,
///    2π).
/// 4. The result is `angular > |t − s|` or `angular > ||t − s| − 2π|`.
#[must_use]
pub fn circular_positions_angle_patterned(
    circle: &CircularPattern,
    a: d3u::geom::Vec2,
    b: d3u::geom::Vec2,
    m: i32,
    l: f64,
    angular: f64,
    relative: f64,
) -> bool {
    use d3u::maths::{atan2, fmod};
    let (va, vb) = (a - circle.centre, b - circle.centre);
    if l > va.length() && l > vb.length() {
        return true;
    }
    let positive = |t: f64| if t < 0.0 { t + TWO_PI } else { t };
    let mut t = if relative > vb.y.abs() && relative > vb.x.abs() {
        0.0
    } else {
        positive(atan2(vb.y, vb.x))
    };
    if relative <= va.y.abs() || relative <= va.x.abs() {
        t -= positive(atan2(va.y, va.x));
    }
    if circle.sense == -1 {
        t = -t;
    }
    let t = positive(fmod(t, TWO_PI));
    let s = positive(fmod(f64::from(m) * circle.value, TWO_PI));
    let difference = (t - s).abs();
    angular > difference || angular > (difference - TWO_PI).abs()
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::model::list::nodes_of;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the fixed line 1, the points 2 and 3, a linear pattern of the line, and a PATTERNED d node of the
    /// two points and the pattern with the multiplier 2.
    fn patterned() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(3, Shape::Point([3.25, 0.5]));
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app.multipliers.insert(20, 2);
        let mut g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let pattern = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a linear pattern");
        g.push(pattern);
        let d = s
            .add_d3(AppPtr::from_addr(20), g[1], g[2], pattern)
            .expect("a patterned dimension");
        (s, g, d)
    }

    #[test]
    fn the_pattern_star_has_two_end_nodes_and_a_pattern_node() {
        let (mut s, g, d) = patterned();
        let p = s.partition_of_d(d);
        s.prepare_patterned_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the PATTERNED d node has its star");
        let ds = s.star_d_nodes(star);
        assert!(ds.iter().all(|&x| s.d_nodes[x].kind == PATTERN_STAR_D));
        assert_eq!(
            [s.gact_node(star), s.goth_node(star), s.star_third_node(star)],
            [g[1], g[2], g[3]]
        );
        assert!(ds.iter().all(|&x| s.pattern_star_of_d(x) == Some(star)));
        assert!(ds.iter().all(|&x| s.symmetry_star_of_d(x).is_none()));
        assert_eq!(s.pattern_star_origin(ds[2]), Some(d));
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
    }

    /// A system with the fixed line 1, the circles 2 and 3, a linear pattern of the line, and a PATTERNED d node of
    /// the two circles and the pattern with the multiplier 1, as the d node c157 of `x2_comsol_pattern`.
    fn patterned_circles() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [0.0, 1.0]));
        s.app.shapes.insert(2, Shape::Circle([0.0, 0.0], 0.2));
        s.app.shapes.insert(3, Shape::Circle([2.0, 2.0], 0.2));
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app.multipliers.insert(20, 1);
        let mut g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let pattern = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a linear pattern");
        g.push(pattern);
        let d = s
            .add_d3(AppPtr::from_addr(20), g[1], g[2], pattern)
            .expect("a patterned dimension");
        (s, g, d)
    }

    #[test]
    fn the_pattern_of_two_circles_gets_an_internal_equal_radius_until_the_clean_up() {
        let (mut s, g, d) = patterned_circles();
        let p = s.partition_of_d(d);
        s.prepare_patterned_for_resolve(d, true);
        let [radius, minor] = s.symmetric_equal_radii[&d];
        let radius = radius.expect("two circles get the EQUAL_RADIUS at +328");
        assert_eq!(minor, None, "+336 is only for two ellipses");
        let node = &s.d_nodes[radius];
        assert_eq!((node.kind, node.rows, node.flags), (ConstraintKind::EQUAL_RADIUS, 1, 0));
        assert_eq!(node.bonds.map(|h| s.bonds[h].g_node), [g[1], g[2]]);
        let ds = s.star_d_nodes(s.d_nodes[d].star.expect("the star"));
        let system = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[p].system_dimensions);
        assert_eq!(
            system,
            [radius, ds[2], ds[1], ds[0]],
            "make_constraint puts the EQUAL_RADIUS at the head, after the three star d nodes"
        );
        assert_eq!(
            s.d_nodes[radius].creation_number,
            s.d_nodes[ds[2]].creation_number + 1,
            "the next creation number after the star d nodes"
        );
        s.clean_up_nodes(p);
        assert!(
            s.symmetric_equal_radii.is_empty(),
            "0x7bd940 writes null into +328 and +336"
        );
        assert!(
            s.d_nodes.get(radius).is_none(),
            "the clean up erases the system d nodes"
        );
    }

    #[test]
    fn two_patterned_points_get_no_equal_radius() {
        let (mut s, _, d) = patterned();
        s.prepare_patterned_for_resolve(d, true);
        assert!(!s.symmetric_equal_radii.contains_key(&d));
    }

    #[test]
    fn the_output_status_of_a_pattern_of_two_circles_takes_the_status_of_its_equal_radius() {
        let (mut s, _, d) = patterned_circles();
        s.prepare_patterned_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the star");
        s.g_nodes[star].s_status = [13; 3];
        let radius = s.symmetric_equal_radii[&d][0].expect("the EQUAL_RADIUS");
        s.d_nodes[radius].s_status = [13; 3];
        assert_eq!(s.patterned_compute_output_status(d, 11), 11);
        s.d_nodes[radius].s_status = [6; 3];
        assert_eq!(
            s.patterned_compute_output_status(d, 11),
            6,
            "NOT_CONSISTENT of the EQUAL_RADIUS is worse"
        );
    }

    #[test]
    fn the_loader_of_a_pattern_d_node_holds_the_data_of_the_patterned_d_node() {
        let (mut s, g, d) = patterned();
        s.prepare_patterned_for_resolve(d, true);
        let ds = s.star_d_nodes(s.d_nodes[d].star.expect("the star"));
        let load = |x: Id<DNode>| s.load_into_bond(s.d_nodes[x].bonds[0], true);
        let ((b1, ok), (b2, _), (b3, _)) = (load(ds[0]), load(ds[1]), load(ds[2]));
        assert!(ok);
        assert!(b1.order && !b2.order && b3.order);
        assert_eq!([b1.kind, b3.kind], [PATTERN_STAR_D, PATTERN_STAR_D]);
        assert_eq!(b3.moving_kind, GeometryKind::LINEAR_PATTERN);
        assert_eq!(b1.dimension.map(|x| x.kind), Some(ConstraintKind::PATTERNED));
        assert!(b1.distance_part && b1.angle_part);
        assert_eq!(b1.value.to_bits(), 0.0_f64.to_bits());
        assert!(!b1.byte_242, "slot 132 of a pattern star is null");
        let _ = g;
    }

    #[test]
    fn the_tables_go_by_slot() {
        assert!(PATTERN_D_OVERRIDES.windows(2).all(|w| w[0].0 < w[1].0));
        assert!(PATTERN_STAR_G_SLOTS.windows(2).all(|w| w[0].0 < w[1].0));
        assert!(!PATTERN_D_OVERRIDES.iter().any(|o| o.0 == 60 || o.0 == 52));
        assert!(PATTERN_D_OVERRIDES.iter().any(|o| o.0 == 326 && o.2 == 0x68_2e60));
    }

    #[test]
    #[should_panic(expected = "DCM2_pattern_d_node::add_implied_parallel (0x7be2d0, slot 253 of a pattern d node)")]
    fn a_ported_base_function_stops_at_a_slot_of_the_pattern_d_node() {
        let (mut s, _, d) = patterned();
        s.prepare_patterned_for_resolve(d, true);
        let d1 = s.star_d_nodes(s.d_nodes[d].star.expect("the star"))[0];
        s.stop_at_override(d1, 60);
        s.stop_at_override(d1, 253);
    }

    /// Move the cached point of the g node `g` to `(x, y)`.
    fn move_point(s: &mut System<TestApp>, g: Id<GNode>, x: f64, y: f64) {
        s.geometry_mut(g).cached = Some(crate::model::geometry::GeometryValue::Point {
            position: d3u::geom::Vec2::new(x, y),
        });
    }

    #[test]
    fn the_star_d_nodes_are_satisfied_only_for_a_point_at_the_step_times_the_multiplier() {
        let (mut s, g, d) = patterned();
        s.prepare_patterned_for_resolve(d, true);
        let ds = s.star_d_nodes(s.d_nodes[d].star.expect("the star"));
        assert!(
            ds.iter().all(|&x| !s.star_satisfied(x)),
            "the value 0 and the point at 3.25"
        );
        s.geometry_mut(g[3]).pattern.as_mut().expect("the pattern data").value = 1.625;
        assert!(
            !s.star_satisfied(ds[0]),
            "the centre is correct, but not the angle (y = 0.5)"
        );
        move_point(&mut s, g[2], 3.25, 0.0);
        assert!(ds.iter().all(|&x| s.star_satisfied(x)));
    }

    #[test]
    fn slot_107_of_a_pattern_d_node_is_the_case_42() {
        let (mut s, g, d) = patterned();
        s.prepare_patterned_for_resolve(d, true);
        let ds = s.star_d_nodes(s.d_nodes[d].star.expect("the star"));
        assert!(ds.iter().all(|&x| s.d_node_satisfied(x) == s.star_satisfied(x)));
        assert!(ds.iter().all(|&x| !s.d_node_satisfied_option(x, 1)));
        s.geometry_mut(g[3]).pattern.as_mut().expect("the pattern data").value = 1.625;
        move_point(&mut s, g[2], 3.25, 0.0);
        assert!(
            ds.iter()
                .all(|&x| s.d_node_satisfied(x) && s.d_node_satisfied_option(x, 1))
        );
        assert_eq!(
            s.d_satisfied_measure(ds[0]),
            super::super::satisfied::SatisfiedMeasure::Measured
        );
    }

    #[test]
    fn the_multiplier_compares_the_original_of_a_copy_geometry() {
        let (mut s, g, d) = patterned();
        s.app.shapes.insert(4, Shape::Point([3.25, 0.5]));
        let copy = s.add_g(AppPtr::from_addr(4)).expect("a point");
        assert_eq!(s.signed_pattern_multiplier(d, g[1], copy), 0, "a different geometry");
        let original = s.g_nodes[g[2]].geometry;
        s.geometry_mut(copy).original = Some(original);
        assert_eq!(s.signed_pattern_multiplier(d, g[1], copy), 2);
        assert_eq!(s.signed_pattern_multiplier(d, copy, g[1]), -2);
    }

    #[test]
    fn the_angle_test_of_a_circular_pattern_compares_the_angles_modulo_two_pi() {
        let circle = CircularPattern {
            centre: d3u::geom::Vec2::ZERO,
            value: std::f64::consts::FRAC_PI_4,
            sense: 1,
        };
        let a = d3u::geom::Vec2::new(2.0, 0.0);
        let b = d3u::geom::Vec2::new(0.0, 2.0);
        let test = |c: &CircularPattern, m| circular_positions_angle_patterned(c, a, b, m, 1.0e-8, 1.0e-6, 1.0e-12);
        assert!(test(&circle, 2));
        assert!(!test(&circle, 1));
        assert!(test(&circle, 10), "10 · π/4 is π/2 modulo 2π");
        assert!(!test(&CircularPattern { sense: -1, ..circle }, 2));
        assert!(circular_positions_angle_patterned(
            &circle,
            a * 0.0,
            b * 0.0,
            1,
            1.0e-8,
            1.0e-6,
            1.0e-12
        ));
    }

    #[test]
    fn the_internal_parallel_is_known_and_a_free_pattern_node_does_not_change_it() {
        let (mut s, g, _) = patterned();
        let main = s.main;
        s.initialise_g_node(main, g[3]);
        let system = s.partitions[main].system_dimensions;
        let d = s.d_lists[system].head().expect("the internal PARALLEL");
        assert!(s.pattern_internal_constraint(d));
        s.passify_pattern_internal(d);
        let d1 = d_of_star(&mut s);
        assert_eq!(s.level_pattern_star_partner(g[1], d1), 4, "no bias: a tie");
        s.g_nodes[g[1]].active_bias = Some((2, 0.0));
        assert_eq!(s.level_pattern_star_partner(g[1], d1), 3, "the partner comes first");
    }

    #[test]
    fn an_internal_parallel_that_is_not_satisfied_does_not_change() {
        let (mut s, g, _) = patterned();
        let main = s.main;
        s.initialise_g_node(main, g[3]);
        let system = s.partitions[main].system_dimensions;
        let d = s.d_lists[system].head().expect("the internal PARALLEL");
        assert!(s.d_node_satisfied(d), "the axis is the direction of the line");
        assert!(!s.failing_bond_constraints(g[3]));
        if let Some(data) = &mut s.geometry_mut(g[3]).pattern {
            data.axis = d3u::geom::Vec2::new(0.6, 0.8);
        }
        assert!(!s.d_node_satisfied(d), "|u × d| is 0.8");
        assert!(
            s.failing_bond_constraints(g[3]),
            "the internal PARALLEL is an active bond"
        );
        // A node that is not free stops only after a satisfied test.
        s.g_nodes[g[3]].flags |= 0x800_0000;
        s.passify_pattern_internal(d);
    }

    /// Make the pattern star of the system of [`patterned`] and return its first star d node.
    fn d_of_star(s: &mut System<TestApp>) -> Id<DNode> {
        let d = s
            .d_nodes
            .iter()
            .find(|(_, x)| x.kind == ConstraintKind::PATTERNED)
            .expect("the d node")
            .0;
        s.prepare_patterned_for_resolve(d, true);
        s.star_d_nodes(s.d_nodes[d].star.expect("the star"))[0]
    }

    #[test]
    fn the_root_of_a_bond_of_a_pattern_star_writes_one_only_for_the_linear_pattern_node() {
        let (mut s, g, d) = patterned();
        s.prepare_patterned_for_resolve(d, true);
        let ds = s.star_d_nodes(s.d_nodes[d].star.expect("the star"));
        let mut end = s.load_into_bond(s.d_nodes[ds[0]].bonds[0], false).0;
        assert_eq!(crate::construct::three_ended::root_of_pattern_star(&mut end), 0);
        let mut node = s.load_into_bond(s.d_nodes[ds[2]].bonds[0], false).0;
        assert_eq!(crate::construct::three_ended::root_of_pattern_star(&mut node), 0);
        assert_eq!(node.dimension.map(|x| x.root(1)), Some(1));
        let view = s.bond_globals().view;
        assert_eq!(s.bond_geometry(g[3]).direction(&view), d3u::geom::Vec2::new(1.0, 0.0));
    }

    #[test]
    fn the_point_moves_to_its_partner_plus_m_steps_and_the_sign_follows_the_order() {
        let (mut s, g, d) = patterned();
        s.prepare_patterned_for_resolve(d, true);
        assert_eq!(s.signed_pattern_multiplier(d, g[1], g[2]), 2);
        assert_eq!(s.signed_pattern_multiplier(d, g[2], g[1]), -2);
        assert_eq!(s.signed_pattern_multiplier(d, g[1], g[3]), 0, "an unknown pair");
        s.geometry_mut(g[3]).pattern.as_mut().expect("the pattern data").value = 1.5;
        let ds = s.star_d_nodes(s.d_nodes[d].star.expect("the star"));
        let (b, _) = s.load_into_bond(s.d_nodes[ds[1]].bonds[0], true);
        assert_eq!(b.pattern_multiplier, 2);
        let mut t = crate::model::transform::Transform2d::IDENTITY;
        assert_eq!(
            crate::construct::pattern_star::compute_pattern_star(&b, &mut t, false),
            crate::model::status::TStatus::Exact
        );
        assert_eq!(t.apply(d3u::geom::Vec2::new(3.25, 0.5)), d3u::geom::Vec2::new(3.0, 0.0));
        let view = s.bond_globals().view;
        assert_eq!(s.bond_geometry(g[3]).pattern_value(&view), 1.5);
    }

    #[test]
    fn the_status_of_a_pattern_d_node_goes_also_to_the_patterned_d_node() {
        let (mut s, _, d) = patterned();
        s.prepare_patterned_for_resolve(d, true);
        let d1 = s.star_d_nodes(s.d_nodes[d].star.expect("the star"))[0];
        s.d_nodes[d].status = 0;
        assert!(s.set_pattern_output_status(d1, 11));
        assert_eq!(s.d_nodes[d1].status, 11);
        assert_eq!(s.d_nodes[d].status, s.patterned_compute_output_status(d, 11));
        let main = s.main;
        let pattern = s.d_nodes[d].extra[0].expect("the pattern node");
        s.initialise_g_node(main, pattern);
        let parallel = s.d_lists[s.partitions[main].system_dimensions]
            .head()
            .expect("the internal PARALLEL");
        assert!(!s.set_pattern_output_status(parallel, 11), "a plain d node");
    }

    #[test]
    fn a_point_of_a_circular_pattern_turns_m_steps_around_the_centre() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([2.0, 0.0]));
        s.app.shapes.insert(3, Shape::Point([0.25, 1.75]));
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app.multipliers.insert(20, 2);
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let pattern = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a circular pattern");
        let d = s
            .add_d3(AppPtr::from_addr(20), g[1], g[2], pattern)
            .expect("the d node");
        s.geometry_mut(pattern)
            .pattern
            .as_mut()
            .expect("the pattern data")
            .value = std::f64::consts::FRAC_PI_4;
        s.prepare_patterned_for_resolve(d, true);
        let d2 = s.star_d_nodes(s.d_nodes[d].star.expect("the star"))[1];
        // The state of the normal pass: the copy of the partner reads its transform only in a state that is not 0.
        s.globals.apply_state = crate::model::view::ApplyState(4);
        let (b, _) = s.load_into_bond(s.d_nodes[d2].bonds[0], true);
        let mut t = crate::model::transform::Transform2d::IDENTITY;
        let status = crate::construct::pattern_star::compute_pattern_star(&b, &mut t, false);
        assert_eq!(status, crate::model::status::TStatus::Exact);
        let moved = t.apply(d3u::geom::Vec2::new(0.25, 1.75));
        assert_eq!(
            (moved.x.to_bits(), moved.y),
            (1.1102230246251565e-16_f64.to_bits(), 2.0)
        );
    }

    #[test]
    fn a_rotation_around_a_centre_keeps_the_centre_and_normalises_the_parts() {
        let mut r = crate::model::transform::Transform2d::IDENTITY;
        r.set_rotation_about(d3u::geom::Vec2::new(1.0, 1.0), -2.0, 0.0, 1.0e-8);
        assert_eq!((r.c, r.s), (0.0, -1.0));
        assert_eq!(r.apply(d3u::geom::Vec2::new(1.0, 1.0)), d3u::geom::Vec2::new(1.0, 1.0));
        assert_eq!(r.apply(d3u::geom::Vec2::new(2.0, 1.0)), d3u::geom::Vec2::new(1.0, 2.0));
    }

    #[test]
    fn the_delete_erases_a_pattern_node_between_the_points_as_the_record_of_the_circular_pattern() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (a, p) in [(1, [0.0, 0.0]), (2, [2.0, 0.0]), (3, [0.25, 1.75])] {
            s.app.shapes.insert(a, Shape::Point(p));
        }
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app.multipliers.insert(20, 2);
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let pattern = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a circular pattern");
        s.add_d3(AppPtr::from_addr(20), g[1], g[2], pattern)
            .expect("the d node");
        let _ = s.app.take_log();
        let app = s.delete();
        let erased: Vec<String> = app
            .take_log()
            .into_iter()
            .filter(|x| x.starts_with("erased_node"))
            .map(|x| x.rsplit(", ").next().unwrap_or_default().to_owned())
            .collect();
        // With no solve, the unknown list has the newest node first. The record of `p4_circular_pattern` has the order
        // 20, 3, 10, 2, 1 after its two solves, which move the nodes between the lists: the port does not compare it,
        // because the second solve of that scenario is a known difference.
        assert_eq!(erased, ["20)", "10)", "3)", "2)", "1)"]);
    }

    #[test]
    fn the_erase_of_a_pattern_node_erases_its_patterned_d_node_then_its_step() {
        let (mut s, g, d) = patterned();
        s.app.dimensions.insert(21, (DType::PatternValue, 1.5));
        s.add_r(AppPtr::from_addr(21), g[3]).expect("the step");
        let _ = s.app.take_log();
        s.erase_g(g[3]);
        let log = s.app.take_log();
        let erased: Vec<_> = log.iter().filter(|x| x.starts_with("erased_node")).collect();
        assert_eq!(erased.len(), 3, "{log:?}");
        assert!(erased[0].contains(", 20)") && erased[1].contains(", 21)") && erased[2].contains(", 10)"));
        assert!(s.d_nodes.get(d).is_none() && s.patterned_d(d).is_none());
        assert!(
            s.g_nodes[g[0]].app_g_nodes.is_empty(),
            "the line loses its pattern node"
        );
    }

    #[test]
    fn the_step_of_the_r_node_goes_into_the_value_of_a_resolved_pattern_node() {
        let (mut s, g, _) = patterned();
        s.app.dimensions.insert(21, (DType::PatternValue, 1.5));
        let r = s.add_r(AppPtr::from_addr(21), g[3]).expect("the step");
        assert_eq!(s.apply_pattern_internal(g[3]), crate::model::status::TStatus::Exact);
        assert_eq!(s.pattern_value(g[3], true), 0.0, "an r node that is not resolved");
        s.globals.apply_state = crate::model::view::ApplyState(5);
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        s.r_nodes[r].s_status[k] = crate::system::resolve::RESOLVED;
        s.apply_pattern_internal(g[3]);
        assert_eq!(s.pattern_value(g[3], true), 1.5);
        let args = crate::compute::ComputeArgs {
            normal_pass: true,
            transform_propagation: false,
            incremental: false,
            status_only: false,
        };
        assert!(s.pattern_node_compute(g[3], &args), "a node that is not resolved");
    }

    #[test]
    fn the_pattern_node_of_each_star_bond_is_the_third_node_of_the_star() {
        let (mut s, g, d) = patterned();
        s.prepare_patterned_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the star");
        for x in s.star_d_nodes(star) {
            let [h1, h2] = s.d_nodes[x].bonds;
            assert_eq!(s.bond_pattern_node(h1), Some(g[3]));
            assert_eq!(s.bond_pattern_node(h2), Some(g[3]), "the bond on the star");
        }
        let [h, _] = s.d_nodes[d].bonds;
        assert_eq!(s.bond_pattern_node(h), None, "a bond of the PATTERNED d node");
    }

    #[test]
    fn the_angle_component_goes_one_time_with_one_row_of_each_star_d_node() {
        let (mut s, _, d) = patterned();
        s.prepare_patterned_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the star");
        let ds = s.star_d_nodes(star);
        assert!(s.prune_rigid_star_angle_component(star));
        assert_eq!(s.g_nodes[star].rigid_star.map(|r| r.component), Some(1));
        assert_eq!(ds.map(|x| s.d_nodes[x].rows), [1, 1, 1]);
        assert!(!s.prune_rigid_star_angle_component(star), "the component 1");
        assert_eq!(ds.map(|x| s.d_nodes[x].rows), [1, 1, 1]);
    }

    #[test]
    fn the_multiplier_of_the_prune_follows_the_identity_classes_of_the_two_ends() {
        let (mut s, g, d) = patterned();
        s.prepare_patterned_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the star");
        let [d1, ..] = s.star_d_nodes(star);
        assert_eq!(s.prg_multiplier(d1, g[1], g[2]), 666, "no identity class");
        s.g_nodes[g[1]].identity_class = 5;
        s.g_nodes[g[2]].identity_class = 6;
        assert_eq!(s.prg_multiplier(d1, g[1], g[2]), 2);
        assert_eq!(s.prg_multiplier(d1, g[2], g[1]), -2);
        s.g_nodes[g[2]].identity_class = 5;
        assert_eq!(s.prg_multiplier(d1, g[1], g[3]), 666, "a partner with no class");
    }

    /// A system with the line 1 of the direction (1, 0), the two parallel lines 2 and 3 at the distance 1.5 along
    /// that direction, a linear pattern of the line 1 with the value `value`, and the pattern star of a PATTERNED d
    /// node of the lines 2 and 3 with the multiplier 1. The result is the system and the star d node on the line 2.
    fn line_star(value: f64) -> (System<TestApp>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(2, Shape::Line([0.0, 0.0], [0.0, 1.0]));
        s.app.shapes.insert(3, Shape::Line([1.5, 0.0], [0.0, 1.0]));
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app.multipliers.insert(20, 1);
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let pattern = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a linear pattern");
        let d = s
            .add_d3(AppPtr::from_addr(20), g[1], g[2], pattern)
            .expect("a patterned dimension");
        s.prepare_patterned_for_resolve(d, true);
        s.geometry_mut(pattern).pattern.as_mut().expect("a pattern").value = value;
        let star = s.d_nodes[d].star.expect("the star");
        let d1 = s.star_d_nodes(star)[0];
        (s, d1)
    }

    #[test]
    fn a_star_of_two_lines_is_satisfied_when_the_step_moves_the_first_line_onto_the_second() {
        let (s, d1) = line_star(1.5);
        assert!(s.pattern_star_satisfied(d1));
        let (s, d1) = line_star(1.0);
        assert!(!s.pattern_star_satisfied(d1), "the distance 0.5 to the second line");
    }

    #[test]
    fn the_s_index_of_one_pattern_star_bond_of_a_moving_point_is_the_start_value() {
        let (mut s, _, d) = patterned();
        s.prepare_patterned_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the star");
        let [d1, ..] = s.star_d_nodes(star);
        let (b, _) = s.load_pattern_star_into_bond(s.d_nodes[d1].bonds[0], false);
        let mut solver = crate::construct::dispatch::GeometrySolver::new(vec![b]);
        let index = solver.s_index_from_one(0);
        assert_eq!(
            (index.value, index.case),
            (2.0, crate::resolve::s_index::SIndexCase::LARGE)
        );
    }

    #[test]
    #[should_panic(expected = "DCM2_s_t and DCM2_s_o of s_index_from_one of the type 42 with the moving type 16")]
    fn the_s_index_of_one_pattern_star_bond_of_a_moving_pattern_node_stops() {
        let (mut s, _, d) = patterned();
        s.prepare_patterned_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the star");
        let [.., d3] = s.star_d_nodes(star);
        let (b, _) = s.load_pattern_star_into_bond(s.d_nodes[d3].bonds[0], false);
        let mut solver = crate::construct::dispatch::GeometrySolver::new(vec![b]);
        let _ = solver.s_index_from_one(0);
    }
}
