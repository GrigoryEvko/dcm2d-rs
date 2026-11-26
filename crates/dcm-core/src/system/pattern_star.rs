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
use crate::model::view::{ViewModelMode, view_state};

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
    /// 4. `collect_constraint_loops(0)` (0x316130). If it is true, the original makes a `DCM2_constraint_loop` with
    ///    the star. The port keeps no constraint loop (refer to `statuses/overdefined.rs`).
    /// 5. `DCM2_d_node::make_passive` (0x4077b0) of this, slot 29 `set_status(REDUNDANT, 0)`, the bit 0x800000 of the
    ///    dimension flags goes, and slot 258 (`set_alignment(null)`).
    /// 6. Two circles (the types 2 and 12) get an internal EQUAL_RADIUS at +328, and two ellipses get the two equal
    ///    radius constraints at +328 and +336, in `system_dimension_list`.
    ///
    /// # Panics
    ///
    /// For the step 6 (task B.4), and if the d node is not a PATTERNED d node.
    pub fn prepare_patterned_for_resolve(&mut self, d: Id<DNode>, a1: bool) {
        let star = self.make_pattern_star(d);
        let ds = self.star_d_nodes(star);
        for x in ds {
            self.just_constructed(x);
        }
        for x in ds {
            self.initialise_pattern_d_node(x, a1);
        }
        self.make_passive(d);
        self.set_d_status(d, REDUNDANT);
        self.d_nodes[d].data.flags &= !FLAG_800000;
        self.set_alignment(d);
        let g1 = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        assert!(
            !matches!(self.geometry(g1).kind.0, 2 | 3 | 12),
            "the equal radius constraints of patterned_d_node::prepare_for_resolve (0x7bda80) come with task B.4"
        );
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

    /// The base `DCM2_d_node::set_root_number(0)` (slot 60, 0x4013c0) of a star d node of a pattern star. O(1).
    ///
    /// 1. `DCM2_temp_view_model_mode` with the mode 0 and the reference 0: the state 11.
    /// 2. `DCM2_g_g_root(h1, false, null)` ([`Self::g_g_root`]): the type 42 is in its mask, thus
    ///    `DCM2_rigid_set_g_root` with the loader of the pattern d node (0x682e60). The root function writes the data
    ///    of the PATTERNED d node.
    /// 3. Slot 279 (`star_node`) is not null: the data (slot 40) of each star d node gets `set_root(root(1), g2
    ///    +138, 0)`.
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a pattern star.
    pub fn set_pattern_star_root_number(&mut self, d: Id<DNode>) {
        let star = self
            .pattern_star_of_d(d)
            .expect("the star branch of set_root_number (0x4013c0) needs a pattern star");
        let old = self.globals.apply_state;
        self.globals.apply_state = view_state(ViewModelMode(0), old, false, 0);
        let h1 = self.d_nodes[d].bonds[0];
        self.g_g_root(h1);
        let root_writes = self.globals.root_writes;
        for x in self.star_d_nodes(star) {
            let data = &mut self.d_nodes[x].data;
            let root = data.root(1);
            data.set_root(root, root_writes, 0);
        }
        self.globals.apply_state = old;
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
    ///    0.
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a pattern star, and for the step 3: the bond of the port does not keep +132
    /// (task B.4).
    #[must_use]
    pub fn load_pattern_star_into_bond(&self, h: Id<Bond>, with_value: bool) -> (BondData, bool) {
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
        let int_540 = self.g_nodes[mine].pattern.as_ref().map_or(0, |data| data.int_540);
        assert!(
            !(self.geometry(mine).kind == GeometryKind::CIRCULAR_PATTERN && int_540 != 0),
            "the bond +132 of the loader of a pattern d node (0x682e60) for a circular pattern with +540 comes with \
             task B.4"
        );
        (b, true)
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
}
