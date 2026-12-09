//! The 2D pattern (task B.4, part q): the 2D pattern node, the PATTERNED_2D d node, and the 2D pattern star.
//!
//! A 2D pattern node (`DCM2_patt2d_g_node`, 0x230 bytes, vtable 0xe01290) is a g node with a `DCM2_patt2d` geometry
//! (type 25, 0x1B0 bytes, vtable 0xddd278). The node has two references (+528, +536), and the geometry has two values
//! (+392, +400). A PATTERNED_2D (26) d node (`DCM2_patt2d_ext_d_node`, 0x148 bytes, vtable 0xe00820) has the 2D pattern
//! node as its third geometry. Its dimension data is a `DCM2_patt2d_dimension_data` (vtable 0xdb6588) with the two
//! multipliers (+144, +148).
//!
//! Slot 89 of the d node (`prepare_for_resolve`, 0x7a6a90) makes a `DCM2_patt2d_star` (0x238 bytes, vtable 0xe01e18), a
//! subclass of `DCM2_rigid_star_node`, with three star d nodes `DCM2_patt2d_star_d_node` (0x138 bytes, vtable
//! 0xe034d0) of the type 62 (`PATT2D_INT`), a subclass of `DCM2_rigid_star_d_node`.
//!
//! The four tables of this module give the slots of the four classes that differ from their base classes, read in the
//! relocations of `.data.rel.ro`.
//!
//! # The path of the solve (measured with `gdb` in `p4_pattern_2d`)
//!
//! The port does all the steps. The module `pattern_2d_solve` has the jiggle, the computes, the loader, the
//! construction, and the outputs, and `construct::pattern_2d` has `DCM2_t_p_p_patt2d`.
//!
//! 1. The cache update reads line 2 before line 1. Slot 194 makes the two internal links, slot 52 of the PATTERNED_2D
//!    d node makes the star, and slot 197 gives the start values 2.25 and 0.875 in the apply-transforms state 1.
//! 2. The two r nodes of the types 28 and 29 are plain `DCM2_r_node` objects: no `DCM2_int_patt_val_r_node` occurs.
//! 3. `DCM2_pre_resolve_2d_patterns` (0x86a6e0, the first call of the solve): refer to the module `pre_resolve_2d`.
//!    The `gdb` trace of each call site of the function and of its passes gives the path. The passify of the bonds
//!    comes first: the bond 1 of d1 (on the point 3), the bond 2 of d2 (on the star), and the bond 1 of d3 (on the 2D
//!    pattern node). Then `DCM2_do_pre_resolve(d)` of d2, d1, and d3, `DCM2_do_pre_resolve(g)` of the point 4 and of
//!    the star, `patt2d_preres_exts` of the PATTERNED_2D d node, and `DCM2_do_pre_res_patt2d_g` of the 2D pattern node.
//!    The third `DCM2_do_pre_resolve(g)` comes from `DCM2_do_pre_res_patt2d_g`. The two calls of `patt2d_preres_exts`
//!    are on the dimension list and on the system dimension list.
//! 4. `replace_2d_patterns` (0x7aaf70) in `prepare_for_resolve`: the two internal links get the status 11, and their
//!    bonds on the references become passive. `DCM2_simplify_2d_patterns` (0x7df3d0, in `prune_overconstrained`)
//!    changes nothing. The later calls of the three functions in the same solve and in `constraint_balance` return
//!    at their entry.
//! 5. `post_process_bf_bonds` reads the two links (the star d nodes are in `pre_res_sys_dim_list` at that time):
//!    slot 276 gives 4, slot 254 gives 0, slot 107 gives 1, and slot 276 gives 4 for the graphs (2, 1, 0) and
//!    (0, 2, 0). Thus no change.
//! 5. The compute (two times, the pre-jiggle mode): `DCM2_patt2d_g_node::compute` (0x7a9080) reads the two values,
//!    `DCM2_patt2d_star::compute` (0x7a5bc0) is only slot 29 `set_status(13, 0)`, then the point 4 moves through
//!    `DCM2_rigid_set_g_compute` with the base loader `DCM2_star_d_node::load_into_bond` (0x682c30), slot 156
//!    (0x7a5c40), slot 298 (0x7ae700), and `DCM2_t_p_p_patt2d` (0x7b7e00). That function moves the point to
//!    `F + ((u1 · v1) · m1 + (u2 · v2) · m2)`, with F the fixed point, the directions u of slot 91, the values v of
//!    slot 87, and the multipliers m of the fixed and the moving geometry.
//! 6. The outputs: the under-defined bits read slots 91 and 87, slot 68 (0x7a6110) writes the status, `satisfied` of
//!    the type 26 and of the r nodes 28 and 29 read slot 87, `update_system_geometry` (0x5b97d0) runs, and
//!    `output_pattern_values` calls `pattern_2d_value_update` with the values 2 and 1.
//! 7. The erase: slot 21 of the 2D pattern node (0x7a60a0), slot 21 of the PATTERNED_2D d node (0x7a5d00). The clean
//!    up deletes the three star d nodes, calls slot 37 of the PATTERNED_2D d node (0x7a5c70), and deletes the star.
//!    `gdb` shows slot 37 in the step of the erase, not at the end of the solve. Slot 284 (0x7ae670) does not occur.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_to_list};
use crate::system::nodes::{DNode, GNode, Geometry};
use crate::system::{Partition, System};

/// The data of a 2D pattern geometry: `DCM2_patt2d` (0x1B0 bytes, constructor 0x5bdb50).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Pattern2dGeometry {
    /// The two values (+392, +400): `patt2d_values` (slot 87, 0x5b9720) reads them. The constructor writes 0.0.
    pub values: [f64; 2],
    /// The application supplies the values (+408): the geometry read writes 1 if `pattern_2d_start_value` gives 1
    /// (specified). The constructor writes 0.
    pub app_supplies: bool,
    /// The geometries of the two references (+416, +424). The original keeps the geometry objects (g node +208). The
    /// port keeps the g nodes, thus a read of a reference uses the functions of the port for a g node.
    pub references: [Id<GNode>; 2],
}

/// The data of a 2D pattern node: `DCM2_patt2d_g_node` (+528 thru +559). `DCM2_make_patt2d_node` (0x7aa660) writes the
/// two references and zero into the other two fields.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Pattern2dData {
    /// The two reference g nodes (+528, +536)
    pub references: [Id<GNode>; 2],
    /// The two g nodes +544 and +552. `compute` (0x7a9080) reads slot 86 of their geometries (`pattern_value`), and
    /// `on_erase` (0x7a6720) clears them. Interpretation from `make_dependee_intermediaries` (0x7a6d20): the linear
    /// pattern nodes of the two directions.
    pub intermediates: [Option<Id<GNode>>; 2],
}

/// The data of a `DCM2_patt2d_ext_d_node` (PATTERNED_2D, 26, 0x148 bytes, constructor 0x7a9520, vtable 0xe00820) and of
/// its `DCM2_patt2d_dimension_data` (constructor 0x387630).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Patterned2dD {
    /// The 2D pattern node (+312): `patt2d_g_node` (slot 217, 0x34bf60)
    pub pattern: Id<GNode>,
    /// The star (+320): `construction_star_node` (slot 285, 0x7a5ac0). The constructor writes null, and
    /// `prepare_for_resolve` (0x7a6a90) writes the new star.
    pub star: Option<Id<GNode>>,
    /// The two multipliers of the dimension data (+144, +148): `patt2d_multipliers` (0x380950) gives them
    pub multipliers: [i32; 2],
}

/// One slot of a class of the 2D pattern that differs from the base class.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Pattern2dSlot {
    /// The slot
    pub slot: u16,
    /// The name of the function
    pub name: &'static str,
    /// The address of the function
    pub address: u32,
    /// `true` if the port dispatches the slot to its own function. Else a base function of the port stops at the slot.
    pub ported: bool,
}

/// Make one row of a table of this module.
const fn row(slot: u16, name: &'static str, address: u32, ported: bool) -> Pattern2dSlot {
    Pattern2dSlot {
        slot,
        name,
        address,
        ported,
    }
}

/// The slots of `DCM2_patt2d_g_node` (0xe01290) that differ from `DCM2_g_node` (0xe0cb18), slots 2 to 366.
///
/// The port functions of the ported rows: `erase_pattern_2d_links` (21), `update_pattern_2d_cache` (45), the field
/// `GNode::pattern_2d` (136),
/// `pattern_associated` (163), `initialise_pattern_2d_node` (194), and `pattern_2d_initialise_after_constraints`
/// (197).
pub const PATTERN_2D_G_SLOTS: &[Pattern2dSlot] = &[
    row(21, "DCM2_patt2d_g_node::erase", 0x7a_60a0, true),
    row(44, "DCM2_patt2d_g_node::on_erase", 0x7a_6720, false),
    row(45, "DCM2_patt2d_g_node::update_cache", 0x7a_6060, true),
    row(68, "DCM2_patt2d_g_node::set_output_status", 0x7a_6110, true),
    row(136, "DCM2_patt2d_g_node::patt2d_g_node", 0x7a_e650, true),
    row(156, "DCM2_patt2d_g_node::get_g", 0x7a_7370, false),
    row(163, "DCM2_patt2d_g_node::associated", 0x7a_5ae0, true),
    row(185, "DCM2_patt2d_g_node::compute", 0x7a_9080, true),
    row(194, "DCM2_patt2d_g_node::initialise", 0x7a_5fd0, true),
    row(195, "DCM2_patt2d_g_node::activate", 0x7a_5ad0, false),
    row(197, "DCM2_patt2d_g_node::initialise_after_constraints", 0x7a_7810, true),
    row(317, "DCM2_patt2d_g_node::replace_ref", 0x7a_5b40, true),
    row(318, "DCM2_patt2d_g_node::generate_foa_data", 0x53_4d50, false),
    row(329, "DCM2_patt2d_g_node::update_comps_from_classes", 0x49_5030, false),
    row(357, "DCM2_patt2d_g_node::export_dependencies", 0x59_5400, false),
    row(358, "DCM2_patt2d_g_node::export_class", 0x59_5520, false),
    row(363, "DCM2_patt2d_g_node::export_name", 0x7a_e660, false),
];

/// The slots of `DCM2_patt2d_ext_d_node` (0xe00820) that differ from `DCM2_d_node` (0xdb7590), slots 2 to 333.
///
/// The port functions of the ported rows: `erase_patterned_2d_d` (21), `clean_up_patterned_2d` (37),
/// `activate_patterned_2d_d_node` (52), `prepare_patterned_2d_for_resolve` (89), the base flood fill, which adds the
/// third geometry (118), the field `System::patterned_2d` (217 and 285), and `null_patterned_2d_star_pointer` (284).
pub const PATTERNED_2D_D_SLOTS: &[Pattern2dSlot] = &[
    row(21, "DCM2_patt2d_ext_d_node::erase", 0x7a_5d00, true),
    row(37, "DCM2_patt2d_ext_d_node::clean_up", 0x7a_5c70, true),
    row(52, "DCM2_patt2d_ext_d_node::activate", 0x7a_67f0, true),
    row(89, "DCM2_patt2d_ext_d_node::prepare_for_resolve", 0x7a_6a90, true),
    row(118, "DCM2_patt2d_ext_d_node::associated", 0x7a_5cd0, true),
    row(150, "DCM2_patt2d_ext_d_node::export_class", 0x36_1ce0, false),
    row(151, "DCM2_patt2d_ext_d_node::export_name", 0x7a_e6a0, false),
    row(174, "DCM2_patt2d_ext_d_node::third_gnode", 0x7a_e690, false),
    row(214, "DCM2_patt2d_ext_d_node::patt2d_ext_d_node", 0x7a_e680, false),
    row(217, "DCM2_patt2d_ext_d_node::patt2d_g_node", 0x34_bf60, true),
    row(284, "DCM2_patt2d_ext_d_node::null_star_pointer", 0x7a_e670, true),
    row(285, "DCM2_patt2d_ext_d_node::construction_star_node", 0x7a_5ac0, true),
    row(307, "DCM2_patt2d_ext_d_node::get_g", 0x7a_5e50, false),
];

/// The slots of `DCM2_patt2d_star` (0xe01e18) that differ from `DCM2_rigid_star_node` (0xe0ee28), slots 2 to 374.
///
/// The port functions of the ported rows: `pattern_2d_star_of_d` (144) and the field `StarData::origin` (368).
pub const PATTERN_2D_STAR_SLOTS: &[Pattern2dSlot] = &[
    row(144, "DCM2_patt2d_star::patt2d_star", 0x7a_e6b0, true),
    row(185, "DCM2_patt2d_star::compute", 0x7a_5bc0, true),
    row(362, "DCM2_patt2d_star::export_class_pass_two", 0x59_8170, false),
    row(363, "DCM2_patt2d_star::export_name", 0x7a_e6e0, false),
    row(368, "DCM2_patt2d_star::originating", 0x7a_e6d0, true),
    row(369, "DCM2_patt2d_star::ext", 0x7a_e6c0, false),
];

/// The slots of `DCM2_patt2d_star_d_node` (0xe034d0) that differ from `DCM2_d_node` (0xdb7590), slots 2 to 333. The
/// class differs from `DCM2_rigid_star_d_node` (0xe1b6d8) only in the slots 132, 151, 156, 215, 298, and 332.
///
/// The port functions of the ported rows: `initialise_pattern_2d_d_node` (51), the field `GNode::rigid_star` (280,
/// 303, and 304), the star functions of the port for each star d node (277 thru 279, 281 thru 283, 324, and 325), and
/// `load_pattern_2d_star_into_bond` (326). The loader has its own copies of the slots 156 and 298.
pub const PATTERN_2D_STAR_D_SLOTS: &[Pattern2dSlot] = &[
    row(51, "DCM2_rigid_star_d_node::initialise", 0x9c_cbf0, true),
    row(58, "DCM2_star_d_node::prune", 0x9c_af90, false),
    row(61, "DCM2_star_d_node::free_subgraph", 0x9c_ad50, false),
    row(63, "DCM2_star_d_node::move_dependent", 0x9c_ada0, false),
    row(72, "DCM2_star_d_node::originating", 0x9c_aff0, false),
    row(93, "DCM2_star_d_node::measure_dimension", 0x9c_ad40, false),
    row(99, "DCM2_star_d_node::numerical_resolve", 0x9c_b290, false),
    row(100, "DCM2_star_d_node::numerical_passify_all_active", 0x9c_b360, false),
    row(101, "DCM2_star_d_node::numerical_move_dependent", 0x6f_05c0, false),
    row(102, "DCM2_star_d_node::numerical_move_supports", 0x9c_b130, false),
    row(119, "DCM2_star_d_node::ok_for_last_chance_subdiag", 0x6f_05b0, false),
    row(126, "DCM2_star_d_node::satisfied_cached", 0x79_9710, false),
    row(127, "DCM2_star_d_node::satisfied_to_lower_res_cached", 0x79_97d0, false),
    row(132, "DCM2_patt2d_star_d_node::allocate_foa_data", 0x53_e840, false),
    row(147, "DCM2_star_d_node::between_rigid", 0x9c_bfe0, false),
    row(151, "DCM2_patt2d_star_d_node::export_name", 0x7a_e740, false),
    row(156, "DCM2_patt2d_star_d_node::effective_value", 0x7a_5c40, false),
    row(185, "DCM2_star_d_node::pre_resolve_and_passify", 0x86_1720, false),
    row(204, "DCM2_rigid_star_d_node::angle", 0x9c_b970, false),
    row(210, "DCM2_rigid_star_d_node::update_type_classes", 0x27_d350, false),
    row(215, "DCM2_patt2d_star_d_node::patt2d_star_d_node", 0x7a_e6f0, false),
    row(263, "DCM2_star_d_node::within_set", 0x9c_ba10, false),
    row(267, "DCM2_rigid_star_d_node::prune_centre_component", 0x9c_b710, false),
    row(268, "DCM2_rigid_star_d_node::prune_angle_component", 0x9c_b610, false),
    row(
        269,
        "DCM2_rigid_star_d_node::prune_non_angle_component",
        0x9c_b690,
        false,
    ),
    row(276, "DCM2_star_d_node::constraint_solvability_state", 0x9c_b1e0, false),
    row(277, "DCM2_star_d_node::star_partner", 0x9c_aef0, true),
    row(278, "DCM2_star_d_node::star_partner_h", 0x9c_af40, true),
    row(279, "DCM2_star_d_node::star_node", 0x9c_ad20, true),
    row(280, "DCM2_rigid_star_d_node::rigid_star_node", 0x9c_b060, true),
    row(281, "DCM2_star_d_node::star_third_node", 0x9c_ae90, true),
    row(282, "DCM2_star_d_node::star_orig_gact", 0x9c_adf0, true),
    row(283, "DCM2_star_d_node::star_orig_goth", 0x9c_ae40, true),
    row(288, "DCM2_rigid_star_d_node::symmetry_star", 0x9c_b830, false),
    row(291, "DCM2_rigid_star_d_node::pattern_star", 0x9c_b8d0, false),
    row(
        296,
        "DCM2_rigid_star_d_node::equal_relative_transform_star",
        0x9c_b790,
        false,
    ),
    row(
        298,
        "DCM2_patt2d_star_d_node::original_dimension_data",
        0x7a_e700,
        false,
    ),
    row(303, "DCM2_rigid_star_d_node::active_angle_component", 0x9c_b510, true),
    row(304, "DCM2_rigid_star_d_node::active_centre_component", 0x9c_b590, true),
    row(324, "DCM2_star_d_node::star_d_node", 0x9c_ad00, true),
    row(325, "DCM2_star_d_node::star_d_node", 0x9c_ad00, true),
    row(326, "DCM2_star_d_node::load_into_bond", 0x68_2c30, true),
    row(328, "DCM2_rigid_star_d_node::n_angular_constraints", 0x9c_c8f0, false),
    row(
        329,
        "DCM2_rigid_star_d_node::n_positional_constraints",
        0x9c_c470,
        false,
    ),
    row(
        330,
        "DCM2_rigid_star_d_node::n_internal_freedom_constraints",
        0x9c_bbd0,
        false,
    ),
    row(332, "DCM2_patt2d_star_d_node::g_comp_satisfied", 0x7a_5c60, false),
];

/// Find the row of `slot` in `table` that has no port. O(k) in the rows of the table.
fn unported(table: &[Pattern2dSlot], slot: u16) -> Option<&Pattern2dSlot> {
    table.iter().find(|row| row.slot == slot && !row.ported)
}

impl<F: Application> System<F> {
    /// `DCM_add_pattern_2d(ds, ap, g1, g2)` (0x39a8b0): a 2D pattern of the references `g1` and `g2`. The manager
    /// function `DCM2_idim_sys_manager::add_patt2d` (0x690120) merges the partitions of `g1` and `g2` (slot 28 of each,
    /// then `merge`), calls the partition function `DCM2_idimension_system::add_patt2d` (0x641030), then deletes the
    /// two checkers.
    ///
    /// Slot 7 (`allowed_to_add_v`) and slot 29 (`new_g_node`) of the manager are the base functions. A null `g1` or
    /// `g2` is not possible in the port. With the callbacks of COMSOL, the add makes no callback: the geometry read of
    /// the 2D pattern calls `pattern_2d_start_value`, which COMSOL does not register. O(n) in the nodes of the merged
    /// partitions.
    pub fn add_pattern_2d(&mut self, ap: AppPtr, g1: Id<GNode>, g2: Id<GNode>) -> Option<Id<GNode>> {
        let (p1, p2) = (self.partition_of(g1), self.partition_of(g2));
        let p = self.merge_many(p1, p2, None, None);
        let node = self.add_pattern_2d_to_partition(p, ap, g1, g2);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        Some(node)
    }

    /// The partition function `DCM2_idimension_system::add_patt2d(ap, g1, g2)` (0x641030): `reset(true)`,
    /// [`Self::make_pattern_2d_node`], slot 154 of `g1` and of `g2` (`add_application_g_node`, 0x5e7270) with the new
    /// node, and slot 45 of the new node (`update_cache(true, true, true, 0)`). O(1) plus the reset of the partition.
    fn add_pattern_2d_to_partition(&mut self, p: Id<Partition>, ap: AppPtr, g1: Id<GNode>, g2: Id<GNode>) -> Id<GNode> {
        self.reset_partition(p, true);
        let node = self.make_pattern_2d_node(p, ap, g1, g2);
        self.g_nodes[g1].app_g_nodes.push(node);
        self.g_nodes[g2].app_g_nodes.push(node);
        self.update_pattern_2d_cache(node, true);
        node
    }

    /// `DCM2_make_patt2d_node(ap, g1, g2, list)` (0x7aa660): the 2D pattern node of the references `g1` and `g2` in the
    /// list `unknown` (+56) of the partition `p`. O(1).
    ///
    /// The geometry is a `DCM2_patt2d` (0x5bdb50) with the type 25, the geometries of `g1` and `g2`, and the last
    /// argument 0: an application geometry (+32 = 1) with the pointer `ap`. The g node constructor (0x5e4ee0) gets the
    /// type 25. It calls `set_creation_number` and `set_degrees_of_freedom` (4 freedoms). Then the node gets the vtable
    /// 0xe01290, the references (+528, +536), and zero in +544 thru +559.
    fn make_pattern_2d_node(&mut self, p: Id<Partition>, ap: AppPtr, g1: Id<GNode>, g2: Id<GNode>) -> Id<GNode> {
        let mut geometry = Geometry::new(GeometryKind::PATTERN_2D, ap, false);
        geometry.pattern_2d = Some(Pattern2dGeometry {
            values: [0.0, 0.0],
            app_supplies: false,
            references: [g1, g2],
        });
        let bonds = self.bond_lists.insert(NodeList::new());
        let node = self.insert_g_node(geometry, bonds);
        let unknown = self.partitions[p].unknown;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, node, Some(unknown), None);
        self.set_creation_number(node);
        self.g_nodes[node].pattern_2d = Some(Box::new(Pattern2dData {
            references: [g1, g2],
            intermediates: [None, None],
        }));
        node
    }

    /// Slot 45 of a 2D pattern node: `DCM2_patt2d_g_node::update_cache(a1, a2, all, opts)` (0x7a6060). O(1).
    ///
    /// The cache status of the partition (slot 28) becomes 2. Then slot 175 of the geometry
    /// (`DCM2_patt2d::update_cached_value(all)`, 0x5b14e0) reads the start values: for an application geometry,
    /// `pattern_2d_start_value` (frustum slot 123). The answer 1 (specified) writes the two values (+392, +400) and
    /// sets +408. The function has no cache optimiser test and no slot 320.
    ///
    /// # Panics
    ///
    /// If `node` is not a 2D pattern node.
    pub(crate) fn update_pattern_2d_cache(&mut self, node: Id<GNode>, all: bool) {
        let _ = all;
        assert!(
            self.geometry(node).pattern_2d.is_some(),
            "update_cache (0x7a6060) of the g node {node:?}, which is not a 2D pattern node"
        );
        self.update_cache_status(2);
        let geometry = self.geometry(node);
        if geometry.internal {
            return;
        }
        let (code, value1, value2) = self.app.pattern_2d_start_value(geometry.app);
        if code.0 != 0 {
            let data = self
                .geometry_mut(node)
                .pattern_2d
                .as_mut()
                .expect("a 2D pattern geometry");
            data.app_supplies = true;
            data.values = [value1, value2];
        }
    }

    /// The stop of a base function of the port at a slot that `DCM2_patt2d_g_node` overrides with a function that has
    /// no port ([`PATTERN_2D_G_SLOTS`]). Each other node returns. O(k) in the rows of the table.
    ///
    /// # Panics
    ///
    /// If `g` is a 2D pattern node and its class overrides `slot` with a function that has no port: task B.4.
    pub fn stop_at_pattern_2d_slot(&self, g: Id<GNode>, slot: u16) {
        if self.g_nodes[g].pattern_2d.is_none() {
            return;
        }
        if let Some(row) = unported(PATTERN_2D_G_SLOTS, slot) {
            panic!(
                "{} ({:#x}, slot {slot} of a 2D pattern node) comes with task B.4",
                row.name, row.address
            );
        }
    }

    /// The stop of a base function of the port at a slot that `DCM2_patt2d_star` overrides with a function that has no
    /// port ([`PATTERN_2D_STAR_SLOTS`]). Each other node returns. O(k) in the rows of the table.
    ///
    /// # Panics
    ///
    /// If `g` is a 2D pattern star and its class overrides `slot` with a function that has no port: task B.4.
    pub fn stop_at_pattern_2d_star_slot(&self, g: Id<GNode>, slot: u16) {
        let kind = self.g_nodes[g].star.as_ref().map(|data| data.kind);
        if kind != Some(crate::system::star::StarKind::Pattern2d) {
            return;
        }
        if let Some(row) = unported(PATTERN_2D_STAR_SLOTS, slot) {
            panic!(
                "{} ({:#x}, slot {slot} of a 2D pattern star) comes with task B.4",
                row.name, row.address
            );
        }
    }

    /// The stop of `stop_at_override` for a PATTERNED_2D d node ([`PATTERNED_2D_D_SLOTS`]) and for a star d node of a
    /// 2D pattern star ([`PATTERN_2D_STAR_D_SLOTS`]). Each other d node returns. O(k) in the rows of the table.
    ///
    /// # Panics
    ///
    /// If `d` is one of these d nodes and its class overrides `slot` with a function that has no port: task B.4.
    pub(crate) fn stop_at_patterned_2d_override(&self, d: Id<DNode>, slot: u16) {
        let (table, class) = if self.patterned_2d.contains_key(&d) {
            (PATTERNED_2D_D_SLOTS, "a PATTERNED_2D d node")
        } else if self.pattern_2d_star_of_d(d).is_some() {
            (PATTERN_2D_STAR_D_SLOTS, "a 2D pattern star d node")
        } else {
            return;
        };
        if let Some(row) = unported(table, slot) {
            panic!(
                "{} ({:#x}, slot {slot} of {class}) comes with task B.4",
                row.name, row.address
            );
        }
    }

    /// The value of a 2D pattern geometry for a bond geometry: the two values (+392, +400) with no transform, and the
    /// directions of the two references in the present view (slot 172 of the geometries +416 and +424,
    /// `direction(true, true)`). O(1).
    ///
    /// The port reads the two directions when it makes the bond geometry. The original reads them only in slot 91
    /// (`patt2d_directions`, 0x5b07e0). A reference with a cache gives the same value with no callback. The reads of
    /// a reference with no cache leave the read log here, and the value keeps them: each call of slot 91 puts them into
    /// the log again ([`crate::construct::geometry::BondGeometry::patt2d_directions`]). The answers are the answers of
    /// the last refresh, which the send of the reads compares with the application. O(r) in the reads of the log.
    ///
    /// # Panics
    ///
    /// If the two directions make more than four reads.
    #[must_use]
    pub(crate) fn pattern_2d_value(&self, data: &Pattern2dGeometry) -> crate::model::geometry::GeometryValue {
        use crate::construct::geometry::{frustum_read_count, remove_frustum_reads};
        let view = self.bond_globals().view;
        let start = frustum_read_count();
        let directions = data.references.map(|r| self.bond_geometry(r).direction(&view));
        let made = remove_frustum_reads(start..frustum_read_count());
        assert!(
            made.len() <= 4,
            "the directions of the two references of a 2D pattern made {} reads",
            made.len()
        );
        let mut reads = [None; 4];
        for (slot, read) in reads.iter_mut().zip(made) {
            *slot = Some(read);
        }
        crate::model::geometry::GeometryValue::Pattern2d {
            values: data.values,
            directions,
            reads,
        }
    }

    /// The base `DCM2_g_node::update_internal_geometry()` (slot 204, 0x5edfd0) of a 2D pattern node. The class does
    /// not override the slot. `output_all_transforms` (0x634db0) calls it before the state becomes 0. O(1).
    ///
    /// 1. Slot 113 (`angle_only`, 0x5f59d0) is `false`, because a 2D pattern node has no split data (+112).
    /// 2. The type bit of the type 25 (0x800000) is not in 0xA703800 and the geometry is an application geometry, thus
    ///    the function calls slot 42 of the geometry: `DCM2_patt2d::update_system_geometry` (0x5b97d0). If the
    ///    application does not supply the values (+408), the values (+392, +400) become `patt2d_values(true)`: with a
    ///    state other than 0, the offsets 1 and 2 of the present transform go into the two values.
    ///
    /// # Panics
    ///
    /// If `g` is not a 2D pattern node.
    pub(crate) fn update_pattern_2d_internal_geometry(&mut self, g: Id<GNode>) {
        let data = self
            .geometry(g)
            .pattern_2d
            .unwrap_or_else(|| panic!("update_system_geometry (0x5b97d0) of the g node {g:?}, not a 2D pattern"));
        if data.app_supplies {
            return;
        }
        let view = self.bond_globals().view;
        let values = self.bond_geometry(g).patt2d_values(&view, true);
        self.patt2d_initialise_values(g, values);
    }

    /// The type 25 branch of `DCM2_g_node_list::output_pattern_values()` (0x729db0, decompiled lines 139 thru 181)
    /// for the 2D pattern node `g`. The caller does the tests of the type bit, of slot 55, and of the application
    /// pointer. O(1).
    ///
    /// The transform of the last state goes into a copy (`DCM2_geometry::transform`). If the application does not
    /// supply the values (+408), the callback `pattern_2d_value_update(ag, v1, v2)` (frustum slot 118) gets
    /// `patt2d_values(false)`: the values with no transform. Each other node returns.
    ///
    /// # Panics
    ///
    /// For values of the application: the test of the offsets 1 and 2 of the transform comes with task B.4.
    pub(crate) fn output_pattern_2d_value(&mut self, g: Id<GNode>) {
        let geometry = self.geometry(g);
        let Some(data) = geometry.pattern_2d else {
            return;
        };
        assert!(
            !data.app_supplies,
            "output_pattern_values (0x729db0) of a 2D pattern with the values of the application comes with task B.4"
        );
        let app = geometry.app;
        self.app.pattern_2d_value_update(app, data.values[0], data.values[1]);
    }

    /// `DCM2_patt2d_g_node::erase()` (slot 21, 0x7a60a0) before the base erase: each g node of +528, +536, +544, and
    /// +552 that is not null gets slot 155 (`DCM2_g_node::remove_application_g_node`, 0x5e7300) with `g`. Thus it
    /// loses `g` from its list of application g nodes. Each other node returns. O(k) in the lists of the four nodes.
    pub(crate) fn erase_pattern_2d_links(&mut self, g: Id<GNode>) {
        let Some(data) = self.g_nodes[g].pattern_2d.as_deref().copied() else {
            return;
        };
        let [r1, r2] = data.references;
        let [i1, i2] = data.intermediates;
        for node in [Some(r1), Some(r2), i1, i2].into_iter().flatten() {
            let list = &mut self.g_nodes[node].app_g_nodes;
            if let Some(i) = list.iter().position(|&x| x == g) {
                list.remove(i);
            }
        }
    }

    /// `DCM2_patt2d_ext_d_node::erase()` (slot 21, 0x7a5d00) before the base erase: the 2D pattern node (+312) loses
    /// the d node (`remove_application_d_node`, 0x5e71a0), and the port removes the data of the d node. The result is
    /// `false` for each other d node. O(k) in the list of the 2D pattern node.
    pub(crate) fn erase_patterned_2d_d(&mut self, d: Id<DNode>) -> bool {
        let Some(data) = self.patterned_2d.remove(&d) else {
            return false;
        };
        let list = &mut self.g_nodes[data.pattern].app_d_nodes;
        if let Some(i) = list.iter().position(|&x| x == d) {
            list.remove(i);
        }
        true
    }

    /// `DCM2_patt2d_ext_d_node::clean_up()` (slot 37, 0x7a5c70) before the base clean-up: the star (+320) becomes
    /// null. The result is `false` for each other d node. O(1).
    pub(crate) fn clean_up_patterned_2d(&mut self, d: Id<DNode>) -> bool {
        self.null_patterned_2d_star_pointer(d)
    }

    /// `DCM2_patt2d_ext_d_node::null_star_pointer()` (slot 284, 0x7ae670): the star (+320) becomes null. The result is
    /// `false` for each other d node. O(1).
    pub fn null_patterned_2d_star_pointer(&mut self, d: Id<DNode>) -> bool {
        let Some(data) = self.patterned_2d.get_mut(&d) else {
            return false;
        };
        data.star = None;
        true
    }

    /// Return the data of a PATTERNED_2D d node, or `None` for each other d node. O(1).
    #[must_use]
    pub fn patterned_2d_d(&self, d: Id<DNode>) -> Option<&Patterned2dD> {
        self.patterned_2d.get(&d)
    }

    /// `DCM2_patt2d_g_node::allows_d_node(pattern, g1, g2)` (0x7a9b50): `true` if a new PATTERNED_2D d node can join
    /// `g1` and `g2` with the 2D pattern node `pattern`. O(n) in the bonds of `g1` and `g2`.
    ///
    /// 1. `g1` equal to `g2`, or two different geometry types of slot 303 (`copy_base`, the node itself for a node
    ///    that is not a copy) give `false`.
    /// 2. The scan of all the bonds of `g1` from the head (+168): the first PATTERNED_2D d node of `pattern` (slot 214,
    ///    then slot 217) gives `false` if `g1` is the g node of its second bond. Else the scan of `g2` follows.
    /// 3. The scan of all the bonds of `g2`: a PATTERNED_2D d node of `pattern` gives `false`. Else the result is
    ///    `true`.
    #[must_use]
    pub fn allows_pattern_2d_d_node(&self, pattern: Id<GNode>, g1: Id<GNode>, g2: Id<GNode>) -> bool {
        if g1 == g2 || self.geometry(g1).kind != self.geometry(g2).kind {
            return false;
        }
        let first = |g: Id<GNode>| {
            crate::model::list::nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
                .into_iter()
                .map(|h| self.bonds[h].d_node)
                .find(|d| self.patterned_2d.get(d).is_some_and(|data| data.pattern == pattern))
        };
        if let Some(d) = first(g1) {
            let second = self.bonds[self.d_nodes[d].bonds[1]].g_node;
            if second == g1 {
                return false;
            }
        }
        first(g2).is_none()
    }

    /// The part of the constructor `DCM2_patt2d_ext_d_node(null, g1, g2, pattern, list, ad, a7)` (0x7a9520) after the
    /// constructor of `DCM2_three_way_d_node` (0x40de40), which is `new_d_node` and the hx node of the 2D pattern node.
    /// O(1).
    ///
    /// The d node gets the 2D pattern node (+312) and null in the star (+320). Then `set_n_constraints`. The dimension
    /// data of the type 26 is a `DCM2_patt2d_dimension_data` (0x387630): its multipliers (+144, +148) are 0, because
    /// the dimension object (+136) is null.
    pub(crate) fn init_patterned_2d_d_node(&mut self, d: Id<DNode>, pattern: Id<GNode>) {
        self.patterned_2d.insert(
            d,
            Patterned2dD {
                pattern,
                star: None,
                multipliers: [0, 0],
            },
        );
        self.set_n_constraints(d);
    }

    /// The first step of `DCM2_patt2d_dimension_data::update_cache(true)` (0x385af0): the two multipliers (+144, +148)
    /// from the callback `pattern_2d_multipliers(d, g1, g2, &m1, &m2)` (frustum slot 36) with the application pointers
    /// of the dimension and of the geometries of the two ends. The dimension object (+136) is null. O(1).
    ///
    /// The caller runs the base refresh of the dimension data (`DCM2_dimension_data::update_cache`) after this step.
    ///
    /// # Panics
    ///
    /// If `d` is not a PATTERNED_2D d node.
    pub(crate) fn update_pattern_2d_multipliers(&mut self, d: Id<DNode>) {
        assert!(
            self.patterned_2d.contains_key(&d),
            "the d node {d:?} is not a PATTERNED_2D d node"
        );
        let [h1, h2] = self.d_nodes[d].bonds;
        let ad = self.d_nodes[d].app;
        let g1 = self.geometry(self.bonds[h1].g_node).app;
        let g2 = self.geometry(self.bonds[h2].g_node).app;
        let (m1, m2) = self.app.pattern_2d_multipliers(ad, g1, g2);
        if let Some(data) = self.patterned_2d.get_mut(&d) {
            data.multipliers = [m1, m2];
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::{PATTERN_2D_G_SLOTS, PATTERN_2D_STAR_D_SLOTS, PATTERN_2D_STAR_SLOTS, PATTERNED_2D_D_SLOTS};
    use crate::model::arena::Id;
    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the line 1 along x, the line 2 along y, the point 3 at the origin, and the point 4 at (2.25, 1.75),
    /// as the scenario `p4_pattern_2d`. Return the system and the four g nodes.
    pub(crate) fn system() -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(2, Shape::Line([0.0, 0.0], [0.0, 1.0]));
        s.app.shapes.insert(3, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(4, Shape::Point([2.25, 1.75]));
        let g = (1..=4)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        (s, g)
    }

    #[test]
    fn the_add_makes_a_2d_pattern_node_with_its_two_references_and_no_callback() {
        let (mut s, g) = system();
        let _ = s.app.take_log();
        let node = s
            .add_pattern_2d(AppPtr::from_addr(10), g[0], g[1])
            .expect("a 2D pattern");
        assert!(s.app.take_log().is_empty(), "no callback with the default start values");
        let geometry = s.geometry(node);
        assert_eq!(geometry.kind, GeometryKind::PATTERN_2D);
        assert!(!geometry.internal, "an application geometry");
        assert_eq!(geometry.creation_number, 5, "the next number after the four geometries");
        let data = geometry.pattern_2d.expect("the 2D pattern geometry");
        assert_eq!((data.values, data.app_supplies), ([0.0, 0.0], false));
        assert_eq!(data.references, [g[0], g[1]]);
        let node_data = *s.g_nodes[node].pattern_2d.as_deref().expect("the 2D pattern node");
        assert_eq!(node_data.references, [g[0], g[1]]);
        assert_eq!(node_data.intermediates, [None, None]);
        assert_eq!(s.g_nodes[g[0]].app_g_nodes, vec![node]);
        assert_eq!(s.g_nodes[g[1]].app_g_nodes, vec![node]);
        assert_eq!(s.g_nodes[node].freedoms, 4);
        assert_eq!(s.globals.cache_status, 2);
    }

    /// Add the 2D pattern 10 of the lines, the PATTERNED_2D d node 20 on the points with the multipliers (1, 2), and the
    /// two steps 21 (2.0) and 22 (1.0). Return the system, the g nodes (the pattern node last), and the d node.
    pub(crate) fn patterned() -> (System<TestApp>, Vec<Id<GNode>>, Id<crate::system::nodes::DNode>) {
        let (mut s, mut g) = system();
        s.app.dimensions.insert(20, (DType::Patterned2d, 0.0));
        s.app.dimensions.insert(21, (DType::Pattern2dValue1, 2.0));
        s.app.dimensions.insert(22, (DType::Pattern2dValue2, 1.0));
        s.app.multipliers_2d.insert(20, (1, 2));
        let node = s
            .add_pattern_2d(AppPtr::from_addr(10), g[0], g[1])
            .expect("a 2D pattern");
        g.push(node);
        let d = s
            .add_d3(AppPtr::from_addr(20), g[2], g[3], node)
            .expect("a PATTERNED_2D d node");
        for a in [21, 22] {
            s.add_r(AppPtr::from_addr(a), node).expect("a step");
        }
        (s, g, d)
    }

    #[test]
    fn a_patterned_2d_dimension_reads_its_two_multipliers_and_has_the_pattern_as_third_geometry() {
        let (mut s, g) = system();
        s.app.dimensions.insert(20, (DType::Patterned2d, 0.0));
        s.app.multipliers_2d.insert(20, (1, 2));
        let node = s
            .add_pattern_2d(AppPtr::from_addr(10), g[0], g[1])
            .expect("a 2D pattern");
        let _ = s.app.take_log();
        let d = s
            .add_d3(AppPtr::from_addr(20), g[2], g[3], node)
            .expect("a PATTERNED_2D d node");
        assert_eq!(
            s.app.take_log(),
            ["dimension_type(20)", "pattern_2d_multipliers(20, 3, 4) = (1, 2)"]
        );
        assert_eq!(s.d_nodes[d].kind, ConstraintKind::PATTERNED_2D);
        assert_eq!(s.d_nodes[d].extra, [Some(node), None]);
        let data = *s.patterned_2d_d(d).expect("the PATTERNED_2D data");
        assert_eq!((data.pattern, data.star, data.multipliers), (node, None, [1, 2]));
        assert!(
            !s.allows_pattern_2d_d_node(node, g[3], g[2]),
            "the second end of the d node of the pattern"
        );
        assert!(!s.allows_pattern_2d_d_node(node, g[2], g[0]), "a point and a line");
        assert!(!s.allows_pattern_2d_d_node(node, g[2], g[2]), "one geometry");
    }

    #[test]
    fn the_two_steps_are_plain_r_nodes_on_the_2d_pattern_node() {
        let (s, g, _) = patterned();
        let kinds: Vec<_> = s.g_nodes[g[4]].app_r_nodes.iter().map(|&r| s.r_nodes[r].kind).collect();
        assert_eq!(
            kinds,
            [ConstraintKind::PATTERN_2D_VALUE_1, ConstraintKind::PATTERN_2D_VALUE_2]
        );
    }

    #[test]
    fn the_tables_go_by_slot() {
        for table in [
            PATTERN_2D_G_SLOTS,
            PATTERNED_2D_D_SLOTS,
            PATTERN_2D_STAR_SLOTS,
            PATTERN_2D_STAR_D_SLOTS,
        ] {
            assert!(table.windows(2).all(|w| w[0].slot < w[1].slot));
            assert!(table.iter().all(|r| r.address != 0));
        }
    }

    #[test]
    #[should_panic(expected = "DCM2_patt2d_g_node::get_g (0x7a7370, slot 156 of a 2D pattern node)")]
    fn the_guard_stops_at_a_slot_of_the_2d_pattern_node_with_no_port() {
        let (mut s, g) = system();
        let node = s
            .add_pattern_2d(AppPtr::from_addr(10), g[0], g[1])
            .expect("a 2D pattern");
        s.stop_at_pattern_2d_slot(g[2], 156);
        s.stop_at_pattern_2d_slot(node, 45);
        s.stop_at_pattern_2d_slot(node, 156);
    }

    #[test]
    #[should_panic(expected = "DCM2_patt2d_star::ext (0x7ae6c0, slot 369 of a 2D pattern star)")]
    fn the_guard_stops_at_a_slot_of_the_2d_pattern_star_with_no_port() {
        let (mut s, g, d) = patterned();
        s.activate(d);
        let star = s.patterned_2d_d(d).and_then(|data| data.star).expect("the star");
        s.stop_at_pattern_2d_star_slot(g[4], 369);
        s.stop_at_pattern_2d_star_slot(star, 144);
        s.stop_at_pattern_2d_star_slot(star, 185);
        s.stop_at_pattern_2d_star_slot(star, 369);
    }

    #[test]
    fn the_internal_geometry_takes_the_offset_of_the_state_and_the_output_sends_the_two_values() {
        let (mut s, g, _) = patterned();
        s.patt2d_initialise_values(g[4], [2.0, 1.0]);
        s.globals.apply_state = crate::model::view::ApplyState(5);
        s.then_offset_1(g[4], 0.5);
        s.update_pattern_2d_internal_geometry(g[4]);
        assert_eq!(s.geometry(g[4]).pattern_2d.map(|data| data.values), Some([2.5, 1.0]));
        let main = s.main;
        let _ = s.app.take_log();
        s.output_all_pattern_values(main);
        assert_eq!(s.app.take_log(), ["pattern_2d_value_update(10, 2.5, 1)"]);
        s.geometry_mut(g[4])
            .pattern_2d
            .as_mut()
            .expect("the 2D pattern")
            .app_supplies = true;
        s.patt2d_initialise_values(g[4], [3.0, 1.0]);
        s.update_pattern_2d_internal_geometry(g[4]);
        assert_eq!(
            s.geometry(g[4]).pattern_2d.map(|data| data.values),
            Some([3.0, 1.0]),
            "the values of the application stay"
        );
    }

    #[test]
    fn the_erase_of_the_2d_pattern_erases_its_dimension_and_its_steps_and_frees_the_references() {
        let (mut s, g, d) = patterned();
        let _ = s.app.take_log();
        s.erase_g(g[4]);
        assert_eq!(
            s.app.take_log(),
            [
                "erased_node(1, 20)",
                "erased_node(2, 22)",
                "erased_node(2, 21)",
                "erased_node(0, 10)"
            ],
            "the sequence of the original"
        );
        assert!(s.patterned_2d_d(d).is_none());
        assert!(s.g_nodes[g[0]].app_g_nodes.is_empty() && s.g_nodes[g[1]].app_g_nodes.is_empty());
        assert!(s.g_nodes[g[2]].app_d_nodes.is_empty() && s.g_nodes[g[3]].app_d_nodes.is_empty());
    }

    #[test]
    fn the_clean_up_and_slot_284_clear_the_star_of_a_patterned_2d_dimension_only() {
        let (mut s, g, d) = patterned();
        s.activate(d);
        assert!(s.patterned_2d_d(d).and_then(|data| data.star).is_some());
        assert!(s.clean_up_patterned_2d(d));
        assert_eq!(s.patterned_2d_d(d).and_then(|data| data.star), None);
        s.activate(d);
        assert!(s.null_patterned_2d_star_pointer(d));
        assert_eq!(s.patterned_2d_d(d).and_then(|data| data.star), None);
        let link = s.g_nodes[g[0]].app_d_nodes.first().copied();
        assert!(
            link.is_none_or(|x| !s.clean_up_patterned_2d(x)),
            "another d node returns false"
        );
    }

    #[test]
    fn the_reads_of_a_reference_with_no_cache_go_into_the_log_at_each_call_of_slot_91() {
        use crate::construct::geometry::{frustum_read_count, take_frustum_reads};
        let (mut s, g, _) = patterned();
        s.geometry_mut(g[1]).frustum_reads = true;
        let _ = take_frustum_reads();
        let b = s.bond_geometry(g[4]);
        assert_eq!(frustum_read_count(), 0, "the make of the bond geometry logs no read");
        let _ = b.patt2d_directions();
        let first = take_frustum_reads();
        assert!(!first.is_empty(), "slot 91 reads the reference with no cache");
        let _ = b.patt2d_directions();
        assert_eq!(take_frustum_reads(), first, "each call reads again");
    }

    #[test]
    fn the_bond_geometry_of_a_2d_pattern_has_its_values_and_the_directions_of_its_references() {
        let (mut s, g) = system();
        let node = s
            .add_pattern_2d(AppPtr::from_addr(10), g[0], g[1])
            .expect("a 2D pattern");
        s.geometry_mut(node).pattern_2d.as_mut().expect("the 2D pattern").values = [2.0, 1.0];
        let view = s.bond_globals().view;
        let b = s.bond_geometry(node);
        assert_eq!(b.patt2d_values(&view, true), [2.0, 1.0]);
        assert_eq!(
            b.patt2d_directions(),
            [d3u::geom::Vec2::new(1.0, 0.0), d3u::geom::Vec2::new(0.0, 1.0)]
        );
    }
}
