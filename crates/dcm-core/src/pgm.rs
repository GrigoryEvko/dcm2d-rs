//! The PGM layer of the original: the profile interface `DCM2_profile_itf_impl`, the profile manager of the application
//! (`DCM2_pgm_itf`), and the high-level PGM d nodes (the loop dimensions).
//!
//! # The original
//!
//! `DCM2_idim_sys_manager::enquire_dcm_pgm_interface` (0x8179d0) makes one object of 24 bytes for each manager: the
//! virtual table 0xd98670 with 225 slots, the manager, and 0. Most slots make a `DCM2_app_ptr_handler`, call one
//! method of the manager (`DCM2_idim_sys_manager`) or of its main partition (`DCM2_idimension_system`), and return
//! `2 * (ok ^ 1)`. Slot 2 (`register_profile_manager`, 0x80eb30) keeps the profile manager of the application at +344
//! of the manager globals. The library then calls the profile manager through its own virtual table: for example
//! `dimension_system::evaluate` (0x3a9350) asks slot 5 of the profile manager if the PGM is active, and an active PGM
//! gets the solve (slot 7). The profile manager then solves with the slots of the interface.
//!
//! The loop dimensions are `DCM2_high_level_pgm_d_node` objects (a `DCM2_d_node` with 0x198 or 0x1a0 bytes) in the
//! high-level list of the main partition (`DCM2_idimension_system` +299). The type word +236 is 68 for a length, 69 for
//! an area, and 70 for a centroid. The node keeps its application pointer (+312), the frustum pointer that slot 98 of
//! the profile manager gives (+320), the value (+336), the edges (`DCM2_pgm_edge`, the array +352), and the coedges of
//! the application (the array +368). The solve makes a hub g node and spoke d nodes from each loop node
//! (`DCM2_pgm_loop_d_node::construct`, 0x82b230).
//!
//! # The port
//!
//! - [`SLOTS`] gives the name and the address of each slot of the interface. A slot with no port stops with
//!   [`slot_not_ported`], which names the slot and its address. The oracle (`dcm-oracle`, the port runner) and the C++
//!   layer call the typed methods of [`crate::system::System`] for each slot with a port: the slot is the contract, and
//!   the method has Rust types.
//! - [`ProfileManager`] is the profile manager of the application. [`Pgm::register`] keeps it, as slot 2 does. The
//!   core calls it where the original calls the slots of `DCM2_pgm_itf`. The oracle implements it on the port side with
//!   the answers of its mock, thus the two logs have the same `pgm.N` entries.
//! - [`loops`] has the high-level d nodes as their own type ([`loops::HighLevelD`] with [`loops::LoopKind`]), in their
//!   own arena ([`Pgm::nodes`]). They are not d nodes of a partition with a type number: the kind is an enum, and the
//!   list of the original is [`Pgm::order`].

mod chirality;
pub mod drag_cache;
mod drag_evaluate;
pub mod edit;
mod erase;
pub mod evaluate;
mod files;
pub mod frustum;
mod help;
pub mod hub;
pub mod hub_aniso;
pub mod hub_aniso_compute;
pub mod hub_compute;
pub mod hub_resolve;
pub mod integrals;
pub mod interface;
pub mod loop_row;
pub mod loops;
pub mod manager;
pub mod move_evaluate;
mod nodes;
mod place;
pub mod positions;
mod queries;
mod slots;
mod tail;

pub use frustum::PgmFrustum;
pub use interface::Interface;
pub use manager::ProfileManager;

use std::rc::Rc;

use crate::model::arena::{Arena, Id};
use loops::HighLevelD;

/// One slot of the virtual table of `DCM2_profile_itf_impl` (0xd98670): the name of the method and its address.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Slot {
    /// The name of the method
    pub name: &'static str,
    /// The address of the method in the original
    pub address: u32,
}

/// Return a row of [`SLOTS`].
const fn slot(name: &'static str, address: u32) -> Slot {
    Slot { name, address }
}

/// The 225 slots of `DCM2_profile_itf_impl`, by index: the virtual table 0xd98670 of the original.
pub const SLOTS: [Slot; 225] = [
    slot("~DCM2_profile_itf_impl", 0x6a_0890),
    slot("~DCM2_profile_itf_impl (deleting)", 0x6a_0790),
    slot("register_profile_manager", 0x80_eb30),
    slot("enquire_context_pointer", 0x80_e570),
    slot("enquire_resolutions", 0x80_e5c0),
    slot("enquire_journaller", 0x80_e620),
    slot("journal_by_name", 0x80_eeb0),
    slot("journal_by_ptr", 0x80_ef30),
    slot("add_d", 0x81_49b0),
    slot("add_d", 0x81_4a70),
    slot("add_d", 0x80_efe0),
    slot("add_offset_d", 0x81_4790),
    slot("set_rigidity", 0x81_3a60),
    slot("add_loop_length_d", 0x81_4580),
    slot("add_loop_area_d", 0x81_4630),
    slot("add_loop_centroid_d", 0x81_46e0),
    slot("get_loop_d_value", 0x80_f0c0),
    slot("get_loop_d_value", 0x80_f120),
    slot("update_loop_d_gnodes", 0x80_f180),
    slot("erase", 0x80_f220),
    slot("update_application_pointer", 0x80_f2b0),
    slot("add_e", 0x81_4840),
    slot("add_g_to_e", 0x80_f330),
    slot("erase", 0x80_f390),
    slot("remove_application_bond", 0x80_f3f0),
    slot("restore_application_bond", 0x80_f460),
    slot("restore_all_application_bonds", 0x80_f4d0),
    slot("add_g", 0x81_48f0),
    slot("erase", 0x80_f520),
    slot("frus_erased_node", 0x81_3dd0),
    slot("set_application_pointer_g", 0x80_f600),
    slot("register_geometry", 0x80_f5a0),
    slot("set_point", 0x80_f660),
    slot("set_line", 0x80_f6d0),
    slot("set_circle", 0x80_f750),
    slot("set_ellipse", 0x80_f7d0),
    slot("set_parametric", 0x80_f860),
    slot("set_conic", 0x80_f8c0),
    slot("reset_position", 0x80_f920),
    slot("vtk_frustum_mode", 0x80_efa0),
    slot("evaluation_for_x2d", 0x80_e480),
    slot("inform_dcm_of_pgm_compute_start", 0x80_f980),
    slot("inform_dcm_of_pgm_change_output", 0x80_e690),
    slot("inform_dcm_of_pgm_compute_end", 0x80_f9e0),
    slot("dcm_journal_xmit", 0x80_fa40),
    slot("prepare_dcm_for_rigid_repositioning_of_sets", 0x80_faa0),
    slot("update_geometry_cache", 0x80_faf0),
    slot("update_loop_parametric_cache", 0x80_fb50),
    slot("all_splines_update", 0x80_fbb0),
    slot("all_conics_update", 0x81_44f0),
    slot("update_dimension_cache", 0x80_fc50),
    slot("cache_geometry_positions", 0x80_fd10),
    slot("update_equation_cache", 0x80_fcb0),
    slot("cache_drag_positions", 0x80_fd70),
    slot("cache_drag_positions", 0x80_fe00),
    slot("cache_drag_positions", 0x80_fe90),
    slot("cache_drag_positions", 0x80_ff20),
    slot("add_drag_links", 0x80_ffb0),
    slot("fix_inverted_roots", 0x81_0020),
    slot("output_inversions", 0x81_02f0),
    slot("flip_help_points_on_blend_arc", 0x81_0070),
    slot("set_starting_positions", 0x81_0340),
    slot("set_starting_positions", 0x81_03b0),
    slot("correct_for_undo_to_initial", 0x81_0410),
    slot("store_cached_non_regenerated_parametric_fvalues", 0x81_0460),
    slot("position_non_regenerated_parametrics_from_cached_fvalues", 0x81_04b0),
    slot("update_geometry_positions_and_transforms", 0x81_0500),
    slot("reset_geometry_transforms", 0x81_0560),
    slot("reset_output_statuses", 0x81_05e0),
    slot("ensure_dcm_internal_bonds", 0x81_0660),
    slot("internal_evaluate", 0x81_06e0),
    slot("internal_transform_and_evaluate", 0x81_07e0),
    slot("internal_move_and_evaluate", 0x81_0860),
    slot("are_external_constraints_satisfied", 0x81_08e0),
    slot("check_constraints_satisfied", 0x81_0940),
    slot("set_not_solved_cache_flags", 0x81_09a0),
    slot("toggle_status_caches", 0x81_09f0),
    slot("update_node_undo_statuses_from_internal_cache", 0x81_0a40),
    slot("update_geom_transforms_from_internal_cache", 0x81_0a90),
    slot("update_hp_transforms_from_internal_cache", 0x81_0af0),
    slot("set_output_statuses", 0x81_0b50),
    slot("set_statuses", 0x81_0bb0),
    slot("correct_for_failing_bonds", 0x81_0c00),
    slot("output_statuses_to_application", 0x81_0c50),
    slot("output_transforms_to_application", 0x81_0ca0),
    slot("regenerate_parametrics_and_splines", 0x81_0cf0),
    slot("regenerate_loop_parametrics", 0x81_0d80),
    slot("update_copy_parametrics", 0x81_0e50),
    slot("restore_variable_dimensions", 0x81_0ed0),
    slot("activate_lock_bonds", 0x81_0e10),
    slot("clean_up_lock_bonds", 0x81_0e30),
    slot("update_moved_internal_parametrics", 0x81_0f50),
    slot("apply_move_transforms", 0x81_0fc0),
    slot("check_move_transforms", 0x81_1040),
    slot("needs_undo", 0x81_10d0),
    slot("internal_undo", 0x81_1130),
    slot("tidy_up", 0x81_1180),
    slot("undo_geometry_and_help_point_positions", 0x81_1240),
    slot("has_undo_for_dynamic_set", 0x81_1290),
    slot("set_undo_for_dynamic", 0x80_e6e0),
    slot("propagate_false_undo_for_dynamic_statuses", 0x81_1320),
    slot("apply_transforms", 0x81_1370),
    slot("set_apply_transforms", 0x81_13d0),
    slot("last_evaluation_type", 0x81_1430),
    slot("set_last_evaluation_type", 0x80_eae0),
    slot("pgm_main_solving_loop_flag", 0x80_e4a0),
    slot("set_pgm_main_solving_loop_flag", 0x80_e4b0),
    slot("solved_cache", 0x80_ec40),
    slot("set_solved_cache", 0x80_ecc0),
    slot("store_temporary_node_statuses", 0x81_1480),
    slot("restore_temporary_node_statuses", 0x81_14d0),
    slot("change_chirality", 0x81_1520),
    slot("dynamically_update_roots", 0x81_1590),
    slot("set_bond_root", 0x81_15e0),
    slot("set_all_bond_roots", 0x81_1640),
    slot("set_constraint", 0x81_16a0),
    slot("get_high_level_value_from_app", 0x81_1700),
    slot("can_update_rigid_offset_value", 0x81_3d40),
    slot("convert_overdefined_to_not_consistent", 0x81_17a0),
    slot("propagate_not_changed", 0x81_1800),
    slot("propagate_not_changed_for_everything", 0x81_1870),
    slot("update_cache", 0x81_18d0),
    slot("set_status", 0x80_e770),
    slot("set_fixed", 0x81_1920),
    slot("set_fixed", 0x80_e7d0),
    slot("set_fixed", 0x80_e830),
    slot("reset_inversion_flag", 0x81_1990),
    slot("set_help_parameter", 0x81_1a00),
    slot("set_help_parameter", 0x81_1ac0),
    slot("update_equivalent_bond_help_from_this", 0x81_1b60),
    slot("update_edge_help_points", 0x81_1bd0),
    slot("d_identify", 0x80_e890),
    slot("d_external_status", 0x80_e8e0),
    slot("get_worst_internal_d_external_status", 0x81_3e70),
    slot("variable_dimension", 0x80_ebd0),
    slot("d_internal_status", 0x81_1c50),
    slot("d_has_good_solved_internal_status", 0x81_1d30),
    slot("d_satisfied", 0x81_1d90),
    slot("help_parameter", 0x81_1e00),
    slot("pgm_pointer", 0x81_1e70),
    slot("g_identify", 0x81_1ee0),
    slot("g_external_status", 0x80_e930),
    slot("g_internal_status", 0x81_1cc0),
    slot("g_has_good_solved_internal_status", 0x81_1f50),
    slot("is_fixed", 0x80_e980),
    slot("is_in_set", 0x81_2010),
    slot("is_copy", 0x80_e4d0),
    slot("has_application_bonds_onto", 0x81_2070),
    slot("pgm_pointer", 0x81_3f40),
    slot("extended", 0x81_3b50),
    slot("share_offset_tree", 0x81_2120),
    slot("create_t_nodes", 0x80_eb80),
    slot("use_t_nodes", 0x81_1fc0),
    slot("is_fixed", 0x80_e4e0),
    slot("is_fixed", 0x80_e500),
    slot("get_solved_value", 0x80_e520),
    slot("list_g_nodes", 0x81_21c0),
    slot("get_d_of_g", 0x81_2230),
    slot("get_r_of_g", 0x81_2370),
    slot("get_g_of_d", 0x81_22a0),
    slot("get_v_of_d", 0x81_2310),
    slot("is_onto", 0x81_4180),
    slot("is_onto", 0x81_2480),
    slot("get_p_node", 0x81_25b0),
    slot("get_t_node", 0x81_3fc0),
    slot("has_interpolation_help_parameter", 0x81_3bf0),
    slot("has_interpolation_help_parameters", 0x81_4e50),
    slot("has_interpolation_help_point", 0x81_26b0),
    slot("update_extensions", 0x81_27b0),
    slot("parametric_extension_evaluator", 0x81_2810),
    slot("parametric_extension_data", 0x80_ed50),
    slot("parametric_extension_parameters", 0x80_ee30),
    slot("point_point", 0x81_28b0),
    slot("line_point", 0x81_2930),
    slot("line_direction", 0x81_29b0),
    slot("circle_centre", 0x81_2a20),
    slot("circle_radius", 0x81_2aa0),
    slot("ellipse_centre", 0x81_2b00),
    slot("ellipse_direction", 0x81_2b80),
    slot("ellipse_major_radius", 0x81_2bf0),
    slot("ellipse_minor_radius", 0x81_2c50),
    slot("parametric_limits", 0x81_2cb0),
    slot("parametric_accuracy", 0x80_e9e0),
    slot("parametric_is_periodic", 0x80_ea80),
    slot("parametric_is_regenerated", 0x81_2de0),
    slot("parametric_period", 0x81_2e30),
    slot("parametric_direction", 0x81_2e90),
    slot("parametric_evaluator", 0x81_2f00),
    slot("parametric_3rd_deriv", 0x81_2ff0),
    slot("parametric_n_discons", 0x81_3070),
    slot("parametric_discon_data", 0x81_30d0),
    slot("bs2_curve", 0x81_4cc0),
    slot("cc_curve", 0x81_4b40),
    slot("offset_distance", 0x81_31c0),
    slot("root_base_curve", 0x81_40f0),
    slot("transform", 0x81_3220),
    slot("copy_transform", 0x81_32f0),
    slot("recompute_equal_size_values", 0x81_3490),
    slot("reset", 0x81_34a0),
    slot("tag", 0x80_e540),
    slot("tag", 0x80_e540),
    slot("tag", 0x80_e540),
    slot("tag", 0x80_e540),
    slot("tag", 0x80_e540),
    slot("debug_xmit", 0x81_3500),
    slot("transmit_tag", 0x81_3580),
    slot("geometry_data_transmit_tag", 0x81_35e0),
    slot("replace_transmit_tag", 0x81_3640),
    slot("xmit_into_journal", 0x81_36a0),
    slot("user_abort", 0x81_36f0),
    slot("current_version_greater_than", 0x81_3aa0),
    slot("start_geometry_positioning", 0x81_3780),
    slot("position_all_gnodes_in_application", 0x81_3830),
    slot("end_geometry_positioning", 0x81_37e0),
    slot("unlock_dcm_solve_statuses", 0x81_3880),
    slot("unlock_idim_sys_solve_statuses", 0x81_38a0),
    slot("lock_idim_sys_solve_statuses", 0x81_38e0),
    slot("lock_dcm_solve_statuses", 0x81_3920),
    slot("set_entry_function", 0x81_3940),
    slot("entry_function", 0x80_e550),
    slot("printf_signatures", 0x80_e560),
    slot("output_signatures_and_checksums", 0x81_3950),
    slot("output_signatures_and_checksums_drag", 0x81_3960),
    slot("full_evaluation_required", 0x81_3970),
    slot("reset_drag_and_move_arrays", 0x81_3a10),
];

/// The task of the port of the PGM layer.
pub const TASK: &str = "C.1mg";

/// Return the cause of a stop at the slot `index` of the interface, which has no port: the slot, its name, and its
/// address.
#[must_use]
pub fn slot_stop_text(index: usize) -> String {
    match SLOTS.get(index) {
        Some(row) => format!(
            "the PGM interface slot {index} {} ({:#x}) has no port (task {TASK})",
            row.name, row.address
        ),
        None => format!("the PGM interface has no slot {index}"),
    }
}

/// Stop at the slot `index` of the interface, which has no port. The runner of the oracle gives the text as the cause
/// of a stop.
///
/// # Panics
///
/// Always.
pub fn slot_not_ported(index: usize) -> ! {
    panic!("{}", slot_stop_text(index))
}

/// Stop at a path of the PGM layer with no port: `what` names the path, and `address` the function of the original.
///
/// # Panics
///
/// Always.
pub fn not_ported(what: &str, address: u32) -> ! {
    panic!("{what} ({address:#x}) of the PGM layer has no port (task {TASK})")
}

/// One entry of the temporary nodes info cache (`DCM2_node_info_cache` and its classes): the node, its internal status
/// in the apply state of its partition (+24 of the entry), and its public status.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum NodeInfo {
    /// A g node (`DCM2_g_node_info_cache`): the public status (+496) and the under-defined bit set (+508)
    G {
        /// The g node
        g: Id<crate::system::nodes::GNode>,
        /// The internal status
        status: i32,
        /// The public status (+496)
        public: i32,
        /// The under-defined bit set (+508)
        underdefined: i32,
    },
    /// A d node (`DCM2_v_node_info_cache`): the public status (+216)
    D {
        /// The d node
        d: Id<crate::system::nodes::DNode>,
        /// The internal status
        status: i32,
        /// The public status (+216)
        public: i32,
    },
    /// An r node (`DCM2_v_node_info_cache`): the public status (+216)
    R {
        /// The r node
        r: Id<crate::system::nodes::RNode>,
        /// The internal status
        status: i32,
        /// The public status (+216)
        public: i32,
    },
    /// An e node (`DCM2_v_node_info_cache`): the public status (+216)
    E {
        /// The e node
        e: Id<crate::system::e_node::ENode>,
        /// The internal status
        status: i32,
        /// The public status (+216)
        public: i32,
    },
    /// A p node (`DCM2_p_node_info_cache`): the public status (+256)
    P {
        /// The p node
        p: Id<crate::system::p_node::PNode>,
        /// The internal status
        status: i32,
        /// The public status (+256)
        public: i32,
    },
    /// A high-level PGM d node (`DCM2_v_node_info_cache`): the public status (+216)
    HighLevel {
        /// The high-level node
        h: Id<HighLevelD>,
        /// The internal status
        status: i32,
        /// The public status (+216)
        public: i32,
    },
}

/// A node of the walk of `DCM2_idimension_system::cache_node_statuses` (0x815280), which makes the entries of the two
/// nodes info caches.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub enum InfoNode {
    /// A g node
    G(Id<crate::system::nodes::GNode>),
    /// A d node
    D(Id<crate::system::nodes::DNode>),
    /// An r node
    R(Id<crate::system::nodes::RNode>),
    /// An e node
    E(Id<crate::system::e_node::ENode>),
    /// A p node
    P(Id<crate::system::p_node::PNode>),
    /// A high-level PGM d node
    HighLevel(Id<HighLevelD>),
}

/// One entry of the nodes info cache (manager +2464): `DCM2_g_node_info_cache` (vtable 0xd970a8),
/// `DCM2_v_node_info_cache` (0xd970e0), or `DCM2_p_node_info_cache` (0xd97118). Slot 51 makes the cache, slot 76
/// toggles the entries, and slot 77 writes them back into their nodes and deletes the cache.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct InfoEntry {
    /// The node (+8)
    pub node: InfoNode,
    /// The internal status at the time of the cache (+24, `DCM2_s_node::status`)
    pub status: i32,
    /// The first stored internal status at the time of the cache (+28, the s node +84)
    pub stored: i32,
    /// The words +40 thru +52. A g node: the public status (+496), the second previous public status (+504), the
    /// under-defined bit set (+508), and the second previous bit set (+516). A v node: the public status (+216) and
    /// the second previous public status (+224). A p node: the public status (+256) and the first previous public
    /// status (+252). `toggle_status` writes the present public status into +44 (and the bit set into +52)
    pub words: [i32; 4],
}

/// The PGM state of the manager: the profile manager of the application and the high-level PGM d nodes.
#[derive(Default)]
pub struct Pgm {
    /// The profile manager (manager globals +344): `None` until slot 2 registers one. A solve of the profile manager
    /// calls the interface, which can call the profile manager again: thus the core holds it in an `Rc`, and a solve
    /// calls a clone of it.
    pub manager: Option<Rc<dyn ProfileManager>>,
    /// The manager globals byte +370: a solve of the PGM is in progress. `on_pgm_compute_start` (0x81d540, slot 41)
    /// writes 1, and `on_pgm_compute_end` (0x817b80, slot 43) writes 0. `reset` (0x641bd0) keeps the f nodes while it
    /// is set
    pub in_compute: bool,
    /// The manager globals byte +371: the main solving loop of the PGM (slot 106 writes it, slot 105 reads it)
    pub main_solving_loop: bool,
    /// The manager globals byte +369: slot 42 (`inform_dcm_of_pgm_change_output`, 0x80e690) writes it. The port has
    /// no reader of it
    pub change_output: bool,
    /// The manager globals byte +372: `update_geometry_cache_for_PGM` (0x818000) writes 1 during its refresh
    pub geometry_update: bool,
    /// The positions caches of the PGM: the geometry positions cache (manager globals +352) and the help point
    /// positions cache (+360). Slot 51 (`cache_geometry_positions`) makes them, and they stay until the next slot 51.
    /// The readers and the writers of the caches with no port stop while they exist (refer to
    /// `assert_no_positions_cache`)
    pub positions: Option<positions::Caches>,
    /// The drag positions cache (manager +2456): the slots 53 thru 56 (`cache_drag_positions`) make it, slot 57
    /// (`add_drag_links`) adds its links, and it stays until the next of the four slots
    pub drag: Option<drag_cache::DragCache>,
    /// The nodes info cache (manager +2464): slot 51 (`cache_geometry_positions` with `a2` false) makes it, and slot
    /// 77 (`update_node_undo_statuses_from_internal_cache`) reads and deletes it
    pub info_cache: Option<Vec<InfoEntry>>,
    /// The manager globals byte +34 (`set_help_points_in_computed_positions`, 0x5a6a00): slot 79
    /// (`update_hp_transforms_from_internal_cache`) sets it
    pub help_points_in_computed_positions: bool,
    /// The manager globals byte +24: an internal evaluate of the PGM (slot 70) is in progress
    pub internal_evaluate: bool,
    /// The entries of the temporary nodes info cache (manager +2472): slot 109 (`store_temporary_node_statuses`,
    /// 0x811480) makes it, and slot 110 (`restore_temporary_node_statuses`, 0x8114d0) reads and deletes it
    pub temporary_cache: Option<Vec<NodeInfo>>,
    /// The manager globals byte +33 (`set_in_pgm_internal_evaluate`, 0x5a69f0): `DCM2_internal_evaluate_manager`
    /// (0x553080) sets it during the PGM work with the positions caches, and its destructor writes the old value back
    pub in_pgm_internal_evaluate: bool,
    /// The update type (`DCM2_update_type`) of the refresh of the geometries: 0 for the refreshes of the library, 2
    /// for slot 46, and 1 for slot 47 (refer to `update_cache_ok` in the module `refresh`)
    pub update_type: u32,
    /// The entry function name (manager +2248, 50 bytes): slot 218 writes it, and slot 219 reads it. The manager
    /// constructor writes zero bytes, thus the name is empty at first
    pub entry_function: String,
    /// The unlock object of the solve statuses of the partition list (interface +16,
    /// `DCM2_unlock_ids_list_solve_statuses`): slot 215 makes it, and slot 216 deletes it
    pub unlocked_statuses: bool,
    /// The high-level PGM d nodes
    pub nodes: Arena<HighLevelD>,
    /// The high-level list of the main partition (`DCM2_idimension_system` +299), from the head. The constructor of
    /// `DCM2_d_node` (0x405980) puts each new node at the head.
    pub order: Vec<Id<HighLevelD>>,
}

impl std::fmt::Debug for Pgm {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Pgm")
            .field("manager", &self.manager.is_some())
            .field("in_compute", &self.in_compute)
            .field("main_solving_loop", &self.main_solving_loop)
            .field("nodes", &self.order)
            .finish()
    }
}

impl Pgm {
    /// `DCM2_profile_itf_impl::register_profile_manager` (0x80eb30, slot 2): the manager globals +344 hold the profile
    /// manager. A second call replaces the first manager.
    pub fn register(&mut self, manager: Rc<dyn ProfileManager>) {
        self.manager = Some(manager);
    }

    /// Return the registered profile manager, or `None`.
    #[must_use]
    pub fn manager(&self) -> Option<&dyn ProfileManager> {
        self.manager.as_deref()
    }

    /// Return a clone of the registered profile manager, for a solve that calls the interface. O(1).
    #[must_use]
    pub fn shared_manager(&self) -> Option<Rc<dyn ProfileManager>> {
        self.manager.clone()
    }

    /// Return `true` if the main partition has high-level PGM d nodes. O(1).
    #[must_use]
    pub fn has_nodes(&self) -> bool {
        !self.order.is_empty()
    }
}

/// A solve of the C++ layer that an active PGM gets: the slot of the profile manager and the method of the original.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Solve {
    /// `dimension_system::evaluate` (0x3a9350): slot 7
    Evaluate,
    /// `dimension_system::re_evaluate` (0x3a9dc0): slot 9
    ReEvaluate,
    /// `dimension_system::dynamic_evaluate`: slot 13
    DynamicEvaluate,
    /// `dimension_system::undo_evaluation` (0x3aabc0): slot 22
    UndoEvaluation,
}

impl Solve {
    /// Return the slot of the profile manager that gets the solve.
    #[must_use]
    pub const fn slot(self) -> usize {
        match self {
            Self::Evaluate => 7,
            Self::ReEvaluate => 9,
            Self::DynamicEvaluate => 13,
            Self::UndoEvaluation => 22,
        }
    }
}

impl<F: dcm_frustum::app::Application> crate::system::System<F> {
    /// The test of the C++ layer before a solve: with a profile manager, slot 5 of the manager tells if the PGM is
    /// active, and an active PGM gets the solve (refer to `dimension_system::evaluate`, 0x3a9350). With no profile
    /// manager, the solve stays in the library and no callback occurs.
    ///
    /// # Panics
    ///
    /// For an active PGM: the solves of the profile manager other than `evaluate` (its slots 8 thru 22) have no port.
    pub fn pgm_solve_test(&self, solve: Solve) {
        let active = self.pgm.manager().is_some_and(ProfileManager::is_active);
        if active {
            panic!(
                "the {solve:?} of an active PGM (slot {} of the profile manager, with the interface slots of its \
                 script) has no port (task {TASK})",
                solve.slot()
            );
        }
    }

    /// Stop if the positions caches of the PGM exist ([`Pgm::positions`]): `site` is a function of the original that
    /// writes or reads them (for example `DCM2_geometry::store_in_cache`, 0x8251c0, or slot 320 of a g node), and
    /// that has no port.
    ///
    /// # Panics
    ///
    /// With the caches.
    pub fn assert_no_positions_cache(&self, site: &str) {
        if self.pgm.positions.is_some() {
            panic!("{site} with the positions caches of the PGM (slot 51) has no port (task {TASK})");
        }
    }

    /// `dimension_system::evaluate(n, list, mode)` (0x3a9350) before the manager: with a profile manager whose slot 5
    /// answers `true`, slot 7 of the profile manager gets the solve with the interface, and its result is the
    /// `DCM_evaluation_type` of the call. `None` for a solve of the library. O(1) with no active PGM.
    pub fn pgm_evaluate(&mut self, nodes: &[Id<crate::system::nodes::GNode>], mode: i32) -> Option<i32> {
        let manager = self.pgm.shared_manager()?;
        if !manager.is_active() {
            return None;
        }
        Some(manager.evaluate(self, nodes, mode))
    }

    /// `dimension_system::re_evaluate(n, list, flag, mode)` (0x3a9dc0) before the manager: as [`Self::pgm_evaluate`],
    /// with slot 9 of the profile manager and the integer `flag` of the call. O(1) with no active PGM.
    pub fn pgm_re_evaluate(&mut self, nodes: &[Id<crate::system::nodes::GNode>], flag: i32, mode: i32) -> Option<i32> {
        let manager = self.pgm.shared_manager()?;
        if !manager.is_active() {
            return None;
        }
        Some(manager.re_evaluate(self, nodes, flag, mode))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_table_has_the_slots_of_the_virtual_table() {
        assert_eq!(SLOTS[2].name, "register_profile_manager");
        assert_eq!(SLOTS[13].address, 0x81_4580);
        assert_eq!(SLOTS[224].name, "reset_drag_and_move_arrays");
        assert!(slot_stop_text(41).contains("inform_dcm_of_pgm_compute_start (0x80f980)"));
    }
}
