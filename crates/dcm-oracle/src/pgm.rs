//! The PGM interface of the original (task C.1lp): the profile interface `DCM2_profile_itf_impl`, and the profile
//! manager of the application ([`mock`]).
//!
//! # The interface
//!
//! `DCM2_idim_sys_manager::enquire_dcm_pgm_interface` (0x8179d0) gives an object of 24 bytes (the virtual table
//! 0xd98670, the manager, and 0). The first call makes it. The table has 225 slots ([`SLOTS`]). Most slots make a
//! `DCM2_app_ptr_handler`, call one method of the manager, and return `2 * (ok ^ 1)`: 0 for success and 2 for a
//! failure. The slot 2 `register_profile_manager` keeps the profile manager of the application (a C++ object with a
//! virtual table) at +344 of the manager globals. The library then calls the profile manager (refer to [`mock`]).
//!
//! # The steps
//!
//! The step `pgm_setup` gets the interface, makes the profile manager of [`mock`], and registers it. Each step
//! `{ "op": "pgm", "slot": K, "args": [...] }` then calls the slot K with the interface as `this`. The row of the slot
//! gives its parameters ([`Param`]) in the C++ order:
//!
//! - An input takes the next argument of the step: a node id (or `"null"`), an application pointer, an integer, a C++
//!   `bool` (an integer, 0 or 1), a double, an enum value, or a list.
//! - A count ([`Param::Count`]) is the length of the list of the next argument. It takes no argument.
//! - An output takes no argument. The runner gives a buffer, and the return entry of the log gives its values. An
//!   output node ([`Param::OutNode`]) gets the id of the application pointer of the call: later steps can use the
//!   node with this id.
//! - A path ([`Param::Path`]) is a new file of the run, as the step `journal` gives it. It takes no argument.
//!
//! The runner calls a slot through one generic signature ([`invoke`]): the System V ABI of x86-64 gives the integer
//! words to the six integer registers and then to the stack in sequence, and the doubles to the eight vector
//! registers. Thus a signature of six integer words, eight doubles, and eight more integer words agrees with each slot
//! of the table. A slot with a C++ `bool` result defines only the low byte of the result: [`Ret::Byte`] keeps that
//! byte.
//!
//! # Crash states of the original
//!
//! The generator must not make these calls (research task R.1): `get_d_of_g` (slot 157) on an edge geometry of a
//! loop, or before the first solve; a help parameter (slots 127, 128, and 138) on a line or an arc of a loop;
//! `remove_application_bond` (slot 24) on a loop d node; and the transmit tags (slots 205 thru 207) outside a debug
//! transmit. The step does not take the slots 0, 1, 2, 205, 206, and 207 (refer to [`Slot::step`]).

pub mod mock;

use std::ffi::{CString, c_char, c_void};

use crate::calls::Arg;
use crate::log::Value;
use crate::model::{Model, Node, app_pointer};
use crate::scenario::{EnumValue, OUT_SENTINEL};

/// The mangled name of `DCM2_idim_sys_manager::enquire_dcm_pgm_interface()` (0x8179d0).
pub const ENQUIRE_INTERFACE: &str = "_ZN21DCM2_idim_sys_manager25enquire_dcm_pgm_interfaceEv";

/// The mangled name of `DCM2_disable_partitioning(void *)`, which the step `pgm_setup` calls with no partitioning.
pub const DISABLE_PARTITIONING: &str = "_Z25DCM2_disable_partitioningPv";

/// The number of entries of an output list ([`Param::OutList`]). The count of the call must not be more.
pub const LIST_BUFFER: usize = 16;

/// The number of bytes of the buffer of a `D3U_trans2` ([`Param::OutTrans`]). The class has 7 doubles (the offsets
/// 1 and 2, the scale, the cosine, the sine, and the translation): `D3U_trans2::set_transform` (0xb5da20).
pub const TRANS_BYTES: usize = 512;

/// The number of doubles of a `D3U_trans2` that the log gives.
pub const TRANS_VALUES: usize = 7;

/// The number of bytes of the `DCM2_file` of [`Param::FileZeros`]: a null `FILE *` and the options 0.
pub const FILE_BYTES: usize = 24;

/// The text that [`Param::Label`] gives.
pub const LABEL: &str = "pgm_step";

/// One parameter of a slot of [`SLOTS`], after `this`. Refer to the module documentation.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Param {
    /// A node of the kind of the letter: `g`, `d`, `e`, `p` (a p node), `r`, or `n` (a node of each kind). The argument
    /// is [`Arg::Node`] or [`Arg::Null`]
    Node(char),
    /// An application pointer, `void *`: [`Arg::App`]
    App,
    /// A C++ `bool`: [`Arg::Int`] with 0 or 1
    Bool,
    /// A C `int` or `unsigned int`: [`Arg::Int`]
    Int,
    /// A value of the enum with this name in `spec/enums.json`: [`Arg::Enum`]. An enum of the C++ interface with no
    /// members in the specification takes [`Arg::Int`]
    Enum(&'static str),
    /// A `double`: [`Arg::F64`] or [`Arg::Int`]
    Double,
    /// A `D3U_vec2 const &` or a `D3U_dir2 const &`: [`Arg::Doubles`] with two values
    Vector,
    /// An array of `D3U_vec2`: [`Arg::Doubles`] with two values for each point
    Points,
    /// The length of the list of the next argument. It takes no argument
    Count,
    /// An array of g nodes, `DCM2_g_node **`: [`Arg::Nodes`]. The id 0 gives a null entry, and an empty list gives a
    /// null array
    Nodes,
    /// An array of C++ `bool`: [`Arg::Bools`]
    Bools,
    /// An array of application pointers, for example `pro_coedge **`: [`Arg::Apps`]
    Apps,
    /// One 3×3 transform in row order, `double (*)[3]`: [`Arg::Matrix`]
    Matrix,
    /// An array of pointers to 3×3 transforms, `double (**)[3]`: [`Arg::Matrices`]
    Matrices,
    /// An array of doubles, `double *`: [`Arg::Doubles`]. An empty list gives a null array
    Doubles,
    /// An array of values of the enum with this name: [`Arg::Enums`]
    Enums(&'static str),
    /// A new file of the run with this extension, `char const *`. It takes no argument
    Path(&'static str),
    /// The text [`LABEL`], `char const *`. It takes no argument
    Label,
    /// A `DCM2_file *` of [`FILE_BYTES`] zeros. It takes no argument
    FileZeros,
    /// An output node of the kind of the letter, `X **`. The node gets the id of the application pointer of the call.
    /// It takes no argument
    OutNode(char),
    /// An output `int` or enum value. It takes no argument
    OutInt,
    /// An output C++ `bool`: the log gives the byte. It takes no argument
    OutBool,
    /// An output array of this number of doubles. It takes no argument
    OutDoubles(usize),
    /// An output pointer, `void **`: the log gives the pointer value. It takes no argument
    OutPointer,
    /// An output array of [`LIST_BUFFER`] pointers: the log gives each entry. The count of the call is the integer
    /// argument before it. It takes no argument
    OutList,
    /// An output `D3U_trans2` of [`TRANS_BYTES`] zeros: the log gives its [`TRANS_VALUES`] doubles. It takes no argument
    OutTrans,
}

impl Param {
    /// Return `true` if the parameter takes an argument of the step.
    #[must_use]
    pub const fn takes_argument(self) -> bool {
        !matches!(
            self,
            Self::Count
                | Self::Path(_)
                | Self::Label
                | Self::FileZeros
                | Self::OutNode(_)
                | Self::OutInt
                | Self::OutBool
                | Self::OutDoubles(_)
                | Self::OutPointer
                | Self::OutList
                | Self::OutTrans
        )
    }
}

/// The result of a slot of [`SLOTS`].
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Ret {
    /// No value
    Void,
    /// The low byte of the result: a C++ `bool`, or a status of 0 or 2 that the slot makes from a `bool`
    Byte,
    /// A C `int` or an enum value
    Int,
    /// A 64-bit unsigned integer
    Long,
    /// A `double`
    Double,
    /// A pointer: the log gives the pointer value
    Pointer,
    /// A zero-terminated text, `char const *`
    Text,
}

/// One slot of the virtual table of `DCM2_profile_itf_impl`.
#[derive(Clone, Copy, Debug)]
pub struct Slot {
    /// The index in the virtual table
    pub index: usize,
    /// The name of the method
    pub name: &'static str,
    /// The parameters after `this`, in the C++ order
    pub params: &'static [Param],
    /// The result
    pub ret: Ret,
    /// `false` for a slot that the step `pgm` does not take: the destructors, `register_profile_manager` (the step
    /// `pgm_setup` calls it), and the transmit tags, which only the profile manager can call during a debug transmit
    pub step: bool,
}

/// A g node.
const G: Param = Param::Node('g');
/// A d node.
const D: Param = Param::Node('d');
/// An e node.
const E: Param = Param::Node('e');
/// The `DCM2_evaluate_type` of the PGM, an enum with no members in the specification.
const TYPE: Param = Param::Int;
/// The `DCM_undo_mode`.
const UNDO: Param = Param::Enum("DCM_undo_mode");
/// The `DCM_dragging_option`.
const DRAG: Param = Param::Enum("DCM_dragging_option");
/// The `DCM_dragging_transformation` values.
const TRANSFORMATIONS: Param = Param::Enums("DCM_dragging_transformation");

/// Return a row of [`SLOTS`] that the step takes.
const fn slot(index: usize, name: &'static str, params: &'static [Param], ret: Ret) -> Slot {
    Slot {
        index,
        name,
        params,
        ret,
        step: true,
    }
}

/// Return a row of [`SLOTS`] that the step does not take.
const fn no_step(index: usize, name: &'static str, params: &'static [Param], ret: Ret) -> Slot {
    Slot {
        index,
        name,
        params,
        ret,
        step: false,
    }
}

use Param::{
    App, Bool, Bools, Count, Double, Doubles, Int, Label, Matrices, Matrix, Nodes, OutBool, OutDoubles, OutInt,
    OutList, OutNode, OutPointer, OutTrans, Path, Points, Vector,
};
use Ret::{Byte, Long, Pointer, Text, Void};

/// The slots of `DCM2_profile_itf_impl` (the virtual table 0xd98670), from the mangled names of their methods. The
/// results come from the code of each method: a `double` in `xmm0`, a pointer, a count or an enum value, or the low
/// byte of a status.
pub const SLOTS: [Slot; 225] = [
    no_step(0, "~DCM2_profile_itf_impl", &[], Void),
    no_step(1, "~DCM2_profile_itf_impl (deleting)", &[], Void),
    no_step(2, "register_profile_manager", &[App], Byte),
    slot(3, "enquire_context_pointer", &[OutPointer], Byte),
    slot(4, "enquire_resolutions", &[OutDoubles(1), OutDoubles(1)], Byte),
    slot(5, "enquire_journaller", &[OutPointer], Byte),
    slot(6, "journal_by_name", &[Path("jou"), Int, Int], Byte),
    slot(7, "journal_by_ptr", &[Param::FileZeros, Int, Int], Byte),
    slot(8, "add_d", &[App, G, G, OutNode('d')], Byte),
    slot(9, "add_d", &[App, G, G, G, OutNode('d')], Byte),
    slot(10, "add_d", &[App, G, G, G, G, OutNode('d')], Byte),
    slot(11, "add_offset_d", &[App, Bool, OutNode('d')], Byte),
    slot(12, "set_rigidity", &[D, Bool], Byte),
    slot(13, "add_loop_length_d", &[App, OutNode('d')], Byte),
    slot(14, "add_loop_area_d", &[App, OutNode('d')], Byte),
    slot(15, "add_loop_centroid_d", &[App, G, OutNode('d')], Byte),
    slot(16, "get_loop_d_value", &[D, OutDoubles(1)], Byte),
    slot(17, "get_loop_d_value", &[App, OutDoubles(1)], Byte),
    slot(
        18,
        "update_loop_d_gnodes",
        &[D, Bool, Bool, Bool, Count, Bools, Nodes, Nodes, Nodes, Param::Apps],
        Byte,
    ),
    slot(19, "erase", &[D], Byte),
    slot(20, "update_application_pointer", &[D], Byte),
    slot(21, "add_e", &[App, OutNode('e')], Byte),
    slot(22, "add_g_to_e", &[E, G], Byte),
    slot(23, "erase", &[E], Byte),
    slot(24, "remove_application_bond", &[D], Byte),
    slot(25, "restore_application_bond", &[D], Byte),
    slot(26, "restore_all_application_bonds", &[], Byte),
    slot(27, "add_g", &[App, OutNode('g'), Bool], Byte),
    slot(28, "erase", &[G], Byte),
    slot(29, "frus_erased_node", &[G, App], Byte),
    slot(30, "set_application_pointer_g", &[G, App], Byte),
    slot(31, "register_geometry", &[G, App], Byte),
    slot(32, "set_point", &[G, Vector, Bool], Byte),
    slot(33, "set_line", &[G, Vector, Vector, Bool], Byte),
    slot(34, "set_circle", &[G, Vector, Double, Bool], Byte),
    slot(35, "set_ellipse", &[G, Vector, Vector, Double, Double, Bool], Byte),
    slot(36, "set_parametric", &[G, Bool], Byte),
    slot(37, "set_conic", &[G, Points], Byte),
    slot(38, "reset_position", &[G], Byte),
    slot(39, "vtk_frustum_mode", &[], Byte),
    slot(40, "evaluation_for_x2d", &[], Byte),
    slot(41, "inform_dcm_of_pgm_compute_start", &[TYPE, OutInt], Byte),
    slot(42, "inform_dcm_of_pgm_change_output", &[Bool], Byte),
    slot(43, "inform_dcm_of_pgm_compute_end", &[TYPE], Byte),
    slot(44, "dcm_journal_xmit", &[TYPE], Byte),
    slot(45, "prepare_dcm_for_rigid_repositioning_of_sets", &[], Byte),
    slot(46, "update_geometry_cache", &[TYPE], Byte),
    slot(47, "update_loop_parametric_cache", &[TYPE], Byte),
    slot(48, "all_splines_update", &[TYPE], Byte),
    slot(49, "all_conics_update", &[], Byte),
    slot(50, "update_dimension_cache", &[TYPE], Byte),
    slot(51, "cache_geometry_positions", &[Bool, Bool], Byte),
    slot(52, "update_equation_cache", &[TYPE], Byte),
    slot(
        53,
        "cache_drag_positions",
        &[Count, Nodes, Matrix, Doubles, DRAG, TYPE],
        Byte,
    ),
    slot(
        54,
        "cache_drag_positions",
        &[Count, Nodes, Matrices, Doubles, DRAG, TYPE],
        Byte,
    ),
    slot(
        55,
        "cache_drag_positions",
        &[Count, Nodes, Matrices, Doubles, Doubles, DRAG, TYPE],
        Byte,
    ),
    slot(
        56,
        "cache_drag_positions",
        &[Count, Nodes, Matrices, Doubles, TRANSFORMATIONS, DRAG, TYPE],
        Byte,
    ),
    slot(57, "add_drag_links", &[Count, Nodes, Nodes], Byte),
    slot(58, "fix_inverted_roots", &[], Byte),
    slot(59, "output_inversions", &[], Byte),
    slot(60, "flip_help_points_on_blend_arc", &[Bool, G, G, G], Ret::Int),
    slot(61, "set_starting_positions", &[TYPE, UNDO, Bool], Byte),
    slot(62, "set_starting_positions", &[TYPE, Bool], Byte),
    slot(63, "correct_for_undo_to_initial", &[], Byte),
    slot(64, "store_cached_non_regenerated_parametric_fvalues", &[], Byte),
    slot(
        65,
        "position_non_regenerated_parametrics_from_cached_fvalues",
        &[],
        Byte,
    ),
    slot(66, "update_geometry_positions_and_transforms", &[Bool], Byte),
    slot(67, "reset_geometry_transforms", &[], Byte),
    slot(68, "reset_output_statuses", &[], Byte),
    slot(69, "ensure_dcm_internal_bonds", &[], Byte),
    slot(
        70,
        "internal_evaluate",
        &[Count, Nodes, Int, Bool, Bool, OutInt, Bool, Bool, Int],
        Byte,
    ),
    slot(
        71,
        "internal_transform_and_evaluate",
        &[Int, OutInt, OutInt, Bool, Bool, Int],
        Byte,
    ),
    slot(
        72,
        "internal_move_and_evaluate",
        &[Int, Bool, OutInt, Bool, Bool, Int],
        Byte,
    ),
    slot(73, "are_external_constraints_satisfied", &[OutBool, Int], Byte),
    slot(74, "check_constraints_satisfied", &[Int], Byte),
    slot(75, "set_not_solved_cache_flags", &[], Byte),
    slot(76, "toggle_status_caches", &[], Byte),
    slot(77, "update_node_undo_statuses_from_internal_cache", &[], Byte),
    slot(78, "update_geom_transforms_from_internal_cache", &[Bool, Bool], Byte),
    slot(79, "update_hp_transforms_from_internal_cache", &[Bool, Bool], Byte),
    slot(80, "set_output_statuses", &[OutBool, OutInt], Byte),
    slot(81, "set_statuses", &[], Byte),
    slot(82, "correct_for_failing_bonds", &[], Byte),
    slot(83, "output_statuses_to_application", &[], Byte),
    slot(84, "output_transforms_to_application", &[], Byte),
    slot(85, "regenerate_parametrics_and_splines", &[], Byte),
    slot(86, "regenerate_loop_parametrics", &[], Byte),
    slot(87, "update_copy_parametrics", &[], Byte),
    slot(88, "restore_variable_dimensions", &[], Byte),
    slot(89, "activate_lock_bonds", &[], Byte),
    slot(90, "clean_up_lock_bonds", &[], Byte),
    slot(91, "update_moved_internal_parametrics", &[Count, Nodes, Matrices], Byte),
    slot(
        92,
        "apply_move_transforms",
        &[Count, Nodes, Matrices, Doubles, Doubles],
        Byte,
    ),
    slot(
        93,
        "check_move_transforms",
        &[Count, Nodes, Matrices, Doubles, Doubles, Bool, OutInt],
        Byte,
    ),
    slot(94, "needs_undo", &[UNDO, OutBool], Byte),
    slot(95, "internal_undo", &[UNDO], Byte),
    slot(96, "tidy_up", &[Bool], Byte),
    slot(97, "undo_geometry_and_help_point_positions", &[UNDO], Byte),
    slot(98, "has_undo_for_dynamic_set", &[G, OutBool], Byte),
    slot(99, "set_undo_for_dynamic", &[G, Bool, Bool], Byte),
    slot(100, "propagate_false_undo_for_dynamic_statuses", &[], Byte),
    slot(101, "apply_transforms", &[], Byte),
    slot(102, "set_apply_transforms", &[Int], Void),
    slot(103, "last_evaluation_type", &[], Ret::Int),
    slot(
        104,
        "set_last_evaluation_type",
        &[Param::Enum("DCM_evaluation_type")],
        Void,
    ),
    slot(105, "pgm_main_solving_loop_flag", &[], Byte),
    slot(106, "set_pgm_main_solving_loop_flag", &[Bool], Void),
    slot(107, "solved_cache", &[G], Byte),
    slot(108, "set_solved_cache", &[G, Bool], Void),
    slot(109, "store_temporary_node_statuses", &[], Byte),
    slot(110, "restore_temporary_node_statuses", &[], Byte),
    slot(111, "change_chirality", &[D, G, G], Byte),
    slot(112, "dynamically_update_roots", &[], Byte),
    slot(113, "set_bond_root", &[D, Bool], Byte),
    slot(114, "set_all_bond_roots", &[], Byte),
    slot(115, "set_constraint", &[D], Byte),
    slot(116, "get_high_level_value_from_app", &[D, OutDoubles(1)], Byte),
    slot(117, "can_update_rigid_offset_value", &[D, TYPE], Byte),
    slot(118, "convert_overdefined_to_not_consistent", &[], Byte),
    slot(119, "propagate_not_changed", &[G, Bool, Bool], Byte),
    slot(120, "propagate_not_changed_for_everything", &[Bool, Bool], Byte),
    slot(121, "update_cache", &[G], Void),
    slot(122, "set_status", &[D, Param::Enum("d_node_status")], Byte),
    slot(123, "set_fixed", &[Param::Node('p'), Bool], Byte),
    slot(124, "set_fixed", &[Param::Node('t'), Bool], Byte),
    slot(125, "set_fixed", &[G, Bool], Byte),
    slot(126, "reset_inversion_flag", &[G], Byte),
    slot(127, "set_help_parameter", &[D, G, Double], Byte),
    slot(128, "set_help_parameter", &[D, Int, Double], Byte),
    slot(129, "update_equivalent_bond_help_from_this", &[D], Byte),
    slot(130, "update_edge_help_points", &[G], Byte),
    slot(131, "d_identify", &[D], Ret::Int),
    slot(132, "d_external_status", &[D], Ret::Int),
    slot(133, "get_worst_internal_d_external_status", &[D], Ret::Int),
    // 0x80ebd0 writes only r12b (`setnz`) for a variable loop node, thus the 24 high bits of its `bool` are undefined.
    slot(134, "variable_dimension", &[D], Byte),
    slot(135, "d_internal_status", &[D], Ret::Int),
    slot(136, "d_has_good_solved_internal_status", &[D], Byte),
    // 0x811d90 forwards the `bool` of `DCM2_idim_sys_manager::satisfied` (0x817910) in eax: only al is defined.
    slot(137, "d_satisfied", &[D], Byte),
    slot(138, "help_parameter", &[G, D], Ret::Double),
    slot(139, "pgm_pointer", &[D], Pointer),
    slot(140, "g_identify", &[G], Ret::Int),
    slot(141, "g_external_status", &[G], Ret::Int),
    slot(142, "g_internal_status", &[G], Ret::Int),
    slot(143, "g_has_good_solved_internal_status", &[G], Byte),
    slot(144, "is_fixed", &[G], Byte),
    slot(145, "is_in_set", &[G], Byte),
    slot(146, "is_copy", &[G], Byte),
    slot(147, "has_application_bonds_onto", &[G], Byte),
    slot(148, "pgm_pointer", &[G], Pointer),
    slot(149, "extended", &[G], Byte),
    slot(150, "share_offset_tree", &[G, G], Byte),
    slot(151, "create_t_nodes", &[], Byte),
    slot(152, "use_t_nodes", &[], Byte),
    slot(153, "is_fixed", &[Param::Node('p')], Byte),
    slot(154, "is_fixed", &[Param::Node('t')], Byte),
    slot(155, "get_solved_value", &[Param::Node('r')], Ret::Double),
    slot(156, "list_g_nodes", &[Int, OutList, OutList], Ret::Int),
    slot(157, "get_d_of_g", &[G, Int, OutList, OutList], Ret::Int),
    slot(158, "get_r_of_g", &[G, Int, OutList], Ret::Int),
    slot(159, "get_g_of_d", &[D, Int, OutList, OutList], Ret::Int),
    slot(160, "get_v_of_d", &[D, OutPointer], Ret::Int),
    slot(161, "is_onto", &[D, G, Bool], Byte),
    slot(162, "is_onto", &[Param::Enum("DCM_d_type"), G], Byte),
    slot(163, "get_p_node", &[D, G, Bool, Bool], Pointer),
    slot(164, "get_t_node", &[D, G, Bool, Bool], Pointer),
    slot(165, "has_interpolation_help_parameter", &[G, D, OutDoubles(1)], Byte),
    slot(166, "has_interpolation_help_parameters", &[G, D, OutDoubles(2)], Byte),
    slot(167, "has_interpolation_help_point", &[G, D, OutDoubles(2)], Byte),
    slot(168, "update_extensions", &[G], Ret::Int),
    slot(
        169,
        "parametric_extension_evaluator",
        &[
            G,
            Double,
            Param::Enum("DCM_para_ext_end"),
            Param::Enum("DCM_para_ext_type"),
            OutDoubles(2),
            OutDoubles(2),
            OutDoubles(2),
        ],
        Ret::Int,
    ),
    slot(
        170,
        "parametric_extension_data",
        &[OutInt, OutInt, OutInt, G, Param::Enum("DCM_para_ext_end")],
        Ret::Int,
    ),
    slot(
        171,
        "parametric_extension_parameters",
        &[OutDoubles(1), OutDoubles(1), G, Param::Enum("DCM_para_ext_end")],
        Void,
    ),
    slot(172, "point_point", &[OutDoubles(2), G], Void),
    slot(173, "line_point", &[OutDoubles(2), G], Void),
    slot(174, "line_direction", &[OutDoubles(2), G], Void),
    slot(175, "circle_centre", &[OutDoubles(2), G], Void),
    slot(176, "circle_radius", &[G], Ret::Double),
    slot(177, "ellipse_centre", &[OutDoubles(2), G], Void),
    slot(178, "ellipse_direction", &[OutDoubles(2), G], Void),
    slot(179, "ellipse_major_radius", &[G], Ret::Double),
    slot(180, "ellipse_minor_radius", &[G], Ret::Double),
    slot(181, "parametric_limits", &[OutDoubles(1), OutDoubles(1), G], Byte),
    slot(182, "parametric_accuracy", &[G, OutDoubles(1)], Byte),
    slot(183, "parametric_is_periodic", &[G], Byte),
    slot(184, "parametric_is_regenerated", &[G], Byte),
    slot(185, "parametric_period", &[G], Ret::Double),
    slot(186, "parametric_direction", &[OutDoubles(2), G], Void),
    slot(
        187,
        "parametric_evaluator",
        &[OutDoubles(2), OutDoubles(2), OutDoubles(2), G, Double, Bool],
        Void,
    ),
    slot(188, "parametric_3rd_deriv", &[OutDoubles(2), G, Double], Void),
    slot(189, "parametric_n_discons", &[G], Ret::Int),
    slot(
        190,
        "parametric_discon_data",
        &[
            // The parameter t: one `double` (0x817240 writes `*a1`).
            OutDoubles(1),
            OutDoubles(2),
            OutDoubles(2),
            OutDoubles(2),
            G,
            Int,
            Param::Enum("DCM_discontinuity_side"),
        ],
        Void,
    ),
    slot(191, "bs2_curve", &[G, OutPointer, OutBool, OutDoubles(9)], Void),
    slot(192, "cc_curve", &[G, OutPointer, OutDoubles(9)], Void),
    slot(193, "offset_distance", &[G], Ret::Double),
    slot(194, "root_base_curve", &[G], Pointer),
    slot(195, "transform", &[OutTrans, G], Void),
    slot(196, "copy_transform", &[OutTrans, G], Byte),
    slot(197, "recompute_equal_size_values", &[], Byte),
    slot(198, "reset", &[], Void),
    slot(199, "tag", &[D], Ret::Int),
    slot(200, "tag", &[D], Ret::Int),
    slot(201, "tag", &[D], Ret::Int),
    slot(202, "tag", &[D], Ret::Int),
    slot(203, "tag", &[D], Ret::Int),
    slot(204, "debug_xmit", &[Path("xmt"), Int, Bool, Bool, Bool], Byte),
    no_step(205, "transmit_tag", &[Param::Node('n')], Ret::Int),
    no_step(206, "geometry_data_transmit_tag", &[Param::Node('n')], Ret::Int),
    no_step(207, "replace_transmit_tag", &[Param::Node('n'), Int], Ret::Int),
    slot(208, "xmit_into_journal", &[Int], Byte),
    slot(209, "user_abort", &[Bool, OutBool], Byte),
    slot(210, "current_version_greater_than", &[Int, Int, Int], Byte),
    slot(211, "start_geometry_positioning", &[Path("pos"), Int], Byte),
    slot(212, "position_all_gnodes_in_application", &[], Byte),
    slot(213, "end_geometry_positioning", &[], Byte),
    // 0x813880 ends with a jump to `DCM2_solve_statuses::reset` (void): al holds pointer bits.
    slot(214, "unlock_dcm_solve_statuses", &[], Void),
    slot(215, "unlock_idim_sys_solve_statuses", &[], Void),
    slot(216, "lock_idim_sys_solve_statuses", &[], Void),
    slot(217, "lock_dcm_solve_statuses", &[], Void),
    slot(218, "set_entry_function", &[Label], Void),
    slot(219, "entry_function", &[], Text),
    slot(220, "printf_signatures", &[], Byte),
    // 0x813950 jumps to `DCM2_idim_sys_manager::output_signatures_and_checksums` (void).
    slot(221, "output_signatures_and_checksums", &[], Void),
    slot(
        222,
        "output_signatures_and_checksums_drag",
        &[Count, Nodes, Matrices, Doubles, TRANSFORMATIONS],
        Long,
    ),
    slot(223, "full_evaluation_required", &[TYPE], Byte),
    slot(224, "reset_drag_and_move_arrays", &[], Void),
];

/// Return the row of a slot, or `None` for an index of no slot.
#[must_use]
pub fn find(slot: usize) -> Option<&'static Slot> {
    SLOTS.get(slot)
}

/// Return the name of a slot in the log: `itf.K name`.
#[must_use]
pub fn call_name(slot: &Slot) -> String {
    format!("itf.{} {}", slot.index, slot.name)
}

/// The kinds of the nodes of the model that a node parameter with the letter `letter` accepts. A node that a step
/// `pgm` adds gets the id of a node of the model of the same kind: a g node of a geometry, a d node of a dimension or a
/// loop, and an e node of an equation.
fn accepts(letter: char, node: &Node) -> bool {
    match node {
        Node::Geometry(_) | Node::Pattern(_) => matches!(letter, 'g' | 'n'),
        Node::Dimension(_) => matches!(letter, 'd' | 'r' | 'n'),
        Node::Variable(_) => letter == 'n',
        Node::Parameter(_) => matches!(letter, 'p' | 'n'),
        Node::Equation(_) => matches!(letter, 'e' | 'n'),
        Node::Term(_) => false,
    }
}

/// Make sure that a step `pgm` names a slot that the step takes, and that its arguments agree with the parameters of
/// the slot. O(n) in the arguments and the ids.
///
/// # Errors
///
/// If the slot is not in the table or the step does not take it, or an argument does not agree with its parameter.
pub fn validate(index: usize, args: &[Arg], model: &Model) -> Result<(), crate::loader::Error> {
    use crate::loader::Error;
    let slot = find(index).filter(|slot| slot.step).ok_or_else(|| {
        Error::new(format!(
            "the step pgm names the slot {index}, which the step does not take. Give a slot from 3 to 224, but not 205, \
             206, or 207"
        ))
    })?;
    let inputs: Vec<Param> = slot
        .params
        .iter()
        .copied()
        .filter(|param| param.takes_argument())
        .collect();
    if inputs.len() != args.len() {
        return Err(Error::new(format!(
            "the step pgm of the slot {index} ({}) has {} arguments, but the slot takes {}: {inputs:?}",
            slot.name,
            args.len(),
            inputs.len()
        )));
    }
    let node = |id: u32, letter: char| -> Result<(), Error> {
        match model.node(id) {
            Some(node) if accepts(letter, node) => Ok(()),
            _ => Err(Error::new(format!(
                "the step pgm of the slot {index} gives the node {id}, which is not a node of the kind {letter} in the \
                 scenario"
            ))),
        }
    };
    let mut counted: Option<usize> = None;
    for (position, (param, arg)) in inputs.iter().zip(args).enumerate() {
        let agrees = match (param, arg) {
            (Param::Node(_), Arg::Null) | (Bool | Int | Param::Enum(_), Arg::Int(_)) => true,
            (Double, Arg::F64(_) | Arg::Int(_)) => true,
            (Param::Node(letter), Arg::Node(id)) => node(*id, *letter).map(|()| true)?,
            (App, Arg::App(id)) => model.node(*id).is_some(),
            (Param::Enum(name), Arg::Enum(value)) => value.resolve_int(name).map(|_| true)?,
            (Nodes, Arg::Nodes(ids)) => {
                ids.iter().filter(|id| **id != 0).try_for_each(|id| node(*id, 'g'))?;
                true
            }
            (Param::Enums(name), Arg::Enums(values)) => {
                values
                    .iter()
                    .try_for_each(|value| value.resolve_int(name).map(|_| ()))?;
                true
            }
            (Vector, Arg::Doubles(values)) => values.len() == 2,
            (Points, Arg::Doubles(values)) => values.len() % 2 == 0,
            (Bools, Arg::Bools(_)) | (Param::Apps, Arg::Apps(_)) => true,
            (Doubles, Arg::Doubles(_)) | (Matrix, Arg::Matrix(_)) | (Matrices, Arg::Matrices(_)) => true,
            _ => false,
        };
        if !agrees {
            return Err(Error::new(format!(
                "the argument {position} of the step pgm of the slot {index} is {arg:?}, but the parameter is {param:?}"
            )));
        }
        if matches!(param, Int)
            && let Arg::Int(count) = arg
        {
            counted = usize::try_from(*count).ok();
        }
    }
    if slot.params.contains(&OutList) && counted.is_none_or(|count| count > LIST_BUFFER) {
        return Err(Error::new(format!(
            "the step pgm of the slot {index} gives the count {counted:?} of an output list. Give {LIST_BUFFER} or less"
        )));
    }
    let counts = slot.params.iter().filter(|param| **param == Count).count();
    if counts > 0 {
        let lengths: Vec<usize> = args.iter().filter_map(Arg::list_length).collect();
        let first = lengths.first().copied().unwrap_or(0);
        let list_params = slot
            .params
            .iter()
            .filter(|param| matches!(param, Nodes | Bools | Param::Apps | Matrices | Param::Enums(_)))
            .count();
        let counted_lists: Vec<usize> = inputs
            .iter()
            .zip(args)
            .filter(|(param, _)| matches!(param, Nodes | Bools | Param::Apps | Matrices | Param::Enums(_)))
            .filter_map(|(_, arg)| arg.list_length())
            .collect();
        if counted_lists.len() != list_params || counted_lists.iter().any(|length| *length != first) {
            return Err(Error::new(format!(
                "the step pgm of the slot {index} gives lists of the lengths {counted_lists:?}. Give each list of the \
                 count the same length"
            )));
        }
    }
    Ok(())
}

/// One word of a call: an integer word (a pointer, an `int`, or a `bool`) or a `double`.
#[derive(Clone, Copy, Debug)]
pub enum Word {
    /// An integer word in a general register or on the stack
    I(u64),
    /// A `double` in a vector register
    D(f64),
}

/// One output buffer of a call of a slot.
#[derive(Debug)]
enum Output {
    /// A node of the letter, which gets the id
    Node(char, u32, Box<*mut c_void>),
    /// An `int`
    Int(Box<i32>),
    /// A C++ `bool`: the byte holds 7 at the start
    Bool(Box<u8>),
    /// Doubles with [`crate::calls::GUARD`] more
    Doubles(Vec<f64>, usize),
    /// A pointer
    Pointer(Box<*mut c_void>),
    /// A list of [`LIST_BUFFER`] pointers
    List(Vec<*mut c_void>),
    /// A `D3U_trans2`
    Trans(Vec<f64>),
}

/// The buffers of the inputs. The words point into them.
#[derive(Debug)]
#[expect(
    dead_code,
    reason = "the buffers own the memory that the words point to, and only the original reads it"
)]
enum Buffer {
    /// Pointers
    Pointers(Vec<*mut c_void>),
    /// Doubles
    Doubles(Vec<f64>),
    /// C `int` values
    Ints(Vec<i32>),
    /// Bytes, for C++ `bool` values, a `DCM2_file`, and texts
    Bytes(Vec<u8>),
}

/// The arguments of one call of a slot: the words, the log values of the inputs, and the buffers.
#[derive(Debug)]
pub struct Prepared {
    /// The words after `this`, in the C++ order
    words: Vec<Word>,
    /// The log values of the inputs and the counts, in the sequence of the parameters
    pub inputs: Vec<Value>,
    /// The input buffers
    buffers: Vec<Buffer>,
    /// The output buffers
    outputs: Vec<Output>,
}

/// The double that each output buffer of doubles holds at the start.
const DOUBLE_SENTINEL: f64 = OUT_SENTINEL as f64;

/// Make the arguments of a call of `slot` with the arguments `args` of a valid step (refer to [`validate`]).
/// `node(id, letter)` gives the node pointer of a scenario id, `value(pointer)` gives the log value of a pointer, and
/// `path(extension)` gives a new file of the run. O(n) in the arguments and the list entries.
///
/// # Errors
///
/// If `node` or `path` gives an error, or an enum value has no member. The error is the cause for the log.
pub fn prepare(
    slot: &Slot,
    args: &[Arg],
    node: &mut dyn FnMut(u32, char) -> Result<*mut c_void, String>,
    value: &mut dyn FnMut(*const c_void) -> Value,
    path: &mut dyn FnMut(&str) -> Result<CString, String>,
) -> Result<Prepared, String> {
    let mut prepared = Prepared {
        words: Vec::with_capacity(slot.params.len()),
        inputs: Vec::new(),
        buffers: Vec::new(),
        outputs: Vec::new(),
    };
    let mut next = args.iter().peekable();
    let mut app: Option<u32> = None;
    for param in slot.params {
        match param {
            Count => {
                let count = next.peek().and_then(|arg| arg.list_length()).unwrap_or(0);
                let count = i32::try_from(count).map_err(|_| format!("the list of {count} entries is too long"))?;
                prepared.int(i64::from(count));
            }
            Path(extension) => {
                let text = path(extension)?;
                let bytes = text.into_bytes_with_nul();
                prepared.bytes(bytes);
                prepared.inputs.push(Value::Text((*extension).to_owned()));
            }
            Label => {
                let bytes = CString::new(LABEL)
                    .map_err(|error| error.to_string())?
                    .into_bytes_with_nul();
                prepared.bytes(bytes);
                prepared.inputs.push(Value::Text(LABEL.to_owned()));
            }
            Param::FileZeros => prepared.bytes(vec![0; FILE_BYTES]),
            OutNode(letter) => {
                let id = app
                    .ok_or_else(|| format!("the slot {} has an output node with no application pointer", slot.index))?;
                let mut out = Box::new(std::ptr::null_mut::<c_void>());
                prepared.words.push(Word::I((&raw mut *out).expose_provenance() as u64));
                prepared.outputs.push(Output::Node(*letter, id, out));
            }
            OutInt => {
                let mut out = Box::new(OUT_SENTINEL);
                prepared.words.push(Word::I((&raw mut *out).expose_provenance() as u64));
                prepared.outputs.push(Output::Int(out));
            }
            OutBool => {
                let mut out = Box::new(7_u8);
                prepared.words.push(Word::I((&raw mut *out).expose_provenance() as u64));
                prepared.outputs.push(Output::Bool(out));
            }
            OutDoubles(count) => {
                let mut values = vec![DOUBLE_SENTINEL; count + crate::calls::GUARD];
                prepared
                    .words
                    .push(Word::I(values.as_mut_ptr().expose_provenance() as u64));
                prepared.outputs.push(Output::Doubles(values, *count));
            }
            OutPointer => {
                let mut out = Box::new(std::ptr::null_mut::<c_void>());
                prepared.words.push(Word::I((&raw mut *out).expose_provenance() as u64));
                prepared.outputs.push(Output::Pointer(out));
            }
            OutList => {
                let mut list = vec![std::ptr::null_mut::<c_void>(); LIST_BUFFER];
                prepared
                    .words
                    .push(Word::I(list.as_mut_ptr().expose_provenance() as u64));
                prepared.outputs.push(Output::List(list));
            }
            OutTrans => {
                let mut values = vec![0.0; TRANS_BYTES / 8];
                prepared
                    .words
                    .push(Word::I(values.as_mut_ptr().expose_provenance() as u64));
                prepared.outputs.push(Output::Trans(values));
            }
            _ => {
                let arg = next
                    .next()
                    .ok_or_else(|| format!("the slot {} has too few arguments", slot.index))?;
                if let (App, Arg::App(id)) = (param, arg) {
                    app = Some(*id);
                }
                prepared.input(*param, arg, node, value)?;
            }
        }
    }
    Ok(prepared)
}

impl Prepared {
    /// Add an integer word and its log value.
    fn int(&mut self, number: i64) {
        // The callee reads only the low 32 bits of an `int`, thus the sign extension is correct.
        self.words.push(Word::I(number as u64));
        self.inputs.push(Value::Int(number));
    }

    /// Add a buffer of bytes as an input buffer and its word.
    fn bytes(&mut self, mut bytes: Vec<u8>) {
        self.words.push(Word::I(bytes.as_mut_ptr().expose_provenance() as u64));
        self.buffers.push(Buffer::Bytes(bytes));
    }

    /// Add an array of pointers as a buffer and its word. An empty array gives a null pointer.
    fn pointers(&mut self, mut pointers: Vec<*mut c_void>) {
        let word = if pointers.is_empty() {
            0
        } else {
            pointers.as_mut_ptr().expose_provenance() as u64
        };
        self.words.push(Word::I(word));
        self.buffers.push(Buffer::Pointers(pointers));
    }

    /// Add an array of doubles as a buffer and its word. An empty array gives a null pointer.
    fn doubles(&mut self, mut values: Vec<f64>) {
        let word = if values.is_empty() {
            0
        } else {
            values.as_mut_ptr().expose_provenance() as u64
        };
        self.words.push(Word::I(word));
        self.buffers.push(Buffer::Doubles(values));
    }

    /// Add the word and the log value of one input.
    fn input(
        &mut self,
        param: Param,
        arg: &Arg,
        node: &mut dyn FnMut(u32, char) -> Result<*mut c_void, String>,
        value: &mut dyn FnMut(*const c_void) -> Value,
    ) -> Result<(), String> {
        let enum_value = |name: &str, item: &EnumValue| item.resolve_int(name).map_err(|error| error.to_string());
        match (param, arg) {
            (Param::Node(_), Arg::Null) => {
                self.words.push(Word::I(0));
                self.inputs.push(Value::Null);
            }
            (Param::Node(letter), Arg::Node(id)) => {
                let pointer = node(*id, letter)?;
                self.words.push(Word::I(pointer.expose_provenance() as u64));
                self.inputs.push(value(pointer));
            }
            (App, Arg::App(id)) => {
                self.words.push(Word::I(app_pointer(*id).expose_provenance() as u64));
                self.inputs.push(Value::App(*id));
            }
            (Bool | Int | Param::Enum(_), Arg::Int(number)) => self.int(i64::from(*number)),
            (Param::Enum(name), Arg::Enum(item)) => self.int(i64::from(enum_value(name, item)?)),
            (Double, Arg::F64(number)) => self.double(*number),
            (Double, Arg::Int(number)) => self.double(f64::from(*number)),
            (Vector | Points | Doubles, Arg::Doubles(values)) => {
                self.inputs.push(Value::doubles(values));
                self.doubles(values.clone());
            }
            (Nodes, Arg::Nodes(ids)) => {
                let mut pointers = Vec::with_capacity(ids.len());
                for id in ids {
                    let pointer = if *id == 0 {
                        std::ptr::null_mut()
                    } else {
                        node(*id, 'g')?
                    };
                    self.inputs.push(value(pointer));
                    pointers.push(pointer);
                }
                self.pointers(pointers);
            }
            (Param::Apps, Arg::Apps(ids)) => {
                self.inputs.extend(ids.iter().map(|id| Value::App(*id)));
                self.pointers(ids.iter().map(|id| app_pointer(*id)).collect());
            }
            (Bools, Arg::Bools(flags)) => {
                self.inputs
                    .extend(flags.iter().map(|flag| Value::Int(i64::from(*flag))));
                let bytes: Vec<u8> = flags.iter().map(|flag| u8::from(*flag)).collect();
                if bytes.is_empty() {
                    self.words.push(Word::I(0));
                } else {
                    self.bytes(bytes);
                }
            }
            (Matrix, Arg::Matrix(matrix)) => {
                let values = matrix.as_flattened().to_vec();
                self.inputs.push(Value::doubles(&values));
                self.doubles(values);
            }
            (Matrices, Arg::Matrices(matrices)) => {
                let mut values = matrices.as_flattened().as_flattened().to_vec();
                self.inputs.push(Value::doubles(&values));
                // Each pointer points to the first row of one transform. The values do not move, because the vector
                // goes into the buffers with no change.
                let pointers = values
                    .chunks_exact_mut(9)
                    .map(|chunk| chunk.as_mut_ptr().cast())
                    .collect();
                self.buffers.push(Buffer::Doubles(values));
                self.pointers(pointers);
            }
            (Param::Enums(name), Arg::Enums(items)) => {
                let mut numbers = Vec::with_capacity(items.len());
                for item in items {
                    let number = enum_value(name, item)?;
                    self.inputs.push(Value::Int(number.into()));
                    numbers.push(number);
                }
                let word = if numbers.is_empty() {
                    0
                } else {
                    numbers.as_mut_ptr().expose_provenance() as u64
                };
                self.words.push(Word::I(word));
                self.buffers.push(Buffer::Ints(numbers));
            }
            _ => {
                return Err(format!(
                    "the argument {arg:?} does not agree with the parameter {param:?}"
                ));
            }
        }
        Ok(())
    }

    /// Add the word and the log value of a `double`.
    fn double(&mut self, number: f64) {
        self.words.push(Word::D(number));
        self.inputs.push(Value::F64(number.into()));
    }

    /// Return the words after `this`, in the C++ order.
    #[must_use]
    pub fn words(&self) -> &[Word] {
        &self.words
    }

    /// Return the nodes of the outputs: the letter, the id, and the node, for each output node in sequence.
    #[must_use]
    pub fn nodes(&self) -> Vec<(char, u32, *mut c_void)> {
        self.outputs
            .iter()
            .filter_map(|output| match output {
                Output::Node(letter, id, node) => Some((*letter, *id, **node)),
                _ => None,
            })
            .collect()
    }

    /// Return the log values of the outputs, in the sequence of the parameters. `value(pointer)` gives the log value of
    /// a pointer.
    ///
    /// # Errors
    ///
    /// If the call wrote an entry of the guard of an output of doubles, or after the 7 doubles of a `D3U_trans2`.
    pub fn outputs(&self, value: &mut dyn FnMut(*const c_void) -> Value) -> Result<Vec<Value>, String> {
        let mut out = Vec::with_capacity(self.outputs.len());
        for output in &self.outputs {
            match output {
                Output::Node(_, _, node) | Output::Pointer(node) => out.push(value(**node)),
                Output::Int(number) => out.push(Value::Int((**number).into())),
                Output::Bool(byte) => out.push(Value::Int((**byte).into())),
                Output::Doubles(values, count) => {
                    if values[*count..]
                        .iter()
                        .any(|v| v.to_bits() != DOUBLE_SENTINEL.to_bits())
                    {
                        return Err(format!(
                            "the slot wrote more than {count} doubles. Give the output a larger size in \
                             dcm_oracle::pgm::SLOTS"
                        ));
                    }
                    out.push(Value::doubles(&values[..*count]));
                }
                Output::List(list) => out.extend(list.iter().map(|pointer| value(pointer.cast_const()))),
                Output::Trans(values) => {
                    if values[TRANS_VALUES..].iter().any(|v| v.to_bits() != 0) {
                        return Err("the slot wrote more than the 7 doubles of a D3U_trans2".to_owned());
                    }
                    out.push(Value::doubles(&values[..TRANS_VALUES]));
                }
            }
        }
        Ok(out)
    }
}

/// The generic signature of a slot with an integer result: six integer words in registers, eight doubles in the vector
/// registers, and eight integer words on the stack. Refer to the module documentation.
type IntSlot = unsafe extern "C" fn(
    u64,
    u64,
    u64,
    u64,
    u64,
    u64,
    f64,
    f64,
    f64,
    f64,
    f64,
    f64,
    f64,
    f64,
    u64,
    u64,
    u64,
    u64,
    u64,
    u64,
    u64,
    u64,
) -> u64;

/// The generic signature of a slot with a `double` result. Refer to [`IntSlot`].
type DoubleSlot = unsafe extern "C" fn(
    u64,
    u64,
    u64,
    u64,
    u64,
    u64,
    f64,
    f64,
    f64,
    f64,
    f64,
    f64,
    f64,
    f64,
    u64,
    u64,
    u64,
    u64,
    u64,
    u64,
    u64,
    u64,
) -> f64;

/// The number of integer words of the generic signature, with `this`.
const INTEGER_WORDS: usize = 14;

/// The number of doubles of the generic signature.
const DOUBLE_WORDS: usize = 8;

/// The result of a call of a slot: the integer register and the vector register.
#[derive(Clone, Copy, Debug)]
pub enum Returned {
    /// The value of `rax`
    Integer(u64),
    /// The value of `xmm0`
    Double(f64),
}

/// Return the address of the slot `index` of the C++ object `object`.
///
/// # Safety
///
/// `object` must be a live C++ object whose virtual table has more than `index` slots.
#[must_use]
pub unsafe fn slot_address(object: *mut c_void, index: usize) -> *const c_void {
    // SAFETY: the caller guarantees an object with a virtual table of more than `index` slots.
    unsafe { *(*object.cast::<*const *const c_void>()).add(index) }
}

/// Call the slot `index` of the C++ object `this` with the words, through the generic signature. `double` tells if
/// the result is a `double`. `None` if the words do not fit in the generic signature.
///
/// # Safety
///
/// `this` must be a live object whose virtual table has the slot, and the words must be correct arguments of it.
pub unsafe fn invoke(this: *mut c_void, index: usize, words: &[Word], double: bool) -> Option<Returned> {
    let mut integers = vec![this.expose_provenance() as u64];
    let mut doubles = Vec::new();
    for word in words {
        match word {
            Word::I(value) => integers.push(*value),
            Word::D(value) => doubles.push(*value),
        }
    }
    if integers.len() > INTEGER_WORDS || doubles.len() > DOUBLE_WORDS {
        return None;
    }
    integers.resize(INTEGER_WORDS, 0);
    doubles.resize(DOUBLE_WORDS, 0.0);
    let i = &integers;
    let d = &doubles;
    // SAFETY: the caller guarantees the object and the slot. The generic signature puts the words where the System V
    // ABI puts the words of the real signature (refer to the module documentation).
    unsafe {
        let address = slot_address(this, index);
        if double {
            let f = std::mem::transmute::<*const c_void, DoubleSlot>(address);
            Some(Returned::Double(f(
                i[0], i[1], i[2], i[3], i[4], i[5], d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7], i[6], i[7], i[8],
                i[9], i[10], i[11], i[12], i[13],
            )))
        } else {
            let f = std::mem::transmute::<*const c_void, IntSlot>(address);
            Some(Returned::Integer(f(
                i[0], i[1], i[2], i[3], i[4], i[5], d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7], i[6], i[7], i[8],
                i[9], i[10], i[11], i[12], i[13],
            )))
        }
    }
}

/// Return the log value of the result of a slot, or `None` for no value. `value(pointer)` gives the log value of a
/// pointer.
///
/// # Safety
///
/// For [`Ret::Text`], the result must be null or point to a zero-terminated text.
#[must_use]
pub unsafe fn returned_value(
    ret: Ret,
    returned: Returned,
    value: &mut dyn FnMut(*const c_void) -> Value,
) -> Option<Value> {
    match (ret, returned) {
        (Ret::Void, _) => None,
        (Ret::Double, Returned::Double(number)) => Some(Value::F64(number.into())),
        (Ret::Byte, Returned::Integer(word)) => Some(Value::Int((word & 0xff) as i64)),
        (Ret::Int, Returned::Integer(word)) => Some(Value::Int(i64::from(word as u32 as i32))),
        (Ret::Long, Returned::Integer(word)) => Some(Value::Int(word as i64)),
        (Ret::Pointer, Returned::Integer(word)) => Some(value(std::ptr::without_provenance(word as usize))),
        (Ret::Text, Returned::Integer(word)) => {
            let pointer = std::ptr::with_exposed_provenance::<c_char>(word as usize);
            if pointer.is_null() {
                Some(Value::Null)
            } else {
                // SAFETY: the caller guarantees a zero-terminated text.
                Some(Value::Text(
                    unsafe { std::ffi::CStr::from_ptr(pointer) }
                        .to_string_lossy()
                        .into_owned(),
                ))
            }
        }
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_slots_are_in_sequence_and_their_words_fit_the_generic_signature() {
        for (index, slot) in SLOTS.iter().enumerate() {
            assert_eq!(slot.index, index, "{}", slot.name);
            let integers = 1 + slot.params.iter().filter(|param| **param != Double).count();
            let doubles = slot.params.iter().filter(|param| **param == Double).count();
            assert!(integers <= INTEGER_WORDS && doubles <= DOUBLE_WORDS, "{}", slot.name);
            let counts = slot.params.iter().filter(|param| **param == Count).count();
            assert!(counts <= 1, "{}", slot.name);
        }
        let excluded: Vec<usize> = SLOTS.iter().filter(|slot| !slot.step).map(|slot| slot.index).collect();
        assert_eq!(excluded, [0, 1, 2, 205, 206, 207]);
    }

    #[test]
    fn a_step_must_give_the_arguments_of_its_slot() {
        let text = r#"{ "name": "p", "geometry": [ { "id": 1, "point": [0.0, 0.0] }, { "id": 2, "point": [1.0, 0.0] },
            { "id": 3, "line": { "point": [0.0, 0.0], "direction": [1.0, 0.0] } } ],
            "loops": [ { "id": 9, "type": "length", "value": 2.0,
              "edges": [ { "curve": 3, "start": 1, "end": 2, "sense": true, "coedge": 100 } ] } ],
            "steps": [] }"#;
        let scenario = crate::Scenario::from_json(text).unwrap();
        let model = Model::from_scenario(&scenario).unwrap();
        assert!(model.is_loop(9) && !model.is_loop(3));
        assert!(validate(13, &[Arg::App(9)], &model).is_ok());
        assert!(validate(13, &[], &model).is_err());
        assert!(validate(205, &[Arg::Node(1)], &model).is_err());
        let update = [
            Arg::Node(9),
            Arg::Int(1),
            Arg::Int(0),
            Arg::Int(0),
            Arg::Bools(vec![true]),
            Arg::Nodes(vec![1]),
            Arg::Nodes(vec![2]),
            Arg::Nodes(vec![3]),
            Arg::Apps(vec![100]),
        ];
        assert!(validate(18, &update, &model).is_ok());
        let mut short = update.clone();
        short[7] = Arg::Nodes(vec![3, 3]);
        assert!(validate(18, &short, &model).is_err());
        assert!(validate(156, &[Arg::Int(17)], &model).is_err());
        assert!(validate(156, &[Arg::Int(16)], &model).is_ok());
    }
}
