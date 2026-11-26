//! The operations of one dimension system.
//!
//! Each method of [`DimensionSystem`] agrees with one method of the C++ class
//! `dimension_system`. The Rust name is the journal name of the C++ wrapper without the prefix
//! `DCM_`. The journal name is the text that the wrapper writes for the call. It is different
//! for each overload, thus it gives one Rust name for each C++ symbol.
//!
//! Each C++ wrapper in `dim_sys.cpp` does the same steps around one method of
//! `DCM2_idim_sys_manager`:
//!
//! 1. It sets `DCM_application_pointer` to the application pointer of the system, and it sets the
//!    previous value again at the end (`DCM2_app_ptr_handler` at 0x697fe0 and 0x698000).
//! 2. It writes the arguments to the journal, if a journal is open.
//! 3. It calls the manager.
//! 4. It writes the arguments and the result to the journal.
//!
//! The wrappers have no `catch` handler (`dcu2d_tryblks.json` gives only cleanup handlers for
//! `dim_sys.cpp`). Thus the original reports a failure only with a null node or a status.

use dcm_types::enums::{
    self, BehaviourVersionResult, DNodeStatus, EvaluationType, GNodeStatus, SetOptionReturn, SolvingMode, UndoMode,
};
use dcm_types::ffi::DCM_version_info;
use dcm_types::handles::{DNode, GNode};

/// The only behaviour version that version 78.3.0 accepts.
///
/// The static constructor of `globals.cpp` at 0x257430 writes `DCM2_version(78, 3, 0)` into
/// `DCM2_SUPPORTED_VERSIONS` at 0xe32c90. `DCM2_manager_globals::DCM2_manager_globals` at
/// 0x5a6ba0 makes a version set with one item from it.
pub const SUPPORTED_BEHAVIOUR_VERSION: DCM_version_info = DCM_version_info {
    major: 78,
    minor: 3,
    patch: 0,
};

/// The operations of one dimension system that the first solves and COMSOL 6.4 need.
///
/// The first solves use points, lines, and circles with distance constraints. The application
/// gives the geometry and the constraint values through the frustum callbacks, not through these
/// methods.
///
/// COMSOL 6.4 imports 32 method names (50 symbols). This trait has the subset for the first
/// solves. These COMSOL methods are not in the trait yet: `add_copy_g`, `add_d` with a p node
/// pair (`DCM_add_dp`), `add_e`, `add_g_to_e`, `add_p_to_e`, `add_v_to_e`, `add_pattern`,
/// `add_pattern_2d`, `add_relative_transform`, `add_r`, `add_spline_g`, `add_v` with a d node or
/// an r node, `constraint_balance`, `dynamic_evaluate`, the `erase`, `status`, and `fix`
/// overloads for the other node kinds, `help_parameter`, `help_parameters`, `parameter_node`,
/// `replace_spline`, `spline_evaluator`, and the two frustum methods.
pub trait DimensionSystem {
    /// The application value of a node. The C interface uses `*mut c_void`.
    ///
    /// The library does not read this value. It gives the value back in the frustum callbacks.
    type App: Copy;

    /// Add a geometry node. `DCM_add_g`: `dimension_system::add_g(void *)` at 0x39ca60.
    ///
    /// The wrapper calls `DCM2_idim_sys_manager::add_g(app, false, false)` at 0x68c4b0. The new
    /// node gets its type and position later, from `DCM_g_identify` and the other frustum
    /// callbacks. The manager returns null only if the virtual `allowed_to_add_g` refuses. No
    /// class overrides it: `DCM2_idim_sys_manager` has no subclass in the RTTI data.
    fn add_g(&mut self, app: Self::App) -> Option<GNode>;

    /// Add a dimension or a constraint between two geometry nodes.
    /// `DCM_add_d`: `dimension_system::add_d(void *, g_node *, g_node *)` at 0x39f400.
    ///
    /// The manager method at 0x68e830 merges the partitions of the two nodes. Then it asks the
    /// application for a directed distance (`DCM2_d_node::directed_distance` at 0x401660). If the
    /// answer is perpendicular or parallel to a line, it also merges the partition of that line.
    /// The manager returns null if one node is null.
    fn add_d(&mut self, app: Self::App, g1: GNode, g2: GNode) -> Option<DNode>;

    /// Add a constraint between three geometry nodes.
    /// `DCM_add_d3`: `dimension_system::add_d(void *, g_node *, g_node *, g_node *)` at 0x39f7e0.
    ///
    /// The wrapper calls `DCM2_idim_sys_manager::add_d` at 0x68ea70.
    fn add_d3(&mut self, app: Self::App, g1: GNode, g2: GNode, g3: GNode) -> Option<DNode>;

    /// Add a constraint between four geometry nodes. `DCM_add_d4`:
    /// `dimension_system::add_d(void *, g_node *, g_node *, g_node *, g_node *)` at 0x39f9f0.
    ///
    /// The wrapper calls `DCM2_idim_sys_manager::add_d` at 0x68ece0.
    fn add_d4(&mut self, app: Self::App, g1: GNode, g2: GNode, g3: GNode, g4: GNode) -> Option<DNode>;

    /// Erase a geometry node. `DCM_erase_g`: `dimension_system::erase(g_node *)` at 0x3a1fb0.
    ///
    /// The manager method at 0x691ca0 erases the split parts of the node first. Then
    /// `DCM2_idimension_system::erase_node` at 0x642420 erases the node. If the node is not
    /// isolated, that method resets its partition. `DCM2_g_node::erase` at 0x5fb5b0 also erases
    /// the dependent nodes. The application gets `DCM_erased_node` for each erased node.
    fn erase_g(&mut self, g: GNode);

    /// Erase a dimension or a constraint. `DCM_erase_d`: `dimension_system::erase(d_node *)` at
    /// 0x3a2130.
    ///
    /// The wrapper calls `DCM2_idim_sys_manager::erase` at 0x691e10. `DCM2_d_node::erase` at
    /// 0x414e70 calls `DCM_erased_node` with the node type 1.
    fn erase_d(&mut self, d: DNode);

    /// Return the status of a geometry node. `DCM_status_g`: `dimension_system::status(g_node *)`
    /// at 0x3a3b20.
    ///
    /// The manager method at 0x692620 reads the option 10060 (`FVERSION_NUMBER`, initial value
    /// 420). If that option is 400, the statuses 6, 7, and 8 become `G_NOT_CONSISTENT`
    /// (`DCM2_not_consistent_conversion` at 0x561120).
    fn status_g(&self, g: GNode) -> GNodeStatus;

    /// Return the status of a dimension or a constraint. `DCM_status_d`:
    /// `dimension_system::status(d_node *)` at 0x3a3cc0.
    ///
    /// The manager method is at 0x6926a0. The status version conversion is the same as for
    /// [`DimensionSystem::status_g`], with `d_node_status` (0x561140).
    fn status_d(&self, d: DNode) -> DNodeStatus;

    /// Fix a geometry node. `DCM_fix`: `dimension_system::fix(g_node *)` at 0x3a5fc0.
    ///
    /// The wrapper calls `DCM2_idim_sys_manager::fix(DCM2_g_node *)`.
    fn fix(&mut self, g: GNode);

    /// Solve the model. `DCM_evaluate`: `dimension_system::evaluate(int, g_node **,
    /// DCM_solving_mode)` at 0x3a9350.
    ///
    /// The wrapper calls `DCM2_idim_sys_manager::evaluate` at 0x69eb90. The meaning of the list
    /// of nodes is not measured yet. The wrapper accepts a null list only with the count 0.
    fn evaluate(&mut self, gs: &[GNode], mode: SolvingMode) -> EvaluationType;

    /// Solve the model again after a change. `DCM_re_evaluate`: `dimension_system::re_evaluate(int,
    /// g_node **, int, DCM_solving_mode)` at 0x3a9dc0.
    ///
    /// COMSOL imports this method and `dynamic_evaluate`, but not `evaluate`. The wrapper gives
    /// `flag != 0` to `DCM2_idim_sys_manager::re_evaluate` at 0x69ff60. The journal writes `flag`
    /// as a boolean. Its name and its meaning are not known. Each `add` and `erase` deletes the
    /// re-evaluate checker of the manager (the pointer at index 273 of the manager: 0x68c4b0,
    /// 0x68e830, 0x691ca0). If the optional object at offset 344 of the manager globals is
    /// active, the wrapper calls that object and not the manager.
    fn re_evaluate(&mut self, gs: &[GNode], flag: bool, mode: SolvingMode) -> EvaluationType;

    /// Move the geometry back. `DCM_undo_evaluation`: `dimension_system::undo_evaluation(
    /// DCM_undo_mode)` at 0x3aabc0.
    ///
    /// The wrapper calls `DCM2_idim_sys_manager::undo_evaluation(mode, true)` at 0x69b740. If the
    /// optional object at offset 344 of the manager globals is active, the wrapper calls that
    /// object instead. The same branch is in [`DimensionSystem::re_evaluate`].
    fn undo_evaluation(&mut self, mode: UndoMode);

    /// Reset the solver data. `DCM_reset`: `dimension_system::reset(int)` at 0x3a88a0.
    ///
    /// The wrapper calls the virtual `DCM2_idim_sys_manager::reset(bool, bool)` at 0x689710 with
    /// the values `flag != 0` and `true`. The meaning of `flag` is not known.
    fn reset(&mut self, flag: bool);

    /// Set an option. `DCM_set_option`: `dimension_system::set_option(DCM_option)` at 0x3b0fe0.
    ///
    /// `DCM2_idim_sys_manager::set_option` at 0x694a90 changes one item of the option table.
    /// Each member of `DCM_option` selects an option key and a value. For a key with two states,
    /// `ON` gives 1 and `OFF` gives 0. The method returns no value.
    fn set_option(&mut self, option: enums::Option);

    /// Set an option by its key. `DCM_set_option2`: `dimension_system::set_option(int, int)` at
    /// 0x3b1160.
    ///
    /// `DCM2_idim_sys_manager::set_option2` at 0x966f30 finds the key in the option table. An
    /// unknown key gives `DCM_SET_OPT_INVALID_KEY`. `DCM2_options::initialise_options` at
    /// 0x331230 adds the keys, for example 10000 (`FCACHEING`) and 10060 (`FVERSION_NUMBER`).
    fn set_option2(&mut self, key: i32, value: i32) -> SetOptionReturn;

    /// Select a behaviour version. `DCM_set_behaviour_version`:
    /// `dimension_system::set_behaviour_version(DCM_version_info)` at 0x3b29e0.
    ///
    /// The wrapper searches the version set of the manager globals. Version 78.3.0 has one item
    /// in this set: [`SUPPORTED_BEHAVIOUR_VERSION`]. A match gives
    /// `DCM_BEHAVIOUR_VERSION_SET` and makes the item current. All other values give
    /// `DCM_BEHAVIOUR_VERSION_NOT_SUPPORTED`.
    fn set_behaviour_version(&mut self, version: DCM_version_info) -> BehaviourVersionResult;
}
