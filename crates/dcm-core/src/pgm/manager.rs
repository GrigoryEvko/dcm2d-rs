//! The profile manager of the application: `DCM2_pgm_itf`, a C++ object with a virtual table that slot 2 of the
//! interface registers (refer to [`super::Pgm::register`]).
//!
//! Each method is one slot of the virtual table of the profile manager, with its slot number. The core calls the
//! method where the original calls the slot. The census of research task R.1 and task C.1lp found about 57 slots that
//! the library calls in the generated sessions. A slot is a method here only when a path of the port calls it.

use dcm_types::AppPtr;

use super::loops::HighLevelD;
use super::{Interface, PgmFrustum};
use crate::model::arena::Id;
use crate::system::nodes::GNode;

/// The profile manager of the application. Its slots of the PGM frustum are the supertrait [`PgmFrustum`].
pub trait ProfileManager: PgmFrustum {
    /// Slot 7: `evaluate(n, gs, mode)` of an active PGM. The profile manager solves with the slots of the interface
    /// `itf`, and the result is a `DCM_evaluation_type` value. `nodes` are the listed g nodes (none for
    /// `DCM_evaluate`), and `mode` is the `DCM_solving_mode` of the call.
    fn evaluate(&self, itf: &mut dyn Interface, nodes: &[Id<GNode>], mode: i32) -> i32;

    /// Slot 9: `re_evaluate(n, gs, flag, mode)` of an active PGM (`dimension_system::re_evaluate`, 0x3a9dc0). As
    /// [`Self::evaluate`], with the integer `flag` of the call.
    fn re_evaluate(&self, itf: &mut dyn Interface, nodes: &[Id<GNode>], flag: i32, mode: i32) -> i32;

    /// Slot 13: `dynamic_evaluate(n, gs, mats, values, transformations, &result, option, mode)` of an active PGM
    /// (`dimension_system::dynamic_evaluate`, 0x3a7540, in place of `DCM2_idim_sys_manager::dynamic_evaluate`). The
    /// profile manager drags with the slots of the interface `itf`. The result is the `DCM_evaluation_type` and the
    /// `DCM_dragging_result` that the profile manager writes into the output of the call.
    fn dynamic_evaluate(
        &self,
        itf: &mut dyn Interface,
        drags: &[crate::system::drag::Drag],
        option: i32,
        mode: i32,
    ) -> (i32, i32);

    /// Slot 14: `move_and_evaluate(n, gs, mats, values1, values2, mode)` of an active PGM
    /// (`dimension_system::move_and_evaluate`, 0x3a8320, after `setup_move_and_evaluate_for_pgm`, 0x817df0, in place
    /// of `DCM2_idim_sys_manager::move_and_evaluate`). The profile manager moves with the slots of the interface
    /// `itf`. `mode` is the `DCM_solving_mode` value of the call. The result is the `DCM_m_and_e_outcome` value of the
    /// call.
    fn move_and_evaluate(&self, itf: &mut dyn Interface, moves: &[crate::system::manager::Move], mode: i32) -> i32;

    /// Slot 22: `undo_evaluation(mode)` of an active PGM (`dimension_system::undo_evaluation`, 0x3aabc0, in place of
    /// `DCM2_idim_sys_manager::undo_evaluation(mode, true)`). The profile manager undoes with the slots of the
    /// interface `itf`. `mode` is the `DCM_undo_mode` value of the call.
    fn undo_evaluation(&self, itf: &mut dyn Interface, mode: i32);

    /// Slot 5: is the PGM active. `dimension_system::evaluate` (0x3a9350) and the other solves of the C++ layer send
    /// the solve to the profile manager when the answer is `true`.
    fn is_active(&self) -> bool;

    /// Slot 50: the status of a high-level PGM d node, `DCM2_frustum_wrapper::d_status(old, new, app, true, version,
    /// globals)` (0x5603e0) with the application pointer of the node. `old` and `new` are the statuses after the
    /// conversions of the status version.
    fn d_status(&self, old: i32, new: i32, app: AppPtr);

    /// Slot 52: the satisfied test of the model by the PGM in `DCM2_idim_sys_manager::model_satisfied(all, linear,
    /// size, unblocked)` (0x6fdd40), with the flag `unblocked` (the last argument of the manager function), the
    /// option 10275 (`FMS_FAST_QUIT`), and the two resolutions. The answer is the result byte and the output status
    /// (the library gives 3 at the start). With the byte 0, the library does the test itself.
    fn model_satisfied(&self, unblocked: bool, fast_quit: bool, linear: f64, size: f64) -> (bool, i32);

    /// Slot 51: the satisfied test of the high-level PGM d node `node` by the profile manager, with the linear
    /// resolution and the size (`linear / angular` of the manager globals +88 and +96). The answer is the result byte
    /// and the output status, a `DCM_satisfied_status` value.
    ///
    /// The contract of the callback: the profile manager always writes the status. `DCM2_model_satisfied::check_dl`
    /// (0x6f9200) reads the status after each answer, also after `false` (0x6f93e3). With `true`, a status other than
    /// 0 goes onto the stack of its value. `DCM2_idim_sys_manager::satisfied(d, linear, size)` (0x6faff0) gives the
    /// status for `true` and 5 (`DCM_SS_NOT_CHECKED`) for `false`. The statuses 3 (`DCM_SS_SATISFIED`) and 5 count as
    /// satisfied.
    fn high_level_satisfied(&self, node: Id<HighLevelD>, linear: f64, size: f64) -> (bool, i32);

    /// Slot 98: the frustum pointer of a high-level PGM d node from its application pointer. The constructor of
    /// `DCM2_high_level_pgm_d_node` (0x80e080) keeps the answer at +320, and the frustum calls of the node use it.
    fn frustum_pointer(&self, app: AppPtr) -> AppPtr;

    /// Slot 96: `calculate_trimmed_current_value_from_pgm(frustum, k)` (0x8383a0), the double value of a loop with
    /// the flag "constrains offset" (+394 of the loop node). `app` is the frustum pointer of the loop d node (+312),
    /// and `k` is the component: 0 for a length or an area, and the coordinate of a centroid.
    /// `DCM2_pgm_loop_hub_g_node::calculate_current_value_with_dependee_solve_and_trim` (0x8382a0) and
    /// `DCM2_pgm_centroid_hub_g_node::calculate_current_value` (0x8393d0) use the answer.
    fn trimmed_loop_value(&self, app: AppPtr, k: i32) -> f64;

    /// Slot 112: the PGM part `kind` of the debug transmit file (`DCM2_debug_xmit::xmit_pgm_list(kind)`, 0x348aa0,
    /// which returns the C++ `bool` of the slot). `dimension_system::debug_xmit` (0x3b0c20) gives the answer of the
    /// part 0x400 to the application.
    ///
    /// `counters` are the four counters of the writer (+16, +20, +28, and +24, the input buffer of the slot after
    /// `pshufd 0xB4`). The second result is the output buffer: the writer fills it with −1 (`pcmpeqd`) before the
    /// call, and the profile manager writes the counters of its part into it. The writer then takes its counters
    /// from it (refer to `Writer::pgm_list` in the module `journal_xmit`).
    fn xmit_pgm_list(&self, kind: u32, counters: [i32; 4]) -> (bool, [i32; 4]);

    /// Slot 110: the PGM part of a debug transmit starts (`DCM2_debug_xmit::initialise`, 0x337830, after the header).
    /// The profile manager can ask the transmit tags of the interface `itf` (the slots 205 thru 207).
    fn start_pgm_xmit(&self, itf: &mut dyn Interface);

    /// Slot 1: the text of the PGM version for the display list (`debug_xmit_ostream`, 0x6942a9), in a buffer of
    /// `size` bytes that holds "-1". The result is the text that the profile manager writes, or `None` for no write.
    fn pgm_version_text(&self, size: i32) -> Option<String>;

    /// Slot 111: the PGM part of a debug transmit ends (`DCM2_debug_xmit::end_pgm_xmit`, 0x349ff0, in the destructor
    /// 0x337490 before the footer).
    fn end_pgm_xmit(&self);

    /// Slot 20, a query with no argument (its name is not known): `process_flips` (0x81dbc0) tests the answer for
    /// more than 1, and `DCM2_g_node_list::set_starting_positions_for_non_regenerated_parametrics` (0x820170) for 1.
    fn iteration_query(&self) -> i32;

    /// The slots 15, 16, 18, and 19: queries with no argument (their names are not known). The library reads the low
    /// byte of the answer of slot 15, 16, and 18 as a C++ `bool`, and the answer of slot 19 as an integer:
    /// `set_bond_chiralities` (0x822620) asks the slots 19 and 18, and `set_bond_chiralities_to_current_positions`
    /// (0x81e5d0) the slots 15 and 16, each one after slot 5 ([`Self::is_active`]).
    fn query(&self, slot: usize) -> i32;

    /// Slot 23 with the C++ `bool` `previous`: the geometries of a partition are in their initial positions
    /// (`place_geometries_in_initial_positions`, 0x821b80, with `false`) or in their previous positions
    /// (`place_geometries_in_previous_positions`, 0x821f50, with `true`), before the regenerate of the parametrics.
    fn positions_placed(&self, previous: bool);

    /// Slot 24: the geometries of a partition are back in their current positions
    /// (`place_geometries_in_current_positions`, 0x822320), before the regenerate of the parametrics.
    fn current_positions_placed(&self);

    /// Slot 109: `DCM2_idim_sys_manager::set_jou_opts(options, n)` (0x6949e0) tells the profile manager that the
    /// journal options changed, after it keeps them (manager +2208, +2212).
    fn journal_options_changed(&self);

    /// Slot 103: the journal file opened (`journal_by_name` 0x3b1fb0 and `journal` 0x3b2670, after `jou_header`).
    /// `named` tells if the name is not null, and `flag` is the bit 6 of the options inverted (1 for `journal`).
    fn journal_opened(&self, named: bool, flag: bool);

    /// Slot 105: the state of the new journal is written (after `fake_state`).
    fn journal_started(&self);

    /// Slot 106: the journal closes (before `close_journal_file`, 0x698910).
    fn journal_closing(&self);

    /// Slot 108: does the profile manager write the lines of `DCM_journal_by_name` itself. With `true`,
    /// `journal_by_name` writes no lines.
    fn writes_journal_by_name(&self) -> bool;

    /// Slot 107: does the profile manager write the lines of `DCM_journal_by_ptr` itself. With `true`,
    /// `journal_by_ptr` (0x3b22d0) writes no lines and sends no message of the resolutions.
    fn writes_journal_by_ptr(&self) -> bool;

    /// Slot 2: the manager of the dimension system goes. The destructor of `DCM2_idim_sys_manager` (0x689b20) calls it
    /// first, after `erase_all` of `DCM_delete_dimension_system`.
    fn manager_deleted(&self);
}
