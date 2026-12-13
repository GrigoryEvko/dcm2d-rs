//! The journal of the API calls: the open, the header, the simulated state, the close, and the lines of each method
//! of `dimension_system` (notes, section 125).
//!
//! Each method of `dimension_system` of the original writes its own two lines: the arguments of the C++ method, then
//! the arguments with the output values and the result. Each function of this module is the journal part of one
//! method: it takes the line number, writes the first line, runs the work of the caller, and writes the second line.
//! The layer above the core calls it, because only that layer has the system pointer and the C pointers of the nodes:
//! the C functions of `dcm-capi`, the C++ methods of `dcm-cpp`, and an application of the core.
//!
//! A call of a method with no port of its lines takes its line number with [`api_guard`], and it stops with a named
//! panic if the journal is open.

use std::ffi::CStr;
use std::fs::OpenOptions;

use d3u::journal::{JournalFile, Journaller, Line};
use dcm_frustum::app::Application;
use dcm_types::enums::DebugMessageType;
use dcm_types::texts;

use crate::system::System;

/// The API entries with a port of their lines. A C++ method that has its own path in `dcm-cpp` has its symbol text. The
/// three transmit functions write the entry `DCM_debug_xmit`.
pub const PORTED_API: [&str; 77] = [
    "DCM_add_e",
    "DCM_add_e_pointer_value",
    "DCM_add_e_value",
    "DCM_add_g_to_e",
    "DCM_add_v_to_e",
    "DCM_add_v_to_e_value",
    "DCM_application_d_pointer",
    "DCM_application_e_pointer",
    "DCM_application_g_pointer",
    "DCM_application_p_pointer",
    "DCM_application_r_pointer",
    "DCM_application_v_pointer",
    "DCM_change_d_pointer",
    "DCM_change_e_pointer",
    "DCM_change_g_pointer",
    "DCM_change_p_pointer",
    "DCM_change_r_pointer",
    "DCM_change_v_pointer",
    "DCM_erase_e",
    "DCM_erase_p",
    "DCM_erase_r",
    "DCM_erase_v",
    "DCM_last_evaluation_type",
    "DCM_last_evaluation_type_d",
    "DCM_last_evaluation_type_e",
    "DCM_last_evaluation_type_g",
    "DCM_last_evaluation_type_p",
    "DCM_last_evaluation_type_r",
    "DCM_last_evaluation_type_v",
    "DCM_reset_d",
    "DCM_reset_e",
    "DCM_reset_g",
    "DCM_reset_p",
    "DCM_reset_r",
    "DCM_reset_v",
    "DCM_status_e",
    "DCM_status_p",
    "DCM_add_offset_g",
    "DCM_evaluate",
    "DCM_evaluate_mode",
    "DCM_evaluate_sr",
    "DCM_dynamic_evaluateg",
    "DCM_re_evaluate_mode",
    "DCM_re_evaluate_sr",
    "DCM_undo_evaluation",
    "DCM_add_d",
    "DCM_add_d3",
    "DCM_add_d4",
    "DCM_add_g",
    "DCM_add_r",
    "DCM_add_vd",
    "DCM_autoconstrain2",
    "DCM_constraint_balance",
    "DCM_delete_dimension_system",
    "DCM_enquire_frustum_functions",
    "DCM_erase_d",
    "DCM_erase_g",
    "DCM_fix",
    "DCM_journal",
    "DCM_journal2",
    "DCM_journal_by_name",
    "DCM_journal_by_ptr",
    "DCM_option_default",
    "DCM_option_state",
    "DCM_re_evaluate",
    "DCM_register_frustum_functions",
    "DCM_reset",
    "DCM_set_option",
    "DCM_set_option2",
    "DCM_status_d",
    "DCM_status_g",
    "DCM_status_r",
    "DCM_status_v",
    "DCM_value",
    "DCM_debug_xmit",
    "DCM_debug_xmit_opts",
    "DCM_debug_xmit_opts2",
];

/// The C++ methods of `dcm-cpp` with their own path, whose lines have a port.
const PORTED_METHODS: [&str; 2] = [
    "dimension_system::re_evaluate(int, g_node **, int, DCM_solving_mode)",
    "dimension_system::evaluate(int, g_node **, DCM_solving_mode)",
];

/// The bit `DCM_JOU_OPT_ON`.
const ON: u32 = 1;
/// The bit `DCM_JOU_OPT_XMIT`.
const XMIT: u32 = 2;
/// The bit `DCM_JOU_OPT_XMIT_INC`.
const XMIT_INC: u32 = 4;
/// The bit `DCM_JOU_OPT_XMIT_START`.
const XMIT_START: u32 = 8;
/// The bit `DCM_JOU_OPT_FRU_OFF`.
const FRU_OFF: u32 = 16;
/// The bit `DCM_JOU_OPT_MATHS_FRU_ON`.
const MATHS_FRU_ON: u32 = 32;
/// The bit `DCM_JOU_OPT_FLUSH_OFF`.
const FLUSH_OFF: u32 = 64;

/// The keys of the options in the order of the option table that `fake_state` walks with `D3U_option_table_iter`
/// (0x32f820, 0x32f7a0): the buckets from 0, and the chain of each bucket. The table (manager globals +120, then +8)
/// has 163 buckets and 80 entries. Measured with `gdb` at `fake_state` (0x39b8a0) in a journal scenario; the order
/// agrees with the measured journal lines 10440, 10180, 10200, 10040, and 17703.
const OPTION_ORDER: [i32; 80] = [
    10270, 10110, 10600, 10275, 10440, 10280, 10120, 10610, 1_000_510, 10290, 17301, 17302, 10130, 17303, 1_000_520,
    10300, 17801, 10140, 17802, 17803, 1_000_530, 10310, 10150, 10320, 1_038_200, 10160, 1_000_550, 10000, 17501,
    10330, 1_038_700, 10170, 1_000_560, 10010, 10500, 1_000_400, 10340, 10180, 1_000_570, 1_000_571, 10020, 10510,
    10350, 10190, 1_000_580, 17201, 10030, 1_038_400, 10200, 1_000_100, 1_000_590, 17701, 10040, 17702, 17703, 10370,
    10210, 10050, 10380, 1_038_100, 10060, 10390, 17401, 17402, 10230, 17403, 10070, 1_038_600, 10400, 1_000_300,
    10240, 10080, 10410, 10250, 10090, 10420, 1_038_300, 10260, 10100, 10430,
];

/// The backdoors `DCM2_*` with a port of their lines that are not in [`crate::system::backdoors::SystemInt`] and
/// [`crate::system::backdoors::SystemOnly`] (refer to [`backdoor`]).
const PORTED_BACKDOORS: [&str; 18] = [
    "DCM2_test_FO_generation",
    "DCM2_set_dormant_state",
    "DCM2_freeze_p_node",
    "DCM2_set_max_partition_size",
    "DCM2_seed_randomiser",
    "DCM2_set_timing",
    "DCM2_set_g_int",
    "DCM2_set_d_int",
    "DCM2_set_r_int",
    "DCM2_set_e_int",
    "DCM2_set_force_fail",
    "DCM2_set_h_int",
    "DCM2_set_hr_int",
    "DCM2_set_ints",
    "DCM2_reset_ints",
    "DCM2_order_lists",
    "DCM2_shuffle_lists",
    "DCM2_set_shuffle_partitions",
];

/// The backdoors `DCM2_*` that take no line number and write no line: they call no method of `dimension_system`, and
/// they have no `D3U_journal` object.
const NO_LINE: [&str; 38] = [
    "DCM2_set_analyse_rigidity",
    "DCM2_rigidity_analyser_dcm::add_collection",
    "DCM2_rigidity_analyser_dcm::add_to_collection",
    "DCM2_rigidity_analyser_dcm::remove_from_collection",
    "DCM2_rigidity_analyser_dcm::erase_collection",
    "DCM2_rigidity_analyser_dcm::enquire_transform",
    "DCM2_get_jiggled_compute_outcome",
    "DCM2_get_equation_implicit_rigidity",
    "DCM2_idim_sys_manager::enquire_dcm_pgm_interface",
    "DCM2_get_part_g_of_node",
    "DCM2_get_part_d_of_node",
    "DCM2_get_part_r_of_node",
    "DCM2_get_part_e_of_node",
    "DCM2_get_part_v_of_node",
    "DCM2_my_partition",
    "DCM2_h_int",
    "DCM2_hr_int",
    "DCM2_get_graph_pictures_level",
    "DCM2_set_graph_pictures_level",
    "DCM2_set_journal_replay",
    "DCM2_reset_journalling",
    "DCM2_send_errors_to_stdout",
    "DCM2_send_errors_to_stderr",
    "DCM2_unit_tests",
    "DCM2_number_of_partitions",
    "DCM2_used_num_occ",
    "DCM2_used_lc_solving",
    "DCM2_g_int",
    "DCM2_d_int",
    "DCM2_r_int",
    "DCM2_e_int",
    "DCM2_get_depth",
    "DCM2_force_fail",
    "DCM2_get_equation_type",
    "DCM2_get_option_keys",
    "DCM2_get_option_valid_states",
    "DCM2_get_option_strings",
    "DCM2_tag",
];

/// The backdoors of the solve statuses and of the transformation achieved signature (task C.1fm). The first five
/// take no line number and write no line, as [`NO_LINE`]. `DCM2_get_transformation_achieved_signature` (0x2b3590)
/// takes its line number in its work and writes only a comment (refer to
/// `System::transformation_achieved_signature`).
const STATUS_BACKDOORS: [&str; 6] = [
    "DCM2_get_internal_string",
    "DCM2_erase_internal_string",
    "DCM2_solve_statuses_output",
    "DCM2_solve_statuses_entry_string",
    "DCM2_diff_solve_statuses",
    "DCM2_get_transformation_achieved_signature",
];

/// Return `true` if the API entry `name` has a port of its lines. O(n) in the names.
#[must_use]
pub fn ported(name: &str) -> bool {
    use crate::system::backdoors::{SystemInt, SystemOnly};
    PORTED_API.contains(&name)
        || PORTED_METHODS.contains(&name)
        || PORTED_BACKDOORS.contains(&name)
        || NO_LINE.contains(&name)
        || STATUS_BACKDOORS.contains(&name)
        || SystemInt::from_name(name).is_some()
        || SystemOnly::from_name(name).is_some()
}

/// The text of the comment line of each backdoor with journal lines.
const BACKDOOR_COMMENT: &str = "Backdoor call";

/// Run `work` as the backdoor `name`: the pattern of the backdoors `DCM2_*` of the original, for example
/// `DCM2_allow_num_occ` (0x2ae320). The backdoor takes the next line number. If a journal file is open, it writes the
/// comment `Backdoor call` (with `DCM2_manager_globals::jfile`, slot 0), the first line with the tokens of `first`,
/// does the work, and writes the second line with the tokens of `second`. Each line starts with the system pointer and
/// `->`.
pub fn backdoor<F, R>(
    s: &mut System<F>,
    name: &'static str,
    first: impl FnOnce(&mut Line<'_>),
    work: impl FnOnce(&mut System<F>) -> R,
    second: impl FnOnce(&mut Line<'_>, &R),
) -> R {
    let mut call = s.app.journaller().call(name, s.app.journal_system());
    call.comment(BACKDOOR_COMMENT);
    call.line(first);
    let result = work(s);
    call.line(|l| second(l, &result));
    result
}

/// Take the line number of the API call `name` if its lines have no port, and stop if the journal is open. Each C
/// function calls it before its work. O(n) in the names of [`PORTED_API`].
///
/// The rule of the line number is known for each API call: each C function `DCM_*` of the original calls exactly one
/// method of `dimension_system` (`DCM_register_thread` and `DCM_unregister_thread` call none, and they do not come
/// here), and each method takes exactly one number with `D3U_journaller::next_line` (0xb6aff0), with the exception of
/// `dimension_system::journal` (0x3b2670, two numbers, refer to [`journal`]). A scan of the decompiled methods
/// (0x39c6f0 thru 0x3b8000) found no other count, and no method calls a second method. Thus the call makes no guess:
/// the numbers of the callbacks and of the maths frustum within the call are the numbers of the work, as for a call
/// with a port of its lines.
///
/// # Panics
///
/// If the lines of `name` have no port and the journal is open.
pub fn api_guard<F>(s: &System<F>, name: &str) {
    if ported(name) {
        return;
    }
    api_line(s, name);
}

/// Take the one line number of the API call `name`, whose rule is known (one `D3U_journal` of its method of
/// `dimension_system`, and no frustum call), but whose lines have no port. The call makes no guess.
///
/// Measured with the header of the debug transmit file: `DCM_register_maths_frustum_functions` (0x3b18f0) and
/// `DCM_enquire_maths_frustum_functions` (0x3b1cc0) take one number each, also for an accepted table (the
/// `get_version` of the internal maths frustum takes none).
///
/// # Panics
///
/// If the journal is open: the lines of the call have no port (task B.7, part a).
pub fn api_line<F>(s: &System<F>, name: &str) {
    let journaller = s.app.journaller();
    journaller.next_line();
    assert!(
        !journaller.is_open(),
        "the journal lines of the API call {name} (dimension_system) have no port (task B.7, part a)"
    );
}

/// Run `work` as the API call `name` whose lines a caller writes: the first line with the tokens of `first`, the
/// work, and the second line with the tokens of `second`. It is for a layer above the core, which has the
/// pointers of the nodes and the arguments of the C function. The call takes its line number at the start, thus the
/// caller must not call [`api_guard`] for it.
pub fn api_call<F, R>(
    s: &mut System<F>,
    name: &'static str,
    first: impl FnOnce(&mut Line<'_>),
    work: impl FnOnce(&mut System<F>) -> R,
    second: impl FnOnce(&mut Line<'_>, &R),
) -> R {
    api(s, name, first, work, second)
}

/// Run `work` as the API call `name`: the first line with the tokens of `first`, the work, and the second line with the
/// tokens of `second`.
fn api<F, R>(
    s: &mut System<F>,
    name: &'static str,
    first: impl FnOnce(&mut Line<'_>),
    work: impl FnOnce(&mut System<F>) -> R,
    second: impl FnOnce(&mut Line<'_>, &R),
) -> R {
    let mut call = s.app.journaller().call(name, s.app.journal_system());
    call.line(first);
    let result = work(s);
    call.line(|l| second(l, &result));
    result
}

/// Write an enum value with the text function of its C enum.
fn enumeration(l: &mut Line<'_>, text: fn(i32) -> Option<&'static str>, value: i32) {
    l.enumeration(text(value), value);
}

/// Write the journal options: `[`, `DCM_JOU_OPT_OFF` if `DCM_JOU_OPT_ON` is not set, the names of the set bits 1 thru
/// 64 with `|` between them, and `]` (`journal_options`, 0x669820).
fn options(l: &mut Line<'_>, value: u32) {
    l.token("[");
    let mut first = true;
    let mut name = |l: &mut Line<'_>, text: &str| {
        if !first {
            l.token("|");
        }
        first = false;
        l.token(text);
    };
    if value & ON == 0 {
        name(l, "DCM_JOU_OPT_OFF");
    }
    for bit in [ON, XMIT, XMIT_INC, XMIT_START, FRU_OFF, MATHS_FRU_ON, FLUSH_OFF] {
        if value & bit != 0 {
            let text = texts::DCM_journal_options(i32::from(u8::try_from(bit).unwrap_or(0))).unwrap_or("");
            name(l, text);
        }
    }
    l.token("]");
}

/// The fields of the frustum table in the order of its journal writer (0x667bb0, measured in a journal). The order
/// is not the order of the fields of `DCM_frustum_functions`.
pub const TABLE_ORDER: [&str; 122] = [
    "g_identify",
    "point_point",
    "line_point",
    "line_direction",
    "circle_center",
    "circle_radius",
    "set_radius",
    "ellipse_center",
    "ellipse_direction",
    "ellipse_major_radius",
    "ellipse_minor_radius",
    "set_major_radius",
    "set_minor_radius",
    "circle_allow_zero_radius",
    "circle_allow_inversion",
    "transform",
    "scale_transform",
    "bi_scale_transform",
    "dimension_type",
    "equal_value_dimension_type",
    "dimension_value",
    "directed_distance",
    "dimension_point",
    "dimension_point_update",
    "equal_distance_dimension_point",
    "equal_distance_dimension_point_update",
    "pattern_multiplier",
    "pattern_2d_multipliers",
    "pattern_value_update",
    "pattern_2d_value_update",
    "size_transform",
    "pattern_start_value",
    "pattern_2d_start_value",
    "size_start_value",
    "circle_inverted",
    "circle_just_inverted",
    "parametric_limits",
    "parametric_period",
    "parametric_evaluator",
    "parametric_direction",
    "parametric_regenerate",
    "parametric_undo_regenerate",
    "parametric_n_discons",
    "parametric_discon_data",
    "p_node_discon_side",
    "parametric_extension_data",
    "parametric_extension_parameters",
    "parametric_extension_evaluator",
    "dimension_parameter",
    "dimension_parameters",
    "dimension_parameter_update",
    "dimension_parameters_update",
    "equal_distance_dimension_parameter",
    "equal_distance_dimension_parameter_update",
    "ellipse_dimension_parameter",
    "offset_orientation",
    "offset_distance",
    "update_offset_data",
    "spline_update",
    "spline_changed",
    "spline_status",
    "conic_update",
    "conic_changed",
    "variable_start_value",
    "variable_new_value",
    "variable_dist_start_sign",
    "variable_angle_value",
    "equation_type",
    "equation_constant_value",
    "equation_coefficient_value",
    "equation_derivative_value",
    "equation_p_node_derivative_value",
    "equation_residual",
    "inequality_minimum",
    "inequality_maximum",
    "g_status",
    "new_underdefined_status",
    "v_status",
    "d_status",
    "e_status",
    "p_status",
    "abort_dcm",
    "abort",
    "resolve_zero_diamond",
    "equal_derivative_alignment",
    "tangent_alignment",
    "normal_alignment",
    "dimension_alignment",
    "symmetry_alignment",
    "circular_pattern_alignment",
    "dimension_rigid",
    "winding_angle_start_value",
    "winding_angle_new_value",
    "g_transform_bias",
    "v_transform_bias",
    "autodim_weight",
    "autodim_dir_weight",
    "automatic_dimension",
    "automatic_dir_dimension",
    "autocon_weight",
    "autocon_weight3",
    "automatic_class",
    "automatic_constraint",
    "automatic_constraint3",
    "deduced_class",
    "deduced_constraint",
    "deduced_constraint4",
    "erased_node",
    "integration_debug_message",
    "debug_message",
    "scaling_centre",
    "scale_direction",
    "relative_transform_transform",
    "copy_transform",
    "update_copy_transform",
    "dimension_half_space",
    "equal_distance_half_space",
    "dd_alignment",
    "d_satisfied_status",
    "r_satisfied_status",
    "e_satisfied_status",
    "run_multiple_tasks",
];

/// Write the frustum table of the application: `&{ { "name" PTR } ... }` in the order of [`TABLE_ORDER`]
/// (0x667bb0). O(n) in the 122 fields.
fn frustum_table<F: Application>(l: &mut Line<'_>, app: &F) {
    table_of(l, |field| app.registered_function(field));
}

/// Write a frustum table with the function address `function(field)` of each field, in the order of [`TABLE_ORDER`]
/// (0x667bb0). The address 0 gives `NULL`. O(n) in the 122 fields, plus the cost of `function`.
fn table_of(l: &mut Line<'_>, function: impl Fn(&str) -> usize) {
    l.token("&{");
    for field in TABLE_ORDER {
        l.token("{")
            .quoted(Some(field.as_bytes()))
            .pointer(function(field))
            .token("}");
    }
    l.token("}");
}

/// The machine lines of the header (`D3U_UTILITY_procid::full_info`). The port writes one line: the lines change with
/// the machine, and the oracle removes them.
const MACHINE_LINES: &str = "#\n# Platform: the Rust port dcm-rs\n#\n";

/// Open the journal file `name` and write the header, the simulated construction, and the simulated state:
/// `open_journal_file` (0x698840), `jou_header` (0x39b410), `jou_init` (0x39b620), and `fake_state` (0x39b8a0).
///
/// An empty name gives the null journal file: no text, but the line counter continues. A name that this system opened
/// before gets the new text at its end. If the file cannot be opened, no journal is open.
///
/// # Panics
///
/// For an option with no known place in the option table: this part has no port (task B.7). With
/// `DCM_JOU_OPT_XMIT_START` and a model with nodes, where the transmit section `start_journal` panics
/// ([`System::xmit_into_journal`]).
///
/// `open_journal_file` writes `DCM_JOU_OPT_MATHS_FRU_ON` into the manager globals byte +145 first
/// ([`crate::system::Globals::maths_journal`]).
///
/// With a profile manager of the PGM, slot 103 (`journal_opened(named, flag)`) follows `jou_header`, and slot 105
/// (`journal_started`) follows `fake_state`. `flag` is the bit 6 of the options inverted in `journal_by_name`
/// (0x3b1fb0), and 1 in `journal` (0x3b2670). A name of the port is never null.
fn open<F: Application>(s: &mut System<F>, name: &[u8], options: u32, start_section: bool, flag: bool) {
    let text = String::from_utf8_lossy(name).into_owned();
    let journaller = s.app.journaller().clone();
    s.globals.maths_journal = options & MATHS_FRU_ON != 0;
    if let Some(call) = journaller.guessed() {
        panic!(
            "the line numbers of the journal are not known: the call {call} took a line number before the open, and its \
             rule has no port (task B.7, part a)"
        );
    }
    assert!(
        s.behaviour_version() == [78, 3, 0],
        "fake_state (0x39b8a0): the entry DCM_set_behaviour_version of a behaviour version that is not the build version \
         has no port (task B.7, part a)"
    );
    let file = if name.is_empty() {
        JournalFile::null()
    } else {
        let append = journaller.opened_before(&text);
        let file = OpenOptions::new()
            .write(true)
            .create(true)
            .append(append)
            .truncate(!append)
            .open(&text);
        match file {
            Ok(file) => JournalFile::new(Box::new(file), options & FLUSH_OFF == 0),
            Err(_) => return,
        }
    };
    journaller.open(&text, file);
    journaller.set_frustum(options & FRU_OFF == 0);
    journaller.with_file(|file| {
        file.write_string("# DCM journal file. Copyright 2025 Siemens.\n");
        file.write_string("# DCM2 version 78.3.0\n");
        file.write_string("# DCM2 Build Date/Time Mar 27 2025 10:10:38\n");
        file.write_string(MACHINE_LINES);
    });
    if let Some(manager) = s.pgm.shared_manager() {
        manager.journal_opened(true, flag);
    }
    if let Some((linear, size)) = s.globals.requested {
        let warning = format!(
            "# Warning: Out of bounds resolutions res_linear = {}, size = {}.\n# \n",
            d3u::journal::g_text(linear),
            d3u::journal::g_text(size)
        );
        journaller.with_file(|file| file.write_string(&warning));
    }
    let resolutions = s.globals.resolutions;
    let app = if s.ds_app.addr() == s.app.journal_system() {
        0
    } else {
        s.ds_app.addr()
    };
    let write = |l: &mut Line<'_>| {
        l.double(resolutions.linear)
            .double(resolutions.linear / resolutions.angular)
            .pointer(app);
    };
    api(s, "DCM_dimension_system", write, |_| (), |l, ()| write(l));
    let counts = node_counts(s);
    if counts.iter().any(|&count| count > 0) {
        // Each line is one `D3U_journaller::write_string`: the wrapper writes its bytes at the end of each line.
        let [g, d, r, e] = counts;
        let lines = [
            "# The initial state of this DCM is non-empty.\n".to_owned(),
            format!("# Number of geometry nodes: {g}\n"),
            format!("# Number of dimension nodes: {d}\n"),
            format!("# Number of radius nodes: {r}\n"),
            format!("# Number of equation nodes: {e}\n"),
        ];
        journaller.with_file(|file| {
            for line in &lines {
                file.write_string(line);
            }
        });
        if start_section {
            s.xmit_into_journal(crate::journal_xmit::XmitSection::StartJournal);
        }
    }
    fake_state(s);
    if let Some(manager) = s.pgm.shared_manager() {
        manager.journal_started();
    }
}

/// The counts of `jou_init` (0x39b620) over the partitions of the manager: `g_node_count` (0x68b570, the g lists +56,
/// +64, +72, and +80), `d_node_count` (0x68b5e0, the lists +104 and +144), `r_node_count` (0x68b640, the lists +160
/// and +152), and `e_node_count` (0x68b6a0, the lists +184 and +200). The dormant list (+96) and the unresolvable list
/// (+88) are not in the count. O(n) in the nodes.
fn node_counts<F>(s: &System<F>) -> [usize; 4] {
    use crate::model::list::nodes_of;
    let mut counts = [0; 4];
    for &p in &s.partition_list {
        let partition = &s.partitions[p];
        let g_lists = [
            Some(partition.unknown),
            partition.plan.level_1_list,
            Some(partition.resolved),
        ]
        .into_iter()
        .chain([Some(partition.unresolved)])
        .flatten();
        counts[0] += g_lists
            .map(|list| nodes_of(&s.g_nodes, &s.g_lists, list).len())
            .sum::<usize>();
        counts[1] += [partition.dimensions, partition.system_dimensions]
            .into_iter()
            .map(|list| nodes_of(&s.d_nodes, &s.d_lists, list).len())
            .sum::<usize>();
        counts[2] += [partition.radii, partition.system_radii]
            .into_iter()
            .flatten()
            .map(|list| nodes_of(&s.r_nodes, &s.r_lists, list).len())
            .sum::<usize>();
        counts[3] += [partition.equations, partition.system_equations]
            .into_iter()
            .flatten()
            .map(|list| nodes_of(&s.e_nodes, &s.e_lists, list).len())
            .sum::<usize>();
    }
    counts
}

/// Write the simulated state: the frustum table, the maths table, and each option with a value that is not its
/// default (`fake_state`, 0x39b8a0). O(n) in the options.
///
/// # Panics
///
/// For an option with no known place in the option table (task B.7).
fn fake_state<F: Application>(s: &mut System<F>) {
    let table = |l: &mut Line<'_>, s: &System<F>| frustum_table(l, &*s.app);
    let mut call = s
        .app
        .journaller()
        .call("DCM_register_frustum_functions0", s.app.journal_system());
    call.line(|l| table(l, s));
    call.line(|l| {
        table(l, s);
        l.returning().boolean(1);
    });
    drop(call);
    let maths = |l: &mut Line<'_>| {
        l.token("&{");
        for name in ["dgesv", "dgesdd", "dgels", "maths_get_version"] {
            l.token("{").quoted(Some(name.as_bytes())).pointer(0).token("}");
        }
        l.token("}");
    };
    api(
        s,
        "DCM_register_maths_frustum_functions",
        maths,
        |_| (),
        |l, ()| {
            maths(l);
            l.returning().boolean(1);
        },
    );
    let changed: Vec<(i32, i32)> = crate::options::REGISTRATIONS
        .iter()
        .filter_map(|spec| {
            let value = s.globals.options.raw(spec.key)?;
            (value != spec.default).then_some((spec.key, value))
        })
        .collect();
    for (key, _) in &changed {
        assert!(
            OPTION_ORDER.contains(key),
            "fake_state (0x39b8a0): the place of the option {key} in the option table is not known (task B.7)"
        );
    }
    for key in OPTION_ORDER {
        if let Some(&(_, value)) = changed.iter().find(|(known, _)| *known == key) {
            let write = |l: &mut Line<'_>| {
                l.int(key).int(value);
            };
            api(
                s,
                "DCM_set_option2",
                write,
                |_| (),
                |l, ()| {
                    write(l);
                    l.returning();
                    enumeration(l, texts::DCM_set_option_return, 0);
                },
            );
        }
    }
}

/// `D3U_journaller::already_opened(caller, name)` (0xb6a040), with the manager globals of this system as the caller.
/// The result is `true` if the caller is in the caller list (journaller +56, the loop at 0xb6a068) and `name` is in the
/// list of the names that the journaller opened before (journaller +48, the `strcmp` loop at 0xb6a088 thru 0xb6a0c8).
/// The open file can have a different name. O(n) in the opened names.
///
/// `start_journalling` (0xb6aaf0) adds the caller before the open. `end_journalling` (0xb6af00) removes it only if a
/// file is open, and then closes the file. `journal_by_name`, `journal` (0x3b2670), and the destructor (0x39c6f0) open
/// and close only through these two functions (`DCM2_idim_sys_manager::open_journal_file`, 0x698840, and
/// `close_journal_file`, 0x698910). Thus, with one system for each journaller, the caller is in the list exactly while
/// a file is open, and [`Journaller::is_open`] stands in for the list. The one exception is a failed `fopen`: then the
/// caller stays in the list with no file.
///
/// Measured with `gdb` in a scratch scenario with the names A, B, and A again: in the third call, with B open, the
/// result is 1. Thus the original does not open A again, and the lines go on into B.
fn already_opened(journaller: &Journaller, name: &[u8]) -> bool {
    journaller.is_open() && journaller.opened_before(&String::from_utf8_lossy(name))
}

/// `dimension_system::journal_by_name(const char *, unsigned int, int)` (0x3b1fb0): open or close the journal file.
/// The result is `true` if the option `DCM_JOU_OPT_ON` is set. With `DCM_JOU_OPT_ON`, a name that the journaller
/// opened before makes no open while a file is open (`D3U_journaller::already_opened`, 0xb6a040), thus the open file
/// stays open.
///
/// With a profile manager of the PGM (manager globals +344): slot 109 after `set_jou_opts` (0x6949e0), the slots
/// 103 and 105 of the open, then slot 108, whose answer `true` skips the two lines. Without `DCM_JOU_OPT_ON`, slot 106
/// comes before the close.
///
/// # Panics
///
/// Where the open panics.
pub fn journal_by_name<F: Application>(s: &mut System<F>, name: Option<&CStr>, options: u32, n: i32) -> bool {
    let mut options = if options & XMIT_INC != 0 {
        options | XMIT
    } else {
        options
    };
    match name {
        None => options = 0,
        Some(text) if !(1..=4095).contains(&text.to_bytes().len()) => return false,
        Some(_) => {}
    }
    let journaller = s.app.journaller().clone();
    journaller.set_options(options, n);
    let manager = s.pgm.shared_manager();
    if let Some(manager) = &manager {
        manager.journal_options_changed();
    }
    let bytes = name.map(CStr::to_bytes);
    if options & ON != 0 && !already_opened(&journaller, bytes.unwrap_or_default()) {
        let flag = options & 0x40 == 0;
        open(s, bytes.unwrap_or_default(), options, options & XMIT_START != 0, flag);
    }
    let on = options & ON != 0;
    let write = |l: &mut Line<'_>| {
        l.quoted(bytes);
        options_and_n(l, options, n);
    };
    if !manager.as_ref().is_some_and(|m| m.writes_journal_by_name()) {
        api(
            s,
            "DCM_journal_by_name",
            write,
            |_| (),
            |l, ()| {
                write(l);
                l.returning().boolean(i32::from(on));
            },
        );
    }
    if !on {
        if let Some(manager) = &manager {
            manager.journal_closing();
        }
        journaller.close();
    }
    on
}

/// `dimension_system::journal_by_ptr(DCM2_file *, unsigned int, int)` (0x3b22d0): open or close the journal on a file
/// object of the application, as [`journal_by_name`] does for a file name. `DCM_journal_by_ptr` (0x39b260) calls it.
/// `stream` is the `FILE *` at +0 of the `DCM2_file`, which the lines write as a pointer. The result is `true` if the
/// option `DCM_JOU_OPT_ON` is set.
///
/// 1. `DCM_JOU_OPT_XMIT_INC` adds `DCM_JOU_OPT_XMIT`, and `set_jou_opts` keeps the options and the count.
/// 2. The two lines `DCM_journal_by_ptr ( %stream [ OPTIONS ] n )` go into the open journal, the second line with
///    `: BOOLEAN`.
/// 3. `DCM2_manager_globals::resolutions_overridden_by_default` (0x5a6870): if the constructor used the fallback
///    resolutions, the message "invalid resolutions" goes to the application (slot 114 of the frustum,
///    `integration_debug_message`).
/// 4. Without `DCM_JOU_OPT_ON`, the journal closes (`close_journal_file`, 0x698910).
///
/// With a profile manager of the PGM (manager globals +344): slot 109 after `set_jou_opts`, then slot 107. Its
/// answer `true` skips the lines and the message. Slot 106 comes before the close.
///
/// # Panics
///
/// For the option `DCM_JOU_OPT_ON`: the open of the journal on a `FILE *` of the application (`open_journal_file`
/// with a `DCM2_file`) has no port (task B.7, part b).
pub fn journal_by_ptr<F: Application>(s: &mut System<F>, stream: usize, options: u32, n: i32) -> bool {
    let options = if options & XMIT_INC != 0 {
        options | XMIT
    } else {
        options
    };
    assert!(
        options & ON == 0,
        "the open of the journal on the FILE * {stream:#x} of a DCM2_file (dimension_system::journal_by_ptr, 0x3b22d0) \
         comes with task B.7, part b"
    );
    let journaller = s.app.journaller().clone();
    journaller.set_options(options, n);
    let manager = s.pgm.shared_manager();
    if let Some(manager) = &manager {
        manager.journal_options_changed();
    }
    if let Some(manager) = &manager
        && manager.writes_journal_by_ptr()
    {
        manager.journal_closing();
        journaller.close();
        return false;
    }
    let write = |l: &mut Line<'_>| {
        l.pointer(stream);
        options_and_n(l, options, n);
    };
    api(
        s,
        "DCM_journal_by_ptr",
        write,
        |_| (),
        |l, ()| {
            write(l);
            l.returning().boolean(0);
        },
    );
    if s.globals.requested.is_some() {
        let r = s.globals.resolutions;
        let text = format!(
            "Using default resolutions res_linear = {}, size = {}",
            d3u::journal::g_text(r.linear),
            d3u::journal::g_text(r.linear / r.angular)
        );
        let text = std::ffi::CString::new(text).expect("the text of a number has no zero byte");
        let ds = s.ds_app;
        s.app
            .integration_debug_message(ds, DebugMessageType::InvalidArgument, c"invalid resolutions", &text);
    }
    if let Some(manager) = &manager {
        manager.journal_closing();
    }
    journaller.close();
    false
}

/// `dimension_system::debug_xmit(name, n, flush)` (0x3b0c20): write the debug transmit file `name` with the API lines
/// `DCM_debug_xmit ( "name" n )`, and give the result of the writer. The result does not tell if the file opened
/// (refer to `journal_xmit::debug_xmit`). The flush argument is not in the lines. The C functions `DCM_debug_xmit`,
/// `DCM_debug_xmit_opts`, and `DCM_debug_xmit_opts2` call it.
pub fn debug_xmit<F: Application>(s: &mut System<F>, name: &CStr, n: i32, flush: i32) -> bool {
    let bytes = name.to_bytes();
    let write = |l: &mut Line<'_>| {
        l.quoted(Some(bytes)).int(n);
    };
    api(
        s,
        "DCM_debug_xmit",
        write,
        |s| crate::journal_xmit::debug_xmit(s, name, n, true, true, flush != 0),
        |l, &written| {
            write(l);
            l.returning().boolean(i32::from(written));
        },
    )
}

/// Write the options and the count of `journal_by_name`.
fn options_and_n(l: &mut Line<'_>, value: u32, n: i32) {
    options(l, value);
    l.int(n);
}

/// `dimension_system::journal(const char *)` (0x3b2670): open the journal with `DCM_JOU_OPT_ON` if no journal is
/// open, and give `true`. Else write the entry, close the journal, and give `false`. The entry is `DCM_journal ( )`
/// for the name `dcm.jou` or an empty name, and `DCM_journal2 ( "name" )` for a different name.
///
/// # Panics
///
/// For the parts of the open with no port (refer to the open).
pub fn journal<F: Application>(s: &mut System<F>, name: &CStr) -> bool {
    let bytes = name.to_bytes();
    let opens = !s.app.journaller().is_open();
    if opens {
        s.app.journaller().set_options(ON, 0);
        open(s, bytes, ON, false, true);
    }
    let short = bytes.is_empty() || bytes == b"dcm.jou";
    let entry = if short { "DCM_journal" } else { "DCM_journal2" };
    let write = |l: &mut Line<'_>| {
        if !short {
            l.quoted(Some(bytes));
        }
    };
    api(
        s,
        entry,
        write,
        |_| (),
        |l, ()| {
            write(l);
            l.returning().boolean(i32::from(opens));
        },
    );
    if !opens {
        if let Some(manager) = s.pgm.shared_manager() {
            manager.journal_closing();
        }
        s.app.journaller().close();
    }
    opens
}

/// `dimension_system::register_frustum_functions(DCM_frustum_functions *)` (0x3b16a0): the line number of the call.
///
/// # Panics
///
/// If the journal is open: the lines of a registration in a journal have no port (task B.7, part a).
pub fn register_frustum_functions<F, R>(s: &mut System<F>, work: impl FnOnce(&mut System<F>) -> R) -> R {
    let call = s
        .app
        .journaller()
        .call("DCM_register_frustum_functions", s.app.journal_system());
    assert!(
        !call.writes(),
        "the journal lines of DCM_register_frustum_functions with no table in an open journal have no port (task B.7, \
         part a)"
    );
    drop(call);
    work(s)
}

/// `dimension_system::register_frustum_functions(DCM_frustum_functions *)` (0x3b16a0) with the table of the call:
/// `function(field)` gives the address of the field `field` in the table, or 0. The two lines write the table in the
/// order of [`TABLE_ORDER`], and the second line ends with `: TRUE` for the result 1. The work gives the result.
/// O(n) in the 122 fields, plus the cost of `function`.
///
/// Measured in the journal of a COMSOL session (`DCM_JOU_OPT_ON` before the registration): the two lines
/// `DCM_register_frustum_functions ( &{ { "g_identify" %0x... } ... } )`, with `NULL` for each field with no function.
pub fn register_frustum_functions_with_table<F>(
    s: &mut System<F>,
    function: impl Fn(&str) -> usize,
    work: impl FnOnce(&mut System<F>) -> i32,
) -> i32 {
    let mut call = s
        .app
        .journaller()
        .call("DCM_register_frustum_functions", s.app.journal_system());
    call.line(|l| table_of(l, &function));
    let result = work(s);
    call.line(|l| {
        table_of(l, &function);
        l.returning().boolean(result);
    });
    result
}

/// `dimension_system::enquire_frustum_functions(DCM_frustum_functions *)` (0x3b1b30): the first line has the address
/// `table` of the output table. The second line has the table that the work wrote: the registered function of each
/// field, and `NULL` for a field with no function or with a default (`set_default_frustum(table, false)`, 0x550de0).
/// The call has no result. O(n) in the 122 fields.
///
/// Measured in the journal of a COMSOL session before the registration: `DCM_enquire_frustum_functions ( %0x... )`,
/// then `DCM_enquire_frustum_functions ( &{ { "g_identify" NULL } ... } )`.
pub fn enquire_frustum_functions<F: Application>(s: &mut System<F>, table: usize, work: impl FnOnce(&mut System<F>)) {
    let mut call = s
        .app
        .journaller()
        .call("DCM_enquire_frustum_functions", s.app.journal_system());
    call.line(|l| {
        l.pointer(table);
    });
    work(s);
    call.line(|l| frustum_table(l, &*s.app));
}

/// `dimension_system::set_option(DCM_option)` (0x3b0fe0).
pub fn set_option<F>(s: &mut System<F>, option: i32, work: impl FnOnce(&mut System<F>)) {
    let write = |l: &mut Line<'_>| enumeration(l, texts::DCM_option, option);
    api(s, "DCM_set_option", write, work, |l, ()| write(l));
}

/// `dimension_system::set_option(int, int)` (0x3b1160). The work gives the `DCM_set_option_return` value.
pub fn set_option2<F>(s: &mut System<F>, key: i32, value: i32, work: impl FnOnce(&mut System<F>) -> i32) -> i32 {
    let write = |l: &mut Line<'_>| {
        l.int(key).int(value);
    };
    api(s, "DCM_set_option2", write, work, |l, &result| {
        write(l);
        l.returning();
        enumeration(l, texts::DCM_set_option_return, result);
    })
}

/// `dimension_system::option_state(int, int *)` (0x3b1320) with the entry `DCM_option_state`, and
/// `dimension_system::option_default(int, int *)` (0x3b14e0) with the entry `DCM_option_default`: the first line
/// `( key %out )` with the output pointer `out`, the work, and the second line `( key value ) :
/// DCM_set_option_return`. The work gives the value that the call writes into the output and the
/// `DCM_set_option_return` value.
pub fn option_query<F>(
    s: &mut System<F>,
    name: &'static str,
    key: i32,
    out: usize,
    work: impl FnOnce(&mut System<F>) -> (i32, i32),
) -> (i32, i32) {
    let first = |l: &mut Line<'_>| {
        l.int(key).pointer(out);
    };
    api(s, name, first, work, |l, &(value, code)| {
        l.int(key).int(value).returning();
        enumeration(l, texts::DCM_set_option_return, code);
    })
}

/// `dimension_system::add_g(void *)` (0x39ca60). The work gives the C pointer of the new node, or null.
pub fn add_g<F, T>(s: &mut System<F>, app: usize, work: impl FnOnce(&mut System<F>) -> *mut T) -> *mut T {
    add_node(
        s,
        "DCM_add_g",
        |l| {
            l.pointer(app);
        },
        work,
    )
}

/// `dimension_system::add_e(void *)` (0x3a0540): the entry `DCM_add_e`, with the lines of `add_g`. The work gives the
/// C pointer of the new node, or null.
pub fn add_e<F, T>(s: &mut System<F>, app: usize, work: impl FnOnce(&mut System<F>) -> *mut T) -> *mut T {
    add_node(
        s,
        "DCM_add_e",
        |l| {
            l.pointer(app);
        },
        work,
    )
}

/// `dimension_system::add_e(double)` (0x3a06e0): the entry `DCM_add_e_value`. The two lines write the value with
/// `operator<<(double)`, and the second line adds the result. The work gives the C pointer of the new node, or null.
pub fn add_e_value<F, T>(s: &mut System<F>, value: f64, work: impl FnOnce(&mut System<F>) -> *mut T) -> *mut T {
    add_node(
        s,
        "DCM_add_e_value",
        |l| {
            l.double(value);
        },
        work,
    )
}

/// `dimension_system::add_e(void *, double)` (0x3a0890): the entry `DCM_add_e_pointer_value`. The two lines write the
/// application pointer and the value, and the second line adds the result. The work gives the C pointer of the new
/// node, or null.
pub fn add_e_pointer_value<F, T>(
    s: &mut System<F>,
    app: usize,
    value: f64,
    work: impl FnOnce(&mut System<F>) -> *mut T,
) -> *mut T {
    add_node(
        s,
        "DCM_add_e_pointer_value",
        |l| {
            l.pointer(app).double(value);
        },
        work,
    )
}

/// The coefficient argument of an add of a term ([`add_term`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TermCoefficient {
    /// The application pointer of the coefficient
    App(usize),
    /// The fixed value of `DCM_add_v_to_e_value`
    Value(f64),
}

/// `dimension_system::add_v_to_e(void *, e_node *, v_node *)` (0x3a0a60), `add_g_to_e(void *, e_node *, g_node *)`
/// (0x3a0e30), and `add_v_to_e(double, e_node *, v_node *)` (0x3a0c40): the entries `DCM_add_v_to_e`,
/// `DCM_add_g_to_e`, and `DCM_add_v_to_e_value`. The first line writes the coefficient (the application pointer, or
/// the value of `DCM_add_v_to_e_value` with `operator<<(double)`), the e node, and the node. The second line adds
/// `returning` and the result with `DCU_boolean`. The work gives the result.
///
/// # Panics
///
/// For an entry name that is not one of the three.
pub fn add_term<F>(
    s: &mut System<F>,
    name: &'static str,
    coefficient: TermCoefficient,
    [e, node]: [usize; 2],
    work: impl FnOnce(&mut System<F>) -> i32,
) -> i32 {
    assert!(
        matches!(name, "DCM_add_v_to_e" | "DCM_add_g_to_e" | "DCM_add_v_to_e_value"),
        "the entry {name} is not an add of a term with a port of its journal lines"
    );
    let write = |l: &mut Line<'_>| {
        match coefficient {
            TermCoefficient::App(app) => l.pointer(app),
            TermCoefficient::Value(value) => l.double(value),
        };
        l.pointer(e).pointer(node);
    };
    api(s, name, write, work, |l, &result| {
        write(l);
        l.returning().boolean(result);
    })
}

/// The lines of an add with one result node: the arguments of `write`, then the arguments, `returning`, and the C
/// pointer of the result.
fn add_node<F, T>(
    s: &mut System<F>,
    name: &'static str,
    write: impl Fn(&mut Line<'_>),
    work: impl FnOnce(&mut System<F>) -> *mut T,
) -> *mut T {
    api(s, name, &write, work, |l, result| {
        write(l);
        l.returning().pointer(result.addr());
    })
}

/// `dimension_system::application_pointer(g_node *)` (0x3ace10) and the forms of the other node kinds (0x3acfb0 thru
/// 0x3ad630): the journal names `DCM_application_pointer_g` thru `DCM_application_pointer_p` (not the C names). The
/// first line writes the node, and the second line the node, `returning`, and the application pointer. The work gives
/// the application pointer.
pub fn application_pointer<F>(
    s: &mut System<F>,
    name: &'static str,
    node: usize,
    work: impl FnOnce(&mut System<F>) -> *mut std::ffi::c_void,
) -> *mut std::ffi::c_void {
    add_node(
        s,
        name,
        |l| {
            l.pointer(node);
        },
        work,
    )
}

/// `dimension_system::change_pointer(g_node *, void *)` (0x3ab230) and the forms of the other node kinds (0x3ab3e0
/// thru 0x3aba60): the entries `DCM_change_g_pointer` thru `DCM_change_p_pointer`. The two lines are the same: the node
/// and the new application pointer.
pub fn change_pointer<F>(
    s: &mut System<F>,
    name: &'static str,
    node: usize,
    app: usize,
    work: impl FnOnce(&mut System<F>),
) {
    let write = |l: &mut Line<'_>| {
        l.pointer(node).pointer(app);
    };
    api(s, name, write, work, |l, ()| write(l));
}

/// `dimension_system::reset(g_node *)` (0x3a8a30) and the forms of the other node kinds (0x3a8bb0 thru 0x3a91b0): the
/// entries `DCM_reset_g` thru `DCM_reset_p`. The two lines are the same: the node.
pub fn reset_node<F>(s: &mut System<F>, name: &'static str, node: usize, work: impl FnOnce(&mut System<F>)) {
    let write = |l: &mut Line<'_>| {
        l.pointer(node);
    };
    api(s, name, write, work, |l, ()| write(l));
}

/// `dimension_system::last_evaluation_type()` (0x3b67c0) with `node` `None`, and the forms with a node (0x3b6940 thru
/// 0x3b7160) with `Some`: the entries `DCM_last_evaluation_type` and `DCM_last_evaluation_type_g` thru `_p`. The first
/// line writes the node, and the second line the node, `returning`, and the `DCM_evaluation_type`. The work gives the
/// evaluation type.
pub fn last_evaluation_type<F>(
    s: &mut System<F>,
    name: &'static str,
    node: Option<usize>,
    work: impl FnOnce(&mut System<F>) -> i32,
) -> i32 {
    let write = |l: &mut Line<'_>| {
        if let Some(node) = node {
            l.pointer(node);
        }
    };
    api(s, name, write, work, |l, &result| {
        write(l);
        l.returning();
        enumeration(l, texts::DCM_evaluation_type, result);
    })
}

/// `dimension_system::add_d(void *, g_node * ...)` with two, three, or four g nodes (0x39f400, 0x39f7e0, 0x39f9f0): the
/// entries `DCM_add_d`, `DCM_add_d3`, and `DCM_add_d4`. The work gives the C pointer of the new node, or null.
///
/// # Panics
///
/// For a count of g nodes that is not 2, 3, or 4.
pub fn add_d<F, T>(s: &mut System<F>, app: usize, gs: &[usize], work: impl FnOnce(&mut System<F>) -> *mut T) -> *mut T {
    let name = match gs.len() {
        2 => "DCM_add_d",
        3 => "DCM_add_d3",
        4 => "DCM_add_d4",
        n => panic!("dimension_system::add_d has no form with {n} g nodes"),
    };
    let write = |l: &mut Line<'_>| {
        l.pointer(app);
        for &g in gs {
            l.pointer(g);
        }
    };
    api(s, name, write, work, |l, result| {
        write(l);
        l.returning().pointer(result.addr());
    })
}

/// `dimension_system::add_r(void *, g_node *)` (0x39fe60). The work gives the C pointer of the new node, or null.
pub fn add_r<F, T>(s: &mut System<F>, app: usize, g: usize, work: impl FnOnce(&mut System<F>) -> *mut T) -> *mut T {
    let write = |l: &mut Line<'_>| {
        l.pointer(app).pointer(g);
    };
    api(s, "DCM_add_r", write, work, |l, result| {
        write(l);
        l.returning().pointer(result.addr());
    })
}

/// `dimension_system::add_offset_g(void *, g_node *)` (0x39cc10): the entry `DCM_add_offset_g`. The work gives the C
/// pointer of the new node, or null. The two lines write the application pointer and the parent with `operator<<`,
/// and the second line adds the result, as the lines of `add_r`.
pub fn add_offset_g<F, T>(
    s: &mut System<F>,
    app: usize,
    parent: usize,
    work: impl FnOnce(&mut System<F>) -> *mut T,
) -> *mut T {
    let write = |l: &mut Line<'_>| {
        l.pointer(app).pointer(parent);
    };
    api(s, "DCM_add_offset_g", write, work, |l, result| {
        write(l);
        l.returning().pointer(result.addr());
    })
}

/// `dimension_system::add_v(void *, d_node *)` (0x3a01c0): the entry `DCM_add_vd`. The work gives the C pointer of
/// the variable, or null. Measured in a COMSOL journal: `DCM_add_vd ( %av %d )`, then the callbacks, then
/// `DCM_add_vd ( %av %d ) : %v`.
pub fn add_vd<F, T>(s: &mut System<F>, app: usize, d: usize, work: impl FnOnce(&mut System<F>) -> *mut T) -> *mut T {
    let write = |l: &mut Line<'_>| {
        l.pointer(app).pointer(d);
    };
    api(s, "DCM_add_vd", write, work, |l, result| {
        write(l);
        l.returning().pointer(result.addr());
    })
}

/// `dimension_system::value(v_node *)` (0x3a4fb0): the entry `DCM_value`. The work gives the value. Measured in a
/// COMSOL journal: `DCM_value ( %v )`, then `DCM_value ( %v ) : 1.0390666902542236`.
pub fn value<F>(s: &mut System<F>, v: usize, work: impl FnOnce(&mut System<F>) -> f64) -> f64 {
    let write = |l: &mut Line<'_>| {
        l.pointer(v);
    };
    api(s, "DCM_value", write, work, |l, &result| {
        write(l);
        l.returning().double(result);
    })
}

/// `dimension_system::erase(g_node *)` (0x3a1fb0) and the forms of the other node kinds (0x3a2130 thru 0x3a2730): the
/// entries `DCM_erase_g` thru `DCM_erase_p`. The two lines are the same, and the call has no result. Measured in a
/// COMSOL journal: `DCM_erase_g ( %g )`, then the `erased_node` callbacks, then `DCM_erase_g ( %g )`.
///
/// # Panics
///
/// For an entry name that is not one of the six.
pub fn erase<F>(s: &mut System<F>, name: &'static str, node: usize, work: impl FnOnce(&mut System<F>)) {
    assert!(
        matches!(
            name,
            "DCM_erase_g" | "DCM_erase_d" | "DCM_erase_r" | "DCM_erase_v" | "DCM_erase_e" | "DCM_erase_p"
        ),
        "the entry {name} is not an erase entry with a port of its journal lines"
    );
    let write = |l: &mut Line<'_>| {
        l.pointer(node);
    };
    api(s, name, write, work, |l, ()| write(l));
}

/// `dimension_system::fix(g_node *)`.
pub fn fix<F>(s: &mut System<F>, g: usize, work: impl FnOnce(&mut System<F>)) {
    let write = |l: &mut Line<'_>| {
        l.pointer(g);
    };
    api(s, "DCM_fix", write, work, |l, ()| write(l));
}

/// `dimension_system::reset(int)`: the argument is a Boolean in the journal (`DCM_reset ( FALSE )`).
pub fn reset<F>(s: &mut System<F>, n: i32, work: impl FnOnce(&mut System<F>)) {
    let write = |l: &mut Line<'_>| {
        l.boolean(n);
    };
    api(s, "DCM_reset", write, work, |l, ()| write(l));
}

/// Write the count `n` and the array of the g nodes of a method of `dimension_system` (`g_node **`): `[`, the C
/// pointer of each node, and `]` for an array (`gns`), else `ERROR-> NULL` (`pointer_error`, 0xb6e4c0) if `n` is not 0,
/// or `NULL`. O(n).
fn counted_nodes(l: &mut Line<'_>, n: i32, gns: Option<&[usize]>) {
    l.int(n);
    match gns {
        Some(pointers) => {
            l.token("[");
            for &pointer in pointers {
                l.pointer(pointer);
            }
            l.token("]");
        }
        None if n != 0 => {
            l.token("ERROR->").token("NULL");
        }
        None => {
            l.pointer(0);
        }
    }
}

/// `dimension_system::re_evaluate(int, g_node **, int, DCM_solving_mode)` (0x3a9dc0). `gns` gives the C pointers of
/// the `n` g nodes, or `None` for a null array. The work gives the `DCM_evaluation_type` value. O(n).
pub fn re_evaluate<F>(
    s: &mut System<F>,
    n: i32,
    gns: Option<&[usize]>,
    flag: i32,
    mode: i32,
    work: impl FnOnce(&mut System<F>) -> i32,
) -> i32 {
    let write = |l: &mut Line<'_>| {
        counted_nodes(l, n, gns);
        l.boolean(flag);
        enumeration(l, texts::DCM_solving_mode, mode);
    };
    api(s, "DCM_re_evaluate", write, work, |l, &result| {
        write(l);
        l.returning();
        enumeration(l, texts::DCM_evaluation_type, result);
    })
}

/// `dimension_system::evaluate(int, g_node **, DCM_solving_mode)` (0x3a9350), the method of `DCM_evaluate`,
/// `DCM_evaluate_mode`, and `DCM_evaluate_sr`: the entry `DCM_evaluate` with the count, the pointer of the node array,
/// and the solving mode. `gns` gives the C pointers of the `n` g nodes, or `None` for a null array. The work gives the
/// `DCM_evaluation_type` value. Measured in a journal of the original:
/// `DCM_evaluate ( 0 NULL DCM_STANDARD_SOLVE ) : DCM_FULL_EVAL`. O(n).
pub fn evaluate<F>(
    s: &mut System<F>,
    n: i32,
    gns: Option<&[usize]>,
    mode: i32,
    work: impl FnOnce(&mut System<F>) -> i32,
) -> i32 {
    let write = |l: &mut Line<'_>| {
        counted_nodes(l, n, gns);
        enumeration(l, texts::DCM_solving_mode, mode);
    };
    api(s, "DCM_evaluate", write, work, |l, &result| {
        write(l);
        l.returning();
        enumeration(l, texts::DCM_evaluation_type, result);
    })
}

/// The arguments of `DCM_autoconstrain2` (`DCM_autocon_options`) for its journal lines.
#[derive(Clone, Copy, Debug)]
pub struct AutoconArguments<'a> {
    /// The `DCM_autocon_version` (+0)
    pub version: i32,
    /// The linear and the angular tolerance (+8, +16)
    pub tolerances: [f64; 2],
    /// The mask (+24)
    pub mask: i32,
    /// The second mask (+28): the lines of `DCM_AUTOCON_VERSION_2` give `min(mask2, 63)` (an unsigned minimum)
    pub mask2: i32,
    /// The C pointers of the g nodes of the six lists (+32 thru +120). An empty list has a null array.
    pub lists: [&'a [usize]; 6],
    /// The `DCM_solving_mode` (+124)
    pub mode: i32,
    /// The `DCM_autocon_check_movement` (+128)
    pub check: i32,
    /// The two tolerances of the movement check (+136, +144)
    pub movement: [f64; 2],
}

/// `dimension_system::autoconstrain(DCM_autocon_options *)` (0x3b4de0): the entry `DCM_autoconstrain2`. The work
/// gives the `DCM_autocon_result`. O(n) in the listed nodes.
///
/// The two lines: the version, the two tolerances, the mask, for `DCM_AUTOCON_VERSION_2` (1) the second mask with
/// the maximum 63, then each list as `[ %g ... ]` (or `NULL` for a null array) with its count, the solving mode, the
/// movement check, and the two movement tolerances. The second line adds `: RESULT`. The object at the manager globals
/// +344 (slot 5 before the work) has no port, as in [`journal_by_name`].
pub fn autoconstrain2<F>(
    s: &mut System<F>,
    args: &AutoconArguments<'_>,
    work: impl FnOnce(&mut System<F>) -> i32,
) -> i32 {
    let write = |l: &mut Line<'_>| {
        enumeration(l, texts::DCM_autocon_version, args.version);
        l.double(args.tolerances[0]).double(args.tolerances[1]).int(args.mask);
        if args.version == 1 {
            let mask2 = u32::from_ne_bytes(args.mask2.to_ne_bytes()).min(63);
            l.int(i32::try_from(mask2).unwrap_or(63));
        }
        for list in args.lists {
            if list.is_empty() {
                l.pointer(0);
            } else {
                l.token("[");
                for &pointer in list {
                    l.pointer(pointer);
                }
                l.token("]");
            }
            l.int(i32::try_from(list.len()).unwrap_or(i32::MAX));
        }
        enumeration(l, texts::DCM_solving_mode, args.mode);
        enumeration(l, texts::DCM_autocon_check_movement, args.check);
        l.double(args.movement[0]).double(args.movement[1]);
    };
    api(s, "DCM_autoconstrain2", write, work, |l, &result| {
        write(l);
        l.returning();
        enumeration(l, texts::DCM_autocon_result, result);
    })
}

/// The arguments of `dimension_system::dynamic_evaluate` for its journal lines.
#[derive(Clone, Copy, Debug)]
pub struct DragArguments<'a> {
    /// The C pointers of the dragged g nodes
    pub nodes: &'a [usize],
    /// The transform of each g node
    pub matrices: &'a [[[f64; 3]; 3]],
    /// The value of each drag
    pub values: &'a [f64],
    /// The `DCM_dragging_transformation` of each drag
    pub transformations: &'a [i32],
    /// The address of the output `DCM_dragging_result`
    pub result: usize,
    /// The `DCM_dragging_option`
    pub option: i32,
    /// The `DCM_solving_mode`
    pub mode: i32,
}

/// `dimension_system::dynamic_evaluate(int, g_node **, double (**)[3], double *, DCM_dragging_transformation *,
/// DCM_dragging_result *, DCM_dragging_option, DCM_solving_mode)` (0x3a7540): the entry `DCM_dynamic_evaluateg`. The
/// work gives the `DCM_evaluation_type` and the `DCM_dragging_result` values. O(n) in the drags.
///
/// # Panics
///
/// For a null output of the dragging result: its lines are not measured (task B.7).
pub fn dynamic_evaluate<F>(
    s: &mut System<F>,
    args: &DragArguments<'_>,
    work: impl FnOnce(&mut System<F>) -> (i32, i32),
) -> (i32, i32) {
    assert!(
        args.result != 0 || !s.app.journaller().is_open(),
        "the journal of dynamic_evaluate with a null dragging result is not measured (task B.7)"
    );
    let count = i32::try_from(args.nodes.len()).unwrap_or(i32::MAX);
    let inputs = |l: &mut Line<'_>| {
        l.int(count).token("[");
        for &node in args.nodes {
            l.pointer(node);
        }
        l.token("]").token("[");
        for matrix in args.matrices {
            l.transform(matrix);
        }
        l.token("]").token("[");
        for &value in args.values {
            l.double(value);
        }
        l.token("]").token("[");
        for &kind in args.transformations {
            enumeration(l, texts::DCM_dragging_transformation, kind);
        }
        l.token("]");
    };
    let tail = |l: &mut Line<'_>| {
        enumeration(l, texts::DCM_dragging_option, args.option);
        enumeration(l, texts::DCM_solving_mode, args.mode);
    };
    let first = |l: &mut Line<'_>| {
        inputs(l);
        l.pointer(args.result);
        tail(l);
    };
    api(s, "DCM_dynamic_evaluateg", first, work, |l, &(result, outcome)| {
        inputs(l);
        l.contents_enum(texts::DCM_dragging_result(outcome), outcome);
        tail(l);
        l.returning();
        enumeration(l, texts::DCM_evaluation_type, result);
    })
}

/// `dimension_system::undo_evaluation(DCM_undo_mode)` (0x3aabc0): `DCM_undo_evaluation ( DCM_UNDO_TO_INITIAL )` in
/// the two lines (measured).
pub fn undo_evaluation<F>(s: &mut System<F>, mode: i32, work: impl FnOnce(&mut System<F>)) {
    let write = |l: &mut Line<'_>| enumeration(l, texts::DCM_undo_mode, mode);
    api(s, "DCM_undo_evaluation", write, work, |l, ()| write(l));
}

/// `dimension_system::constraint_balance(int *, int *, int *)`. `outputs` gives the three output pointers. The work
/// gives the `DCM_constraint_balance_result` value and the three counts.
pub fn constraint_balance<F>(
    s: &mut System<F>,
    outputs: [usize; 3],
    work: impl FnOnce(&mut System<F>) -> (i32, [i32; 3]),
) -> (i32, [i32; 3]) {
    let first = |l: &mut Line<'_>| {
        for pointer in outputs {
            l.pointer(pointer);
        }
    };
    api(s, "DCM_constraint_balance", first, work, |l, (result, counts)| {
        for count in counts {
            l.contents(&count.to_string());
        }
        l.returning();
        enumeration(l, texts::DCM_constraint_balance_result, *result);
    })
}

/// `dimension_system::status(g_node *)` (0x3a3b20) and the forms of the other node kinds (0x3a3cc0 thru 0x3a4340): the
/// entries `DCM_status_g` thru `DCM_status_p`. The work gives the status value. A variable and a p node have a
/// `g_node_status` (measured in a COMSOL journal: `DCM_status_v ( %v ) : G_WELL_DEFINED`), and an e node has a
/// `d_node_status`.
///
/// # Panics
///
/// For an entry name that is not one of the six.
pub fn status<F>(s: &mut System<F>, name: &'static str, node: usize, work: impl FnOnce(&mut System<F>) -> i32) -> i32 {
    let text: fn(i32) -> Option<&'static str> = match name {
        "DCM_status_g" | "DCM_status_v" | "DCM_status_p" => texts::g_node_status,
        "DCM_status_d" | "DCM_status_r" | "DCM_status_e" => texts::d_node_status,
        _ => panic!("the entry {name} is not a status entry"),
    };
    let write = |l: &mut Line<'_>| {
        l.pointer(node);
    };
    api(s, name, write, work, |l, &result| {
        write(l);
        l.returning();
        enumeration(l, text, result);
    })
}

/// The destructor of `dimension_system` (0x39c6f0): the entry `DCM_delete_dimension_system ( )` around the delete,
/// then the close of the journal.
pub fn delete<F, R>(s: System<F>, work: impl FnOnce(System<F>) -> R) -> R {
    let journaller = s.app.journaller().clone();
    let mut call = journaller.call("DCM_delete_dimension_system", s.app.journal_system());
    call.line(|_| {});
    let result = work(s);
    call.line(|_| {});
    drop(call);
    journaller.close();
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::TestApp;

    /// Return the text of the panic of `work`, or `None` if it does not panic.
    fn panic_text(work: impl FnOnce()) -> Option<String> {
        let payload = std::panic::catch_unwind(std::panic::AssertUnwindSafe(work)).err()?;
        payload
            .downcast_ref::<String>()
            .cloned()
            .or_else(|| payload.downcast_ref::<&str>().map(|text| (*text).to_owned()))
    }

    #[test]
    fn the_open_stops_at_each_part_with_no_port() {
        // Each stop comes before the file opens, thus the test makes no file. `DCM_JOU_OPT_MATHS_FRU_ON` only sets the
        // manager globals byte +145, and the lines of an external solution stop where the maths frustum writes them.
        let name = c"/nonexistent-directory/a.jou";
        let mut s = System::new(TestApp::default(), 1e-8, 1000.0);
        let _ = journal_by_name(&mut s, Some(name), 33, 0);
        assert!(s.globals.maths_journal);
        s.stop_at_maths_frustum_lines(100, 200);
        let text = panic_text(|| s.stop_at_maths_frustum_lines(101, 200)).expect("a stop for an external solution");
        assert!(text.contains("maths frustum"), "{text}");

        // An API call with no port of its lines takes one number with no guess. A frustum default with no port of its
        // lines (refer to `AppFrustum::unported`) makes a guess, and the open stops.
        let mut s = System::new(TestApp::default(), 1e-8, 1000.0);
        api_guard(&s, "DCM_enquire_transform_from_initial2");
        assert_eq!(s.app.journaller().last_line(), 0, "the call takes one number");
        assert_eq!(s.app.journaller().guessed(), None);
        s.app.journaller().guess("DCM_spline_status");
        let text = panic_text(|| {
            let _ = journal_by_name(&mut s, Some(name), 1, 0);
        })
        .expect("a stop for a guessed number");
        assert!(text.contains("DCM_spline_status"), "{text}");

        // The port keeps only the build version as the behaviour version, thus the stop of a different version has no
        // test.
        let s = System::new(TestApp::default(), 1e-8, 1000.0);
        api_guard(&s, "DCM2_set_all_numerical");
        assert_eq!(s.app.journaller().last_line(), -1, "the backdoor takes no line number");
        assert_eq!(s.app.journaller().guessed(), None);
        assert!(!s.app.journaller().is_open());
    }

    /// A new directory of a test. The drop removes it with its files, also after a failed assertion.
    struct TestDirectory(std::path::PathBuf);

    impl TestDirectory {
        /// Make the directory `name` in the temporary directory of the system.
        fn new(name: &str) -> Self {
            let path = std::env::temp_dir().join(format!("{name}-{}", std::process::id()));
            std::fs::create_dir_all(&path).expect("make the directory");
            Self(path)
        }
    }

    impl Drop for TestDirectory {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }

    #[test]
    fn a_second_journal_call_writes_its_entry_and_closes_the_file() {
        let directory = TestDirectory::new("dcm-core-journal2");
        let path = directory.0.join("b.jou");
        let name = std::ffi::CString::new(path.to_string_lossy().into_owned()).expect("no zero byte");
        let mut s = System::new(TestApp::default(), 1e-8, 1000.0);
        s.app.set_journal_system(0x10);
        assert!(journal(&mut s, &name));
        assert!(!journal(&mut s, &name));
        assert!(!s.app.journaller().is_open());
        let text = std::fs::read_to_string(&path)
            .expect("read the journal")
            .replace("\\\n", "");
        let lines: Vec<&str> = text.lines().collect();
        let quoted = format!("\"{}\"", path.display());
        assert_eq!(lines[lines.len() - 4], format!("3 %0x10 -> DCM_journal2 ( {quoted} )"));
        assert!(lines[lines.len() - 3].starts_with(&format!("3 %0x10 -> DCM_journal2 ( {quoted} ) : TRUE (")));
        assert_eq!(lines[lines.len() - 2], format!("4 %0x10 -> DCM_journal2 ( {quoted} )"));
        assert!(lines[lines.len() - 1].starts_with(&format!("4 %0x10 -> DCM_journal2 ( {quoted} ) : FALSE (")));
    }

    /// The first line of `DCM_register_frustum_functions` in the journal 1 of the COMSOL session of `Erase.java`
    /// (`j_erase_orig.1.jou`, the lines 136 thru 175), with the wraps of the original.
    const COMSOL_REGISTRATION: &str = r#"10 %0x7f699204fa50 -> DCM_register_frustum_functions ( &{ { "g_identify" %0x7f69804464a0 } { "point_point" \
%0x7f69804464b0 } { "line_point" %0x7f69804464d0 } { "line_direction" %0x7f69804464f0 } { "circle_center" \
%0x7f6980446540 } { "circle_radius" %0x7f6980446560 } { "set_radius" %0x7f6980446590 } { "ellipse_center" \
%0x7f69804465c0 } { "ellipse_direction" %0x7f69804465e0 } { "ellipse_major_radius" %0x7f6980446600 } { \
"ellipse_minor_radius" %0x7f6980446610 } { "set_major_radius" %0x7f6980446620 } { "set_minor_radius" %0x7f6980446650 \
} { "circle_allow_zero_radius" %0x7f6980446570 } { "circle_allow_inversion" %0x7f6980446580 } { "transform" \
%0x7f6980446510 } { "scale_transform" NULL } { "bi_scale_transform" NULL } { "dimension_type" %0x7f69804466a0 } { \
"equal_value_dimension_type" NULL } { "dimension_value" %0x7f69804466b0 } { "directed_distance" %0x7f69804466c0 } { \
"dimension_point" %0x7f6980446730 } { "dimension_point_update" %0x7f6980446740 } { "equal_distance_dimension_point" \
%0x7f69804467f0 } { "equal_distance_dimension_point_update" %0x7f6980446800 } { "pattern_multiplier" %0x7f69804468a0 \
} { "pattern_2d_multipliers" %0x7f69804468b0 } { "pattern_value_update" %0x7f69804468c0 } { "pattern_2d_value_update" \
%0x7f69804468f0 } { "size_transform" NULL } { "pattern_start_value" NULL } { "pattern_2d_start_value" NULL } { \
"size_start_value" NULL } { "circle_inverted" NULL } { "circle_just_inverted" NULL } { "parametric_limits" NULL } { \
"parametric_period" NULL } { "parametric_evaluator" NULL } { "parametric_direction" NULL } { "parametric_regenerate" \
NULL } { "parametric_undo_regenerate" NULL } { "parametric_n_discons" NULL } { "parametric_discon_data" NULL } { \
"p_node_discon_side" NULL } { "parametric_extension_data" NULL } { "parametric_extension_parameters" NULL } { \
"parametric_extension_evaluator" NULL } { "dimension_parameter" %0x7f6980446770 } { "dimension_parameters" \
%0x7f69804467b0 } { "dimension_parameter_update" %0x7f6980446780 } { "dimension_parameters_update" %0x7f69804467c0 } \
{ "equal_distance_dimension_parameter" %0x7f6980446840 } { "equal_distance_dimension_parameter_update" \
%0x7f6980446850 } { "ellipse_dimension_parameter" %0x7f6980446680 } { "offset_orientation" NULL } { "offset_distance" \
NULL } { "update_offset_data" NULL } { "spline_update" NULL } { "spline_changed" %0x7f6980446690 } { "spline_status" \
NULL } { "conic_update" NULL } { "conic_changed" NULL } { "variable_start_value" %0x7f6980446980 } { \
"variable_new_value" %0x7f6980446990 } { "variable_dist_start_sign" NULL } { "variable_angle_value" NULL } { \
"equation_type" %0x7f69804469c0 } { "equation_constant_value" %0x7f69804469d0 } { "equation_coefficient_value" \
%0x7f69804469e0 } { "equation_derivative_value" %0x7f6980446a10 } { "equation_p_node_derivative_value" \
%0x7f6980446a30 } { "equation_residual" %0x7f69804469f0 } { "inequality_minimum" NULL } { "inequality_maximum" NULL } \
{ "g_status" NULL } { "new_underdefined_status" NULL } { "v_status" NULL } { "d_status" NULL } { "e_status" NULL } { \
"p_status" NULL } { "abort_dcm" %0x7f6980446b70 } { "abort" NULL } { "resolve_zero_diamond" NULL } { \
"equal_derivative_alignment" NULL } { "tangent_alignment" %0x7f69804466f0 } { "normal_alignment" NULL } { \
"dimension_alignment" %0x7f69804466e0 } { "symmetry_alignment" NULL } { "circular_pattern_alignment" NULL } { \
"dimension_rigid" %0x7f6980446720 } { "winding_angle_start_value" %0x7f6980446890 } { "winding_angle_new_value" NULL \
} { "g_transform_bias" NULL } { "v_transform_bias" NULL } { "autodim_weight" NULL } { "autodim_dir_weight" NULL } { \
"automatic_dimension" NULL } { "automatic_dir_dimension" NULL } { "autocon_weight" NULL } { "autocon_weight3" NULL } \
{ "automatic_class" NULL } { "automatic_constraint" NULL } { "automatic_constraint3" NULL } { "deduced_class" NULL } \
{ "deduced_constraint" NULL } { "deduced_constraint4" NULL } { "erased_node" %0x7f6980446a50 } { \
"integration_debug_message" %0x7f6980446b80 } { "debug_message" NULL } { "scaling_centre" NULL } { "scale_direction" \
NULL } { "relative_transform_transform" %0x7f6980446960 } { "copy_transform" %0x7f6980446920 } { \
"update_copy_transform" %0x7f6980446930 } { "dimension_half_space" %0x7f6980446700 } { "equal_distance_half_space" \
NULL } { "dd_alignment" %0x7f69804466d0 } { "d_satisfied_status" NULL } { "r_satisfied_status" NULL } { \
"e_satisfied_status" NULL } { "run_multiple_tasks" NULL } } )"#;

    /// Return the address of each field of the table in [`COMSOL_REGISTRATION`]. O(n) in the text.
    fn comsol_table() -> std::collections::HashMap<String, usize> {
        let text = COMSOL_REGISTRATION.replace("\\\n", "");
        let tokens: Vec<&str> = text.split(' ').collect();
        tokens
            .windows(2)
            .filter_map(|pair| {
                let name = pair[0].strip_prefix('"')?.strip_suffix('"')?;
                let address = match pair[1] {
                    "NULL" => 0,
                    text => usize::from_str_radix(text.strip_prefix("%0x")?, 16).ok()?,
                };
                Some((name.to_owned(), address))
            })
            .collect()
    }

    #[test]
    fn the_enquire_and_the_registration_in_an_open_journal_write_the_lines_of_the_original() {
        let directory = TestDirectory::new("dcm-core-journal-register");
        let path = directory.0.join("r.jou");
        let name = std::ffi::CString::new(path.to_string_lossy().into_owned()).expect("no zero byte");
        let mut s = System::new(TestApp::default(), 1e-8, 1000.0);
        s.app.set_journal_system(0x7f69_9204_fa50);
        // The calls of COMSOL before the registration: the lines 0 thru 8.
        assert!(journal_by_name(&mut s, Some(&name), 1, 0));
        for option in [
            dcm_types::ffi::DCM_option::DCM_OP_USE_WORST_PARTIAL_STATUS_ON,
            dcm_types::ffi::DCM_option::DCM_OP_CHAIN_SOLVING_ON,
            dcm_types::ffi::DCM_option::DCM_OP_ABORT_ON,
        ] {
            set_option(&mut s, option.0, |_| ());
        }
        for key in [17703, 10440] {
            set_option2(&mut s, key, 0, |_| 0);
        }
        enquire_frustum_functions(&mut s, 0x7f69_9d9f_c718, |_| ());
        let table = comsol_table();
        assert_eq!(table.len(), TABLE_ORDER.len());
        let result = register_frustum_functions_with_table(&mut s, |field| table[field], |_| 1);
        assert_eq!(result, 1);
        drop(s);
        let text = std::fs::read_to_string(&path).expect("read the journal");
        drop(directory);
        // The raw text: the enquire of the lines 100 and 101 thru 135, and the registration of the lines 136 thru 175.
        let start = text
            .find("9 %0x7f699204fa50 -> DCM_enquire")
            .expect("the line of the enquire");
        let raw: Vec<&str> = text[start..].lines().collect();
        assert_eq!(
            raw[0],
            "9 %0x7f699204fa50 -> DCM_enquire_frustum_functions ( %0x7f699d9fc718 )"
        );
        assert_eq!(
            raw[1],
            "9 %0x7f699204fa50 -> DCM_enquire_frustum_functions ( &{ { \"g_identify\" NULL } { \"point_point\" NULL } { \
             \"line_point\" \\"
        );
        assert!(
            raw[35].starts_with("\"run_multiple_tasks\" NULL } } ) (0."),
            "{}",
            raw[35]
        );
        let registration: Vec<&str> = COMSOL_REGISTRATION.lines().collect();
        assert_eq!(raw[36..76], registration[..]);
        // The second line of the original (the lines 176 thru 215) is the first line with the result.
        let joined = raw[76..].join("\n").replace("\\\n", "");
        let expected = COMSOL_REGISTRATION
            .replace("\\\n", "")
            .replace(" } } )", " } } ) : TRUE (0.");
        assert!(joined.starts_with(&expected), "{joined}");
    }

    #[test]
    fn the_lines_of_the_variable_calls_and_of_the_erase_have_the_form_of_the_original() {
        let directory = TestDirectory::new("dcm-core-journal-variables");
        let path = directory.0.join("v.jou");
        let name = std::ffi::CString::new(path.to_string_lossy().into_owned()).expect("no zero byte");
        let mut s = System::new(TestApp::default(), 1e-8, 1000.0);
        s.app.set_journal_system(0x10);
        assert!(journal_by_name(&mut s, Some(&name), 1, 0));
        let v = add_vd(&mut s, 0xdc0_0080, 0x70, |_| {
            std::ptr::without_provenance_mut::<u8>(0x80)
        });
        assert_eq!(v.addr(), 0x80);
        // The status 10 of the record of `x2_comsol_measure`, `G_WELL_DEFINED` in the journal of COMSOL.
        assert_eq!(status(&mut s, "DCM_status_v", 0x80, |_| 10), 10);
        assert!((value(&mut s, 0x80, |_| 1.039_066_690_254_223_6) - 1.039_066_690_254_223_6).abs() < f64::EPSILON);
        erase(&mut s, "DCM_erase_d", 0x30, |_| ());
        erase(&mut s, "DCM_erase_g", 0, |_| ());
        erase(&mut s, "DCM_erase_r", 0x40, |_| ());
        let stop = panic_text(|| erase(&mut s, "DCM_erase_x", 0x40, |_| ())).expect("a stop");
        assert!(stop.contains("DCM_erase_x"), "{stop}");
        drop(s);
        let text = std::fs::read_to_string(&path).expect("read the journal");
        drop(directory);
        let untimed: Vec<&str> = text
            .lines()
            .skip_while(|line| !line.contains("DCM_add_vd"))
            .map(|line| line.rsplit_once(" (0.").map_or(line, |(head, _)| head))
            .collect();
        // The forms of the journal of the COMSOL session of `Erase.java` (`j_erase_orig.1.jou`, the lines 298 thru 302
        // and 963 thru 980), and of `j_erase_orig.0.jou` for `DCM_erase_d`.
        assert_eq!(
            untimed,
            [
                "4 %0x10 -> DCM_add_vd ( %0xdc00080 %0x70 )",
                "4 %0x10 -> DCM_add_vd ( %0xdc00080 %0x70 ) : %0x80",
                "5 %0x10 -> DCM_status_v ( %0x80 )",
                "5 %0x10 -> DCM_status_v ( %0x80 ) : G_WELL_DEFINED",
                "6 %0x10 -> DCM_value ( %0x80 )",
                "6 %0x10 -> DCM_value ( %0x80 ) : 1.0390666902542236",
                "7 %0x10 -> DCM_erase_d ( %0x30 )",
                "7 %0x10 -> DCM_erase_d ( %0x30 )",
                "8 %0x10 -> DCM_erase_g ( NULL )",
                "8 %0x10 -> DCM_erase_g ( NULL )",
                "9 %0x10 -> DCM_erase_r ( %0x40 )",
                "9 %0x10 -> DCM_erase_r ( %0x40 )",
            ]
        );
    }

    #[test]
    fn the_lines_of_dimension_alignment_have_the_form_of_the_original() {
        let directory = TestDirectory::new("dcm-core-journal-alignment");
        let path = directory.0.join("a.jou");
        let name = std::ffi::CString::new(path.to_string_lossy().into_owned()).expect("no zero byte");
        let mut s = System::new(TestApp::default(), 1e-8, 1000.0);
        s.app.set_journal_system(0x10);
        assert!(journal_by_name(&mut s, Some(&name), 1, 0));
        let answer = s.app.dimension_alignment(dcm_types::AppPtr::from_addr(0xdc0_0040));
        drop(s);
        let text = std::fs::read_to_string(&path).expect("read the journal");
        drop(directory);
        let lines: Vec<&str> = text
            .lines()
            .skip_while(|line| !line.contains("DCM_dimension_alignment"))
            .map(|line| line.rsplit_once(" (0.").map_or(line, |(head, _)| head))
            .filter(|line| !line.trim_start().starts_with('#'))
            .collect();
        let value = texts::DCM_alignment(answer.0).expect("a text of the answer");
        // The form of the journal 0 of the COMSOL session of `Erase.java` (`j_erase_orig.0.jou`, the lines 1298 and
        // 1299): `DCM_dimension_alignment ( %d )`, then `DCM_dimension_alignment ( %d ) : DCM_ALIGNMENT_NOT_SPECIFIED`.
        // There the call is in a `DCM_add_d`, thus it has the indent of the depth 1. Here no API call holds it.
        assert_eq!(
            lines,
            [
                "4 DCM_dimension_alignment ( %0xdc00040 )".to_owned(),
                format!("4 DCM_dimension_alignment ( %0xdc00040 ) : {value}"),
            ]
        );
    }

    /// `already_opened` (0xb6a040) reads the list of all the opened names, not the name of the open file: with B open,
    /// a call with the name A of the first file opens nothing, and its entry goes into B (measured with `gdb`). After
    /// the close, the open of A appends to A.
    #[test]
    fn a_name_that_the_journaller_opened_before_opens_no_file_while_a_journal_is_open() {
        let directory = TestDirectory::new("dcm-core-journal-already-opened");
        let [a, b] = ["a.jou", "b.jou"].map(|file| directory.0.join(file));
        let [name_a, name_b] =
            [&a, &b].map(|path| std::ffi::CString::new(path.to_string_lossy().into_owned()).expect("no zero byte"));
        let read = |path: &std::path::Path| std::fs::read_to_string(path).expect("read the journal");
        let mut s = System::new(TestApp::default(), 1e-8, 1000.0);
        s.app.set_journal_system(0x10);
        assert!(journal_by_name(&mut s, Some(&name_a), 1, 0));
        assert!(journal_by_name(&mut s, Some(&name_b), 1, 0));
        let first = read(&a);
        assert!(journal_by_name(&mut s, Some(&name_a), 1, 0));
        assert_eq!(s.app.journaller().open_name(), Some(b.to_string_lossy().into_owned()));
        assert_eq!(read(&a), first, "the file A does not change");
        let entry = format!("DCM_journal_by_name ( \"{}\" [ DCM_JOU_OPT_ON ] 0 )", a.display());
        let in_b = read(&b).replace("\\\n", "");
        assert_eq!(in_b.lines().filter(|line| line.contains(&entry)).count(), 2);
        assert!(!journal_by_name(&mut s, Some(&name_a), 0, 0));
        assert!(!s.app.journaller().is_open());
        assert!(journal_by_name(&mut s, Some(&name_a), 1, 0));
        let again = read(&a);
        assert!(
            again.starts_with(&first) && again.len() > first.len(),
            "the second open appends"
        );
        drop(s);
        drop(directory);
    }

    #[test]
    fn a_null_name_and_a_long_name_open_no_journal() {
        let mut s = System::new(TestApp::default(), 1e-8, 1000.0);
        assert!(!journal_by_name(&mut s, None, 1, 0));
        assert_eq!(s.app.journaller().options(), (0, 0));
        let long = std::ffi::CString::new(vec![b'a'; 4096]).expect("no zero byte");
        assert!(!journal_by_name(&mut s, Some(&long), 1, 0));
        assert!(!s.app.journaller().is_open());
        assert_eq!(
            s.app.journaller().last_line(),
            0,
            "only the null name takes a line number"
        );
    }

    #[test]
    fn the_table_order_has_each_field_one_time() {
        let mut order = TABLE_ORDER.to_vec();
        order.sort_unstable();
        let mut fields: Vec<&str> = dcm_frustum::FIELDS.iter().map(|field| field.name).collect();
        fields.sort_unstable();
        assert_eq!(order, fields);
    }

    #[test]
    fn a_journal_has_the_header_the_simulated_state_and_the_entries() {
        let directory = TestDirectory::new("dcm-core-journal");
        let path = directory.0.join("a.jou");
        let name = std::ffi::CString::new(path.to_string_lossy().into_owned()).expect("a path with no zero byte");
        let mut app = TestApp::default();
        app.shapes
            .insert(0xdc0_0010, crate::system::test_app::Shape::Point([3.5, -2.0]));
        let mut s = System::new(app, 1e-8, 1000.0);
        s.app.set_journal_system(0x10);
        register_frustum_functions(&mut s, |_| ());
        assert!(journal_by_name(&mut s, Some(&name), 1, 0));
        let g = add_g(&mut s, 0xdc0_0010, |s| {
            let added = s.add_g(dcm_types::AppPtr::from_addr(0xdc0_0010));
            std::ptr::without_provenance_mut::<u8>(usize::from(added.is_some()) * 0x20)
        });
        assert_eq!(g.addr(), 0x20);
        api_guard(&s, "DCM_status_g");
        let text = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            api_guard(&s, "DCM_enquire_transform_from_initial2");
        }));
        assert!(text.is_err(), "an API call with no port of its lines stops");
        delete(s, |s| drop(s.delete()));
        let text = std::fs::read_to_string(&path).expect("read the journal");
        drop(directory);
        assert!(text.lines().all(|line| line.len() <= 119));
        let text = text.replace("\\\n", "");
        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(
            lines[..5],
            [
                "# DCM journal file. Copyright 2025 Siemens.",
                "# DCM2 version 78.3.0",
                "# DCM2 Build Date/Time Mar 27 2025 10:10:38",
                "#",
                "# Platform: the Rust port dcm-rs",
            ]
        );
        assert_eq!(
            lines[6],
            "1 %0x10 -> DCM_dimension_system ( 1e-08 999.99999999999989 NULL )"
        );
        assert!(lines[7].starts_with("1 %0x10 -> DCM_dimension_system ( 1e-08 999.99999999999989 NULL ) ("));
        assert!(lines[8].starts_with("2 %0x10 -> DCM_register_frustum_functions0 ( &{ { \"g_identify\" NULL }"));
        assert_eq!(
            lines[12],
            format!(
                "4 %0x10 -> DCM_journal_by_name ( \"{}\" [ DCM_JOU_OPT_ON ] 0 )",
                path.display()
            )
        );
        let untimed: Vec<&str> = lines[14..20]
            .iter()
            .map(|line| line.rsplit_once(" (0.").map_or(*line, |(head, _)| head))
            .collect();
        assert_eq!(
            untimed[..3],
            [
                "5 %0x10 -> DCM_add_g ( %0xdc00010 )",
                "    6 DCM_g_identify ( %0xdc00010 )",
                "    6 DCM_g_identify ( %0xdc00010 ) : DCM_POINT",
            ]
        );
        assert!(untimed[3].starts_with("    7 DCM_point_point ( %0x7"), "{}", untimed[3]);
        assert_eq!(
            untimed[4..],
            [
                "    7 DCM_point_point ( &( 3.5 -2 ) %0xdc00010 )",
                "5 %0x10 -> DCM_add_g ( %0xdc00010 ) : %0x20",
            ]
        );
        assert_eq!(lines[20], "9 %0x10 -> DCM_delete_dimension_system ( )");
        assert_eq!(
            lines[21],
            "    10 DCM_erased_node ( DCM_G_NODE %0x7e0000000010 %0xdc00010 )"
        );
        assert_eq!(lines[22], "    # No function registered - using default.");
        assert!(lines[23].starts_with("    10 DCM_erased_node ( DCM_G_NODE %0x7e0000000010 %0xdc00010 ) ("));
        assert!(lines[24].starts_with("9 %0x10 -> DCM_delete_dimension_system ( ) ("));
        assert_eq!(lines.len(), 25);
    }
}
