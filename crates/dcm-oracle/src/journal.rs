//! The normal form of a journal file: the form that a journal of the original and a journal of the port must agree
//! in (notes, section 125.10).
//!
//! The normal form changes these parts of a journal, because they change between runs or between two libraries:
//!
//! 1. A line that ends with `\` continues on the next line (the line wrapper `D3U_line_wrapper::write`, 0xb6b3e0).
//!    The normal form joins the two lines. Thus the positions of the wraps have no effect.
//! 2. The machine lines of the header (`# CPU:` thru `# Memory:`, between the first two lines `#`) go away.
//! 3. The time `(%f)` at the end of the second line of an entry becomes `(T)`.
//! 4. The quoted file name of `DCM_journal_by_name`, `DCM_journal2`, and `DCM_debug_xmit` becomes `"PATH"`.
//! 5. An application pointer of the scenario (refer to [`crate::model::app_pointer`]) stays. A pointer in a frustum
//!    table `&{ ... }` becomes `%FN`. An output pointer becomes `%OUT`: [`OUTPUTS`] gives the arguments that are output
//!    pointers. The original gives them stack addresses, and it uses one stack slot for different calls, thus they
//!    cannot map one to one. An address in the raw data `&( ... )` of the first line of `DCM_enquire_spline` (the
//!    output arrays of the application, refer to `RAW_DATA_ENTRIES`) also becomes `%OUT`. Each other pointer becomes `%P<k>`, with `k` the index of its first occurrence. The
//!    contents of an output pointer to a pointer (`&%0x...`, `contents`, 0xb6e610) keep the `&` before the normal
//!    form of the pointer. The tag `[ %tasks : index ]` of a line in a task comes before the entry name.
//!
//! After the second line of `DCM_erased_node`, the address of the erased node gets a new index at its next
//! occurrence, because the allocator can give it to a new node. The second line of the erase call (for example
//! `DCM_erase_e`) writes the address again, thus the address gets a new index again after the second line of the
//! call at the left margin. The node of the erase call (the first argument) also gets a new index after the second
//! line of the call, because a journal with the frustum lines off has no line `DCM_erased_node`. Measured in the ineq
//! session 3843: `DCM_add_e` gives the address of the e node of an earlier `DCM_erase_e`. After the second line of
//! `DCM_erase_all`, each address but the system pointer gets a new index. Thus two normal forms are equal only if the
//! map from the addresses of one journal to the addresses of the other is one to one for each node life.
//!
//! A debug transmit file has its own normal form ([`transmit_normal_form`]), and [`first_file_difference`] compares the
//! files of two runs in these forms.

use std::collections::HashMap;

use crate::model::app_id;

/// The output pointer arguments of each entry, by the entry name: the index of the argument after `(`. An array or a
/// vector in parentheses counts as one argument.
pub const OUTPUTS: &[(&str, &[usize])] = &[
    ("DCM_point_point", &[0]),
    ("DCM_line_point", &[0]),
    ("DCM_line_direction", &[0]),
    ("DCM_circle_center", &[0]),
    ("DCM_ellipse_center", &[0]),
    ("DCM_ellipse_direction", &[0]),
    ("DCM_ellipse_dimension_parameter", &[2]),
    ("DCM_pattern_start_value", &[0]),
    ("DCM_scale_direction", &[0]),
    ("DCM_dimension_point", &[0]),
    ("DCM_directed_distance", &[1, 2]),
    ("DCM_scaling_centre", &[1]),
    ("DCM_g_transform_bias", &[1]),
    ("DCM_v_transform_bias", &[1]),
    ("DCM_pattern_2d_multipliers", &[3, 4]),
    ("DCM_dimension_half_space", &[3, 4]),
    ("DCM_equal_distance_half_space", &[3, 4]),
    ("DCM_constraint_balance", &[0, 1, 2]),
    ("DCM_add_spline_g", &[2]),
    ("DCM_spline_evaluator", &[4]),
    ("DCM_dynamic_evaluateg", &[5]),
    ("DCM_dynamic_evaluate_partitionsg", &[7]),
    ("DCM_old_transform_and_evaluate_mode", &[5]),
    ("DCM_old_transform_and_evaluate2", &[5]),
    ("DCM_old_transform_and_evaluate3", &[6]),
    ("DCM_list_g_nodes", &[1, 2]),
    ("DCM_list_e_nodes", &[1, 2]),
    ("DCM_list_v_nodes", &[1, 2]),
    ("DCM_list_d_nodes", &[1, 2, 3]),
    ("DCM_list_r_nodes", &[1, 2, 3]),
    ("DCM_list_singular_d_nodes", &[0, 2, 3]),
    ("DCM_list_singular_r_nodes", &[0, 2, 3]),
    ("DCM_list_singular_e_nodes", &[0, 2, 3]),
    ("DCM_get_d_of_g", &[2, 3]),
    ("DCM_get_d_of_v", &[2, 3]),
    ("DCM_get_e_of_g", &[2, 3]),
    ("DCM_get_e_of_v", &[2, 3]),
    ("DCM_get_g_of_d", &[2, 3]),
    ("DCM_get_g_of_e", &[2, 3]),
    ("DCM_get_g_of_g", &[2, 3]),
    ("DCM_get_r_of_g", &[2, 3]),
    ("DCM_get_v_of_e", &[2, 3]),
    ("DCM_get_r_of_v", &[1, 2]),
    ("DCM_get_v_of_d", &[1, 2]),
    ("DCM_get_v_of_r", &[1, 2]),
    ("DCM_help_point", &[2]),
    ("DCM_enquire_maths_frustum_functions", &[0]),
    ("DCM_get_version", &[0]),
    ("DCM_get_behaviour_version", &[0]),
    ("DCM_get_all_behaviour_versions", &[1]),
    ("DCM_enquire_transform", &[1, 2, 3, 4, 5]),
    ("DCM_enquire_transform_from_initial", &[1, 2, 3]),
    ("DCM_get_g_of_r", &[1, 2]),
    ("DCM_get_s_of_g", &[1, 2]),
    ("DCM_parametric_direction", &[0]),
    ("DCM_parametric_limits", &[0, 1]),
    ("DCM_parametric_evaluator", &[0, 1, 2]),
    ("DCM_winding_angle_start_value", &[0]),
    ("DCM_copy_transform", &[2]),
    ("DCM_query_copy_transform", &[1]),
    ("DCM_relative_transform_transform", &[0]),
    ("DCM_pattern_2d_start_value", &[0, 1]),
    ("DCM_measured_value", &[1]),
    ("DCM_list_p_nodes", &[1, 2]),
    ("DCM_get_d_of_p", &[2, 3]),
    ("DCM_get_e_of_p", &[2, 3]),
    ("DCM_get_p_of_d", &[2, 3]),
    ("DCM_get_p_of_e", &[2, 3]),
    ("DCM_get_p_of_g", &[2, 3]),
    ("DCM_get_g_of_p", &[1, 2]),
    ("DCM_underdefined_dof", &[1, 2, 3, 4, 5, 6, 7, 8]),
    ("DCM_spline_discontinuities", &[2, 3]),
    ("DCM_help_parameters", &[1]),
    ("DCM_spline_parameter_limits", &[1, 2]),
    ("DCM_equal_distance_help_point", &[3]),
    ("DCM_equal_distance_help_parameter", &[3]),
    ("DCM_option_state", &[1]),
    ("DCM_option_default", &[1]),
    ("DCM_enquire_winding_angle", &[1]),
    ("DCM_variable_angle_value", &[1]),
    ("DCM_inequality_minimum", &[0]),
    ("DCM_inequality_maximum", &[0]),
    ("DCM_equation_residual", &[1]),
    ("DCM_equation_derivative_value", &[3]),
];

/// The erase calls of the API: the first argument is the erased node.
const ERASE_ENTRIES: [&str; 6] = [
    "DCM_erase_g",
    "DCM_erase_d",
    "DCM_erase_r",
    "DCM_erase_e",
    "DCM_erase_v",
    "DCM_erase_p",
];

/// The entries whose first quoted text is a file name.
const FILE_ENTRIES: [&str; 3] = ["DCM_journal_by_name", "DCM_journal2", "DCM_debug_xmit"];

/// The entries whose first line writes a `DCM_bs_data` with the raw addresses of its arrays inside `&( ... )`:
/// `dimension_system::enquire_spline` (0x39db60) calls `DCM2_journal_bs_data` (0x669930) with its third argument
/// false before the work. Each address is an output array of the application (the C runner allocates it for the
/// call), thus the two libraries cannot map it one to one, and the normal form writes it as `%OUT`. The first line
/// has no value inside `&( ... )` other than the mask names and these addresses (a null array stays `NULL`), and the
/// second line (with the values that the library wrote) keeps its normal form.
const RAW_DATA_ENTRIES: [&str; 1] = ["DCM_enquire_spline"];

/// The join of the wrapped lines of `dcm-io`, the step 1 of the normal form.
pub use dcm_io::journal::join_wrapped;

/// Return the tokens of an entry line: the parts between single spaces. A quoted text with spaces stays one token.
/// O(n) in the bytes.
fn tokens(line: &str) -> Vec<&str> {
    let mut out = Vec::new();
    let mut start = 0;
    let mut quoted = false;
    let mut escaped = false;
    for (i, byte) in line.bytes().enumerate() {
        match byte {
            b'\\' if quoted && !escaped => escaped = true,
            b'"' if !escaped => quoted = !quoted,
            b' ' if !quoted => {
                out.push(&line[start..i]);
                start = i + 1;
            }
            _ => escaped = false,
        }
        if byte != b'\\' {
            escaped = false;
        }
    }
    out.push(&line[start..]);
    out
}

/// Return the address of a pointer token `%0x...`, or `None` for a different token.
fn address(token: &str) -> Option<u64> {
    let digits = token.strip_prefix("%0x")?;
    u64::from_str_radix(digits, 16).ok()
}

/// The time token `(%f)` of `jendl` (0xb6d290), as the COMSOL import reads it.
use dcm_io::journal::is_time_token as is_time;

/// The index of each address in the normal form.
#[derive(Debug, Default)]
struct Pointers {
    /// The index of each address that has one
    index: HashMap<u64, usize>,
    /// The next index
    next: usize,
    /// The addresses of the erased nodes of the current entry at the left margin
    erased: Vec<u64>,
}

impl Pointers {
    /// Return the text `%P<k>` of an address.
    fn name(&mut self, address: u64) -> String {
        let next = &mut self.next;
        let k = *self.index.entry(address).or_insert_with(|| {
            *next += 1;
            *next - 1
        });
        format!("%P{k}")
    }
}

/// Return the normal form of one entry line, without its indent. `top` is true for a line at the left margin: the
/// line of a call of the application, not of a callback. O(n) in the tokens.
fn normal_entry(body: &str, top: bool, pointers: &mut Pointers) -> String {
    let mut tokens: Vec<String> = tokens(body).into_iter().map(str::to_owned).collect();
    let mut name_at = 1;
    if tokens.len() > 3 && address(&tokens[1]).is_some() && tokens[2] == "->" {
        name_at = 3;
    }
    // The system pointer of an entry at the left margin (`%0x... -> NAME`).
    let system = if name_at == 3 { address(&tokens[1]) } else { None };
    // The tag `[ %tasks : index ]` of a line in a task (`begin_entry`, 0xb6c670) comes before the name.
    if tokens.get(name_at).is_some_and(|token| token == "[")
        && tokens.get(name_at + 2).is_some_and(|token| token == ":")
        && tokens.get(name_at + 4).is_some_and(|token| token == "]")
    {
        name_at += 5;
    }
    let name = tokens.get(name_at).cloned().unwrap_or_default();
    let outputs = OUTPUTS
        .iter()
        .find(|(entry, _)| *entry == name)
        .map_or(&[][..], |(_, args)| *args);
    let second = tokens.last().is_some_and(|token| is_time(token));
    if second && let Some(last) = tokens.last_mut() {
        *last = "(T)".to_owned();
    }
    let mut quoted_file = FILE_ENTRIES.contains(&name.as_str());
    let raw_data = !second && RAW_DATA_ENTRIES.contains(&name.as_str());
    let mut erased = None;
    let (mut depth, mut table_depth, mut argument) = (0_usize, None, 0_usize);
    // The depth of the open `&(` of a raw data argument (refer to `RAW_DATA_ENTRIES`).
    let mut raw_depth = None;
    let start = name_at + 2;
    let mut open = true;
    for (i, token) in tokens.iter_mut().enumerate() {
        let in_arguments = i >= start && open;
        if let Some(value) = address(token) {
            let output = in_arguments && depth == 0 && outputs.contains(&argument);
            *token = if app_id(std::ptr::without_provenance(value as usize)).is_some() {
                token.clone()
            } else if table_depth.is_some() {
                "%FN".to_owned()
            } else if output || (in_arguments && raw_depth.is_some()) {
                "%OUT".to_owned()
            } else {
                if name == "DCM_erased_node" && argument == 1 && second {
                    erased = Some(value);
                }
                // The node of an erase call at the left margin is dead after the second line of the call, also in a
                // journal with the frustum lines off (`DCM_JOU_OPT_FRU_OFF`), which has no line `DCM_erased_node`.
                if top && second && argument == 0 && ERASE_ENTRIES.contains(&name.as_str()) {
                    erased = Some(value);
                }
                pointers.name(value)
            };
        } else if let Some(value) = token.strip_prefix('&').and_then(address) {
            // The contents of an output pointer to a pointer (`contents(void **)`, 0xb6e610): `&` and the pointer.
            let named = if app_id(std::ptr::without_provenance(value as usize)).is_some() {
                format!("%{value:#x}")
            } else {
                pointers.name(value)
            };
            *token = format!("&{named}");
        } else if quoted_file && token.starts_with('"') {
            *token = "\"PATH\"".to_owned();
            quoted_file = false;
        }
        if !in_arguments {
            continue;
        }
        match token.as_str() {
            "&(" if raw_data => {
                depth += 1;
                raw_depth.get_or_insert(depth);
            }
            "[" | "{" | "&(" | "&[" => depth += 1,
            "&{" => {
                depth += 1;
                table_depth.get_or_insert(depth);
            }
            "]" | "}" | ")" if depth > 0 => {
                if table_depth == Some(depth) {
                    table_depth = None;
                }
                if raw_depth == Some(depth) {
                    raw_depth = None;
                }
                depth -= 1;
            }
            ")" => {
                open = false;
                continue;
            }
            _ => {}
        }
        if depth == 0 {
            argument += 1;
        }
    }
    if let Some(value) = erased {
        pointers.index.remove(&value);
        pointers.erased.push(value);
    }
    if second && top {
        for value in std::mem::take(&mut pointers.erased) {
            pointers.index.remove(&value);
        }
        // `DCM_erase_all` erases each node of the system, thus only the system pointer stays alive. Measured in the
        // api session 1885: the next `DCM_add_g` gives the address of a node of the system before the call.
        if name == "DCM_erase_all" {
            pointers.index.retain(|&value, _| Some(value) == system);
        }
    }
    tokens.join(" ")
}

/// Return the normal form of a journal. Refer to the module documentation. O(n) in the bytes, plus a hash map
/// operation for each pointer token.
#[must_use]
pub fn normal_form(text: &str) -> String {
    let mut pointers = Pointers::default();
    let mut out = String::with_capacity(text.len());
    let mut header_marks = 0;
    for line in join_wrapped(text) {
        let body = line.trim_start_matches(' ');
        let indent = &line[..line.len() - body.len()];
        if header_marks < 2 && body == "#" {
            header_marks += 1;
            out.push_str("#\n");
            continue;
        }
        if header_marks == 1 {
            continue;
        }
        if body.is_empty() || body.starts_with('#') {
            out.push_str(&line);
        } else {
            out.push_str(indent);
            out.push_str(&normal_entry(body, indent.is_empty(), &mut pointers));
        }
        out.push('\n');
    }
    out
}

/// The first line of a debug transmit file (`write_header`, 0x3376c0).
const TRANSMIT_HEAD: &str = "# DCM debug transmit file.";

/// Return the normal form of a debug transmit file: each pointer `%0x...` that is not an application pointer of the
/// scenario becomes `%P<k>`, with `k` the index of its first occurrence. The labels `DCM_LABEL` of the nodes are heap
/// addresses, thus they change between runs and between two libraries. Each other byte stays. O(n) in the bytes, plus
/// a hash map operation for each pointer.
#[must_use]
pub fn transmit_normal_form(text: &str) -> String {
    let mut pointers = Pointers::default();
    let mut out = String::with_capacity(text.len());
    for (i, part) in text.split(' ').enumerate() {
        if i > 0 {
            out.push(' ');
        }
        match address(part) {
            Some(value) if app_id(std::ptr::without_provenance(value as usize)).is_none() => {
                out.push_str(&pointers.name(value));
            }
            _ => out.push_str(part),
        }
    }
    out
}

/// Return the normal form of a file of a run: [`transmit_normal_form`] for a debug transmit file (its first line is
/// the header of `write_header`), and [`normal_form`] for a journal file. An empty file stays empty.
#[must_use]
pub fn file_normal_form(text: &str) -> String {
    if text.starts_with(TRANSMIT_HEAD) {
        transmit_normal_form(text)
    } else {
        normal_form(text)
    }
}

/// The first difference of the files of two runs (refer to [`first_file_difference`]).
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct FileDifference {
    /// The index of the file in the sequence of the files of the run
    pub file: usize,
    /// The line of the first difference in the normal form, from 1. 0 for a different number of files
    pub line: usize,
    /// The kind of the file of the original: `journal` or `transmit`
    pub kind: &'static str,
    /// The line of the original in the normal form, or `(no line)`
    pub expected: String,
    /// The line of the port in the normal form, or `(no line)`
    pub actual: String,
}

/// Return the first difference between the files `original` of a run of the original and the files `port` of a run of
/// the port, in the normal form of [`file_normal_form`], or `None` if they agree byte for byte in that form. O(n) in
/// the bytes.
#[must_use]
pub fn first_file_difference(original: &[String], port: &[String]) -> Option<FileDifference> {
    let kind = |text: &str| {
        if text.starts_with(TRANSMIT_HEAD) {
            "transmit"
        } else {
            "journal"
        }
    };
    for (file, (expected, actual)) in original.iter().zip(port).enumerate() {
        let (expected_form, actual_form) = (file_normal_form(expected), file_normal_form(actual));
        if expected_form == actual_form {
            continue;
        }
        let mut theirs = expected_form.split('\n');
        let mut ours = actual_form.split('\n');
        let mut line = 1;
        loop {
            match (theirs.next(), ours.next()) {
                (Some(a), Some(b)) if a == b => line += 1,
                (a, b) => {
                    return Some(FileDifference {
                        file,
                        line,
                        kind: kind(expected),
                        expected: a.unwrap_or("(no line)").to_owned(),
                        actual: b.unwrap_or("(no line)").to_owned(),
                    });
                }
            }
        }
    }
    (original.len() != port.len()).then(|| FileDifference {
        file: original.len().min(port.len()),
        line: 0,
        kind: "journal",
        expected: format!("{} files", original.len()),
        actual: format!("{} files", port.len()),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_transmit_form_masks_the_node_addresses_and_keeps_the_application_pointers() {
        let one = "# DCM debug transmit file. Copyright 2025 Siemens. \nUSER_LABEL  %0xdc00010 \n\
            DCM_LABEL  %0x55d0b589cba0 \nDCM_LABEL  %0x55d0b589d700 \nDCM_LABEL  %(nil) \n";
        let two = "# DCM debug transmit file. Copyright 2025 Siemens. \nUSER_LABEL  %0xdc00010 \n\
            DCM_LABEL  %0x7000 \nDCM_LABEL  %0x7100 \nDCM_LABEL  %(nil) \n";
        assert_eq!(file_normal_form(one), file_normal_form(two));
        assert!(file_normal_form(one).contains("USER_LABEL  %0xdc00010 \nDCM_LABEL  %P0 \nDCM_LABEL  %P1 "));
        let same = two.replace("%0x7100", "%0x7000");
        let difference = first_file_difference(&[one.to_owned()], &[same]).expect("a difference");
        assert_eq!((difference.file, difference.line, difference.kind), (0, 4, "transmit"));
        assert_eq!(difference.expected, "DCM_LABEL  %P1 ");
        assert_eq!(difference.actual, "DCM_LABEL  %P0 ");
    }

    #[test]
    fn a_missing_file_is_a_difference() {
        let difference = first_file_difference(&["a\n".to_owned()], &[]).expect("a difference");
        assert_eq!((difference.file, difference.line), (0, 0));
        assert_eq!(first_file_difference(&[], &[]), None);
    }

    #[test]
    fn a_wrapped_line_joins_its_next_line() {
        let text = "42 %0x1 -> DCM_add_d3 ( %0xdc000b0 ) : %0x2 \\\n(0.000008)\n# a \\\n# b\nx\\\ny\n";
        assert_eq!(
            join_wrapped(text),
            ["42 %0x1 -> DCM_add_d3 ( %0xdc000b0 ) : %0x2 (0.000008)", "# a b", "xy"]
        );
    }

    #[test]
    fn the_normal_form_masks_the_times_the_files_and_the_pointers() {
        let text = "# DCM journal file. Copyright 2025 Siemens.\n#\n# CPU: x\n# Memory: y\n#\n\
            0 %0x5550 -> DCM_dimension_system ( 1e-08 999.99999999999989 %0xdc00000 )\n\
            1 %0x5550 -> DCM_journal_by_name ( \"/tmp/a b/0.jou\" [ DCM_JOU_OPT_ON ] 0 ) : TRUE (0.000002)\n\
            2 %0x5550 -> DCM_add_g ( %0xdc00010 ) : %0x7770 (0.000047)\n    \
            3 DCM_point_point ( %0x7ffe0 %0xdc00010 )\n    \
            3 DCM_point_point ( &( 0 0 ) %0xdc00010 ) (0.000003)\n    \
            4 DCM_directed_distance ( %0xdc000a0 %0x7ffe0 %0x7ffe8 ) : DCM_NOT_DIRECTED (0.000001)\n    \
            5 DCM_erased_node ( DCM_G_NODE %0x7770 %0xdc00010 ) (0.000002)\n\
            6 %0x5550 -> DCM_add_g ( %0xdc00020 ) : %0x7770 (0.000040)\n\
            7 DCM_register_frustum_functions0 ( &{ { \"g_identify\" %0x4000 } { \"point_point\" NULL } } )\n";
        let expected = "# DCM journal file. Copyright 2025 Siemens.\n#\n#\n\
            0 %P0 -> DCM_dimension_system ( 1e-08 999.99999999999989 %0xdc00000 )\n\
            1 %P0 -> DCM_journal_by_name ( \"PATH\" [ DCM_JOU_OPT_ON ] 0 ) : TRUE (T)\n\
            2 %P0 -> DCM_add_g ( %0xdc00010 ) : %P1 (T)\n    \
            3 DCM_point_point ( %OUT %0xdc00010 )\n    \
            3 DCM_point_point ( &( 0 0 ) %0xdc00010 ) (T)\n    \
            4 DCM_directed_distance ( %0xdc000a0 %OUT %OUT ) : DCM_NOT_DIRECTED (T)\n    \
            5 DCM_erased_node ( DCM_G_NODE %P1 %0xdc00010 ) (T)\n\
            6 %P0 -> DCM_add_g ( %0xdc00020 ) : %P2 (T)\n\
            7 DCM_register_frustum_functions0 ( &{ { \"g_identify\" %FN } { \"point_point\" NULL } } )\n";
        assert_eq!(normal_form(text), expected);
    }

    #[test]
    fn the_task_tag_the_node_contents_and_erase_all_keep_the_map_one_to_one() {
        // A line in a task: the name comes after the tag, thus its output pointer becomes %OUT.
        let tagged = "    5 [ %0x30 : 1 ] DCM_measured_value ( %0xdc00010 %0x7ff0 )\n";
        assert_eq!(
            normal_form(tagged),
            "    5 [ %P0 : 1 ] DCM_measured_value ( %0xdc00010 %OUT )\n"
        );
        // The contents of an output pointer to a node get the index of the address.
        let contents = "1 %0x10 -> DCM_get_g_of_r ( %0x20 %0x7ff0 %0x7ff8 )\n\
                        1 %0x10 -> DCM_get_g_of_r ( %0x20 &%0x40 &%0xdc00010 ) : 1 (0.1)\n";
        assert!(normal_form(contents).ends_with("( %P1 &%P2 &%0xdc00010 ) : 1 (T)\n"));
        // After erase_all, an address gets a new index.
        let erase = |address: &str| {
            format!(
                "1 %0x10 -> DCM_reset_g ( %0x20 )\n1 %0x10 -> DCM_reset_g ( %0x20 ) (0.1)\n\
                 2 %0x10 -> DCM_erase_all ( )\n2 %0x10 -> DCM_erase_all ( ) (0.1)\n\
                 3 %0x10 -> DCM_add_g ( %0xdc00010 ) : {address} (0.1)\n"
            )
        };
        assert_eq!(normal_form(&erase("%0x20")), normal_form(&erase("%0x30")));
    }

    #[test]
    fn an_erased_address_gets_a_new_index_after_the_erase_call() {
        let erase = |address: &str| {
            format!(
                "1 %0x10 -> DCM_add_e ( %0xdc00010 ) : %0x20 (0.1)\n2 %0x10 -> DCM_erase_e ( %0x20 )\n    \
                 3 DCM_erased_node ( DCM_E_NODE %0x20 %0xdc00010 )\n    \
                 3 DCM_erased_node ( DCM_E_NODE %0x20 %0xdc00010 ) (0.1)\n\
                 2 %0x10 -> DCM_erase_e ( %0x20 ) (0.1)\n4 %0x10 -> DCM_add_e ( %0xdc00020 ) : {address} (0.1)\n"
            )
        };
        let reused = normal_form(&erase("%0x20"));
        assert_eq!(reused, normal_form(&erase("%0x30")));
        assert!(reused.ends_with("DCM_add_e ( %0xdc00020 ) : %P3 (T)\n"));
    }

    #[test]
    fn the_raw_arrays_of_the_first_line_of_enquire_spline_are_outputs() {
        let journal = |knots: &str, vectors: &str, second: &str| {
            format!(
                "1 %0x10 -> DCM_add_g ( %0xdc00010 ) : %0x20 (0.1)\n\
                 2 %0x10 -> DCM_enquire_spline ( %0x20 4 0 3 &( [ DCM_BS_KNOT_VECTOR | DCM_BS_CP_VECTORS ] {knots} \
                 {vectors} ) )\n\
                 2 %0x10 -> DCM_enquire_spline ( %0x20 &( [ DCM_BS_KNOT_VECTOR | DCM_BS_CP_VECTORS ] [ ] [ 0 1 ] \
                 [ {second} 2 ] ) ) : DCM_BS_STATUS_OK (0.1)\n"
            )
        };
        let one = normal_form(&journal("%0x5631d680ee00", "%0x5631d680f130", "1.5"));
        assert!(one.contains("( %P1 4 0 3 &( [ DCM_BS_KNOT_VECTOR | DCM_BS_CP_VECTORS ] %OUT %OUT ) )\n"));
        // Other addresses, and the two arrays at one address, give the same normal form.
        assert_eq!(one, normal_form(&journal("%0x7000", "%0x7000", "1.5")));
        // A null array stays NULL.
        assert_ne!(one, normal_form(&journal("NULL", "%0x7000", "1.5")));
        // A value of the second line stays, and the g node keeps its index.
        assert_ne!(one, normal_form(&journal("%0x7000", "%0x7100", "1.25")));
        let moved = journal("%0x7000", "%0x7100", "1.5").replace("( %0x20 4", "( %0x30 4");
        assert_ne!(one, normal_form(&moved));
        // The numbers before the data stay.
        let counts = journal("%0x7000", "%0x7100", "1.5").replace(" 4 0 3 ", " 4 0 2 ");
        assert_ne!(one, normal_form(&counts));
        // An address in the data of a different entry keeps its index.
        let other = journal("%0x7000", "%0x7100", "1.5").replace("DCM_enquire_spline", "DCM_replace_spline");
        assert!(normal_form(&other).contains("] %P2 %P3 ) )\n"));
    }

    #[test]
    fn two_journals_with_a_one_to_one_map_of_the_addresses_agree() {
        let one = "1 %0x10 -> DCM_add_g ( %0xdc00010 ) : %0x20 (0.1)\n2 %0x10 -> DCM_fix ( %0x20 ) (0.1)\n";
        let two = "1 %0x90 -> DCM_add_g ( %0xdc00010 ) : %0x80 (0.2)\n2 %0x90 -> DCM_fix ( %0x80 ) (0.2)\n";
        let bad = "1 %0x90 -> DCM_add_g ( %0xdc00010 ) : %0x80 (0.2)\n2 %0x90 -> DCM_fix ( %0x81 ) (0.2)\n";
        assert_eq!(normal_form(one), normal_form(two));
        assert_ne!(normal_form(one), normal_form(bad));
        let same = "1 %0x10 -> DCM_add_d ( %0xdc00010 %0x20 %0x20 ) : %0x30 (0.1)\n";
        let split = "1 %0x10 -> DCM_add_d ( %0xdc00010 %0x20 %0x21 ) : %0x30 (0.1)\n";
        assert_ne!(normal_form(same), normal_form(split));
    }
}
