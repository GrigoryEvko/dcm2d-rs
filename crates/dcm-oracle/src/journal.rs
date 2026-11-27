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
//!    cannot map one to one. Each other pointer becomes `%P<k>`, with `k` the index of its first occurrence.
//!
//! After the second line of `DCM_erased_node`, the address of the erased node gets a new index at its next
//! occurrence, because the allocator can give it to a new node. Thus two normal forms are equal only if the map from
//! the addresses of one journal to the addresses of the other is one to one for each node life.

use std::collections::HashMap;

use crate::model::app_id;

/// The output pointer arguments of each entry, by the entry name: the index of the argument after `(`. An array or a
/// vector in parentheses counts as one argument.
pub const OUTPUTS: &[(&str, &[usize])] = &[
    ("DCM_point_point", &[0]),
    ("DCM_line_point", &[0]),
    ("DCM_line_direction", &[0]),
    ("DCM_circle_center", &[0]),
    ("DCM_dimension_point", &[0]),
    ("DCM_directed_distance", &[1, 2]),
    ("DCM_scaling_centre", &[1]),
    ("DCM_g_transform_bias", &[1]),
    ("DCM_dimension_half_space", &[3, 4]),
    ("DCM_equal_distance_half_space", &[3, 4]),
    ("DCM_constraint_balance", &[0, 1, 2]),
    ("DCM_add_spline_g", &[2]),
    ("DCM_spline_evaluator", &[4]),
    ("DCM_dynamic_evaluateg", &[5]),
];

/// The entries whose first quoted text is a file name.
const FILE_ENTRIES: [&str; 3] = ["DCM_journal_by_name", "DCM_journal2", "DCM_debug_xmit"];

/// Return the lines of a journal with each wrapped line joined to its next line. On a comment line, the `# ` at the
/// start of the next line also goes away. O(n) in the bytes.
#[must_use]
pub fn join_wrapped(text: &str) -> Vec<String> {
    let mut lines = Vec::new();
    let mut pending: Option<String> = None;
    for line in text.lines() {
        let line = match pending.take() {
            Some(mut start) => {
                let comment = start.trim_start().starts_with('#');
                start.push_str(if comment {
                    line.strip_prefix("# ").unwrap_or(line)
                } else {
                    line
                });
                start
            }
            None => line.to_owned(),
        };
        match line.strip_suffix('\\') {
            Some(start) => pending = Some(start.to_owned()),
            None => lines.push(line),
        }
    }
    lines.extend(pending);
    lines
}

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

/// Return `true` for the time token `(%f)` of `jendl` (0xb6d290).
fn is_time(token: &str) -> bool {
    token
        .strip_prefix('(')
        .and_then(|rest| rest.strip_suffix(')'))
        .is_some_and(|number| number.contains('.') && number.parse::<f64>().is_ok())
}

/// The index of each address in the normal form.
#[derive(Debug, Default)]
struct Pointers {
    /// The index of each address that has one
    index: HashMap<u64, usize>,
    /// The next index
    next: usize,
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

/// Return the normal form of one entry line, without its indent. O(n) in the tokens.
fn normal_entry(body: &str, pointers: &mut Pointers) -> String {
    let mut tokens: Vec<String> = tokens(body).into_iter().map(str::to_owned).collect();
    let mut name_at = 1;
    if tokens.len() > 3 && address(&tokens[1]).is_some() && tokens[2] == "->" {
        name_at = 3;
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
    let mut erased = None;
    let (mut depth, mut table_depth, mut argument) = (0_usize, None, 0_usize);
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
            } else if output {
                "%OUT".to_owned()
            } else {
                if name == "DCM_erased_node" && argument == 1 && second {
                    erased = Some(value);
                }
                pointers.name(value)
            };
        } else if quoted_file && token.starts_with('"') {
            *token = "\"PATH\"".to_owned();
            quoted_file = false;
        }
        if !in_arguments {
            continue;
        }
        match token.as_str() {
            "[" | "{" | "&(" | "&[" => depth += 1,
            "&{" => {
                depth += 1;
                table_depth.get_or_insert(depth);
            }
            "]" | "}" | ")" if depth > 0 => {
                if table_depth == Some(depth) {
                    table_depth = None;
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
            out.push_str(&normal_entry(body, &mut pointers));
        }
        out.push('\n');
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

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
