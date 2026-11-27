//! The journal file of the original library (`dcm.jou`): options, line kinds, and tokens.
//!
//! The journal is a text file. Each API call and each frustum call gives lines. All facts come
//! from the Linux build 78.3.0 and are measured, unless a comment says "interpretation".
//!
//! Grammar of one line, after [`join_wrapped`]:
//!
//! ```text
//! line     = indent ( comment | entry ) "\n"
//! indent   = "" | "    " | "        " | "            " | "                "
//! comment  = "# " text
//! entry    = number [ " " pointer " ->" ] " " name " (" { " " token } end
//! end      = " )" [ " " time ] | " ) :" " " result [ " " time ]
//! time     = "(" %f ")"
//! ```
//!
//! An API call and a frustum call each give two entries with the same line number: the inputs
//! before the call, and the outputs and the result after the call. An API entry has the address
//! of the system and `->`. The text `) :` (written by `returning`, 0xb6d1a0) comes before the
//! result. The second entry always ends with the time of the call as `(%f)` (`jendl`, 0xb6d290),
//! and the first entry has no time.
//!
//! The line wrapper (`D3U_line_wrapper::write`, 0xb6b3e0) breaks a line of more than 119
//! characters: the part before the break ends with `\`. Join the parts with [`join_wrapped`]
//! before [`parse_line`].
//!
//! A journal can hold transmit sections. Refer to [`XmitSection`].

/// The options of `DCM_journal_by_name` and `DCM_journal_by_ptr`, a set of bits.
///
/// The values come from the enum `DCM_journal_options` (`DCM2_enum_to_string`, 0x654550).
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug, Default)]
pub struct JournalOptions(pub u32);

impl JournalOptions {
    /// `DCM_JOU_OPT_OFF`: no journal.
    pub const OFF: Self = Self(0);
    /// `DCM_JOU_OPT_ON`: write the journal.
    pub const ON: Self = Self(1);
    /// `DCM_JOU_OPT_XMIT`: write a transmit section before and after each evaluation.
    /// `DCM2_idim_sys_manager::evaluate_internal` writes `start_eval` and `end_eval` if
    /// bit 2 of the options is set.
    pub const XMIT: Self = Self(2);
    /// `DCM_JOU_OPT_XMIT_INC`. `dimension_system::journal_by_name` (0x3b1fb0) adds
    /// [`Self::XMIT`] when it finds this bit.
    pub const XMIT_INC: Self = Self(4);
    /// `DCM_JOU_OPT_XMIT_START`.
    pub const XMIT_START: Self = Self(8);
    /// `DCM_JOU_OPT_FRU_OFF`: do not write the frustum calls (interpretation of the name).
    pub const FRU_OFF: Self = Self(16);
    /// `DCM_JOU_OPT_MATHS_FRU_ON`: write the calls of the maths frustum (interpretation of the
    /// name).
    pub const MATHS_FRU_ON: Self = Self(32);
    /// `DCM_JOU_OPT_FLUSH_OFF`: do not flush the file after each line (interpretation of the
    /// name).
    pub const FLUSH_OFF: Self = Self(64);

    /// Return true if all bits of `other` are set in `self`.
    #[must_use]
    pub const fn contains(self, other: Self) -> bool {
        self.0 & other.0 == other.0
    }

    /// Return the options that the original uses: [`Self::XMIT_INC`] adds [`Self::XMIT`].
    #[must_use]
    pub const fn effective(self) -> Self {
        if self.contains(Self::XMIT_INC) {
            Self(self.0 | Self::XMIT.0)
        } else {
            self
        }
    }
}

/// The kind of a transmit section in a journal (the internal enum `D3U_xmit_in_jou`).
///
/// `D3U_journal_file::write_xmit` (0xb6bb60) writes a section as follows:
///
/// ```text
/// "\n#XMIT START " marker "_" number "\n"  transmit-file-text  "#XMIT END\n\n"
/// ```
///
/// The number is a counter for each pair of markers. A start marker increments it, and the end
/// marker of the same pair uses the same value. The counters are static in the original, thus
/// two dimension systems share them.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
#[allow(missing_docs)] // Each member has the name of its marker. Refer to `MARKERS`.
pub enum XmitSection {
    StartEval = 0,
    EndEval,
    StartReEval,
    EndReEval,
    StartMoveEval,
    EndMoveEval,
    StartDynEval,
    EndDynEval,
    StartJournal,
    StartAutoCon,
    EndAutoCon,
    StartAutoDim,
    EndAutoDim,
    StartPgmCreateOffset,
    EndPgmCreateOffset,
    StartPgmEdgeApprox,
    EndPgmEdgeApprox,
    StartPgmLoopFromSubloop,
    EndPgmLoopFromSubloop,
    StartPgmCreateEnclosingLoop,
    EndPgmCreateEnclosingLoop,
    StartConfigure,
    EndConfigure,
    EndConfigureTransformsOn,
    StartConfigureUpdate,
    EndConfigureUpdate,
    CciUnderdefinedStart,
    CciUnderdefinedEnd,
    CciSolvableStart,
    CciSolvableEnd,
}

/// The marker text of each [`XmitSection`], in the order of the enum values 0 thru 29.
pub static MARKERS: [&str; 30] = [
    "start_eval",
    "end_eval",
    "start_re_eval",
    "end_re_eval",
    "start_move_eval",
    "end_move_eval",
    "start_dyn_eval",
    "end_dyn_eval",
    "start_journal",
    "start_auto_con",
    "end_auto_con",
    "start_auto_dim",
    "end_auto_dim",
    "start_pgm_create_offset",
    "end_pgm_create_offset",
    "start_pgm_edge_approx",
    "end_pgm_edge_approx",
    "start_pgm_loop_from_subloop",
    "end_pgm_loop_from_subloop",
    "start_pgm_create_enclosing_loop",
    "end_pgm_create_enclosing_loop",
    "start_configure",
    "end_configure",
    "end_configure_transforms_on",
    "start_configure_update",
    "end_configure_update",
    "CCI_underdefined_start",
    "CCI_underdefined_end",
    "CCI_solvable_start",
    "CCI_solvable_end",
];

const SECTIONS: [XmitSection; 30] = {
    use XmitSection as S;
    [
        S::StartEval,
        S::EndEval,
        S::StartReEval,
        S::EndReEval,
        S::StartMoveEval,
        S::EndMoveEval,
        S::StartDynEval,
        S::EndDynEval,
        S::StartJournal,
        S::StartAutoCon,
        S::EndAutoCon,
        S::StartAutoDim,
        S::EndAutoDim,
        S::StartPgmCreateOffset,
        S::EndPgmCreateOffset,
        S::StartPgmEdgeApprox,
        S::EndPgmEdgeApprox,
        S::StartPgmLoopFromSubloop,
        S::EndPgmLoopFromSubloop,
        S::StartPgmCreateEnclosingLoop,
        S::EndPgmCreateEnclosingLoop,
        S::StartConfigure,
        S::EndConfigure,
        S::EndConfigureTransformsOn,
        S::StartConfigureUpdate,
        S::EndConfigureUpdate,
        S::CciUnderdefinedStart,
        S::CciUnderdefinedEnd,
        S::CciSolvableStart,
        S::CciSolvableEnd,
    ]
};

impl XmitSection {
    /// Return the marker text of this section kind.
    #[must_use]
    pub const fn marker(self) -> &'static str {
        MARKERS[self as usize]
    }

    /// Return the section kind of a marker text. The search is linear in the 30 markers.
    #[must_use]
    pub fn from_marker(marker: &str) -> Option<Self> {
        MARKERS.iter().position(|m| *m == marker).map(|i| SECTIONS[i])
    }
}

/// The text before the marker of a section start.
pub const XMIT_START: &str = "#XMIT START";
/// The line at the end of a section.
pub const XMIT_END: &str = "#XMIT END";

/// The `printf` format of a `double` in the journal (`D3U_journal::double_format_string`,
/// 0xb6c570). Seventeen digits give the same `double` when you read the text again.
pub const DOUBLE_FORMAT: &str = "%.17g";

/// The token of a null pointer (`operator<<(D3U_journal&, void const*)`, 0xb6c5d0).
pub const NULL_TOKEN: &str = "NULL";

/// Return the indent of an entry at a depth of nested calls (`D3U_journal::begin_entry`,
/// 0xb6c670).
///
/// An API call has depth 1. Each frustum method adds one level while it runs. The indent has a
/// maximum of 16 spaces.
#[must_use]
pub const fn indent(depth: u32) -> &'static str {
    match depth {
        0 | 1 => "",
        2 => "    ",
        3 => "        ",
        4 => "            ",
        _ => "                ",
    }
}

/// The kind of one line of a journal.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Line<'a> {
    /// An empty line. The section frame writes empty lines.
    Blank,
    /// A comment: the text after `# `. The header and `D3U_journal_file::write_comment`
    /// (0xb6ba30) write comments.
    Comment {
        /// The number of indent spaces
        indent: usize,
        /// The text after `# `
        text: &'a str,
    },
    /// The start of a transmit section.
    XmitStart {
        /// The kind of the section
        section: XmitSection,
        /// The counter of the section kind
        number: u32,
    },
    /// The end of a transmit section.
    XmitEnd,
    /// An entry of an API call or a frustum call.
    Entry {
        /// The number of indent spaces
        indent: usize,
        /// The tokens of the entry, with one space between two tokens
        text: &'a str,
    },
}

/// An error in a line of a journal or a transmit file.
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct ParseError {
    /// The line number, from 1
    pub line: usize,
    /// What is incorrect
    pub message: String,
}

impl core::fmt::Display for ParseError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "line {}: {}", self.line, self.message)
    }
}

impl std::error::Error for ParseError {}

/// Return the lines of a journal with each wrapped line joined to its next line: the `\` at the end of a part goes
/// away. A part of a comment line continues with `# `, and that text also goes away. A transmit section does not go
/// through the wrapper, but its lines never end with `\`. O(n) in the bytes.
#[must_use]
pub fn join_wrapped(text: &str) -> Vec<String> {
    join_wrapped_numbered(text).into_iter().map(|(_, line)| line).collect()
}

/// Return the lines of [`join_wrapped`], each with the number of its first line in the text, from 1. The line wrapper
/// of the original is `D3U_line_wrapper::write` (0xb6b3e0). O(n) in the bytes.
#[must_use]
pub fn join_wrapped_numbered(text: &str) -> Vec<(usize, String)> {
    let mut lines = Vec::new();
    let mut pending: Option<(usize, String)> = None;
    for (index, line) in text.lines().enumerate() {
        let (first, mut joined) = match pending.take() {
            Some((first, mut start)) => {
                let comment = start.trim_start().starts_with('#');
                start.push_str(if comment {
                    line.strip_prefix("# ").unwrap_or(line)
                } else {
                    line
                });
                (first, start)
            }
            None => (index + 1, line.to_owned()),
        };
        if joined.ends_with('\\') {
            joined.pop();
            pending = Some((first, joined));
        } else {
            lines.push((first, joined));
        }
    }
    lines.extend(pending);
    lines
}

/// Return `true` for the time token `(%f)` at the end of the second line of an entry (`jendl`, 0xb6d290). The format
/// `%f` always writes a decimal point. O(n) in the token.
#[must_use]
pub fn is_time_token(token: &str) -> bool {
    token
        .strip_prefix('(')
        .and_then(|rest| rest.strip_suffix(')'))
        .is_some_and(|number| number.contains('.') && number.parse::<f64>().is_ok())
}

/// Return the kind of one line of a journal, without its end-of-line characters. Join the wrapped lines first with
/// [`join_wrapped`].
///
/// # Errors
///
/// Returns an error if a line starts with [`XMIT_START`] but has no known marker and number.
pub fn parse_line(line_number: usize, line: &str) -> Result<Line<'_>, ParseError> {
    let line = line.trim_end_matches(['\n', '\r']);
    let body = line.trim_start_matches(' ');
    let indent = line.len() - body.len();
    if body.is_empty() {
        return Ok(Line::Blank);
    }
    if body == XMIT_END {
        return Ok(Line::XmitEnd);
    }
    if let Some(rest) = body.strip_prefix(XMIT_START) {
        return parse_xmit_start(rest.trim()).ok_or_else(|| ParseError {
            line: line_number,
            message: format!("the section start '{body}' has no known marker and number"),
        });
    }
    if let Some(text) = body.strip_prefix('#') {
        let text = text.strip_prefix(' ').unwrap_or(text);
        return Ok(Line::Comment { indent, text });
    }
    Ok(Line::Entry { indent, text: body })
}

/// Parse `marker_number` after [`XMIT_START`].
fn parse_xmit_start(rest: &str) -> Option<Line<'static>> {
    let (marker, number) = rest.rsplit_once('_')?;
    let section = XmitSection::from_marker(marker)?;
    let number = number.parse().ok()?;
    Some(Line::XmitStart { section, number })
}

/// Return the address of a pointer token, or `None` for [`NULL_TOKEN`].
///
/// The original writes a pointer with the format `%%%p`: a `%` and then the `%p` text of the
/// C library. The `%p` text of glibc starts with `0x`. The `%p` text of the Microsoft C library
/// has hexadecimal digits without `0x` (interpretation: this study did not read a Windows
/// journal). The function accepts the two forms.
///
/// # Errors
///
/// Returns the token if it is not a pointer token.
pub fn parse_pointer(token: &str) -> Result<Option<u64>, &str> {
    if token == NULL_TOKEN {
        return Ok(None);
    }
    let body = token.strip_prefix('%').ok_or(token)?;
    let digits = body
        .strip_prefix("0x")
        .or_else(|| body.strip_prefix("0X"))
        .unwrap_or(body);
    if digits.is_empty() {
        return Err(token);
    }
    u64::from_str_radix(digits, 16).map(Some).map_err(|_| token)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn markers_round_trip() {
        for (i, m) in MARKERS.iter().enumerate() {
            let s = XmitSection::from_marker(m).unwrap();
            assert_eq!(s as usize, i);
            assert_eq!(s.marker(), *m);
        }
        assert_eq!(XmitSection::from_marker("start"), None);
    }

    #[test]
    fn options_add_xmit_for_xmit_inc() {
        let o = (JournalOptions(JournalOptions::ON.0 | JournalOptions::XMIT_INC.0)).effective();
        assert!(o.contains(JournalOptions::XMIT));
        assert!(!JournalOptions::ON.effective().contains(JournalOptions::XMIT));
    }

    #[test]
    fn line_kinds() {
        assert_eq!(parse_line(1, ""), Ok(Line::Blank));
        assert_eq!(parse_line(1, "#XMIT END"), Ok(Line::XmitEnd));
        assert_eq!(
            parse_line(1, "#XMIT START end_eval_12"),
            Ok(Line::XmitStart {
                section: XmitSection::EndEval,
                number: 12
            })
        );
        assert_eq!(
            parse_line(1, "    # DCM2: Start of journal xmt frustum calls"),
            Ok(Line::Comment {
                indent: 4,
                text: "DCM2: Start of journal xmt frustum calls"
            })
        );
        assert!(matches!(
            parse_line(1, "    DCM_point_point"),
            Ok(Line::Entry { indent: 4, .. })
        ));
        assert!(parse_line(7, "#XMIT START nothing_1").is_err());
    }

    #[test]
    fn pointer_tokens() {
        assert_eq!(parse_pointer("NULL"), Ok(None));
        assert_eq!(parse_pointer("%0x55d0c0a0"), Ok(Some(0x55d0_c0a0)));
        assert_eq!(parse_pointer("%00000255D0C0A0F0"), Ok(Some(0x0255_D0C0_A0F0)));
        assert_eq!(parse_pointer("1.5"), Err("1.5"));
        assert_eq!(parse_pointer("%"), Err("%"));
        assert_eq!(parse_pointer("%0x"), Err("%0x"));
    }

    #[test]
    fn a_wrapped_entry_becomes_one_line() {
        let text = "42 %0x5555557066a0 -> DCM_add_d3 ( %0xdc000b0 ) : %0x55555572fed0 \\\n(0.000008)\n# a \\\n# b\n";
        let lines = join_wrapped(text);
        assert_eq!(
            lines,
            [
                "42 %0x5555557066a0 -> DCM_add_d3 ( %0xdc000b0 ) : %0x55555572fed0 (0.000008)",
                "# a b"
            ]
        );
        assert!(matches!(parse_line(1, &lines[0]), Ok(Line::Entry { indent: 0, .. })));
    }

    #[test]
    fn a_numbered_line_has_the_number_of_its_first_part() {
        let lines = join_wrapped_numbered("1 a ( b \\\nc ) (0.1)\n# x \\\n# y\nend\\");
        assert_eq!(
            lines,
            [
                (1, "1 a ( b c ) (0.1)".to_owned()),
                (3, "# x y".to_owned()),
                (5, "end".to_owned())
            ]
        );
    }

    #[test]
    fn a_time_token_has_a_decimal_point() {
        assert!(is_time_token("(0.000008)"));
        assert!(is_time_token("(12.5)"));
        assert!(!is_time_token("(5)"));
        assert!(!is_time_token("()"));
        assert!(!is_time_token("(0.1"));
        assert!(!is_time_token(")"));
    }

    #[test]
    fn indent_has_a_maximum() {
        assert_eq!(indent(1), "");
        assert_eq!(indent(2).len(), 4);
        assert_eq!(indent(9).len(), 16);
    }
}
