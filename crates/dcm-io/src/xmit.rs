//! The debug transmit file of the original library (`dcmdebug.xmt`): header and line forms.
//!
//! `DCM2_debug_xmit` (unit `dcm_xmit.cpp`) writes the file. A journal holds the same text in
//! its transmit sections. All facts come from the Linux build 78.3.0 and are measured, unless
//! a comment says "interpretation".
//!
//! Grammar:
//!
//! ```text
//! file      = header { line } footer
//! header    = comment lines, refer to [`XmitHeader`]
//! line      = separator | entry | list | vectors
//! separator = "# \n"                               (write_separator, 0x337570)
//! entry     = name value " \n"                      (write_entry, 0x337630 and others)
//! value     = " %d" | " %.16g" | " %" pointer | " " text
//! list      = name { item } " \n"                   (write_list_head 0x33ab40, write_list_entry)
//! item      = [ "\n" ] ( " %d" | " %.16g" | " " enum-text )
//! vectors   = name { " %.16g %.16g\n" }             (write_list_entry of a vec 2d, 0x33ad60)
//! footer    = "# end of data \n"                    (write_footer, 0x3375d0)
//! ```
//!
//! An item of a list starts a new line if the column (writer +72) plus the length of the item is more than 79. The
//! head is not in the column. The caller writes the end `" \n"` of a list of int, double, or enum items. A list of
//! vectors has no end: each item ends its line (notes, section 125.7).
//!
//! A name can hold spaces, for example `CLASS POINT` or `FCENTRE TAG`. A `TAG` entry refers to
//! a node by its tag number, not by its address. The file of `DCM_debug_xmit` holds some answers
//! of the application (for example `circle_allow_inversion` and the alignments), because that
//! writer asks the frustum. A transmit section in a journal asks the frustum no question, thus
//! its text can be different (notes, section 125.7).
//!
//! No reader of this format is in the library (interpretation). The units `import.cpp` and
//! `*_import.cpp` read a different format: only 2 of their 102 texts are in the 294 texts of
//! `dcm_xmit.cpp`. That format has codes of five characters (for example `GRAD2`), values with
//! `%.20g`, and the markers `2DCMXS` and `2DCMXE`.

use crate::journal::ParseError;

/// The `printf` format of a `double` in a transmit file (`write_entry(char const*, double)`,
/// 0x338d20). Sixteen digits do not always give the same `double` when you read the text again.
/// Thus a comparison of values from a transmit file needs a tolerance of one unit in the last
/// place.
pub const DOUBLE_FORMAT: &str = " %.16g";

/// The text of the last line, without the space at its end.
pub const FOOTER: &str = "# end of data";

/// The data of the comment lines at the start of a transmit file
/// (`DCM2_debug_xmit::write_header`, 0x3376c0).
#[derive(Clone, PartialEq, Debug, Default)]
pub struct XmitHeader {
    /// The version text, for example `78.3.0`
    pub version: String,
    /// The linear resolution of the model
    pub res_linear: f64,
    /// The size of the model
    pub res_size: f64,
    /// The text after `sub_version`
    pub sub_version: String,
    /// The value of `# Number of partitions %d`. The writer always writes this line (measured), but a file of a
    /// different source can omit it
    pub partitions: Option<u32>,
    /// The value of `# Journal file command number %d`, if the line is present. This value
    /// connects the file to a line of the journal.
    pub command_number: Option<u32>,
}

/// Read the header data from the comment lines of a transmit file.
///
/// The function reads lines until the first line that is not a comment. The other comment
/// lines (copyright, build date) have no data.
///
/// # Errors
///
/// Returns an error if the version line is missing or a number in it is not valid.
pub fn parse_header(text: &str) -> Result<XmitHeader, ParseError> {
    let mut header = XmitHeader::default();
    let mut version_line = None;
    for (index, line) in text.lines().enumerate() {
        let line_number = index + 1;
        let Some(body) = line.strip_prefix('#') else {
            break;
        };
        let body = body.trim();
        if let Some(rest) = body.strip_prefix("DCM version ") {
            parse_version(line_number, rest, &mut header)?;
            version_line = Some(line_number);
        } else if let Some(rest) = body.strip_prefix("Number of partitions ") {
            header.partitions = Some(parse_number(line_number, rest)?);
        } else if let Some(rest) = body.strip_prefix("Journal file command number ") {
            header.command_number = Some(parse_number(line_number, rest)?);
        }
    }
    match version_line {
        Some(_) => Ok(header),
        None => Err(ParseError {
            line: 1,
            message: "the header has no line '# DCM version ...'".to_owned(),
        }),
    }
}

/// Parse `%s res_linear %.16g res_size %.16g sub_version %s`.
fn parse_version(line: usize, rest: &str, header: &mut XmitHeader) -> Result<(), ParseError> {
    let words: Vec<&str> = rest.split_whitespace().collect();
    let error = |message: &str| ParseError {
        line,
        message: format!("{message} in the version line '{rest}'"),
    };
    let [version, "res_linear", linear, "res_size", size, "sub_version", sub @ ..] = words.as_slice() else {
        return Err(error("the words are not in the expected order"));
    };
    header.version = (*version).to_owned();
    header.res_linear = linear.parse().map_err(|_| error("res_linear is not a number"))?;
    header.res_size = size.parse().map_err(|_| error("res_size is not a number"))?;
    header.sub_version = sub.join(" ");
    Ok(())
}

/// Parse a count at the end of a header line.
fn parse_number(line: usize, text: &str) -> Result<u32, ParseError> {
    text.trim().parse().map_err(|_| ParseError {
        line,
        message: format!("'{text}' is not a count"),
    })
}

/// Return true if the line is the last line of a transmit file.
#[must_use]
pub fn is_footer(line: &str) -> bool {
    line.trim_end() == FOOTER
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn header_fields() {
        let text = "# DCM debug transmit file. Copyright 2025 Siemens.\n\
                    # DCM version 78.3.0 res_linear 1e-08 res_size 1000 sub_version 0\n\
                    # Number of partitions 2\n\
                    # Journal file command number 41\n\
                    CLASS POINT \n";
        let h = parse_header(text).unwrap();
        assert_eq!(h.version, "78.3.0");
        assert_eq!(h.res_linear, 1e-8);
        assert_eq!(h.res_size, 1000.0);
        assert_eq!(h.sub_version, "0");
        assert_eq!(h.partitions, Some(2));
        assert_eq!(h.command_number, Some(41));
    }

    #[test]
    fn header_needs_a_version() {
        let e = parse_header("# Number of partitions 1\n").unwrap_err();
        assert!(e.message.contains("DCM version"));
    }

    #[test]
    fn footer_has_a_trailing_space() {
        assert!(is_footer("# end of data \n"));
        assert!(!is_footer("# end"));
    }
}
