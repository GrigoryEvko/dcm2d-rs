//! The debug transmit writer: `DCM2_idim_sys_manager::debug_xmit` (0x699be0), `debug_xmit_ostream` (0x694160), and
//! the writers of `DCM2_debug_xmit` (unit `dcm_xmit.cpp`, notes section 125.7).
//!
//! The writer gives a text form of the full model: a header, the display list (the options), the g nodes, the d nodes,
//! the r nodes, the e nodes, the preferences, and a footer. [`Lines`] gives the line forms, and `dcm_io::xmit` gives
//! the grammar.
//!
//! The port has the line forms and the header. The display list and the nodes stop with a named panic (task B.7, part
//! b).

use std::ffi::{CStr, OsStr};
use std::io::{BufWriter, Write};
use std::os::unix::ffi::OsStrExt as _;
use std::path::Path;

use d3u::journal::xmit_double_text;
use dcm_frustum::app::Application;

use crate::manager::Resolutions;
use crate::system::System;

/// The text of the copyright in the first line (`write_header`, 0x3376c0).
const COPYRIGHT: &str = "2025 Siemens";
/// The version text of the header (`write_header` writes `%d.%d.%d` of 78, 3, 0).
const VERSION: &str = "78.3.0";
/// The build date and time of the unit `dcm_xmit.cpp`. The journal writer has a different time (`10:10:38`).
const BUILD: (&str, &str) = ("Mar 27 2025", "10:10:21");
/// The maximum column of a list line (`write_list_entry`, 0x33abc0 thru 0x33b3c0).
const LIST_WIDTH: usize = 79;

/// The output of the writer: the stream holder of `DCM2_debug_xmit` (+8) and the list column (+72).
///
/// The original does not examine the state of the stream. Thus a write error has no effect on the result, and the
/// writer ignores it.
pub struct Lines<'a> {
    /// The stream
    out: &'a mut dyn Write,
    /// Flush the stream after each line end (the byte +8 of the stream holder)
    flush: bool,
    /// The column of the open list line (+72). The head of the list is not in the column
    column: usize,
}

impl core::fmt::Debug for Lines<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Lines")
            .field("flush", &self.flush)
            .field("column", &self.column)
            .finish_non_exhaustive()
    }
}

impl<'a> Lines<'a> {
    /// Write to `out`. If `flush` is set, each line end flushes the stream.
    pub fn new(out: &'a mut dyn Write, flush: bool) -> Self {
        Self { out, flush, column: 0 }
    }

    /// Write `text` with no line end.
    fn raw(&mut self, text: &str) {
        let _ = self.out.write_all(text.as_bytes());
    }

    /// Write the line end ` \n` of a usual line, and flush if necessary.
    fn end(&mut self) {
        self.raw(" \n");
        if self.flush {
            let _ = self.out.flush();
        }
    }

    /// `write_separator` (0x337570): `#` and the line end.
    pub fn separator(&mut self) {
        self.raw("#");
        self.end();
    }

    /// `write_footer` (0x3375d0): `# end of data` and the line end.
    pub fn footer(&mut self) {
        self.raw("# end of data");
        self.end();
    }

    /// `write_entry(name)` (0x337630): the name and the line end.
    pub fn entry(&mut self, name: &str) {
        self.raw(name);
        self.end();
    }

    /// `write_entry(name, int)` (0x338c40): the name, ` %d`, and the line end.
    pub fn entry_int(&mut self, name: &str, value: i32) {
        self.raw(name);
        self.raw(&format!(" {value}"));
        self.end();
    }

    /// `write_entry(name, int, int)` (0x337b40): the name, two ` %d`, and the line end.
    pub fn entry_ints(&mut self, name: &str, first: i32, second: i32) {
        self.raw(name);
        self.raw(&format!(" {first} {second}"));
        self.end();
    }

    /// `write_entry(name, double)` (0x338d20): the name, ` %.16g`, and the line end.
    pub fn entry_double(&mut self, name: &str, value: f64) {
        self.raw(name);
        self.raw(" ");
        self.raw(&xmit_double_text(value));
        self.end();
    }

    /// `write_entry(name, vec_2d)` (0x337920): the name, two ` %.16g`, and the line end.
    pub fn entry_vector(&mut self, name: &str, value: [f64; 2]) {
        self.raw(name);
        for part in value {
            self.raw(" ");
            self.raw(&xmit_double_text(part));
        }
        self.end();
    }

    /// `write_entry(name, text)` (0x338e10) and the enum writers (0x337c30 thru 0x339540): the name, a space, the
    /// text, and the line end.
    pub fn entry_text(&mut self, name: &str, text: &str) {
        self.raw(name);
        self.raw(" ");
        self.raw(text);
        self.end();
    }

    /// `write_entry(name, pointer)` (0x338f00): the name, a space, ` %%%p`, and the line end. Thus a label has two
    /// spaces before it: `USER_LABEL  %0xdc00010 `. The `%p` of the C library writes `(nil)` for a null pointer.
    pub fn entry_pointer(&mut self, name: &str, address: usize) {
        self.raw(name);
        if address == 0 {
            self.raw("  %(nil)");
        } else {
            self.raw(&format!("  %{address:#x}"));
        }
        self.end();
    }

    /// `write_list_head` (0x33ab40): the name with no space, and the column 0.
    pub fn list_head(&mut self, name: &str) {
        self.raw(name);
        self.column = 0;
    }

    /// Write one item of a list: start a new line first if the item does not fit into the column [`LIST_WIDTH`].
    fn list_item(&mut self, text: &str) {
        if self.column + text.len() > LIST_WIDTH {
            self.raw("\n");
            self.column = 0;
        }
        self.raw(text);
        self.column += text.len();
    }

    /// `write_list_entry(int)`: ` %d`.
    pub fn list_int(&mut self, value: i32) {
        self.list_item(&format!(" {value}"));
    }

    /// `write_list_entry(double)` (0x33ac90): ` %.16g`.
    pub fn list_double(&mut self, value: f64) {
        self.list_item(&format!(" {}", xmit_double_text(value)));
    }

    /// The enum forms of `write_list_entry` (for example 0x33afb0): a space and the enum text.
    pub fn list_text(&mut self, text: &str) {
        self.list_item(&format!(" {text}"));
    }

    /// `write_list_entry(vec_2d)` (0x33ad60): ` %.16g %.16g` and `\n`, always. A list of vectors has no other end.
    pub fn list_vector(&mut self, value: [f64; 2]) {
        self.raw(&format!(
            " {} {}\n",
            xmit_double_text(value[0]),
            xmit_double_text(value[1])
        ));
    }

    /// The end of a list of int, double, or enum items, which the caller writes inline: `""` and the line end.
    pub fn list_end(&mut self) {
        self.end();
    }
}

/// `DCM2_debug_xmit::write_header(command, partitions)` (0x3376c0): the five comment lines. The writer adds the line
/// of the journal command number only if `command` is more than 0. `res_size` is the linear resolution divided by the
/// angular resolution (manager globals +88 and +96), thus it is not always the size of the system.
pub fn write_header(lines: &mut Lines<'_>, resolutions: &Resolutions, command: i32, partitions: i32) {
    lines.entry(&format!("# DCM debug transmit file. Copyright {COPYRIGHT}."));
    lines.entry(&format!(
        "# DCM version {VERSION} res_linear {} res_size {} sub_version {VERSION}",
        xmit_double_text(resolutions.linear),
        xmit_double_text(resolutions.linear / resolutions.angular)
    ));
    lines.entry(&format!("# DCM Build Date/Time {} {}", BUILD.0, BUILD.1));
    lines.entry(&format!("# Number of partitions {partitions}"));
    if command > 0 {
        lines.entry(&format!("# Journal file command number {command}"));
    }
}

/// `DCM2_idim_sys_manager::debug_xmit(name, n, query, flush, not_configure_view)` (0x699be0): open the file `name`
/// for output, and write the model with [`debug_xmit_ostream`].
///
/// The original opens an `std::fstream` and does not examine it. Thus a file that does not open gives no error: the
/// writer writes to no file and gives the result of [`debug_xmit_ostream`].
///
/// # Panics
///
/// Refer to [`debug_xmit_ostream`].
pub fn debug_xmit<F: Application>(s: &mut System<F>, name: &CStr, n: i32, query: bool, flush: bool) -> bool {
    match std::fs::File::create(Path::new(OsStr::from_bytes(name.to_bytes()))) {
        Ok(file) => {
            let mut out = BufWriter::new(file);
            let written = debug_xmit_ostream(s, &mut out, n, query, flush, false, true);
            // The original closes the `filebuf` and ignores its result.
            let _ = out.flush();
            written
        }
        Err(_) => debug_xmit_ostream(s, &mut std::io::sink(), n, query, flush, false, true),
    }
}

/// `DCM2_idim_sys_manager::debug_xmit_ostream(out, n, query, flush, end_configure, not_configure_view)` (0x694160):
/// write the model to `out`.
///
/// The port of the header is [`write_header`]. Its arguments are the last line number of the journaller (the line of
/// the API call `DCM_debug_xmit` is in it) and the node count of the partition list (manager +24). The partition count
/// has no port: the records give 1 before the first solve and 2 after it.
///
/// # Panics
///
/// The partition count, the display list (`xmit_dislis`, 0x33b4d0), and the node writers have no port (task B.7, part
/// b).
pub fn debug_xmit_ostream<F: Application>(
    _s: &mut System<F>,
    _out: &mut dyn Write,
    _n: i32,
    _query: bool,
    _flush: bool,
    _end_configure: bool,
    _not_configure_view: bool,
) -> bool {
    panic!(
        "DCM2_idim_sys_manager::debug_xmit_ostream (0x694160): the partition count, xmit_dislis (0x33b4d0), and the \
         node writers have no port (task B.7, part b)"
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Return the text that `write` gives to a [`Lines`] with no flush.
    fn text(write: impl FnOnce(&mut Lines<'_>)) -> String {
        let mut out = Vec::new();
        write(&mut Lines::new(&mut out, false));
        String::from_utf8(out).expect("the writer gives UTF-8")
    }

    #[test]
    fn the_header_agrees_with_the_measured_lines() {
        let resolutions = Resolutions {
            linear: 1e-8,
            angular: 1e-8 / 1000.0,
            relative: 10.0 * f64::EPSILON,
        };
        assert_eq!(
            text(|l| write_header(l, &resolutions, 1, 1)),
            "# DCM debug transmit file. Copyright 2025 Siemens. \n\
             # DCM version 78.3.0 res_linear 1e-08 res_size 999.9999999999999 sub_version 78.3.0 \n\
             # DCM Build Date/Time Mar 27 2025 10:10:21 \n\
             # Number of partitions 1 \n\
             # Journal file command number 1 \n"
        );
        assert!(!text(|l| write_header(l, &resolutions, 0, 2)).contains("command number"));
    }

    #[test]
    fn the_entries_agree_with_the_measured_lines() {
        let out = text(|l| {
            l.separator();
            l.entry_text("CLASS", "DISPLAY_LIST 0");
            l.entry_vector("FVALUE", [6.0, 8.0]);
            l.entry_double("RES_LINEAR", 1e-8);
            l.entry_int("FDEBUG_INT", 2);
            l.entry_ints("CONTROL VERTICES", 2, 4);
            l.entry_pointer("USER_LABEL", 0xdc0_0010);
            l.entry_pointer("DCM_LABEL", 0);
            l.entry("FIS_PERIODIC");
            l.footer();
        });
        assert_eq!(
            out,
            "# \nCLASS DISPLAY_LIST 0 \nFVALUE 6 8 \nRES_LINEAR 1e-08 \nFDEBUG_INT 2 \nCONTROL VERTICES 2 4 \n\
             USER_LABEL  %0xdc00010 \nDCM_LABEL  %(nil) \nFIS_PERIODIC \n# end of data \n"
        );
    }

    #[test]
    fn a_list_breaks_before_an_item_after_the_column_79() {
        let out = text(|l| {
            l.list_head("KNOT_VECTOR");
            for knot in [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0] {
                l.list_double(knot);
            }
            l.list_end();
            l.list_head("CP_VECTORS");
            l.list_vector([0.0, 0.0]);
            l.list_vector([1.3, 2.4]);
            l.list_head("CP_FREEDOMS");
            for _ in 0..4 {
                l.list_text("DCM_BS_CP_FREEDOM_FREE");
            }
            l.list_end();
            l.list_head("N");
            l.list_int(4);
            l.list_end();
        });
        assert_eq!(
            out,
            "KNOT_VECTOR 0 0 0 0 1 1 1 1 \nCP_VECTORS 0 0\n 1.3 2.4\n\
             CP_FREEDOMS DCM_BS_CP_FREEDOM_FREE DCM_BS_CP_FREEDOM_FREE DCM_BS_CP_FREEDOM_FREE\n \
             DCM_BS_CP_FREEDOM_FREE \nN 4 \n"
        );
    }
}
