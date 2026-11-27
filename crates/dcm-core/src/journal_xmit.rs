//! The debug transmit writer: `DCM2_idim_sys_manager::debug_xmit` (0x699be0), `debug_xmit_ostream` (0x694160), and
//! the writers of `DCM2_debug_xmit` (unit `dcm_xmit.cpp`, notes section 125.7).
//!
//! The writer gives a text form of the full model: a header, the display list (the options), the g nodes, the d nodes,
//! the r nodes, the e nodes, the preferences, and a footer. `dcm_io::xmit` gives the line forms.

use std::ffi::{CStr, OsStr};
use std::io::{BufWriter, Write};
use std::os::unix::ffi::OsStrExt as _;
use std::path::Path;

use dcm_frustum::app::Application;

use crate::system::System;

/// `DCM2_idim_sys_manager::debug_xmit(name, n, query, flush, not_configure_view)` (0x699be0): open the file `name`
/// for output, and write the model with [`debug_xmit_ostream`]. The result is `false` if the file does not open.
///
/// # Panics
///
/// Refer to [`debug_xmit_ostream`].
pub fn debug_xmit<F: Application>(s: &mut System<F>, name: &CStr, n: i32, query: bool, flush: bool) -> bool {
    let Ok(file) = std::fs::File::create(Path::new(OsStr::from_bytes(name.to_bytes()))) else {
        return false;
    };
    let mut out = BufWriter::new(file);
    let written = debug_xmit_ostream(s, &mut out, n, query, flush, false, true);
    // A failure of the last flush is not in the result: the original closes the `filebuf` and ignores its result.
    let _ = out.flush();
    written
}

/// `DCM2_idim_sys_manager::debug_xmit_ostream(out, n, query, flush, end_configure, not_configure_view)` (0x694160):
/// write the model to `out`.
///
/// # Panics
///
/// The writer has no port (task B.7, part b).
pub fn debug_xmit_ostream<F: Application>(
    _s: &mut System<F>,
    _out: &mut dyn Write,
    _n: i32,
    _query: bool,
    _flush: bool,
    _end_configure: bool,
    _not_configure_view: bool,
) -> bool {
    panic!("DCM2_idim_sys_manager::debug_xmit_ostream (0x694160) has no port (task B.7, part b)")
}
