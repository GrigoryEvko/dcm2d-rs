//! Import and export of a dimension system, the journal, and the debug transmit file.
//!
//! The original library writes a journal of its API calls (`DCM_journal`, the file `dcm.jou`)
//! and a debug transmit file (`DCM_debug_xmit`, the file `dcmdebug.xmt`). The test vectors of
//! this project use these formats.
//!
//! The original library has the import and the export of each node type in the units
//! `*_import` and `*_export`. Six of these units (`import`, `export`, `g_import`, `g_export`,
//! `sub_import`, `dcm_xmit`) are in the core cycle. A separate crate is a design decision of
//! this project: the test vectors need a stable format outside the core.
