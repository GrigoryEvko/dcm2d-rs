//! The journal and the debug transmit file of the original library, as text formats.
//!
//! The original library writes a journal of its API calls and frustum calls (`DCM_journal`,
//! the file `dcm.jou`, refer to [`journal`]) and a debug transmit file of the model
//! (`DCM_debug_xmit`, the file `dcmdebug.xmt`, refer to [`xmit`]). A journal with the option
//! [`journal::JournalOptions::XMIT`] holds a transmit section before and after each
//! evaluation. Thus one journal gives the model before a solve, the frustum calls, and the
//! model after the solve: the input and the expected output of a test.
//!
//! Only the API can start a journal. On Linux 78.3.0, `dimension_system::journal`,
//! `journal_by_name`, and `journal_by_ptr` are the only callers of
//! `DCM2_idim_sys_manager::open_journal_file` (measured). The two builds read only the
//! environment variables `X2D_TIME_DLL`, `DEB_BEHAVE_AS_PATCH_VER`, and (Linux)
//! `DCM2_FIT_DETAILED_EXPERIMENT`. None of them starts a journal (measured on Linux: they set
//! the timer, the behaviour version, and the frustum timer experiment).
//!
//! This crate has only the text formats. It uses no core type. Facts that decide its layer:
//!
//! - Each frustum method of the original writes journal lines (`frus_app.cpp` has 1368 calls
//!   to the journal unit). Thus the writer of journal lines must be below the core.
//! - The core writes the transmit sections during an evaluation (`manager.cpp` calls
//!   `DCM2_debug_xmit`). Thus the writer of the model text is in the core, or the core calls
//!   it through an interface below the core.
//! - The other calls from the core into `dcm_xmit.cpp` go to eight small accessors of core
//!   classes, for example `DCM2_pattern::app_supplies_value` (0x34bf00). The address interval
//!   gave these accessors to `dcm_xmit.cpp`. They are not transmit code.

pub mod journal;
pub mod xmit;
