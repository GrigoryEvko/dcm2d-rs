//! The file slots of the interface: 7 `journal_by_ptr`, 44 `dcm_journal_xmit`, 204 `debug_xmit`, 208
//! `xmit_into_journal`, and 211 thru 213 (the geometry positioning, which does no work).

use std::ffi::CStr;

use dcm_frustum::app::Application;

use super::not_ported;
use crate::journal_xmit::XmitSection;
use crate::system::System;

/// Return the transmit section of `from_pgm_journal_xmit` (0x817d60) for the `DCM2_evaluate_type` `kind`:
/// `CSWTCH_1653` (0xba3150) for the types 0 thru 6, else the section 0.
const fn journal_xmit_section(kind: i32) -> XmitSection {
    match kind {
        0 | 1 => XmitSection::EndEval,
        2 | 3 => XmitSection::EndReEval,
        4 | 5 => XmitSection::EndDynEval,
        6 => XmitSection::EndMoveEval,
        _ => XmitSection::StartEval,
    }
}

impl<F: Application> System<F> {
    /// Slot 7 `journal_by_ptr(file, options, n)` (0x80ef30): `dimension_system::journal_by_ptr` (0x3b22d0, refer to
    /// [`crate::journal::journal_by_ptr`]) with the `FILE *` at +0 of the `DCM2_file`. The status is always 0.
    ///
    /// # Panics
    ///
    /// Where [`crate::journal::journal_by_ptr`] panics.
    pub fn pgm_journal_by_ptr(&mut self, stream: usize, options: u32, n: i32) {
        crate::journal::journal_by_ptr(self, stream, options, n);
    }

    /// Slot 44 `dcm_journal_xmit(type)` (0x80fa40): `DCM2_idim_sys_manager::from_pgm_journal_xmit(type)` (0x817d60).
    /// The result of the manager function is always `true`, thus the status is 0. O(n) in the nodes for a section.
    ///
    /// The slot `configuring_state` of the manager is the base function (0). With the journal options
    /// `DCM_JOU_OPT_ON` and `DCM_JOU_OPT_XMIT` (manager +2208), [`System::xmit_into_journal`] writes the section of
    /// `CSWTCH_1653` (0xba3150): the types 0 thru 6 give the end sections 1, 1, 3, 3, 7, 7, and 5, and each other type
    /// gives the section 0.
    ///
    /// # Panics
    ///
    /// Where [`System::xmit_into_journal`] panics.
    pub fn pgm_dcm_journal_xmit(&mut self, kind: i32) {
        if self.app.journaller().options().0 & 3 != 3 {
            return;
        }
        self.xmit_into_journal(journal_xmit_section(kind));
    }

    /// Slot 208 `xmit_into_journal(kind)` (0x8136a0): `DCM2_idim_sys_manager::xmit_into_journal(kind)` (0x699790,
    /// [`System::xmit_into_journal`]). The status is always 0.
    ///
    /// # Panics
    ///
    /// For a `D3U_xmit_in_jou` value that the port does not have (13 thru 25), and where
    /// [`System::xmit_into_journal`] panics.
    pub fn pgm_xmit_into_journal(&mut self, kind: i32) {
        let Some(section) = XmitSection::from_value(kind) else {
            not_ported(&format!("xmit_into_journal with the section {kind}"), 0x81_36a0);
        };
        self.xmit_into_journal(section);
    }

    /// Slot 204 `debug_xmit(name, n, query, pgm, flush)` (0x813500): `DCM2_idim_sys_manager::debug_xmit` (0x699be0,
    /// [`crate::journal_xmit::debug_xmit`]) with no lines of the API. The status is `written ^ 1`: 0 or 1.
    ///
    /// # Panics
    ///
    /// Where [`crate::journal_xmit::debug_xmit`] panics.
    pub fn pgm_debug_xmit(&mut self, name: &CStr, n: i32, query: bool, pgm: bool, flush: bool) -> u8 {
        let written = crate::journal_xmit::debug_xmit(self, name, n, query, pgm, flush);
        u8::from(!written)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The words of `CSWTCH_1653` in the library (`objdump -s` at 0xba3150): 1, 1, 3, 3, 7, 7, and 5.
    #[test]
    fn the_journal_sections_of_slot_44_are_the_words_of_the_table() {
        let sections: Vec<i32> = (0..=7).map(|kind| journal_xmit_section(kind) as i32).collect();
        assert_eq!(sections, [1, 1, 3, 3, 7, 7, 5, 0]);
        assert_eq!(journal_xmit_section(-1), XmitSection::StartEval);
        for value in 0..=12 {
            assert_eq!(XmitSection::from_value(value).map(|s| s as i32), Some(value));
        }
        assert_eq!(XmitSection::from_value(13), None);
    }
}
