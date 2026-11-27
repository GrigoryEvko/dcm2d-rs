//! The version queries and the option queries of a system: `DCM_get_version`, `DCM_get_behaviour_version`,
//! `DCM_set_behaviour_version`, `DCM_get_all_behaviour_versions`, `DCM_option_default`, and `DCM_option_state`.
//!
//! The library supports one behaviour version, {78, 3, 0} (`DCM2_SUPPORTED_VERSIONS` at 0x257430, notes section 10).
//! The version set of the manager globals (+72) holds this one element, and its current element (+24 of the set) is
//! always that element. Thus the port keeps no state for the behaviour version. A query sends no callback.

use dcm_frustum::app::Application;
use dcm_types::enums::{BehaviourVersionResult, SetOptionReturn};

use super::System;
use crate::options::REGISTRATIONS;

/// The version of the library that `dimension_system::get_version` (0x3b7500) writes: major, minor, and patch.
pub const VERSION: [i32; 3] = [78, 3, 0];

/// The supported behaviour versions, `DCM2_SUPPORTED_VERSIONS` (0x257430), in the sequence of the version set.
pub const BEHAVIOUR_VERSIONS: [[i32; 3]; 1] = [[78, 3, 0]];

/// The patch value that `DCM2_version_info_matcher` (0xb83ef0) accepts as each patch.
const ANY_PATCH: i32 = 999;

/// `DCM2_version_info_matcher::operator()` (0xb83ef0): if one of the two patches is 999, the major and the minor values
/// must agree. Else the three values must agree.
#[must_use]
pub const fn versions_match(element: [i32; 3], version: [i32; 3]) -> bool {
    if element[2] == ANY_PATCH || version[2] == ANY_PATCH {
        element[0] == version[0] && element[1] == version[1]
    } else {
        element[0] == version[0] && element[1] == version[1] && element[2] == version[2]
    }
}

/// The result of an option query: the return code and the value that the query writes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct OptionQuery {
    /// `DCM_SET_OPT_OK_NO_CHANGE` if the system has the key, else `DCM_SET_OPT_INVALID_KEY`
    pub code: SetOptionReturn,
    /// The value, or −1 if the system does not have the key
    pub value: i32,
}

impl OptionQuery {
    /// The result of the two option queries (0x966f90 and 0x966ff0) for a value that the table look-up found, or did
    /// not find. The conversion function of the option table (+32) gives the code 1 (`OK_NO_CHANGE`) or the code 2
    /// (`INVALID_KEY`): `set_option2` (0x966f30) gives the code 2 of the same function for a key that is not there.
    const fn from_look_up(value: Option<i32>) -> Self {
        match value {
            Some(value) => Self {
                code: SetOptionReturn::OkNoChange,
                value,
            },
            None => Self {
                code: SetOptionReturn::InvalidKey,
                value: -1,
            },
        }
    }
}

impl<F: Application> System<F> {
    /// `dimension_system::get_version` (0x3b7500): the version {78, 3, 0} of the library. O(1).
    #[must_use]
    pub const fn version(&self) -> [i32; 3] {
        VERSION
    }

    /// `dimension_system::get_behaviour_version` (0x3b2bd0): the current element of the version set (+24). The C
    /// function gives `DCM_BEHAVIOUR_VERSION_INVALID_INPUT` for a null pointer. O(1).
    #[must_use]
    pub const fn behaviour_version(&self) -> [i32; 3] {
        BEHAVIOUR_VERSIONS[0]
    }

    /// `dimension_system::set_behaviour_version` (0x3b29e0): the search of the version set from its last element for
    /// an element that [`versions_match`] accepts. A found element becomes the current element, and the result is
    /// `DCM_BEHAVIOUR_VERSION_SET`. Else the result is `DCM_BEHAVIOUR_VERSION_NOT_SUPPORTED`. The set has one element,
    /// thus the current element does not change. O(n) in the versions.
    #[must_use]
    pub fn set_behaviour_version(&mut self, version: [i32; 3]) -> BehaviourVersionResult {
        if BEHAVIOUR_VERSIONS
            .iter()
            .rev()
            .any(|&element| versions_match(element, version))
        {
            BehaviourVersionResult::Set
        } else {
            BehaviourVersionResult::NotSupported
        }
    }

    /// `dimension_system::get_all_behaviour_versions(n, versions)` (0x3b2e00): the elements that the function copies,
    /// and the count of the elements, which is the result. The function sign-extends `n` and compares it as an unsigned
    /// value with the count (`cmova` at 0x3b2f31). Thus a negative `n` copies all elements, and 0 copies none. O(1).
    #[must_use]
    pub fn all_behaviour_versions(&self, n: i32) -> (&'static [[i32; 3]], i32) {
        let count = BEHAVIOUR_VERSIONS.len();
        // The cast keeps the bits of the sign extension, as the original does.
        #[allow(clippy::cast_sign_loss)]
        let wanted = i64::from(n) as u64;
        let copied = usize::try_from(wanted).map_or(count, |wanted| wanted.min(count));
        let total = i32::try_from(count).expect("the count of the versions fits in an int");
        (&BEHAVIOUR_VERSIONS[..copied], total)
    }

    /// `DCM2_idim_sys_manager::option_default(key, value)` (0x966ff0): the default of the option `key` (+12 of the
    /// record of the option table). O(80).
    #[must_use]
    pub fn option_default(&self, key: i32) -> OptionQuery {
        OptionQuery::from_look_up(
            REGISTRATIONS
                .iter()
                .find(|spec| spec.key == key)
                .map(|spec| spec.default),
        )
    }

    /// `DCM2_idim_sys_manager::option_state(key, value)` (0x966f90): the raw value of the option `key` (+16 of the
    /// record of the option table). O(80).
    #[must_use]
    pub fn option_state(&self, key: i32) -> OptionQuery {
        OptionQuery::from_look_up(self.globals.options.raw(key))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::TestApp;

    #[test]
    fn the_matcher_accepts_the_patch_999() {
        assert!(versions_match([78, 3, 0], [78, 3, 999]));
        assert!(versions_match([78, 3, 999], [78, 3, 5]));
        assert!(!versions_match([78, 3, 0], [78, 3, 1]));
        assert!(!versions_match([78, 3, 0], [78, 2, 999]));
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        assert_eq!(s.set_behaviour_version([78, 3, 999]), BehaviourVersionResult::Set);
        assert_eq!(
            s.set_behaviour_version([77, 3, 0]),
            BehaviourVersionResult::NotSupported
        );
        assert_eq!(s.behaviour_version(), [78, 3, 0]);
        assert_eq!(s.version(), [78, 3, 0]);
    }

    #[test]
    fn a_negative_count_copies_all_versions() {
        let s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        assert_eq!(s.all_behaviour_versions(0), (&[][..], 1));
        assert_eq!(s.all_behaviour_versions(5).0.len(), 1);
        assert_eq!(s.all_behaviour_versions(-1).0.len(), 1);
    }

    #[test]
    fn the_option_queries_give_the_default_and_the_state() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let spec = &REGISTRATIONS[0];
        assert_eq!(s.option_default(spec.key).value, spec.default);
        assert_eq!(s.option_state(spec.key).code, SetOptionReturn::OkNoChange);
        let missing = s.option_state(-5);
        assert_eq!((missing.code, missing.value), (SetOptionReturn::InvalidKey, -1));
        let key = 1_038_100;
        s.globals.options.set_key(key, 1, || false);
        assert_eq!(s.option_state(key).value, 1);
        assert_eq!(s.option_default(key).value, 0);
    }
}
