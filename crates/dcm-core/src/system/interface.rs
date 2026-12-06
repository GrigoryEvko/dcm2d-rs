//! The two option operations of the C interface: `DCM_set_option` and `DCM_set_option2`.
//!
//! The option table is in [`crate::options`]. These methods add the step that the manager does after a change: the
//! reset of `DCM2_options_utilities::post_change_reset` (0x3363a0). The C library (`dcm-capi`) and the runner of the
//! port use the same rules.

use dcm_frustum::app::Application;
use dcm_types::enums::{Option as DcmOption, SetOptionReturn};
use dcm_types::ffi;

use super::System;

impl<F: Application> System<F> {
    /// `DCM_set_option(ds, option)`: `dimension_system::set_option(DCM_option)` (0x3b0fe0) calls
    /// `DCM2_idim_sys_manager::set_option` (0x694a90). O(n) in the partitions and the nodes for a reset, else O(1).
    ///
    /// The manager ignores a value that `DCM_option` does not name. If the typed value of an option with
    /// `post_change_reset` changes, the manager resets the system with (false, false).
    pub fn set_option(&mut self, option: ffi::DCM_option) {
        if let Ok(option) = DcmOption::try_from(option)
            && self.globals.options.set_public(option)
        {
            self.reset_manager(false, false);
        }
    }

    /// `DCM_set_option2(ds, key, value)`: `dimension_system::set_option(int, int)` (0x3b1160) calls
    /// `DCM2_idim_sys_manager::set_option2` (0x966f30). O(n) in the partitions and the nodes for a reset, else O(1).
    ///
    /// Refer to [`crate::options::Options::set_key`] for the return codes. A key with `post_change_reset` resets the
    /// system with (false, false), also when the value does not change.
    pub fn set_option2(&mut self, key: i32, value: i32) -> SetOptionReturn {
        let any_inequalities = self.any_inequalities();
        let outcome = self.globals.options.set_key(key, value, || any_inequalities);
        if outcome.reset {
            self.reset_manager(false, false);
        }
        outcome.code
    }

    /// Tell if a partition of the system has an inequality. Only the permit function of option 10420 asks. O(p + e)
    /// in the partitions and the e nodes.
    ///
    /// `allow_changing_block_old_ineqs` (0x3363c0) walks the partitions of the manager (+24) and calls
    /// `DCM2_idimension_system::has_currently_any_inequalities` (0x636320) for each one. That function walks the e
    /// node list of the partition (+184) and asks slot 160 (`inequality()`, +1280) of each e node. The function has
    /// no side effect, thus the sequence of the walk has no effect on the result.
    #[must_use]
    pub fn any_inequalities(&self) -> bool {
        self.partitions.iter().any(|(_, partition)| {
            partition.equations.is_some_and(|list| {
                crate::model::list::nodes_of(&self.e_nodes, &self.e_lists, list)
                    .into_iter()
                    .any(|e| self.e_nodes[e].class.inequality())
            })
        })
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::options::keys;
    use crate::system::test_app::{Shape, TestApp};

    /// Make a system with two points and a distance, and solve it one time.
    fn solved() -> System<TestApp> {
        let mut app = TestApp::default();
        app.shapes
            .extend([(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([3.0, 4.0]))]);
        app.dimensions.insert(3, (DType::Distance, 10.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        s.add_d(AppPtr::from_addr(3), g1, g2).expect("a distance");
        s.fix(g1);
        s.re_evaluate(true, dcm_types::enums::SolvingMode::StandardSolve);
        s
    }

    #[test]
    fn an_unknown_key_gives_invalid_key_and_no_reset() {
        let mut s = solved();
        let before = s.globals.options.clone();
        assert_eq!(s.set_option2(-1, 0), SetOptionReturn::InvalidKey);
        assert_eq!(s.globals.options, before);
    }

    #[test]
    fn a_public_option_changes_its_key_and_an_unknown_value_changes_nothing() {
        let mut s = solved();
        let before = s.globals.options.clone();
        s.set_option(ffi::DCM_option(-12_345));
        assert_eq!(s.globals.options, before);
        s.set_option(ffi::DCM_option::from(DcmOption::ChainSolvingOn));
        assert_ne!(s.globals.options, before);
        assert_eq!(s.set_option2(keys::STATUSES_MODE, 0), SetOptionReturn::OkChange);
        assert_eq!(s.set_option2(keys::STATUSES_MODE, 0), SetOptionReturn::OkNoChange);
    }

    /// Option 10420 changes only if no partition has an inequality e node. An equation of an inequality type with
    /// the class `DCM2_e_node` is not an inequality (slot 160 gives 0).
    #[test]
    fn option_10420_changes_only_with_no_inequality_e_node() {
        let mut s = solved();
        let e = s.add_e_value(1.0);
        s.e_nodes[e].equation.kind = crate::system::e_node::EType::INEQUALITY;
        assert!(!s.any_inequalities());
        assert_eq!(
            s.set_option2(keys::BLOCK_OLD_INEQUALITIES, 0),
            SetOptionReturn::OkChange
        );
        assert_eq!(
            s.set_option2(keys::BLOCK_OLD_INEQUALITIES, 1),
            SetOptionReturn::OkChange
        );
        s.e_nodes[e].class = crate::system::e_node::EClass::LinearInequality;
        assert!(s.any_inequalities());
        assert_eq!(s.set_option2(keys::BLOCK_OLD_INEQUALITIES, 0), SetOptionReturn::Error);
        // The same typed value asks no partition.
        assert_eq!(
            s.set_option2(keys::BLOCK_OLD_INEQUALITIES, 1),
            SetOptionReturn::OkNoChange
        );
        assert!(s.globals.options.flag(keys::BLOCK_OLD_INEQUALITIES));
    }
}
