//! The public status queries of a system: `DCM_status_g`, `DCM_status_d`, and `DCM_status_r`.
//!
//! Each query reads the public status that the last output wrote into the node, and then applies the conversions of
//! the status version (option 10060, `FVERSION_NUMBER`). A query sends no callback.

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{DNode, GNode, RNode};
use super::output::convert_not_changed;
use crate::model::arena::Id;
use crate::model::status::convert_not_consistent;
use crate::options::keys;

impl<F: Application> System<F> {
    /// `DCM2_idim_sys_manager::status(DCM2_g_node *)` (0x692620): the public status of a g node, a `g_node_status`.
    ///
    /// `DCM2_idimension_system::status(g)` (0x631480) reads the status +496. Then, for the status version 400,
    /// `DCM2_not_consistent_conversion` (0x561120) changes the statuses 6, 7, and 8 to 5 (`G_NOT_CONSISTENT`). O(1).
    ///
    /// # Panics
    ///
    /// If `g` is stale. The original has no test for an erased node.
    #[must_use]
    pub fn status_g(&self, g: Id<GNode>) -> i32 {
        let version = self.globals.options.get(keys::VERSION_NUMBER);
        convert_not_consistent(version, self.g_nodes[g].status)
    }

    /// `DCM2_idim_sys_manager::status(DCM2_d_node *)` (0x6926a0): the public status of a d node, a `d_node_status`.
    ///
    /// `DCM2_idimension_system::status(d)` (0x631490) reads the status +216. Then the two conversions of the status
    /// version apply: 6, 7, and 8 become 5 for the version 400, and 1, 2, and 9 become 10 (`D_NOT_CHANGED`) for the
    /// versions 400 and 410. O(1).
    ///
    /// # Panics
    ///
    /// If `d` is stale. The original has no test for an erased node.
    #[must_use]
    pub fn status_d(&self, d: Id<DNode>) -> i32 {
        self.version_d_status(self.d_nodes[d].status)
    }

    /// `DCM2_idim_sys_manager::status(DCM2_r_node *)` (0x692770): the public status of an r node, a `d_node_status`.
    ///
    /// `DCM2_idimension_system::status(r)` (0x6314a0) reads the status +216. Then the two conversions of
    /// [`Self::status_d`] apply. O(1).
    ///
    /// # Panics
    ///
    /// If `r` is stale. The original has no test for an erased node.
    #[must_use]
    pub fn status_r(&self, r: Id<RNode>) -> i32 {
        self.version_d_status(self.r_nodes[r].status)
    }

    /// The two conversions of a `d_node_status` in 0x6926a0 and 0x692770, in this sequence: for the version 400,
    /// `DCM2_not_consistent_conversion` (0x561140) changes 6, 7, and 8 to 5 (`D_NOT_CONSISTENT`). Then, for the
    /// versions 400 and 410, `DCM2_not_changed_conversion` (0x561160) changes 1, 2, and 9 to 10 (`D_NOT_CHANGED`).
    /// The original reads option 10060 one time for each conversion. O(1).
    pub(crate) fn version_d_status(&self, status: i32) -> i32 {
        let version = self.globals.options.get(keys::VERSION_NUMBER);
        convert_not_changed(version, convert_not_consistent(version, status))
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// Make a system with two points and a distance between them.
    fn system() -> (System<TestApp>, Id<GNode>, Id<DNode>) {
        let mut app = TestApp::default();
        app.shapes
            .extend([(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([3.0, 4.0]))]);
        app.dimensions.insert(3, (DType::Distance, 5.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(3), g1, g2).expect("a distance");
        (s, g1, d)
    }

    #[test]
    fn the_version_400_gives_not_consistent_for_the_three_statuses() {
        let (mut s, g, d) = system();
        for (raw, current, old) in [(6, 6, 5), (7, 7, 5), (8, 8, 5), (11, 11, 11), (0, 0, 0)] {
            s.g_nodes[g].status = raw;
            s.globals.options.set_key(keys::VERSION_NUMBER, 420, || false);
            assert_eq!(s.status_g(g), current, "{raw}");
            s.globals.options.set_key(keys::VERSION_NUMBER, 400, || false);
            assert_eq!(s.status_g(g), old, "{raw}");
        }
        s.d_nodes[d].status = 6;
        assert_eq!(s.status_d(d), 5);
    }

    #[test]
    fn the_versions_400_and_410_give_not_changed_for_a_d_node() {
        let (mut s, _, d) = system();
        for (raw, v400, v410, v420) in [
            (1, 10, 10, 1),
            (2, 10, 10, 2),
            (9, 10, 10, 9),
            (6, 5, 6, 6),
            (11, 11, 11, 11),
        ] {
            s.d_nodes[d].status = raw;
            for (value, expected) in [(400, v400), (410, v410), (420, v420)] {
                s.globals.options.set_key(keys::VERSION_NUMBER, value, || false);
                assert_eq!(s.status_d(d), expected, "{raw} {value}");
            }
        }
    }
}
