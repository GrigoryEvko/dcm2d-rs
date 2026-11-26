//! The output of a partition after a solve: `App_outputter::execute` (0x634fe0, notes sections 75, 76, and 106).
//!
//! The order: the transforms of the unknown, the resolved, and the unresolved list, then the g statuses of the
//! same lists, then the d statuses of the dimension list. Each list goes from its head.

use dcm_types::enums::DNodeStatus;
use dcm_types::ffi;

use dcm_frustum::app::Application;

use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::model::status::convert_not_consistent;
use crate::model::view::ApplyState;
use crate::options::keys;

/// The key of option 1038200 (`FVTK_FRUSTUM_MODE`): it stops each output callback.
const VTK_FRUSTUM_MODE: i32 = 1_038_200;

/// `DCM2_not_changed_conversion` (0x561160): for the versions 400 and 410 (400 + 10 · index ≤ 419), the d
/// statuses 1, 2, and 9 become 10 (`D_NOT_CHANGED`).
#[must_use]
pub fn convert_not_changed(version_index: i32, status: i32) -> i32 {
    if 400 + 10 * version_index <= 419 && matches!(status, 1 | 2 | 9) {
        10
    } else {
        status
    }
}

impl<F: Application> System<F> {
    /// The output of one partition: `App_outputter::execute` (0x634fe0) for the nodes of the slice. `sel` is the
    /// selector (partition +2820): it selects the previous status that the change tests read.
    pub fn output_partition(&mut self, p: Id<Partition>, sel: bool) {
        self.output_all_transforms(p);
        self.output_all_g_statuses(p, sel);
        self.output_d_statuses(p, sel);
        if self.globals.cache_status != 4 {
            self.globals.cache_status = 4;
        }
    }

    /// `output_all_transforms()` (0x634db0): `DCM2_gm_apply_transform` (0x5c1e40) for each node of the unknown, the
    /// resolved, and the unresolved list. Then the last apply-transforms state is kept, and the state becomes 0.
    fn output_all_transforms(&mut self, p: Id<Partition>) {
        let partition = &self.partitions[p];
        let lists = [partition.unknown, partition.resolved, partition.unresolved];
        for list in lists {
            for node in nodes_of(&self.g_nodes, &self.g_lists, list) {
                self.apply_transform_output(node);
            }
        }
        if self.globals.cache_status != 4 {
            self.globals.cache_status = 4;
        }
        self.globals.last_apply_state = self.globals.apply_state;
        self.globals.apply_state = ApplyState(0);
    }

    /// `DCM2_gm_apply_transform` (0x5c1e40) for a point, a line, or a circle: the callback `transform` unless the
    /// selected transform moves nothing to the tolerances (10ε for the rotation, the linear accuracy for the
    /// translation).
    ///
    /// # Panics
    ///
    /// For a nonzero offset 1 (`set_radius`, task B.1).
    fn apply_transform_output(&self, node: Id<super::nodes::GNode>) {
        let g = &self.g_nodes[node];
        if g.geometry.is_not_geometry() || self.globals.options.flag(VTK_FRUSTUM_MODE) {
            return;
        }
        let r = &self.globals.resolutions;
        let t = g.geometry.slots.read(self.globals.apply_state, r.angular, r.relative);
        let tol_l = self.globals.linear_accuracy;
        if !t.am_i_offset_and_scale_only(r.relative, tol_l) {
            let (matrix, ..) = t.output(r.relative, tol_l);
            self.app.transform(g.geometry.app, &matrix);
        }
        assert!(
            t.am_i_zero_offset_1(tol_l),
            "set_radius after a solve comes with task B.1"
        );
    }

    /// `output_all_g_statuses()` (0x634f20) and `DCM2_g_node_data::output_status(sel)` (0x5de910): the status
    /// callbacks of each application node of the three g lists, from the head.
    fn output_all_g_statuses(&mut self, p: Id<Partition>, sel: bool) {
        let partition = &self.partitions[p];
        let lists = [partition.unknown, partition.resolved, partition.unresolved];
        for list in lists {
            for node in nodes_of(&self.g_nodes, &self.g_lists, list) {
                let g = &self.g_nodes[node];
                if g.geometry.internal {
                    continue;
                }
                let k = if sel { 0 } else { 1 };
                let (old, old_under) = (g.previous_status[k], g.previous_underdefined[k]);
                let (status, under, ag) = (g.status, g.underdefined, g.geometry.app);
                if old != status {
                    self.change_status(old, status, ag);
                }
                if old_under != under {
                    self.change_underdefined_status(old_under, under, ag);
                }
            }
        }
    }

    /// `DCM2_d_node_list::output_status(sel)` (0x72de40) and `DCM2_v_node::output_status` (0xb858b0): the callback
    /// `d_status` of each d node with a change, from the head. The wrapper converts the two values for the status
    /// version.
    fn output_d_statuses(&self, p: Id<Partition>, sel: bool) {
        let version = self.globals.options.get(keys::VERSION_NUMBER);
        let convert = |v: i32| {
            let v = convert_not_changed(version, convert_not_consistent(version, v));
            DNodeStatus::try_from(ffi::d_node_status(v)).expect("the status maps give the values 0 to 11 only")
        };
        let list = self.partitions[p].dimensions;
        for node in nodes_of(&self.d_nodes, &self.d_lists, list) {
            let d = &self.d_nodes[node];
            let old = d.previous_status[usize::from(!sel)];
            if old != d.status && !d.app.is_null() {
                self.app.d_status(convert(old), convert(d.status), d.app);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use d3u::geom::Vec2;
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    #[test]
    fn the_output_sends_the_transform_then_the_statuses() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([3.0, 4.0]));
        app.dimensions.insert(9, (DType::Distance, 10.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        s.fix(g1);
        let d = s.add_d(AppPtr::from_addr(9), g1, g2).expect("a distance");
        s.app.take_log();
        // The state of a solve in the normal pass: slot 0 holds the move of the free point to (6, 8).
        s.globals.apply_state = ApplyState(4);
        s.g_nodes[g2].geometry.slots.slots[0].set_translation(Vec2::new(3.0, 4.0));
        s.g_nodes[g2].status = 11;
        s.g_nodes[g2].underdefined = 16;
        s.d_nodes[d].status = 11;
        let main = s.main;
        s.output_partition(main, false);
        assert_eq!(
            s.app.take_log(),
            [
                "transform(2, [[1.0, 0.0, 3.0], [-0.0, 1.0, 4.0], [0.0, 0.0, 1.0]])",
                "g_status(0, 11, 2)",
                "new_underdefined_status(0, 16, 2)",
                "d_status(0, 11, 9)"
            ]
        );
        assert_eq!(
            (s.globals.apply_state, s.globals.last_apply_state),
            (ApplyState(0), ApplyState(4))
        );
        assert_eq!(s.globals.cache_status, 4);
    }

    #[test]
    fn the_not_changed_conversion_applies_to_the_versions_400_and_410() {
        assert_eq!(convert_not_changed(0, 9), 10);
        assert_eq!(convert_not_changed(1, 1), 10);
        assert_eq!(convert_not_changed(2, 9), 9);
    }
}
