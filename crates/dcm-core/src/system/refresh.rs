//! The cache refresh of a partition before a solve (notes sections 97.1, 97.2, and 110.8).
//!
//! `DCM2_idim_sys_manager::update_cache(stack, call, type, mask)` (0x69a3a0) runs one `Cache_updater` for each
//! partition. A full refresh reads all application values again. A refresh that is not full reads only the
//! geometry and the dimension values.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::GNode;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::list::nodes_of;

/// The manager call of a refresh: `DCM2_manager_call`. `evaluate_internal` gives 0 and `re_evaluate_internal`
/// gives 5.
#[repr(transparent)]
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub struct ManagerCall(pub i32);

impl ManagerCall {
    /// `evaluate`
    pub const EVALUATE: Self = Self(0);
    /// `re_evaluate`
    pub const RE_EVALUATE: Self = Self(5);
}

impl<F: Application> System<F> {
    /// `Cache_updater::do_full_update(call)` (0x63a8f0): `true` if the refresh of the partition reads all values.
    #[must_use]
    pub fn do_full_update(&self, p: Id<Partition>, call: ManagerCall) -> bool {
        let partition = &self.partitions[p];
        let command = partition.last_command;
        if command == 0 {
            return true;
        }
        match call.0 {
            0 | 3 => command != 7,
            1 | 5 => command != 6 && !matches!(command, 1 | 2),
            2 | 4 => !matches!(partition.e_status, 1..=3),
            6 | 7 => false,
            _ => true,
        }
    }

    /// `Cache_updater::set_update_options(call)` (0x63a990): 3 for the calls 0 to 5, 0 for call 6.
    ///
    /// # Panics
    ///
    /// For call 7 (the output after a drag), which comes with task K.5.
    #[must_use]
    pub fn update_options(call: ManagerCall) -> u32 {
        match call.0 {
            0..=5 => 3,
            6 => 0,
            _ => panic!("the update options of the manager call {} come with task K.5", call.0),
        }
    }

    /// Refresh one partition: `Cache_updater::execute` (0x6512d0) with the type 0 and a mask.
    ///
    /// Bit 1 refreshes the geometry of the unknown list, the resolved list, and the unresolved list, in this
    /// order, each from its head. The cache optimiser updates each creation number once. Bit 2 refreshes the
    /// dimension list, then the radius list (+160), each from its head. The PGM d list (+2392) is empty. Bits 4 and
    /// 8 change nothing for the nodes of the slice. If a bit of 15 is set, the cache status becomes 1 at the end.
    /// O(n) nodes.
    pub fn refresh_partition(&mut self, p: Id<Partition>, call: ManagerCall, mask: u32) {
        let full = self.do_full_update(p, call);
        let opts = Self::update_options(call);
        self.refresh_partition_with(p, full, opts, mask);
    }

    /// `Cache_updater::update_cache(null)` (0x63aae0) with the full byte (+16), the update options (+20), the type 0
    /// (+24), and the mask (+28): the steps of [`Self::refresh_partition`]. `Cache_updater::execute` (0x6512d0) has the
    /// same steps. The constraint balance (0x64d670) gives the values directly. O(n) nodes.
    pub fn refresh_partition_with(&mut self, p: Id<Partition>, full: bool, opts: u32, mask: u32) {
        if mask & 1 != 0 {
            self.cache_optimiser = Some(HashSet::new());
            if !matches!(self.globals.cache_status, 1 | 2) {
                self.update_cache_status(2);
            }
            let partition = &self.partitions[p];
            for list in [partition.unknown, partition.resolved, partition.unresolved] {
                for node in nodes_of(&self.g_nodes, &self.g_lists, list) {
                    self.update_listed_g_cache(node, full, opts);
                }
            }
            self.cache_optimiser = None;
        }
        if mask & 2 != 0 {
            self.update_cache_status(2);
            let list = self.partitions[p].dimensions;
            for node in nodes_of(&self.d_nodes, &self.d_lists, list) {
                self.update_d_cache(node, full);
            }
            if let Some(list) = self.partitions[p].radii {
                for node in nodes_of(&self.r_nodes, &self.r_lists, list) {
                    self.update_r_cache(node, full);
                }
            }
        }
        if mask & 4 != 0 || mask & 8 != 0 {
            self.update_cache_status(2);
        }
        // Bit 8: `DCM2_e_node_list::update_cache(full)` (0x72f2f0) on the e node list (+184), from its head. Each e
        // node gets slot 50 (`DCM2_e_node::update_cache`).
        if mask & 8 != 0
            && let Some(list) = self.partitions[p].equations
        {
            for e in nodes_of(&self.e_nodes, &self.e_lists, list) {
                self.update_e_cache(e, full);
            }
        }
        if mask & 15 != 0 && self.globals.cache_status != 1 {
            self.globals.cache_status = 1;
        }
        self.partitions[p].full_update_done = full;
    }

    /// The body of the loop of `DCM2_g_node_list::update_cache(full, 0, flagged, opts)` (0x725c50) for one node of
    /// the list. O(f) in the flagged parents.
    ///
    /// With the flagged object of the manager refresh ([`Self::flagged_parents`]), the node refreshes its part parent
    /// p (slot 316): a parent with part children gets the flag at its first refresh, and a flagged parent gets no
    /// second refresh. Thus the first partition of the call that holds the parent or one of its children reads the
    /// parent. Without the flagged object, slot 45 of the node runs.
    fn update_listed_g_cache(&mut self, node: Id<GNode>, full: bool, opts: u32) {
        let Some(flagged) = &mut self.flagged_parents else {
            self.update_g_cache(node, full, opts);
            return;
        };
        let p = self.g_nodes[node].part_parent.unwrap_or(node);
        if !self.g_nodes[p].part_children.is_empty() {
            if flagged.contains(&p) {
                return;
            }
            flagged.push(p);
        }
        self.update_g_cache(p, full, opts);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    #[test]
    fn a_full_refresh_reads_the_lists_from_the_head_with_the_bias_and_the_dimensions() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([3.0, 4.0]));
        app.dimensions.insert(9, (DType::Distance, 5.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        s.fix(g1);
        s.add_d(AppPtr::from_addr(9), g1, g2).expect("a distance");
        s.app.take_log();
        let main = s.main;
        assert!(s.do_full_update(main, ManagerCall::EVALUATE));
        s.refresh_partition(main, ManagerCall::EVALUATE, 15);
        // The unknown list holds point 2 first. Only the free point gets a bias read: the TestApp default
        // answer of g_transform_bias records nothing.
        assert_eq!(
            s.app.take_log(),
            [
                "point_point(2)",
                "point_point(1)",
                "directed_distance(9)",
                "dimension_rigid(9)",
                "dimension_value(9)"
            ]
        );
        assert_eq!(s.globals.cache_status, 1);
    }

    #[test]
    fn the_radius_list_comes_after_the_dimension_list() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Circle([3.0, 0.0], 1.0));
        app.dimensions.insert(9, (DType::Distance, 4.0));
        app.dimensions.insert(10, (DType::Radius, 2.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let p = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let c = s.add_g(AppPtr::from_addr(2)).expect("a circle");
        s.add_r(AppPtr::from_addr(10), c).expect("a radius");
        s.add_d(AppPtr::from_addr(9), p, c).expect("a distance");
        s.app.take_log();
        let main = s.main;
        s.refresh_partition(main, ManagerCall::EVALUATE, 15);
        assert_eq!(
            s.app.take_log(),
            [
                "circle_center(2)",
                "circle_radius(2)",
                "point_point(1)",
                "directed_distance(9)",
                "dimension_rigid(9)",
                "dimension_value(9)",
                "dimension_rigid(10)",
                "dimension_value(10)"
            ]
        );
        // The refresh that is not full reads only the geometry and the values.
        s.partitions[main].last_command = 1;
        s.refresh_partition(main, ManagerCall::RE_EVALUATE, 15);
        assert_eq!(
            s.app.take_log(),
            [
                "circle_center(2)",
                "circle_radius(2)",
                "point_point(1)",
                "dimension_value(9)",
                "dimension_value(10)"
            ]
        );
    }

    #[test]
    fn the_full_test_follows_the_last_command() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let main = s.main;
        s.partitions[main].last_command = 1;
        assert!(!s.do_full_update(main, ManagerCall::RE_EVALUATE));
        assert!(s.do_full_update(main, ManagerCall::EVALUATE));
        s.partitions[main].last_command = 7;
        assert!(!s.do_full_update(main, ManagerCall::EVALUATE));
        assert_eq!(System::<TestApp>::update_options(ManagerCall::RE_EVALUATE), 3);
    }
}
