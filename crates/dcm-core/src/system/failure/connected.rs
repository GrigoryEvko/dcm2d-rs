//! The walks over the connected nodes of the failure statuses: `DCM2_g_node_util::large_all_connected` (0x60cde0)
//! with the data `DCM2_not_changed_data`, `DCM2_reset_transforms_data`, and `DCM2_not_consistent_data`.

use dcm_frustum::app::Application;

use super::FlaggedNodes;
use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::GNode;

impl<F: Application> System<F> {
    /// `DCM2_g_node::not_changed(a1, other, a3, flag)` (slot 72, 0x931530).
    ///
    /// # Panics
    ///
    /// The port of this function is open (task K.2).
    pub fn not_changed(
        &mut self,
        g: Id<GNode>,
        a1: bool,
        other: Option<Id<GNode>>,
        a3: bool,
        flag: Option<&mut FlaggedNodes>,
    ) {
        let _ = (g, a1, other, a3, flag);
        panic!("DCM2_g_node::not_changed (0x931530) comes with task K.2")
    }

    /// `DCM2_g_node::reset_not_changed_transforms(flag)` (slot 73, 0x930db0).
    ///
    /// # Panics
    ///
    /// The port of this function is open (task K.2).
    pub fn reset_not_changed_transforms(&mut self, g: Id<GNode>, flag: &FlaggedNodes) {
        let _ = (g, flag);
        panic!("DCM2_g_node::reset_not_changed_transforms (0x930db0) comes with task K.2")
    }

    /// `DCM2_g_node::not_consistent(s)` (slot 74, 0x9301f0).
    ///
    /// # Panics
    ///
    /// The port of this function is open (task K.2).
    pub fn not_consistent(&mut self, g: Id<GNode>, s: i32) {
        let _ = (g, s);
        panic!("DCM2_g_node::not_consistent (0x9301f0) comes with task K.2")
    }
}
