//! The rigid set test of the failure statuses: `DCM2_rig` (unit `rig.cpp`).

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::GNode;

impl<F: Application> System<F> {
    /// `DCM2_rig::rigid_set(stack)` (0x92f6c0): `true` if the nodes are a rigid set. `nodes` is the stack from the
    /// top (index 0 is the last push), as `stack_computed_supports` gives it.
    ///
    /// # Panics
    ///
    /// The port of this function is open (task K.2).
    pub fn rigid_set(&mut self, nodes: &[Id<GNode>]) -> bool {
        let _ = nodes;
        panic!("DCM2_rig::rigid_set (0x92f6c0) comes with task K.2")
    }
}
