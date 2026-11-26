//! The compute of a chain g node: `DCM2_chain_g_node::compute(DCM2_compute_args *)` (slot 185, 0x2d7810).

use dcm_frustum::app::Application;

use crate::compute::ComputeArgs;
use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::GNode;

impl<F: Application> System<F> {
    /// `DCM2_chain_g_node::compute(args)` (slot 185, 0x2d7810).
    ///
    /// # Panics
    ///
    /// Always: the compute comes with task K.6, part c.
    pub fn chain_compute(&mut self, chain: Id<GNode>, args: &ComputeArgs) -> bool {
        let _ = args;
        panic!("DCM2_chain_g_node::compute (0x2d7810) of the chain {chain:?} comes with task K.6, part c")
    }
}
