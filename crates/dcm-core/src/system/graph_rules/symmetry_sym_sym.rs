//! `prune_symmetries` (0xa51c90) with `DCM2_sym_sym_ladder` (0xa99c50), and `DCM2_prune_centre_part_symmetries`
//! (0xa96c60) with `prune_centre_part_symmetries` (0xa91de0), in `DCM2_prune_implied_by_symmetry` (0xa810c0, task B.4,
//! part v).
//!
//! The functions of this module have no port yet. Each one gives `false` and changes nothing.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::DNode;

impl<F: Application> System<F> {
    /// The static `prune_symmetries(local, gd)` (0xa51c90, the calls at 0xa813a0 and 0xa81540) on the local list.
    pub(in crate::system) fn prune_symmetries(&mut self, local: &[Id<DNode>]) -> bool {
        let _ = local;
        false
    }

    /// `DCM2_prune_centre_part_symmetries(list, a2)` (0xa96c60, the call at 0xa813bd) on `system_dimension_list`.
    pub(in crate::system) fn prune_centre_part_symmetry_list(&mut self, list: &[Id<DNode>], a2: bool) -> bool {
        let _ = (list, a2);
        false
    }
}
