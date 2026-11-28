//! The rules of the type 41 d nodes in `DCM2_prune_implied_by_symmetry` (0xa810c0, task B.4, part v): the seven
//! rules of the loop at 0xa81260 and the two rules of the last loop at 0xa813f1.
//!
//! The functions of this module have no port yet. Each one gives `false` and changes nothing.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::{Bond, DNode};

impl<F: Application> System<F> {
    /// The static `prune_vertices_of_symmetry_fans(h)` (0xa67f50) of the first bond `h` of an end star d node.
    pub(in crate::system) fn prune_vertices_of_symmetry_fans(&mut self, h: Id<Bond>) -> bool {
        let _ = h;
        false
    }

    /// The static `prune_coi_on_self_symmetric_circle(d)` (0xa69010) of the type 41 d node `d`.
    pub(in crate::system) fn prune_coi_on_self_symmetric_circle(&mut self, d: Id<DNode>) -> bool {
        let _ = d;
        false
    }

    /// The static `prune_symmetric_points_coi_to_self_symm_circle(d)` (0xa80b00) of the type 41 d node `d`.
    pub(in crate::system) fn prune_symmetric_points_coi_to_self_symm_circle(&mut self, d: Id<DNode>) -> bool {
        let _ = d;
        false
    }

    /// The static `prune_symmetric_lines_coi_to_self_symm_point(d)` (0xa807c0) of the type 41 d node `d`.
    pub(in crate::system) fn prune_symmetric_lines_coi_to_self_symm_point(&mut self, d: Id<DNode>) -> bool {
        let _ = d;
        false
    }

    /// The static `prune_tan_on_self_symmetric_circle(h)` (0xa80070) of the first bond `h` of an end star d node.
    pub(in crate::system) fn prune_tan_on_self_symmetric_circle(&mut self, h: Id<Bond>) -> bool {
        let _ = h;
        false
    }

    /// The static `prune_extra_sym_case_1(d)` (0xa6a700) of the type 41 d node `d`.
    pub(in crate::system) fn prune_extra_sym_case_1(&mut self, d: Id<DNode>) -> bool {
        let _ = d;
        false
    }

    /// The static `prune_misc_case_14(h)` (0xa4e740) of the first bond `h` of the gact star d node.
    pub(in crate::system) fn prune_misc_case_14(&mut self, h: Id<Bond>) -> bool {
        let _ = h;
        false
    }
}
