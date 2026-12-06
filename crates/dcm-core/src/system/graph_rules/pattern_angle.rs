//! `DCM2_pattern_implies_angle(unknown_list, system_dimension_list, patterned)` (0x7e5ba0, decompiled line 873 of
//! `prune_overconstrained`, 0x644410): a PARALLEL of the goth of a linear pattern star and the reference of the
//! pattern, and the angle rules of the circular patterns.
//!
//! Measured with `callgrind` on the 793 `matrix` scenarios of the seeds 0 thru 799 (task C.1lz): the result is `true`
//! in 6 scenarios. The make of `pattern_implies_parallel` (0x7d6dfe) runs in the seed 705, and the makes of
//! `imply_angles_from_closed_circular` (0x7d7039, 0x7d719a) in the seeds 87, 124, 255, 408, and 792. The makes of
//! `pattern_imply_prune_angle_case_one` (0x7e578d, 0x7e580f) do not run.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::system::nodes::{DNode, GNode};
use crate::system::{Partition, System};

/// The type 42: a star d node of a pattern star.
const PATTERN_STAR_D: ConstraintKind = ConstraintKind(42);

impl<F: Application> System<F> {
    /// `DCM2_pattern_implies_angle(unknown_list, system_dimension_list, patterned)` (0x7e5ba0) of the partition `p`.
    /// The result is `true` if the rule makes a d node. O(n · b²) for n nodes with b bonds.
    ///
    /// The rule returns `false` if the PATTERNED count (global data +80) is 0. Each node of the unknown list, from the
    /// head:
    ///
    /// - A linear pattern node (slot 137) gets [`Self::pattern_implies_parallel`].
    /// - A circular pattern node (slot 138) with the count +540 at 0 gets `pattern_imply_prune_angle_case_one`
    ///   (0x7e4f00), and with a count gets `imply_angles_from_closed_circular` (0x7d6e40) two times.
    ///
    /// # Panics
    ///
    /// For a circular pattern node with a count (the port writes no count): task C.1lz. As
    /// [`Self::pattern_implies_parallel`].
    pub(crate) fn pattern_implies_angle(&mut self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.patterned == 0 {
            return false;
        }
        let list = self.partitions[p].system_dimensions;
        let mut result = false;
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            match self.geometry(g).kind {
                GeometryKind::LINEAR_PATTERN => result |= self.pattern_implies_parallel(p, g, list),
                GeometryKind::CIRCULAR_PATTERN => self.guard_circular_pattern_angles(g),
                _ => {}
            }
        }
        result
    }

    /// The circular branch of [`Self::pattern_implies_angle`] for the circular pattern node `g`. O(1).
    ///
    /// With the count +540 at 0, `pattern_imply_prune_angle_case_one` (0x7e4f00) walks the active bonds of the node
    /// (the count +16 of the bond list) with a star d node of the type 42 whose star gact (slot 282) is a point, and
    /// collects the patterned set of that point (`collect_patterned_set`, 0x7c0db0). It has no port and no guard
    /// (open, task C.1lz): its makes (0x7e578d, 0x7e580f) do not run in the measure, and a guard on such a pin stops
    /// the recorded scenario `p4_circular_pattern`, where the function does not act.
    ///
    /// # Panics
    ///
    /// For a count that is not 0: `imply_angles_from_closed_circular` comes with task C.1lz. The port writes no count
    /// (`DCM2_determine_closed_circular_patterns` has no port), thus no model gets here.
    fn guard_circular_pattern_angles(&self, g: Id<GNode>) {
        let count = self.g_nodes[g].pattern.as_ref().map_or(0, |data| data.int_540);
        assert!(
            count == 0,
            "imply_angles_from_closed_circular (0x7d6e40) of DCM2_pattern_implies_angle (0x7e5ba0) comes with task C.1lz"
        );
    }

    /// `pattern_implies_parallel(L, D)` (0x7d6a60) of the linear pattern node `l` with the system dimension list D.
    /// The result is `true` if the function makes a PARALLEL. O(b²) in the bonds of the walks.
    ///
    /// R is the reference of L (slot 369, `pattern_reference`, +528). For each pin of the stack of
    /// `store_all_active(42)` of L, from the first push, with the d node d:
    ///
    /// 1. A is the star gact of d (slot 282) and B the star goth (slot 283). A must be a line that is not parallel to
    ///    R, and B must be neither parallel nor perpendicular to R (the parallel class +148).
    /// 2. m is slot 293 of d (`pattern_multiplier(A, B)`).
    /// 3. For each COINCIDENT of the stack of `store_all_active(COINCIDENT)` of A whose other node P is a point, each
    ///    pin k of the stack of `store_all_active(42)` of P whose pattern node (`DCM2_h_node::pattern_node`) is L
    ///    gives the star partner Q. If Q is coincident to B (`DCM2_g_node::coincident_to`) and slot 293 of the d node
    ///    of k (`pattern_multiplier(P, Q)`) is not m, the function makes `make_constraint(B, PARALLEL, R, D, null,
    ///    null, NOT_SPECIFIED, false, true)` (0x5f12d0).
    ///
    /// # Panics
    ///
    /// As [`Self::pin_multiplier`].
    fn pattern_implies_parallel(&mut self, p: Id<Partition>, l: Id<GNode>, list: Id<NodeList<DNode>>) -> bool {
        let reference = self.g_nodes[l]
            .pattern
            .as_ref()
            .expect("a linear pattern node has its pattern data")
            .reference;
        let mut pins = Vec::new();
        self.store_active_bonds_of_kind(l, PATTERN_STAR_D, None, &mut pins);
        let mut result = false;
        for h in pins {
            let d = self.bonds[h].d_node;
            let a = self.star_orig_gact(d);
            if self.geometry(a).kind != GeometryKind::LINE || self.g_parallel(a, reference) {
                continue;
            }
            let b = self.star_orig_goth(d);
            if self.g_parallel(b, reference) || self.perpendicular(b, reference) {
                continue;
            }
            let m = self.pin_multiplier(d, a, b);
            let mut coincidents = Vec::new();
            self.store_active_bonds_of_kind(a, ConstraintKind::COINCIDENT, None, &mut coincidents);
            for c in coincidents {
                let point = self.other_node(c);
                if self.geometry(point).kind != GeometryKind::POINT {
                    continue;
                }
                let mut point_pins = Vec::new();
                self.store_active_bonds_of_kind(point, PATTERN_STAR_D, None, &mut point_pins);
                for k in point_pins {
                    if self.bond_pattern_node(k) != Some(l) {
                        continue;
                    }
                    let Some(q) = self.pin_partner(k) else {
                        continue;
                    };
                    if !self.coincident_to(q, b) {
                        continue;
                    }
                    if self.pin_multiplier(self.bonds[k].d_node, self.bonds[k].g_node, q) == m {
                        continue;
                    }
                    let made = self.make_unpruned_constraint(b, reference, ConstraintKind::PARALLEL, list);
                    self.set_alignment(made);
                    self.update_type_classes_of_new_d(p, made);
                    self.prune_new_identity(b, reference, made);
                    let class = self.g_nodes[b].classes[0];
                    self.update_parallel_class(p, reference, class);
                    result = true;
                }
            }
        }
        result
    }
}
