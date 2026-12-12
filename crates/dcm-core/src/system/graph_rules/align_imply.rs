//! `DCM2_align_imply::imply_parallels_from_symmetries()` (0x2674b0, decompiled line 691 of `prune_overconstrained`,
//! 0x644410): a PARALLEL or a PERPENDICULAR with a locked alignment between the two ends of a SYMMETRIC with a
//! specified alignment.
//!
//! The prune makes a `DCM2_align_imply` on its stack with the partition (+0) and the pp alignment handler of the prune
//! (+8). Measured with `callgrind` on the 793 `matrix` scenarios of the seeds 0 thru 799 (the hits of the `jnz` after
//! the call at 0x644d11 and of the next instruction): the result is `true` in 33 scenarios (task C.1lz).

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::dimension::flags;
use crate::model::kinds::ConstraintKind;
use crate::model::list::{NodeList, nodes_of};
use crate::system::nodes::{DNode, GNode};
use crate::system::pp_alignment::PpAlignmentHandler;
use crate::system::{Partition, System};

/// The bits 0x40 (alignment specified) and 0x80 (alignment locked) of the dimension flags.
const SPECIFIED_AND_LOCKED: u32 = flags::ALIGNMENT_SPECIFIED | flags::ALIGNMENT_LOCKED;
/// The status 2 of a g node (`DCM2_s_node::status`).
const STATUS_2: i32 = 2;

impl<F: Application> System<F> {
    /// `DCM2_align_imply::imply_parallels_from_symmetries()` (0x2674b0) with `process_symmetries` (0x267430) on the
    /// dimension list (+104) of `p`. The result is `true` if a d node is made. O(d·b) for d d nodes and b bonds of an
    /// end.
    ///
    /// The rule returns `false` if the SYMMETRIC count (global data +52) is 0 or less. Else each d node of the list
    /// from the head that is a SYMMETRIC (slot 226, `symmetric_d_node`) with the dimension flag 0x40 (alignment
    /// specified) gets [`Self::parallel_from_symmetry`]. The results are joined with OR.
    ///
    /// # Panics
    ///
    /// As [`Self::pp_add_one`].
    pub(crate) fn imply_parallels_from_symmetries(
        &mut self,
        p: Id<Partition>,
        handler: &mut PpAlignmentHandler,
    ) -> bool {
        if self.partitions[p].global_data.symmetric <= 0 {
            return false;
        }
        let mut result = false;
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions) {
            let node = &self.d_nodes[d];
            if node.kind == ConstraintKind::SYMMETRIC && node.data.flags & flags::ALIGNMENT_SPECIFIED != 0 {
                result |= self.parallel_from_symmetry(p, d, handler);
            }
        }
        result
    }

    /// `DCM2_align_imply::parallel_from_symmetry(S)` (0x2672e0) of the SYMMETRIC `s` with the ends g1 (the first bond)
    /// and g2 (the second bond) and the axis A (+312, slot 287). O(b) for the bonds of g1.
    ///
    /// 1. The result is `false` if g1 and g2 are not parallel (`DCM2_g_node::parallel`, the parallel class +148).
    /// 2. If g1 has the status 2: the result is `false` if g2 also has the status 2.
    /// 3. If A is parallel to g1, the sense is slot 184 of S (`is_positive_pp_aligned`). Else, if A is perpendicular
    ///    to g1, the sense is the opposite of slot 184. Else the result is `false`.
    /// 4. `add_one(g1, g2, true, sense)` of the handler ([`Self::pp_add_one`]). If the d node goes onto the flagged
    ///    list, `set_symmetry_not_resolvable(S)` ([`Self::set_symmetry_not_resolvable`]) follows.
    fn parallel_from_symmetry(&mut self, p: Id<Partition>, s: Id<DNode>, handler: &mut PpAlignmentHandler) -> bool {
        let [g1, g2] = self.d_nodes[s].bonds.map(|h| self.bonds[h].g_node);
        let axis = self.symmetry_axis(s).expect("a SYMMETRIC d node has an axis (+312)");
        if !self.g_parallel(g1, g2) || (self.g_status(g1) == STATUS_2 && self.g_status(g2) == STATUS_2) {
            return false;
        }
        let sense = if self.g_parallel(axis, g1) {
            self.is_positive_pp_aligned(s)
        } else if self.perpendicular(axis, g1) {
            !self.is_positive_pp_aligned(s)
        } else {
            return false;
        };
        let (made, flagged) = self.pp_add_one(p, g1, g2, true, sense, handler);
        if flagged {
            self.set_symmetry_not_resolvable(s);
        }
        made
    }

    /// `DCM2_symmetric_d_node::is_positive_pp_aligned()` (slot 184, 0x85bfd0): with the dimension flag 0x80
    /// (alignment locked), the bit 0x10 (the measured side). Else bit 0 of `DCM2_dimension_data::root(1)` (+104).
    /// O(1).
    pub(crate) fn is_positive_pp_aligned(&self, s: Id<DNode>) -> bool {
        let data = &self.d_nodes[s].data;
        if data.flags & flags::ALIGNMENT_LOCKED != 0 {
            data.flags & flags::MEASURED_SIDE != 0
        } else {
            data.roots[1] & 1 != 0
        }
    }

    /// `DCM2_pp_alignment_handler::add_one(g1, g2, parallel, sense, &flagged)` (0x85d390). The result is `true` if
    /// the function makes a d node. O(b) for the bonds of g1.
    ///
    /// 1. The result is `false` if g1 is g2.
    /// 2. The walk of the bonds of g1 from the head, for the full count (+20 of the bond list): with `parallel`, a
    ///    PARALLEL d node (+236 is 4) with the dimension flags 0x40 and 0x80 and the side bit 0x10 equal to `sense`
    ///    gives `false`. Without `parallel`, a PERPENDICULAR (5) with the same test gives `false`.
    /// 3. If g1 and g2 have one pp alignment class (+164 without the two low bits, not 0): the rotation of g2 equal
    ///    to the rotation of g1 plus the step (with `parallel`, 0 for `sense` and 2 else, without it 1 for `sense`
    ///    and 3 else) gives `false`. Else the d node is flagged.
    /// 4. `make_constraint(g1, PARALLEL or PERPENDICULAR, g2, system_dimension_list, null, null, NOT_SPECIFIED, false,
    ///    true)` (0x5f12d0). The dimension flags get 0xC0, and 0x10 with `sense` (else 0x10 is clear). The pp
    ///    counter (global data +172) increases by 1.
    /// 5. A flagged d node goes onto the flagged list of the handler (0x85d4f9). Else `set_end_classes` of the new d
    ///    node. The result is `true` in the two cases.
    ///
    /// The second result is the flag (the argument `&flagged`).
    pub(crate) fn pp_add_one(
        &mut self,
        p: Id<Partition>,
        g1: Id<GNode>,
        g2: Id<GNode>,
        parallel: bool,
        sense: bool,
        handler: &mut PpAlignmentHandler,
    ) -> (bool, bool) {
        if g1 == g2 {
            return (false, false);
        }
        let wanted = if parallel { 4 } else { 5 };
        let count = usize::try_from(self.g_nodes[g1].bond_counts.0[1]).unwrap_or(0);
        let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g1].bonds);
        for &h in bonds.iter().take(count) {
            let node = &self.d_nodes[self.bonds[h].d_node];
            if node.kind.0 == wanted
                && node.data.flags & SPECIFIED_AND_LOCKED == SPECIFIED_AND_LOCKED
                && sense == (node.data.flags & flags::MEASURED_SIDE != 0)
            {
                return (false, false);
            }
        }
        let (c1, c2) = (self.g_nodes[g1].pp_class, self.g_nodes[g2].pp_class);
        let mut contradicted = false;
        if c1 & !3 != 0 && c2 & !3 == c1 & !3 {
            let step = match (parallel, sense) {
                (true, true) => 0,
                (true, false) => 2,
                (false, true) => 1,
                (false, false) => 3,
            };
            if c2 & 3 == (step + c1) & 3 {
                return (false, false);
            }
            contradicted = true;
        }
        let list = self.partitions[p].system_dimensions;
        let d = self.make_pp_constraint(p, list, g1, g2, parallel);
        let data = &mut self.d_nodes[d].data;
        data.flags |= SPECIFIED_AND_LOCKED;
        if sense {
            data.flags |= flags::MEASURED_SIDE;
        } else {
            data.flags &= !flags::MEASURED_SIDE;
        }
        self.partitions[p].global_data.alignments.pp += 1;
        if contradicted {
            handler.push(d);
        } else {
            self.set_end_classes(d, handler);
        }
        (true, contradicted)
    }

    /// `DCM2_g_node::make_constraint(g1, PARALLEL or PERPENDICULAR, g2, list, null, null, NOT_SPECIFIED, false, true)`
    /// (0x5f12d0) in the partition `p`: the new d node between `g1` and `g2`, at the head of `list`. O(c) in the
    /// parallel class of `g2`.
    ///
    /// The steps: the plain d node, slot 258 (`set_alignment`), the type classes of the new d node, the prune of a new
    /// identity, and the parallel class of `g2` (the class of `g1` for a PARALLEL, its negative class for a
    /// PERPENDICULAR). The callers `DCM2_pp_alignment_handler::add_one` (0x85d390) and the two set functions of
    /// `DCM2_par_or_perp_alignable_pair` (0x266bf0, 0x266ce0) give the system dimension list (+144) and then write
    /// the alignment flags. `sym_sym_ladder` (0xa939f0) gives its list (a10).
    pub(crate) fn make_pp_constraint(
        &mut self,
        p: Id<Partition>,
        list: Id<NodeList<DNode>>,
        g1: Id<GNode>,
        g2: Id<GNode>,
        parallel: bool,
    ) -> Id<DNode> {
        let kind = if parallel {
            ConstraintKind::PARALLEL
        } else {
            ConstraintKind::PERPENDICULAR
        };
        let d = self.make_unpruned_constraint(g1, g2, kind, list);
        self.set_alignment(d);
        self.update_type_classes_of_new_d(p, d);
        self.prune_new_identity(g1, g2, d);
        let class = self.g_nodes[g1].classes[0];
        self.update_parallel_class(p, g2, if parallel { class } else { class.wrapping_neg() });
        d
    }
}
