//! `DCM2_prune_symmetry_cases(unknown_list, dimension_list, system_dimension_list, global)` (0xa78760, decompiled
//! line 1839 of `prune_overconstrained`). The caller does not read its result.
//!
//! The rule returns at once if the SYMMETRIC count (global data +52) is 0. Else `system_dimension_list` goes into a
//! local list (one d node after the other from the head, thus the local list has the opposite sequence), and these
//! functions run:
//!
//! 1. `prune_miscellaneous_cases(local)` (0xa710c0), `midpoint_occ_misc(unknown_list, null, ..)` (0xa53860), and
//!    `midpoint_occs` (0xa6f8c0) on `dimension_list` and then on the local list.
//! 2. `prune_misc_case_13` (0xa78320) of each active symmetry star d node (the type 41) of the local list whose first
//!    star geometry is a line, and `prune_misc_case_15` (0xa50b70) of each circle (the types 2 and 12) of
//!    `unknown_list`.
//! 3. `midpoint_circle_lines(unknown_list, null)` (0xa6fbb0) and `prune_spline_end_conditions` (0xa57b60).
//! 4. `equal_distance_coincident_points_(dimension_list, null)` and `(local, null)` (0xa59750,
//!    [`System::equal_distance_coincident_points`]).
//! 5. `prune_sym_patterned_to_fixed(unknown_list)` (0xa4df80). Then the local list goes back to
//!    `system_dimension_list` with the sequence of the entry.
//!
//! The port has only step 4. The measure of task C.1gk (with `gdb` on the CAD and COMSOL profiles and on the first
//! 10,222 models of the `wide` profile, a breakpoint on each function that changes the graph between the call and the
//! return of the rule) sees a change in step 4 in 19 CAD, 30 COMSOL, and 5 `wide` models (for example the CAD seeds
//! 1425, 3102, and 7619, size 30). Step 1 changes the graph only in the CAD seed 29103: `prune_midpoint_case_5`
//! (0xa58a60) of `midpoint_occs` prunes two d nodes (measured with `gdb`, task C.1gp). That seed stops before at
//! `DCM2_prune_reflexive`. Refer to the table of the module `prune_rules`.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::status::NodeStatus;
use crate::system::nodes::DNode;
use crate::system::{Partition, System};

/// The internal type 41: the d node of a symmetry star that `DCM2_symmetric_d_node::make_star` makes.
const SYMMETRY_STAR: i32 = 41;

impl<F: Application> System<F> {
    /// `DCM2_prune_symmetry_cases` (0xa78760) with its step 4: refer to the module doc. O(s·b²) for s symmetry star
    /// d nodes with b DISTANCE bonds at each end.
    pub(crate) fn prune_symmetry_cases(&mut self, p: Id<Partition>) {
        if self.partitions[p].global_data.symmetric == 0 {
            return;
        }
        let dimensions = nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions);
        let mut local = nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].system_dimensions);
        local.reverse();
        self.equal_distance_coincident_points(&dimensions);
        self.equal_distance_coincident_points(&local);
    }

    /// `equal_distance_coincident_points_(list, null)` (0xa59750) on the d nodes `list` (from the head), in its prune
    /// form (the second argument is null). O(s·b²) for s symmetry star d nodes with b DISTANCE bonds at each end.
    ///
    /// 1. Each d node of the type 41 that does not `ignore` (0x40b290) and has an active first bond goes onto a
    ///    stack. The loop takes the stack from the top: the sequence is opposite to the list.
    /// 2. For a star d node S with the star geometries A (slot 282) and B (slot 283) and the g node X of its first
    ///    bond (+120): A must be a point, A and B must not have one identity class (+144, more than 0), A and B must
    ///    not be coincident to X (`coincident_to`, 0x5f2150), and the line L through A and B
    ///    (`line_through_points(B, null, null, true)`, 0x5f18d0) must exist.
    /// 3. The DISTANCE bonds of A (`store_all_active(0)`) from the top: an internal equal distance D1 to a point P
    ///    that is coincident to L and to X (with the second argument null, `!coincident_to(P, X)` must be `false`).
    ///    With c the class number of D1, the DISTANCE bonds of B from the top: an active bond (+52 is not 1) of an
    ///    internal equal distance D2 of the class c to a point Q with the identity class of P (more than 0). Then
    ///    slot 58 of D1 with 14 and `DCM2_prune_repeated_equal_distance(D1, D2, false)` (0x8e63f0), and the loop
    ///    goes to the next DISTANCE bond of A.
    ///
    /// The other form (a second argument that is not null) makes a COINCIDENT of X and P. No caller of the port uses
    /// it.
    pub(crate) fn equal_distance_coincident_points(&mut self, list: &[Id<DNode>]) {
        let stars: Vec<Id<DNode>> = list
            .iter()
            .copied()
            .filter(|&d| {
                self.d_nodes[d].kind.0 == SYMMETRY_STAR
                    && !self.d_ignore(d)
                    && !self.bonds[self.d_nodes[d].bonds[0]].passive
            })
            .collect();
        for &s in stars.iter().rev() {
            self.equal_distance_coincident_points_of(s);
        }
    }

    /// The steps 2 and 3 of [`Self::equal_distance_coincident_points`] for the symmetry star d node `s`. O(b²).
    fn equal_distance_coincident_points_of(&mut self, s: Id<DNode>) {
        let star = self
            .symmetry_star_of_d(s)
            .expect("a d node of the type 41 is a star d node of a symmetry star");
        let (a, b) = (self.gact_node(star), self.goth_node(star));
        if self.geometry(a).kind != GeometryKind::POINT {
            return;
        }
        let class = self.g_nodes[a].identity_class;
        if class > 0 && class == self.g_nodes[b].identity_class {
            return;
        }
        let x = self.bonds[self.d_nodes[s].bonds[0]].g_node;
        if self.coincident_to(a, x) || self.coincident_to(b, x) {
            return;
        }
        let Some(line) = self.line_through_points(a, b) else {
            return;
        };
        let at_a = self.active_stack(a, ConstraintKind::DISTANCE);
        let at_b = self.active_stack(b, ConstraintKind::DISTANCE);
        for h1 in at_a {
            let d1 = self.bonds[h1].d_node;
            if !self.an_internal_equal_distance(d1) {
                continue;
            }
            let point = self.other_node(h1);
            if self.geometry(point).kind != GeometryKind::POINT
                || !self.coincident_to(point, line)
                || !self.coincident_to(point, x)
            {
                continue;
            }
            let c = self.class_number(d1);
            let wanted = self.g_nodes[point].identity_class;
            let partner = at_b.iter().copied().find_map(|h2| {
                let d2 = self.bonds[h2].d_node;
                let q = self.other_node(h2);
                let same = !self.bonds[h2].passive
                    && self.an_internal_equal_distance(d2)
                    && c == self.class_number(d2)
                    && self.geometry(q).kind == GeometryKind::POINT
                    && self.g_nodes[q].identity_class > 0
                    && self.g_nodes[q].identity_class == wanted;
                same.then_some(d2)
            });
            if let Some(d2) = partner {
                let _ = self.prune_d_node(d1, NodeStatus::Pruned);
                self.prune_repeated_equal_distance_with_hits(d1, &[d2]);
            }
        }
    }
}
