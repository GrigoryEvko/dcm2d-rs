//! The symmetry ladder (task B.4, part o): `DCM2_symmetry_ladder::propagate_ladder` (0xa9e600) in the imply mode of
//! `sym_lad_imply_simple_constraints` (0xa507a0), which `DCM2_constraints_implied_by_symmetry` (0xa7ca30, the line
//! 1026 of `prune_overconstrained`) calls, and the prune mode of `DCM2_prune_symmetry_ladder` (0xa9fa70), which
//! `DCM2_prune_implied_by_symmetry` (0xa810c0, line 1863) calls (refer to the module `symmetry_prune`).
//!
//! A ladder starts at a d node D of the type T between the nodes a1 and a2. For each active symmetry star bond of a1
//! (the type 40), the image s1 of a1 and the image s2 of a2 about the axis of the star are the two sides of a rung. In
//! the imply mode, the ladder makes the d node of the type T between s1 and s2, and goes on from that rung. In the
//! prune mode, the ladder prunes such a rung if it exists. The pairs of the identity classes of the visited rungs
//! stop the walk.
//!
//! Measured with `gdb` (one breakpoint on the entry, on the return, and on the return address of each test):
//!
//! - `b4_comsol` and `j1_b4_journal` give four calls in the prune mode (n = 154 and 707). Each gives 0:
//!   `other_ladder_side_ss` gives 0, and the first end has no active symmetry star bond. `b4_symmetric_points`,
//!   `b4s_symmetric_lines`, and `s5_add_d3_stub` give no call.
//! - `x2_comsol_mirror`: each call gives 0 in the same way, except the ladder of the COINCIDENT cn 3 (the point cn 4
//!   and the line cn 5). At n = 6814 (imply), the star bond of cn 4 gives the axis, `axis_supported_for_laddering`
//!   gives 1 (`fc_state` 3 and `fixed_and_moved` 0), `other_ladder_side` gives the line cn 5 itself (it is
//!   perpendicular to the axis, with no bond), `find_rung_bonds` gives 1 with no bond, `equivalent_by_type` gives 0,
//!   `allowed_implication` gives 1, and `make_constraint` makes the COINCIDENT of the image cn 26 and the line cn 5.
//!   `DCM2_imply_symmetry_tangent_ladder_alignments` and the two `imply_parameter_relationship` give 0. The depth 2
//!   (cn 26 and cn 5) stops at the visited pair and gives 0. At n = 6940 (the pass after the start again),
//!   `find_rung_bonds` gives the new COINCIDENT, and the result is 0. At n = 7031 (prune), the same rung gets
//!   `prune(14)`. The same occurs at n = 7784, 7911, and 8002.

use std::collections::HashSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use crate::construct::geometry::BondGeometry;
use crate::measure::correct_points::{PointTolerances, readout_dimension_points};
use crate::measure::dimension_points::{
    HelpVector, get_dimension_points_with_tolerances, gm_near_point, help_point_available,
};
use crate::model::NodeStatus;
use crate::model::arena::Id;
use crate::model::dimension::flags::ALIGNMENT_SPECIFIED;
use crate::model::help_vector::VectorEnd;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::system::model_satisfied::help_points::relaxed_hps;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::rigid_star::gm_reflect;
use crate::system::type_classes::GComp;
use crate::system::{Partition, System};

/// The readout bit of the flag word of the dimension data (+120, the byte +122 bit 0x40)
const DATA_READOUT: u32 = 0x40_0000;
/// The budget step of `propagate_ladder` (0xa9e63d): 1200 for each level.
const LEVEL_BUDGET: i32 = 1200;
/// The budget of the system (+2672) at the entry of each measured call (`x2_comsol_mirror`, the calls 7 to 14 of
/// 0xa810c0). The port has no field for it: the ladder adds its levels to this value.
pub(super) const SYSTEM_BUDGET: i32 = 400_000;
/// The internal type 40: a star d node of a symmetry star.
const SYMMETRY_STAR_D: i32 = 40;
/// The bit 0x8000 of the g node flags (+488), which the COINCIDENT test of `is_centre_on_line` skips.
const STOP_FLAG: u32 = 0x8000;
/// The property bit 2 of a d node (+284), which `is_centre_on_line` follows.
const CONCENTRIC_PROPERTY: i32 = 2;
/// The key of option 17801, which `other_ladder_side` reads (0xa98003).
const LADDER_SELF_SYMMETRY: i32 = 17_801;
/// The bit 1 of the d node flag word (+296): the prune mode does not prune a rung d node with the bit.
const D_FLAG_2: u32 = 2;
/// The bit 0x20 of +296 (a fixed parameter): `prune_symmetric_parameters` calls `prune_symmetric_pnode`.
const D_FIXED_PARAMETER: u32 = 0x20;
/// The bit 0x40000 of +296 that the prune mode writes into a pruned rung d node (decompiled line 381).
const D_LADDER_PRUNED: u32 = 0x4_0000;

/// One `DCM2_symmetry_ladder` (0xa99800): the ladder of one d node.
#[derive(Debug)]
struct Ladder {
    /// The partition of the d node
    p: Id<Partition>,
    /// The type of the d node (+40)
    kind: ConstraintKind,
    /// The class number of the d node (+44)
    class: i32,
    /// The first bond of the d node (+32 → +120)
    first: Id<Bond>,
    /// The list of the new d nodes in the imply mode (+2168), or `None` in the prune mode
    imply: Option<Id<NodeList<DNode>>>,
    /// The visited first sides (+1072) and second sides (+2128), one push for each level
    visited: (Vec<Id<GNode>>, Vec<Id<GNode>>),
    /// The levels of the walk at this time
    depth: i32,
    /// The byte +2176 (the argument a3 of `DCM2_prune_symmetry_ladder`): `other_ladder_side_ss` reads the star
    /// bonds of the second end from the bottom of the stack
    reverse: bool,
}

/// The out values of `other_ladder_side_ss` and `other_ladder_side`: the axis, the two sides, the two d nodes of
/// the sides, and the flag of a circle or of a perpendicular side.
#[derive(Clone, Copy, Debug)]
struct Rung {
    /// The axis of the star (v103)
    axis: Id<GNode>,
    /// The first side (v101)
    side1: Id<GNode>,
    /// The second side (v102)
    side2: Id<GNode>,
    /// The d node of the first side (v104)
    d1: Option<Id<DNode>>,
    /// The d node of the second side (v105)
    d2: Option<Id<DNode>>,
}

impl<F: Application> System<F> {
    /// The ladders of `DCM2_constraints_implied_by_symmetry(system, list, true)` (0xa7ca30, decompiled lines 1149 to
    /// 1166) in the partition `p`: one set of hit d nodes (`DCM2_flagged_d_nodes`) for the two calls of
    /// `sym_lad_imply_simple_constraints`, first on `dimension_list` (+104), then on `system_dimension_list` (+144).
    /// The result is `true` if a ladder made a d node, which starts the rules again (line 1030). O(d·L).
    ///
    /// The other rules of the function before these calls give `false` in the port (refer to
    /// [`Self::self_symmetry_triangles`] in the module `prune`), and the rules after them (`imply_extra_symmetries`,
    /// `imply_equivalences`, and the midpoint rules) have no port.
    ///
    /// # Panics
    ///
    /// With `use_t_nodes`: the original then calls `sym_lad_imply_simple_constraints` on a third list and
    /// `imply_extra_symmetries` (decompiled lines 1164 to 1170), which have no port (task C.1ml). The `feat` session of
    /// the seed 2016 also shows a difference before them: after a SYMMETRIC of `imply_symmetries_on_dependencies_from_splines`,
    /// the original reads the fixed line 56 in `fixed_and_moved` of `DCM2_axis_supported_for_laddering` (0xa99870,
    /// `line_point` at the entry 568), and the port records no read there and starts the rules again.
    pub(in crate::system) fn symmetry_ladder_implies(&mut self, p: Id<Partition>) -> bool {
        self.stop_with_t_nodes(
            p,
            "the ladders of DCM2_constraints_implied_by_symmetry (sym_lad_imply_simple_constraints of the t list and \
             imply_extra_symmetries)",
            0xa7_ca30,
        );
        let (dimensions, system) = (self.partitions[p].dimensions, self.partitions[p].system_dimensions);
        let mut hits = HashSet::new();
        if self.sym_lad_imply_simple_constraints(p, dimensions, &mut hits) {
            self.sym_lad_imply_simple_constraints(p, system, &mut hits);
            true
        } else {
            self.sym_lad_imply_simple_constraints(p, system, &mut hits)
        }
    }

    /// `DCM2_prune_symmetry_ladder(d, null, reverse)` (0xa9fa70): the prune mode of the ladder of `d`, with a new set
    /// of hit d nodes. The result is `true` if the ladder pruned a rung. O(L).
    ///
    /// # Panics
    ///
    /// As [`Self::run_ladder`].
    pub(in crate::system) fn prune_symmetry_ladder(&mut self, d: Id<DNode>, reverse: bool) -> bool {
        let mut hits = HashSet::new();
        self.run_ladder(d, None, &mut hits, reverse)
    }

    /// `sym_lad_imply_simple_constraints(list, hits)` (0xa507a0) in the imply mode. O(d·L) for d d nodes and L the
    /// cost of a ladder.
    ///
    /// For each d node of `list` from the head that is not in `hits` (the bonds have no t node) and whose first bond
    /// is active: the types 2, 4, and 5 with no regenerated parametric end, and the types 6 (with no bit 0 of +296)
    /// and 7 for which `imply_dnode` (0xa4fdd0) is true. If the identity classes of the two ends are not one class
    /// more than 0, the result gets `DCM2_imply_symmetry_ladder(d, hits)` (0xa9f950).
    pub(in crate::system) fn sym_lad_imply_simple_constraints(
        &mut self,
        p: Id<Partition>,
        list: Id<NodeList<DNode>>,
        hits: &mut HashSet<Id<DNode>>,
    ) -> bool {
        let mut result = false;
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            let [h1, h2] = self.d_nodes[d].bonds;
            if hits.contains(&d) || self.bonds[h1].passive {
                continue;
            }
            let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            let candidate = match self.d_nodes[d].kind.0 {
                6 if self.d_nodes[d].flags & 1 != 0 => false,
                6 | 7 => self.imply_dnode(d),
                2 | 4 | 5 => !self.a_regenerated_parametric(g1, false) && !self.a_regenerated_parametric(g2, false),
                _ => false,
            };
            let class = self.g_nodes[g1].identity_class;
            if candidate && (class <= 0 || class != self.g_nodes[g2].identity_class) {
                let system = self.partitions[p].system_dimensions;
                result |= self.run_ladder(d, Some(system), hits, false);
            }
        }
        result
    }

    /// The static `imply_dnode(d)` (0xa4fdd0) with no t nodes: the help point combination (0x?, refer to
    /// [`Self::help_point_combination`]), or the help point class (+280) for the combinations 1 and 3, is 0. O(1).
    fn imply_dnode(&self, d: Id<DNode>) -> bool {
        let mut c = self.help_point_combination(d);
        if c & !2 == 1 {
            c = self.d_nodes[d].help_point_class;
        }
        c == 0
    }

    /// `DCM2_imply_symmetry_ladder(d, hits)` (0xa9f950) with the imply list `imply`, and the prune mode of
    /// `DCM2_prune_symmetry_ladder(d, null, reverse)` (0xa9fa70) with `None`: the ladder of `d` from its first bond.
    /// O(L).
    ///
    /// # Panics
    ///
    /// For the types 73 and 75 thru 77 (`propagate_teqd`, task B.4).
    fn run_ladder(
        &mut self,
        d: Id<DNode>,
        imply: Option<Id<NodeList<DNode>>>,
        hits: &mut HashSet<Id<DNode>>,
        reverse: bool,
    ) -> bool {
        let kind = self.d_nodes[d].kind;
        assert!(
            kind.0 != 73 && !(75..=77).contains(&kind.0),
            "DCM2_ladder_base::propagate_teqd (0xb2ec80) of the symmetry ladder comes with task B.4"
        );
        let first = self.d_nodes[d].bonds[0];
        let mut ladder = Ladder {
            p: self.partition_of_d(d),
            kind,
            class: self.class_number(d),
            first,
            imply,
            visited: (Vec::new(), Vec::new()),
            depth: 0,
            reverse,
        };
        let (a1, a2) = (self.bonds[first].g_node, self.other_node(first));
        self.propagate_ladder(&mut ladder, a1, a2, Some(first), hits)
    }

    /// `DCM2_symmetry_ladder::propagate_ladder(a1, a2, a3)` (0xa9e600). O(s·L) for s star bonds of the two ends.
    ///
    /// The budget of the system (+2672) decreases by 1200 for the level, and a negative budget sets the sticky byte
    /// +2676 and gives 0. a1 and a2 go onto the visited stacks. Then the loop of `other_ladder_side_ss` on the star
    /// bonds of a2, and the loop on the star bonds of a1 from the top of the stack ([`Self::ladder_step`]).
    fn propagate_ladder(
        &mut self,
        ladder: &mut Ladder,
        a1: Id<GNode>,
        a2: Id<GNode>,
        a3: Option<Id<Bond>>,
        hits: &mut HashSet<Id<DNode>>,
    ) -> bool {
        ladder.depth += 1;
        assert!(
            SYSTEM_BUDGET - ladder.depth * LEVEL_BUDGET >= 0,
            "the end of the budget (+2672) in DCM2_symmetry_ladder::propagate_ladder (0xa9e600) comes with task B.4"
        );
        ladder.visited.0.push(a1);
        ladder.visited.1.push(a2);
        let s1 = self.star_stack(a1);
        let s2 = self.star_stack(a2);
        let mut result = false;
        // The start index (v100): the bottom of the stack with the byte +2176.
        let mut index = if ladder.reverse {
            i32::try_from(s2.len()).expect("a stack has less than 2^31 bonds") - 1
        } else {
            0
        };
        while let Some(rung) = self.other_ladder_side_ss(a1, &s2, &mut index, ladder.reverse) {
            if self.axis_supported_for_laddering(rung.axis) {
                self.ladder_step(ladder, a1, a2, a3, rung, hits, &mut result);
            }
        }
        for &h in &s1 {
            let d = self.bonds[h].d_node;
            let axis = self.star_axis(d);
            let side1 = self.star_partner(h);
            if !self.axis_supported_for_laddering(axis) {
                continue;
            }
            if let Some((side2, d2)) = self.symmetry_other_ladder_side(a2, axis, &s2) {
                let rung = Rung {
                    axis,
                    side1,
                    side2,
                    d1: Some(d),
                    d2,
                };
                self.ladder_step(ladder, a1, a2, a3, rung, hits, &mut result);
            }
        }
        ladder.depth -= 1;
        result
    }

    /// The body of the two loops of `propagate_ladder` (LABEL_12, 0xa9e8a0) for one rung. O(v + L) for v visited
    /// pairs.
    ///
    /// 1. A rung whose sides have one identity class more than 0, or whose pair of classes is a visited pair (in one
    ///    of the two orders, each class more than 0), gives 0.
    /// 2. `find_rung_bonds`. A result 0 takes `constrained_by_type(s1, T, s2, class)`. Else an empty stack gives no
    ///    rung bond. With a bond a3, `matching_rung_bond` selects the rung bond, and with no bond a3 it is the top of
    ///    the stack.
    /// 3. The imply mode ([`Self::ladder_imply`]), or the prune mode: the prune of a rung bond
    ///    ([`Self::ladder_prune_rung`]), and then the d nodes of the sides that are not star d nodes go into `hits`.
    /// 4. The recursion on the two sides with the rung bond. In the prune mode, the d nodes of the sides leave `hits`.
    ///
    /// `result` is the result of the call of `propagate_ladder` (v97) up to this rung. O(v + L).
    ///
    /// # Panics
    ///
    /// As [`Self::ladder_imply`] and [`Self::ladder_prune_rung`].
    #[allow(clippy::too_many_arguments)]
    fn ladder_step(
        &mut self,
        ladder: &mut Ladder,
        a1: Id<GNode>,
        a2: Id<GNode>,
        a3: Option<Id<Bond>>,
        rung: Rung,
        hits: &mut HashSet<Id<DNode>>,
        result: &mut bool,
    ) {
        let (s1, s2) = (rung.side1, rung.side2);
        let (c1, c2) = (self.g_nodes[s1].identity_class, self.g_nodes[s2].identity_class);
        if c1 > 0 && c2 == c1 {
            return;
        }
        let visited = ladder.visited.0.iter().zip(&ladder.visited.1).any(|(&x, &y)| {
            let (cx, cy) = (self.g_nodes[x].identity_class, self.g_nodes[y].identity_class);
            (cx > 0 && cx == c1 && cy > 0 && cy == c2) || (cx > 0 && cx == c2 && cy > 0 && cy == c1)
        });
        if visited {
            return;
        }
        let rung_bond = match self.find_rung_bonds(ladder, s1, s2) {
            None => self.constrained_by_type(s1, ladder.kind, s2, ladder.class),
            // 0xa9e964 (the jump to 0xa9f0e0): with no bond a3, the rung bond is the top of the stack, with no call of
            // `matching_rung_bond`. An empty stack gives null, as with a bond a3.
            Some(stack) => match a3 {
                None => stack.last().copied(),
                // 0xa9e96c: with an empty stack (the count of v113 is 0 or less), the original does not call
                // `matching_rung_bond`, thus the help points and `gm_reflect` do not read the geometries. Measured in
                // the CAD model of the seed 17993 (size 30), where the reads of a part child show the difference.
                Some(_) if stack.is_empty() => None,
                Some(a3) => self.matching_rung_bond(a3, &stack, rung.axis),
            },
        };
        let next = if let Some(list) = ladder.imply {
            let (r, next) = self.ladder_imply(ladder, list, a1, a2, a3, rung, rung_bond, hits);
            *result |= r;
            next
        } else {
            if let Some(h) = rung_bond {
                self.ladder_prune_rung(ladder, rung, h, hits, result);
            }
            for d in [rung.d1, rung.d2].into_iter().flatten() {
                if self.d_nodes[d].kind.0 != SYMMETRY_STAR_D {
                    hits.insert(d);
                }
            }
            rung_bond
        };
        *result |= self.propagate_ladder(ladder, s1, s2, next, hits);
        if ladder.imply.is_none() {
            for d in [rung.d1, rung.d2].into_iter().flatten() {
                if self.d_nodes[d].kind.0 != SYMMETRY_STAR_D {
                    hits.remove(&d);
                }
            }
        }
    }

    /// The prune mode of the body (decompiled lines 320 to 441, the call at 0xa9f17c thru the prune at 0xa9f64c) for
    /// the rung bond `h` of the rung d node D. `result` is v97. O(1) plus the prune.
    ///
    /// D is not pruned if it is in `hits`, if it has the bit 1 of +296, or if `symmetric_help_points` gives 0. For a
    /// COINCIDENT, also if a symmetry star d node of a side (the type 40) has no active centre component (slot 304,
    /// `active_centre_component`). Then `prune_symmetric_parameters` must give 1. For the prune, slot 324
    /// (`rigid_star_d_node`) of D is null: D gets the bit 0x40000 of +296 and slot 58 `prune(14)`
    /// (`DCM2_d_node::prune`, 0x4145f0, at 0xa9f64c). With `collect_constraint_loops(0)`, a `DCM2_constraint_loop`
    /// ("DCM2_symmetry_ladder::propagate_ladder") gets the d node of the ladder and D. After a prune, or after a
    /// skipped D with `result` already `true`, D goes into `hits` and `result` becomes `true`.
    ///
    /// Measured with `gdb` in `x2_comsol_mirror` (the calls 13 and 14 of `DCM2_prune_implied_by_symmetry`, n = 7031
    /// and 8002): the ladder of the COINCIDENT of the point in the class 14 and the line in the class 17 finds the
    /// COINCIDENT of the imply as its rung bond. `symmetric_help_points` gives 1, slot 304 of the star d node of the
    /// first side gives 1 (the second side has no star d node), `prune_symmetric_parameters` gives 1, and slot 324
    /// gives null. The rung gets `prune(14)` with +296 0x40000. A rung d node with a helper object (+288, an internal
    /// distance of an EQUAL_DISTANCE) gives the prune to slot 13 of its handler ([`Self::prune_d_node`]).
    ///
    /// # Panics
    ///
    /// For a star rung d node (slot 324 is not null: `star_node` and `prune_whole`, task B.4), for the sides of the
    /// constraint loop (task K.5), and as [`Self::symmetric_help_points`], [`Self::prune_symmetric_parameters`], and
    /// [`Self::prune_d_node`].
    fn ladder_prune_rung(
        &mut self,
        ladder: &Ladder,
        rung: Rung,
        h: Id<Bond>,
        hits: &mut HashSet<Id<DNode>>,
        result: &mut bool,
    ) {
        let d = self.bonds[h].d_node;
        // v92 is the first bond (+120) of the d node of the ladder (+32), which the function reads at its start
        // (decompiled line 123), not the ladder bond a3 (v94) of this level. Measured in the CAD model 15518: a rung
        // bond of the first level (no a3) gets these tests.
        let first = ladder.first;
        let star_d = |x: Option<Id<DNode>>| x.filter(|&x| self.d_nodes[x].kind.0 == SYMMETRY_STAR_D);
        let no_centre = |x: Option<Id<DNode>>| star_d(x).is_some_and(|x| !self.star_active_centre(x));
        let act = !hits.contains(&d)
            && self.d_nodes[d].flags & D_FLAG_2 == 0
            && self.symmetric_help_points(ladder.p, first, h, rung.axis)
            && !(self.d_nodes[d].kind == ConstraintKind::COINCIDENT && (no_centre(rung.d1) || no_centre(rung.d2)))
            && self.prune_symmetric_parameters(ladder.p, h);
        if act {
            assert!(
                self.d_nodes[d].star.is_none(),
                "the prune of a star rung d node (slot 324 is not null, 0xa9f26d) in DCM2_symmetry_ladder::propagate_ladder \
                 comes with task B.4"
            );
            self.d_nodes[d].flags |= D_LADDER_PRUNED;
            self.prune_d_node(d, NodeStatus::Pruned);
            if self.collect_constraint_loops(ladder.p, 0) {
                assert!(
                    !self.collect_constraint_loops(ladder.p, 2),
                    "the sides of the constraint loop of the prune of DCM2_symmetry_ladder::propagate_ladder (decompiled \
                     line 393) come with task K.5"
                );
                let start = self.bonds[ladder.first].d_node;
                self.partitions[ladder.p].plan.symmetry_ladder_loops.push([start, d]);
            }
        }
        if act || *result {
            hits.insert(d);
            *result = true;
        }
    }

    /// `DCM2_ladder_base::prune_symmetric_parameters(a3, h, s1, s2)` (0xa98690) for the rung bond `h`: with no t
    /// nodes, 1 if the rung d node has no bit 0x20 of +296. O(1).
    ///
    /// # Panics
    ///
    /// With `use_t_nodes` (`prune_symmetric_t_nodes`), and for the bit 0x20 (`prune_symmetric_pnode`): task B.4.
    fn prune_symmetric_parameters(&self, p: Id<Partition>, h: Id<Bond>) -> bool {
        assert!(
            !self.use_t_nodes(p),
            "prune_symmetric_t_nodes of prune_symmetric_parameters (0xa98690) comes with task B.4"
        );
        assert!(
            self.d_nodes[self.bonds[h].d_node].flags & D_FIXED_PARAMETER == 0,
            "prune_symmetric_pnode of prune_symmetric_parameters (0xa98690) comes with task B.4"
        );
        true
    }

    /// Slot 304 (`DCM2_rigid_star_d_node::active_centre_component`, 0x9cb590) of the symmetry star d node `d`: the
    /// centre component of its rigid star is active. O(log n).
    ///
    /// # Panics
    ///
    /// For a d node that is not a star d node of a symmetry star with a rigid star.
    pub(super) fn star_active_centre(&self, d: Id<DNode>) -> bool {
        let star = self
            .symmetry_star_of_d(d)
            .expect("a d node of the type 40 is a star d node of a symmetry star");
        self.g_nodes[star]
            .rigid_star
            .expect("a symmetry star is a rigid star")
            .active_centre()
    }

    /// `DCM2_baddata::conflicting_par_nos(c1, c2)` (0x2b38f0) of the bad data of the global data (+224): `true` if the
    /// list has the pair of parallel classes (c1, c2). O(1) in the port.
    ///
    /// `DCM2_baddata::zero` (0x2b3820) empties the list in `prune_equivalent` and in `DCM2_global_data::zero`. The only
    /// writer, `set_conflicting_par_nos` (0x2b3830), is in the conflict of two classes of `partition_parallels`
    /// (0x490130). The list is [`crate::system::Partition::conflicting_par_nos`] of the partition of `g`.
    fn conflicting_par_nos(&self, g: Id<GNode>, classes: (i32, i32)) -> bool {
        self.partitions[self.partition_of(g)]
            .conflicting_par_nos
            .contains(&classes)
    }

    /// The imply mode of the body (LABEL_26, 0xa9e9a0): the result and the rung bond of the recursion. O(1) plus the
    /// new d node.
    ///
    /// 1. Sides that are equivalent by the type T give 0, and the rung d node goes into `hits`.
    /// 2. Two fixed sides (+140 is 0), a result 0 of `allowed_implication`, and for the types 4 and 5 the parallel
    ///    classes (+148) of the sides in the bad data ([`Self::conflicting_par_nos`]) give 0.
    /// 3. With no rung bond: [`Self::build_symmetric_dimension`] of the bond of T between a1 and a2 (if a1 and a2
    ///    have such a bond). If a1 or a2 is a curve (the type bits 0xD0070) and no help point dimension is made, the
    ///    result is 0. Then `make_constraint(s1, T, s2, list, dimension, null, NOT_SPECIFIED, 0, 1)` (0x5f12d0) and
    ///    the type classes of the new d node, and the constraint loop of the new d node
    ///    ([`Self::record_ladder_loop`]). The result is 1, and the first bond of the new d node is the rung bond.
    /// 4. With the bond a3: `DCM2_imply_symmetry_tangent_ladder_alignments` (0x267e90, 0 if the d node of a3 is not a
    ///    TANGENT) and `imply_parameter_relationship` (0xa98b90, 0 for a bond with no t node at +80) give 0.
    /// 5. The rung d node goes into `hits`.
    ///
    /// # Panics
    ///
    /// For a TANGENT ladder with a bond a3 (task B.4). For the sides of a constraint loop, as
    /// [`Self::record_ladder_loop`], and as [`Self::build_symmetric_dimension`].
    #[allow(clippy::too_many_arguments)]
    fn ladder_imply(
        &mut self,
        ladder: &Ladder,
        list: Id<NodeList<DNode>>,
        a1: Id<GNode>,
        a2: Id<GNode>,
        a3: Option<Id<Bond>>,
        rung: Rung,
        rung_bond: Option<Id<Bond>>,
        hits: &mut HashSet<Id<DNode>>,
    ) -> (bool, Option<Id<Bond>>) {
        let (s1, s2) = (rung.side1, rung.side2);
        let mut rung_d = rung_bond.map(|h| self.bonds[h].d_node);
        if self.equivalent_by_type(s1, s2, ladder.kind) {
            if let Some(d) = rung_d {
                hits.insert(d);
            }
            return (false, rung_bond);
        }
        if (self.g_nodes[s1].fixed.0 == 0 && self.g_nodes[s2].fixed.0 == 0) || !self.allowed_implication(s1, s2) {
            return (false, rung_bond);
        }
        let classes = (self.g_nodes[s1].classes[0], self.g_nodes[s2].classes[0]);
        if matches!(ladder.kind.0, 4 | 5) && self.conflicting_par_nos(s1, classes) {
            return (false, rung_bond);
        }
        let mut result = false;
        let mut next = rung_bond;
        if rung_d.is_none() {
            let help = self
                .constrained_by_type(a1, ladder.kind, a2, ladder.class)
                .and_then(|h| self.build_symmetric_dimension(h, rung.axis, s1, s2));
            let curve = |s: &Self, g: Id<GNode>| s.geometry(g).type_bit & 0xD_0070 != 0;
            if (curve(self, a1) || curve(self, a2)) && help.is_none() {
                return (false, rung_bond);
            }
            let d = match help {
                Some(sources) => self.make_constraint_with_help_vectors(s1, s2, ladder.kind, list, sources),
                None => self.make_constraint(s1, s2, ladder.kind, list),
            };
            self.update_type_classes_of_new_d(ladder.p, d);
            self.record_ladder_loop(ladder, d);
            rung_d = Some(d);
            next = Some(self.d_nodes[d].bonds[0]);
            result = true;
        }
        if let Some(h3) = a3 {
            let d3 = self.bonds[ladder.first].d_node;
            assert!(
                !self.tangent_ladder_alignments_act(d3, rung_d),
                "DCM2_imply_symmetry_tangent_ladder_alignments (0x267e90) of a TANGENT of a line and a circle with a \
                 specified alignment comes with task B.4"
            );
            // `imply_parameter_relationship` (0xa98b90) gives 0 for a bond with no t node (+80). Only a bond on a
            // parametric curve has a t node, and the port keeps a help parameter in the dimension data. Thus this
            // test is wider than the test of the original: it stops if one of these nodes is a parametric curve.
            let parametric = |g: Id<GNode>| {
                matches!(
                    self.geometry(g).kind,
                    GeometryKind::ELLIPSE | GeometryKind::PARAMETRIC | GeometryKind::SPLINE | GeometryKind::CONIC
                )
            };
            let pair = self.bonds[h3].pair.map(|h| self.bonds[h].g_node);
            let ends = [
                Some(self.bonds[h3].g_node),
                pair,
                Some(a1),
                Some(a2),
                Some(s1),
                Some(s2),
            ];
            assert!(
                !ends.into_iter().flatten().any(parametric),
                "imply_parameter_relationship (0xa98b90) of a symmetry ladder with a parametric curve (a bond with a \
                 t node) comes with task B.3"
            );
        }
        if let Some(d) = rung_d {
            hits.insert(d);
        }
        (result, next)
    }

    /// The constraint loop of the imply mode (0xa9f4e5 thru 0xa9f5b9) for the new rung d node `d`. O(1).
    ///
    /// If `collect_constraint_loops(0)` is `true`, a `DCM2_constraint_loop` ("DCM2_symmetry_ladder::propagate_ladder")
    /// gets the d node of the ladder (the ladder +32, `DCM2_constraint_loop::add`, 0x3174e0). With
    /// `collect_constraint_loops(2)`, it also gets the d nodes of the two sides, or the self symmetry bonds of a side with
    /// no d node (`DCM2_g_node::self_symmetry_bonds`). Then `add_implied(d)` (0x317e60) and `loop_complete` (0x316910).
    /// The port keeps the loop in [`crate::system::plan::PlanState::symmetry_ladder_loops`].
    ///
    /// Measured with `gdb` in `x2_comsol_mirror` (the solves 10 and 11, one loop in each): `collect_constraint_loops(0)`
    /// gives 1 at 0xa9f4ea, and `collect_constraint_loops(2)` gives 0 at 0xa9f563.
    ///
    /// # Panics
    ///
    /// If `collect_constraint_loops(2)` is `true`: no scenario reaches the sides of the loop (task K.5).
    fn record_ladder_loop(&mut self, ladder: &Ladder, d: Id<DNode>) {
        if !self.collect_constraint_loops(ladder.p, 0) {
            return;
        }
        assert!(
            !self.collect_constraint_loops(ladder.p, 2),
            "the sides of the constraint loop of DCM2_symmetry_ladder::propagate_ladder (0xa9f563) come with task K.5"
        );
        let start = self.bonds[ladder.first].d_node;
        self.partitions[ladder.p].plan.symmetry_ladder_loops.push([start, d]);
    }

    /// `DCM2_symmetry_ladder::build_symmetric_dimension(h, axis, s1, s2)` (0xa9d940): the help points of the new d
    /// node of the rung (s1, s2), as the sources of a `DCM2_help_point_dimension`. The result is `None` (a null
    /// dimension) if no end of the d node D of `h` has a help point. O(1).
    ///
    /// g1 is the node of `h` and g2 the node of its pair. For each end of D with a help point on its geometry
    /// (`DCM2_dimension_data::help_point_available(g)`, 0x386220, the end of the node g1, then of g2): the help point
    /// of the image (s1 for g1, s2 for g2) is `DCM2_new_help_point` (0x61c610) of the image, and
    /// [`Self::build_symmetric_hp`] gives it the reflected help point of D. The help point 1 of the dimension is on s1,
    /// and the help point 2 on s2.
    ///
    /// Measured with `gdb` in the CAD models of the seeds 4119 and 6241: each call has a TANGENT ladder of a line and
    /// a circle, with the help point on the circle, and gives a dimension.
    ///
    /// # Panics
    ///
    /// For an image that is an alias parametric (slot 3 gives 3, not an ellipse: the help parameter of the dim end,
    /// task B.3), and for the panics of [`Self::build_symmetric_hp`].
    fn build_symmetric_dimension(
        &self,
        h: Id<Bond>,
        axis: Id<GNode>,
        s1: Id<GNode>,
        s2: Id<GNode>,
    ) -> Option<[Option<VectorEnd>; 2]> {
        let d = self.bonds[h].d_node;
        let ends = [self.bonds[h].g_node, self.other_node(h)];
        let available = ends.map(|g| self.end_help_point_available(d, g));
        if available == [false, false] {
            return None;
        }
        let mut sources = [None, None];
        for (i, s) in [s1, s2].into_iter().enumerate() {
            if !available[i] {
                continue;
            }
            assert!(
                !(self.an_alias_parametric(s) && self.geometry(s).kind.0 & !16 != 3),
                "the help parameter of the image in DCM2_symmetry_ladder::build_symmetric_dimension (0xa9d940) comes \
                 with task B.3"
            );
            let mut hp = VectorEnd::new(self.geometry(s).kind).unwrap_or_else(|| {
                panic!(
                    "DCM2_new_help_point (0x61c610) of the geometry type {} in build_symmetric_dimension (0xa9d940) \
                     gives no help vector",
                    self.geometry(s).kind.0
                )
            });
            let v = self.build_symmetric_hp(ends[i], s, axis, d);
            hp.set_value(self.globals.apply_state, v);
            sources[i] = Some(hp);
        }
        Some(sources)
    }

    /// `DCM2_dimension_data::help_point_available(g)` (0x386220) of the d node `d` for the geometry of its end `g`:
    /// the type of `g` is a type of the help points, and the end of `g` has a help point. O(1).
    fn end_help_point_available(&self, d: Id<DNode>, g: Id<GNode>) -> bool {
        let data = &self.d_nodes[d].data;
        let i = usize::from(self.bonds[self.d_nodes[d].bonds[0]].g_node != g);
        help_point_available(data, self.geometry(g).kind) && data.help_points[i]
    }

    /// `DCM2_ladder_base::build_symmetric_hp(g, s, axis, d, hp)` (0xa9d690): the help point of D on `g`, reflected in
    /// the line through the position of `g` along the axis, and moved from `g` to its image `s`. The result is the
    /// vector of slot 29 (`set_value`) of the new help point. O(1).
    ///
    /// 1. v is `DCM2_dimension_data::help_vector(g)` (0x3862f0): `vector(true)` of the help point of the end of `g`,
    ///    else (0, 0).
    /// 2. `get_relaxed_hps(d, h1, h2)` (0xa98760, the steps of [`relaxed_hps`] with the help points of the ends of D
    ///    as the outputs): if it gives 1, v is `vector(true)` of h1 if the identity class (+144) of `g` is the class of
    ///    the node of the first bond of D (more than 0), else of h2.
    /// 3. With u the direction of the axis (slot 52), p and q the positions of `g` and `s` (slot 169): f = p +
    ///    ((v − p) · u)·u, and the result is (2·f − v) + (q − p).
    ///
    /// # Panics
    ///
    /// For the panics of [`relaxed_hps`] and of the help vector of an end with a help parameter (task B.3).
    pub(super) fn build_symmetric_hp(&self, g: Id<GNode>, s: Id<GNode>, axis: Id<GNode>, d: Id<DNode>) -> Vec2 {
        let data = self.d_nodes[d].data;
        let ends = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let class = self.g_nodes[ends[0]].identity_class;
        let first = class > 0 && self.g_nodes[g].identity_class == class;
        let globals = self.bond_globals();
        let view = globals.view;
        let i = usize::from(ends[0] != g);
        assert!(
            data.parameters[i].is_none(),
            "DCM2_dimension_data::help_vector (0x3862f0) of an end with a help parameter in build_symmetric_hp \
             (0xa9d690) comes with task B.3"
        );
        let mut v = data.vectors[i].map_or(Vec2::ZERO, |end| end.vector(view.state, true));
        let [g1, g2] = ends.map(|x| self.bond_geometry(x));
        let new = |x: &BondGeometry| {
            HelpVector::new(x.kind).unwrap_or_else(|| {
                panic!(
                    "the help point of the geometry type {} in get_relaxed_hps (0xa98760) comes with task B.3",
                    x.kind.0
                )
            })
        };
        let (mut h1, mut h2, mut h3, mut h4) = (new(&g1), new(&g2), new(&g1), new(&g2));
        let linear = self.globals.resolutions.linear;
        if relaxed_hps(&data, &g1, &g2, [&mut h1, &mut h2, &mut h3, &mut h4], &globals, linear) {
            v = if first { h3 } else { h4 }.vector(view.state, true);
        }
        let u = self.bond_geometry(axis).direction(&view);
        let p = self.bond_geometry(g).value(&view);
        let q = self.bond_geometry(s).value(&view);
        let shift = q - p;
        let t = (v - p).dot(u);
        let foot = p + u * t;
        (foot * 2.0 - v) + shift
    }

    /// The first tests of `DCM2_imply_symmetry_tangent_ladder_alignments(d1, d2, d3, rung, a5)` (0x267e90): `true` if
    /// the function goes past them to the alignable pairs. O(1).
    ///
    /// The function gives 0 at once (LABEL_8) if d3 is not a TANGENT (+236 is 7) of a line and a circle (the types 2
    /// and 12, in each order), or if the flag 0x40 (`ALIGNMENT_SPECIFIED`) of the data (+120) is clear on d3 and on
    /// the rung d node. The side d nodes d1 and d2 are read before these tests, with no effect.
    ///
    /// Measured with `gdb` in the CAD models of the seeds 4119 and 6241: the TANGENT ladders of a line and a circle
    /// give 0 here.
    fn tangent_ladder_alignments_act(&self, d3: Id<DNode>, rung: Option<Id<DNode>>) -> bool {
        let node = &self.d_nodes[d3];
        if node.kind != ConstraintKind::TANGENT {
            return false;
        }
        let [k1, k2] = node.bonds.map(|h| self.geometry(self.bonds[h].g_node).kind.0);
        let circle = |k: i32| matches!(k, 2 | 12);
        if !((k1 == 1 && circle(k2)) || (k2 == 1 && circle(k1))) {
            return false;
        }
        let specified = |d: Id<DNode>| self.d_nodes[d].data.flags & ALIGNMENT_SPECIFIED != 0;
        specified(d3) || rung.is_some_and(specified)
    }

    /// `DCM2_g_node::make_constraint(s1, T, s2, list, dimension, null, NOT_SPECIFIED, 0, 1)` (0x5f12d0) with the help
    /// point dimension of [`Self::build_symmetric_dimension`]: the d node constructor (0x405980) gives each end with a
    /// help point of the dimension a help vector whose source is that help point (`new_dd_from_hps`, 0x405580), then
    /// slot 39 (`just_constructed`) and slot 51 (`initialise`), as [`Self::make_constraint`]. O(1).
    ///
    /// The ends exist before `just_constructed`: its `DCM2_dimension_data::initialise` refreshes each end
    /// (`update_hp_cache(end, false)`), which gives the help vector the vector of its source. The root of the d node
    /// (`set_circle_root`) then reads that vector. Measured with `gdb` in the COMSOL model 8742: the TANGENT d nodes
    /// of `propagate_ladder` have the root 79 at `classify_help_point_type`, and the help point class 0.
    fn make_constraint_with_help_vectors(
        &mut self,
        s1: Id<GNode>,
        s2: Id<GNode>,
        kind: ConstraintKind,
        list: Id<NodeList<DNode>>,
        sources: [Option<VectorEnd>; 2],
    ) -> Id<DNode> {
        let d = self.construct_plain_d_node(s1, s2, kind, list);
        let ends = [s1, s2].map(|g| self.geometry(g).kind);
        let data = &mut self.d_nodes[d].data;
        for (i, source) in sources.into_iter().enumerate() {
            if let Some(source) = source {
                data.help_points[i] = true;
                data.vectors[i] = VectorEnd::new(ends[i]);
                data.vector_source[i] = Some(source);
            }
        }
        self.just_constructed(d);
        self.initialise_new_d_node(d);
        self.prune_new_identity(s1, s2, d);
        d
    }

    /// The active symmetry star bonds of `g` (`store_all_active(40)`, 0x5ea880) as the stack of the original, from
    /// its top. O(b).
    pub(super) fn star_stack(&self, g: Id<GNode>) -> Vec<Id<Bond>> {
        let mut out = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind(SYMMETRY_STAR_D), None, &mut out);
        out.reverse();
        out
    }

    /// Slot 287 (`symmetry_axis`) of the symmetry star d node `d`: the third node of its star. O(log n).
    ///
    /// # Panics
    ///
    /// For a d node that is not a star d node of a symmetry star.
    pub(super) fn star_axis(&self, d: Id<DNode>) -> Id<GNode> {
        let star = self
            .symmetry_star_of_d(d)
            .expect("a d node of the type 40 is a star d node of a symmetry star");
        self.star_third_node(star)
    }

    /// `DCM2_h_node::star_partner(h)` (0x61dd70) of a symmetry star bond. O(log n).
    ///
    /// # Panics
    ///
    /// For a bond with no star partner.
    pub(crate) fn star_partner(&self, h: Id<Bond>) -> Id<GNode> {
        let star = self
            .symmetry_star_of_d(self.bonds[h].d_node)
            .expect("a d node of the type 40 is a star d node of a symmetry star");
        self.star_partner_of(star, self.bonds[h].g_node)
            .expect("an end of a symmetry star has a partner (DCM2_h_node::star_partner)")
    }

    /// The flag of `self_symmetric` in the two `other_ladder_side` functions: `!option 17801`, or `false` with the
    /// manager globals byte +19 ("use best code"). O(1).
    pub(super) fn ladder_self_symmetry_flag(&self) -> bool {
        !self.globals.use_best_code && !self.globals.options.flag(LADDER_SELF_SYMMETRY)
    }

    /// `DCM2_symmetry_ladder::other_ladder_side_ss(a1, a2, ...)` (0xa97cc0) in the imply mode (the step +1): from the
    /// index `index` of the stack `s2` (from its top), the first star bond of a2 whose axis makes a1 symmetric to
    /// itself. The rung has a1 as its first side and the star partner of the bond as its second side. O(s·b).
    ///
    /// With `reverse` (the byte +2176), the step is −1 (decompiled line 57), and the caller starts at the bottom of
    /// the stack.
    ///
    /// Measured: each call in `x2_comsol_mirror`, `b4_comsol`, and `j1_b4_journal` gives 0 (a point a1 and a line
    /// axis).
    fn other_ladder_side_ss(&self, a1: Id<GNode>, s2: &[Id<Bond>], index: &mut i32, reverse: bool) -> Option<Rung> {
        let flag = self.ladder_self_symmetry_flag();
        let step = if reverse { -1 } else { 1 };
        while let Some(&h) = usize::try_from(*index).ok().and_then(|i| s2.get(i)) {
            *index += step;
            let d = self.bonds[h].d_node;
            let axis = self.star_axis(d);
            if let Some(out) = self.ladder_self_symmetric(a1, axis, flag) {
                return Some(Rung {
                    axis,
                    side1: a1,
                    side2: self.star_partner(h),
                    d1: out.map(|x| self.bonds[x].d_node),
                    d2: Some(d),
                });
            }
        }
        None
    }

    /// `DCM2_ladder_base::other_ladder_side(a2, axis, ...)` (0xa97ec0): the second side and its d node. a2 itself if
    /// it is symmetric to itself about the axis. Else the star partner of the first star bond of `s2` (from its top)
    /// whose axis has the identity class of `axis` (more than 0). O(s·b).
    fn symmetry_other_ladder_side(
        &self,
        a2: Id<GNode>,
        axis: Id<GNode>,
        s2: &[Id<Bond>],
    ) -> Option<(Id<GNode>, Option<Id<DNode>>)> {
        if let Some(out) = self.ladder_self_symmetric(a2, axis, self.ladder_self_symmetry_flag()) {
            return Some((a2, out.map(|x| self.bonds[x].d_node)));
        }
        let class = self.g_nodes[axis].identity_class;
        s2.iter().find_map(|&h| {
            let d = self.bonds[h].d_node;
            let c = self.g_nodes[self.star_axis(d)].identity_class;
            (c > 0 && c == class).then(|| (self.star_partner(h), Some(d)))
        })
    }

    /// `DCM2_g_node::self_symmetric(axis, flag, &h)` (slot 261 and `DCM2_g_node_data::self_symmetric`, 0xade9f0):
    /// `Some(h)` if `g` is symmetric to itself about `axis`, with the bond of the test. O(b).
    ///
    /// A line uses [`Self::line_self_symmetric`], with no bond. A point, a circle, and the type 12 use
    /// `centre_on_line` ([`Self::ladder_centre_on_line`]). An ellipse (3) uses `centre_on_line` only if it is parallel
    /// (0x48d0b0) or perpendicular (0x48d0d0) to `axis`. The node data of a spline (5,
    /// `DCM2_spline_g_node_data::self_symmetric`, 0x987f50) gives `false`. The node data of the patterns (the types 16
    /// and 17) is the base `DCM2_g_node_data`, whose `default` case gives `false`. A conic (6) uses
    /// [`Self::conic_self_symmetric`], with no bond.
    ///
    /// # Panics
    ///
    /// For the other types (task B.4). Also as [`Self::ladder_centre_on_line`].
    pub(super) fn ladder_self_symmetric(&self, g: Id<GNode>, axis: Id<GNode>, flag: bool) -> Option<Option<Id<Bond>>> {
        match self.geometry(g).kind.0 {
            0 | 2 | 12 => self.ladder_centre_on_line(g, axis, flag),
            1 => self.line_self_symmetric(g, axis).then_some(None),
            3 if self.same_parallel_class(g, axis) || self.perpendicular(g, axis) => {
                self.ladder_centre_on_line(g, axis, flag)
            }
            3 | 5 | 16 | 17 => None,
            // The node data of a conic (0x308720) writes null into the out bond.
            6 => self.conic_self_symmetric(g, axis, flag).then_some(None),
            kind => panic!("self_symmetric (0xade9f0) of a ladder side of the type {kind} comes with task B.4"),
        }
    }

    /// `DCM2_g_node::centre_on_line(line, false, &h)` (0xade880) of `g`, with `is_centre_on_line` (0xade060,
    /// [`Self::ladder_is_centre_on_line`]) and a new flag, for the flag `false` and no t nodes. O(n + b) for the walk.
    ///
    /// # Panics
    ///
    /// For the flag `true` (task B.4).
    fn ladder_centre_on_line(&self, g: Id<GNode>, line: Id<GNode>, flag: bool) -> Option<Option<Id<Bond>>> {
        assert!(
            !flag,
            "is_centre_on_line (0xade060) with the flag true in a symmetry ladder comes with task B.4"
        );
        self.ladder_is_centre_on_line(g, line, &mut HashSet::new()).map(Some)
    }

    /// One node of `is_centre_on_line(g, line, false, &h, flag, stack)` (0xade060) with an out bond. A node in
    /// `visited` gives `None`, else the node goes into `visited` (the flag of the original). O(n + b) for the n
    /// nodes and b bonds of the walk.
    ///
    /// 1. For a point: the bonds from the head up to the first passive bond (h +52). A COINCIDENT to a node without
    ///    the bit 0x8000 of +488 and with the identity class of `line` (more than 0) gives that bond. The walk of the
    ///    t nodes (the pair +80) finds nothing: the bonds of the port have no t node.
    /// 2. For each other type, the out bond skips the test of the centre (`DCM2_line_intersects_point`).
    /// 3. Then each bond up to the first passive bond whose d node has the property bit 1 (d +284, the value 2)
    ///    continues the walk on its other node. The first bond that the walk finds is the result.
    fn ladder_is_centre_on_line(
        &self,
        g: Id<GNode>,
        line: Id<GNode>,
        visited: &mut HashSet<Id<GNode>>,
    ) -> Option<Id<Bond>> {
        if !visited.insert(g) {
            return None;
        }
        let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds);
        let active: Vec<Id<Bond>> = bonds.into_iter().take_while(|&h| !self.bonds[h].passive).collect();
        if self.geometry(g).kind == GeometryKind::POINT {
            let class = self.g_nodes[line].identity_class;
            let found = active.iter().copied().find(|&h| {
                let other = self.other_node(h);
                let c = self.g_nodes[other].identity_class;
                self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::COINCIDENT
                    && self.g_nodes[other].flags & STOP_FLAG == 0
                    && c > 0
                    && c == class
            });
            if found.is_some() {
                return found;
            }
        }
        active.into_iter().find_map(|h| {
            if self.d_nodes[self.bonds[h].d_node].properties & CONCENTRIC_PROPERTY == 0 {
                return None;
            }
            self.ladder_is_centre_on_line(self.other_node(h), line, visited)
        })
    }

    /// `DCM2_axis_supported_for_laddering(axis)` (0xa99870). O(1).
    ///
    /// The result is 1 if the axis has no line class, if the state of the class is not 2, 3, or 4, or if
    /// `fixed_and_moved` (slot 4 of the constrained geometry, 0x300dd0) gives 0. For the state 3,
    /// `fixed_and_moved` compares the copy of the geometry (+72) with the geometry of the node. The type classes of
    /// the port and that copy come from the same prune, which moves no geometry, thus the port takes 0. For the
    /// states 2 and 4 the function gives 0.
    ///
    /// For the state 3, `fixed_and_moved` makes the view of the class component of the constrained geometry with
    /// `DCM2_geo_2d::make_from(c, g, false)`: for a line, slot 51 and then slot 52 with no transform. A part child
    /// sends `DCM_line_point`, then `DCM_line_direction` (measured with `gdb` in the CAD model of the seed 23595, size
    /// 30: `DCM2_constrained_geometry::fixed_and_moved` reads the part child at each call from
    /// `DCM2_symmetry_ladder::propagate_ladder`). The port records these reads.
    ///
    /// A fixed class with a solved copy (`DCM2_constrained_to_excited::define_from`, 0x4ad2c0, which the port keeps)
    /// compares that copy with the view of the node ([`Self::solved_copy_moved`]).
    ///
    /// # Panics
    ///
    /// If `fixed_and_moved` gives 1 for a solved copy: the direction test is not ported (task B.4).
    pub(crate) fn axis_supported_for_laddering(&self, axis: Id<GNode>) -> bool {
        use crate::system::no_cache::LineRead;
        use crate::system::type_classes::FcState;
        let p = self.partition_of(axis);
        let Some(c) = self.type_classes.type_class(axis, GComp::LINE, self.active_tt(p)) else {
            return true;
        };
        let class = &self.type_classes.classes[c];
        if class.state == FcState::Fixed
            && let (Some(solved), Some(g)) = (class.solved.clone(), class.constrained_geometry)
        {
            assert!(
                !self.solved_copy_moved(solved, g),
                "the direction test of propagate_ladder after fixed_and_moved (0x300dd0) gives 1 for a solved copy of \
                 DCM2_constrained_to_excited::define_from (0x4ad2c0): task B.4"
            );
            return true;
        }
        if class.state == FcState::Fixed
            && let Some(g) = class.constrained_geometry
            && self.geometry(g).kind == GeometryKind::LINE
        {
            self.record_line_reads(g, &[LineRead::Point, LineRead::Direction]);
        }
        // `fixed_and_moved` gives 0 in each state (refer to the doc), thus the direction test does not occur.
        true
    }

    /// `DCM2_constrained_geometry::fixed_and_moved()` (0x300dd0) of a fixed class with the solved copy `solved` of the
    /// g node `g` (+48): `true` if `DCM2_geo_2d::identical` (manager globals resolutions) of the copy (+72) and of
    /// `DCM2_geo_2d(c, geometry of g, false)` is `false`. The view with `false` reads the cached values with no
    /// transform: the state 0 of the reads. O(1).
    ///
    /// # Panics
    ///
    /// For a part child (the reads of the view are not measured, task B.4), and for a view or a compare that the
    /// port does not have.
    fn solved_copy_moved(&self, solved: crate::system::type_classes::equivalent::GeoView, g: Id<GNode>) -> bool {
        assert!(
            !self.geometry(g).frustum_reads,
            "fixed_and_moved (0x300dd0) of a part child with a solved copy comes with task B.4"
        );
        let view = crate::construct::geometry::ViewContext {
            state: crate::model::view::ApplyState(0),
            ..self.bond_globals().view
        };
        let inverted = self.geometry(g).inverted();
        let r = &self.globals.resolutions;
        let node = crate::system::type_classes::equivalent::GeoView::make_from(
            solved.comp,
            &self.bond_geometry(g),
            &view,
            inverted,
        );
        let same = node.and_then(|v| solved.identical(&v, r.linear, r.angular));
        !same.unwrap_or_else(|reason| panic!("fixed_and_moved (0x300dd0) of a solved copy: {reason}"))
    }

    /// `DCM2_symmetry_ladder::matching_rung_bond(a3, stack, axis)` (0xa9e0b0) for the bond `a3` of the level (v94 of
    /// `propagate_ladder`) and the rung axis `axis` (v103). `stack` holds the rung bonds in the sequence of the
    /// pushes, thus the original reads it from the last push (the index 0 of the original is the top). O(k) for k
    /// rung bonds, plus the help points.
    ///
    /// 1. If the d node D of `a3` is a CONCENTRIC (+236 is 2), or no end of `a3` is a circle, an ellipse, or the type
    ///    12, the result is the top of the stack, or `None` for an empty stack.
    /// 2. Else r1 and r2 are the reflections (`DCM2_gm_reflect` about `axis`) of the help points of the two ends of
    ///    `a3` ([`Self::rung_help_points`]): first the end of the g node of `a3`, then the other end.
    /// 3. For each rung bond from the top: p1 and p2 are the help points of its ends in the same sequence. If
    ///    `DCM2_vec_2d::identical` (L > |r − p|) is true for the two pairs, the result is this bond. Else the bond
    ///    gets the distance |r2 − p2| + |r1 − p1|.
    /// 4. With no identical bond, the result is the first bond from the top with the minimum distance: the walk takes
    ///    an entry if the minimum at this time is negative (the start is −10.0) or more than the entry (`comisd` with
    ///    `ja` and `jbe`, thus a NaN entry stays out after the first).
    ///
    /// For one rung bond, the steps 2 to 4 give that bond. The help points read the geometry with no callback.
    ///
    /// Measured with `gdb` (a breakpoint on the entry and the return) in the 26 COMSOL models of the stop of this
    /// function in the baseline at 42cd53a5 (for example 3161, 695, 18760): each call has one rung bond, of a
    /// COINCIDENT of a point and a circle or a line (or of a line and a circle, the type 7 in 11619, and two lines,
    /// the type 4 in 3935), and gives that bond.
    ///
    /// # Panics
    ///
    /// As [`Self::rung_help_points`].
    fn matching_rung_bond(&self, a3: Id<Bond>, stack: &[Id<Bond>], axis: Id<GNode>) -> Option<Id<Bond>> {
        let d = self.bonds[a3].d_node;
        let curve = |g: Id<GNode>| matches!(self.geometry(g).kind.0, 2 | 3 | 12);
        let help = self.d_nodes[d].kind != ConstraintKind::CONCENTRIC
            && (curve(self.bonds[a3].g_node) || curve(self.other_node(a3)));
        if !help {
            return stack.last().copied();
        }
        let view = self.bond_globals().view;
        let linear = self.globals.resolutions.linear;
        let axis = self.bond_geometry(axis);
        let [q1, q2] = self.rung_help_points(a3);
        let (r1, r2) = (gm_reflect(q1, &axis, &view), gm_reflect(q2, &axis, &view));
        let mut distances = Vec::with_capacity(stack.len());
        for &h in stack.iter().rev() {
            let [p1, p2] = self.rung_help_points(h);
            let (first, second) = ((r1 - p1).length(), (r2 - p2).length());
            // `DCM2_vec_2d::identical` (0xb7fe50): L (manager globals +88) > |a − b|.
            if linear > first && linear > second {
                return Some(h);
            }
            distances.push((second + first, h));
        }
        let mut minimum = -10.0;
        let mut found = None;
        for (distance, h) in distances {
            if 0.0 > minimum || minimum > distance {
                minimum = distance;
                found = Some(h);
            }
        }
        found
    }

    /// The help points of the two ends of the bond `h` in `matching_rung_bond` (0xa9e0b0): the vectors
    /// (`DCM2_help_point::vector(true)`, 0x6198e0) of new help points (`DCM2_help_point(g, false)`, 0x61c740) of the
    /// geometry of the g node of `h` and of the other node, after `DCM2_dm_better_dimension_points(g1, g2, data, h1,
    /// h2, root, false, 0.0)` (0x38f8d0) of the d node D of `h`. g1 is the geometry of the first bond of D (+120) and
    /// g2 the other end, `data` the dimension data of D (slot 40), and `root` the circle root of the chirality 1
    /// (`DCM2_d_node::circle_root`, 0x405ba0, +244). The result is in the sequence of the ends of `h`. O(1).
    ///
    /// `DCM2_dm_better_dimension_points` with the flag `a7` false:
    ///
    /// 1. With no help point for g1 and g2 (`DCM2_dimension_data::help_point_available`): `DCM2_gm_near_point(g2, g1)`
    ///    gives the point on g1 to h1 and the point on g2 to h2 (`new_vector`).
    /// 2. With the readout bit of the data (byte +122, bit 0x40): `DCM2_readout_dimension_points` (0x38f7e0). A result
    ///    that is not 0 gives the points. The result 0 goes to `DCM2_get_improved_dimension_points` (0x38ed50).
    /// 3. Else `DCM2_get_dimension_points` (0x38dea0).
    ///
    /// # Panics
    ///
    /// - For an end with no help vector: a help parameter (the curves, task B.3), or a null help object of a type with
    ///   no help point.
    /// - For the result 0 of the readout: `DCM2_get_improved_dimension_points` comes with task G.7.
    /// - As `gm_near_point`, `readout_dimension_points`, and `get_dimension_points_with_tolerances`.
    fn rung_help_points(&self, h: Id<Bond>) -> [Vec2; 2] {
        let d = self.bonds[h].d_node;
        let first = self.d_nodes[d].bonds[0];
        let (ga, go) = (
            self.bond_geometry(self.bonds[h].g_node),
            self.bond_geometry(self.other_node(h)),
        );
        let new = |g: &BondGeometry| {
            HelpVector::new(g.kind).unwrap_or_else(|| {
                panic!(
                    "the null help point of the type {} in DCM2_symmetry_ladder::matching_rung_bond (0xa9e0b0) comes \
                     with task B.4",
                    g.kind.0
                )
            })
        };
        let (mut ha, mut ho) = (new(&ga), new(&go));
        let (g1, g2) = (
            self.bond_geometry(self.bonds[first].g_node),
            self.bond_geometry(self.other_node(first)),
        );
        let globals = self.bond_globals();
        let view = globals.view;
        let tol = PointTolerances {
            linear: self.globals.resolutions.linear,
            accuracy: globals.accuracy,
            prepare_undone: self.globals.prepare_undone,
            circle_help_points: globals.circle_help_points,
        };
        let data = self.d_nodes[d].data;
        let root = self.d_nodes[d].circle_roots[1];
        let (h1, h2) = if h == first {
            (&mut ha, &mut ho)
        } else {
            (&mut ho, &mut ha)
        };
        if !help_point_available(&data, g1.kind) && !help_point_available(&data, g2.kind) {
            let (p, q, _) = gm_near_point(&g2, &g1, &view, tol.linear);
            h1.new_vector(p);
            h2.new_vector(q);
        } else if data.flags & DATA_READOUT != 0 {
            let Some((_, [p1, p2])) = readout_dimension_points(&g1, &g2, &data, root, &view, tol) else {
                panic!(
                    "DCM2_get_improved_dimension_points in DCM2_dm_better_dimension_points (0x38f8d0) comes with task \
                     G.7"
                )
            };
            h1.new_vector(p1);
            h2.new_vector(p2);
        } else {
            get_dimension_points_with_tolerances(&g1, &g2, &data, root, h1, h2, &view, tol);
        }
        [ha.vector(view.state, true), ho.vector(view.state, true)]
    }

    /// `DCM2_symmetry_ladder::find_rung_bonds(s1, s2, &stack)` (0xa994a0): `None` if `s1` has no type class, else the
    /// rung bonds in the sequence of the pushes. O(i) for i bond items of the class of `s1`.
    ///
    /// With no contradiction in the two classes, each active bond item of the class of `s1` whose other item is in
    /// the class of `s2`, with the type and the class number of the ladder, goes onto the stack. Then, if
    /// `equivalent(s1, s2)` is `true`, the bond of `DCM2_g_node_util::constrained_by_type(s1, type, s2, class)`
    /// (0x608980) also goes onto the stack. The result is the stack.
    ///
    /// With a contradiction (the state 5) in a class, the walk of the items does not occur, and the bond of
    /// `constrained_by_type` goes onto the stack with no test of `equivalent` (`LABEL_16`). The original calls
    /// `equivalent` there, but it does not read the result. Measured in the CAD seed 24218 after the MIDPOINT of
    /// `imply_midpoints_from_equal_distances` (task C.1gt).
    fn find_rung_bonds(&self, ladder: &Ladder, s1: Id<GNode>, s2: Id<GNode>) -> Option<Vec<Id<Bond>>> {
        let tt = self.active_tt(ladder.p);
        let t1 = self
            .type_classes
            .type_class(s1, GComp::of_kind(self.geometry(s1).kind), tt)?;
        let t2 = self
            .type_classes
            .type_class(s2, GComp::of_kind(self.geometry(s2).kind), tt);
        let classes = &self.type_classes;
        let c1 = &classes.classes[t1];
        let mut stack = Vec::new();
        // A contradiction in a class (0xa99504 and 0xa99530): no walk of the items, and the bond of
        // `constrained_by_type` goes onto the stack also if the two sides are not equivalent.
        if c1.includes_contradiction() || t2.is_some_and(|t| classes.classes[t].includes_contradiction()) {
            stack.extend(self.constrained_by_type(s1, ladder.kind, s2, ladder.class));
            return Some(stack);
        }
        for &i in &c1.items {
            let Some(item) = classes.item(i) else {
                continue;
            };
            let other = item.partner.and_then(|x| classes.item(x)).map(|x| x.class);
            let d = self.bonds[item.bond].d_node;
            if !self.bonds[item.bond].passive
                && other.is_some()
                && other == t2
                && self.d_nodes[d].kind == ladder.kind
                && self.class_number(d) == ladder.class
            {
                stack.push(item.bond);
            }
        }
        // `LABEL_16` (0xa995b7): for equivalent sides, the bond of `constrained_by_type(s1, type, s2, class)` goes
        // onto the stack after the bonds of the class.
        if self.equivalent(s1, s2)
            && let Some(h) = self.constrained_by_type(s1, ladder.kind, s2, ladder.class)
        {
            stack.push(h);
        }
        Some(stack)
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::{Bond, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// The points 1 and 2 symmetric about the line 3 (the x axis), the line 4 perpendicular to the axis, and the
    /// line 5 parallel to it. The SYMMETRIC is active, thus the two points have a star bond.
    fn mirror() -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.5, 1.0]));
        s.app.shapes.insert(2, Shape::Point([0.5, -1.0]));
        s.app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(4, Shape::Line([0.5, 0.0], [0.0, 1.0]));
        s.app.shapes.insert(5, Shape::Line([0.0, 2.0], [1.0, 0.0]));
        s.app.dimensions.insert(10, (DType::Symmetric, 0.0));
        let g: Vec<_> = (1..=5).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]).expect("a SYMMETRIC");
        s.activate(d);
        s.g_nodes[g[2]].classes[0] = 2;
        s.g_nodes[g[3]].classes[0] = -2;
        s.g_nodes[g[4]].classes[0] = 2;
        (s, g)
    }

    /// A line perpendicular to the axis is its own second side with no bond, and a parallel line is not.
    #[test]
    fn a_perpendicular_line_is_its_own_side_of_the_ladder() {
        let (s, g) = mirror();
        assert_eq!(s.ladder_self_symmetric(g[3], g[2], false), Some(None));
        assert_eq!(s.ladder_self_symmetric(g[4], g[2], false), None);
        assert_eq!(s.symmetry_other_ladder_side(g[3], g[2], &[]), Some((g[3], None)));
        assert_eq!(s.symmetry_other_ladder_side(g[4], g[2], &[]), None);
    }

    /// A circle with a CONCENTRIC bond (the property bit 1) to a point on the axis is its own side of the ladder,
    /// with the COINCIDENT bond of the point. A pattern node is never its own side.
    #[test]
    fn a_circle_concentric_with_a_point_on_the_axis_is_its_own_side() {
        let (mut s, g) = mirror();
        s.app.shapes.insert(6, Shape::Point([3.0, 0.0]));
        s.app.shapes.insert(7, Shape::Circle([3.0, 0.0], 1.0));
        s.app.dimensions.insert(11, (DType::Coincident, 0.0));
        s.app.dimensions.insert(12, (DType::Concentric, 0.0));
        let point = s.add_g(AppPtr::from_addr(6)).unwrap();
        let circle = s.add_g(AppPtr::from_addr(7)).unwrap();
        let on_axis = s.add_d(AppPtr::from_addr(11), point, g[2]).expect("a COINCIDENT");
        let concentric = s.add_d(AppPtr::from_addr(12), circle, point).expect("a CONCENTRIC");
        s.activate(on_axis);
        s.activate(concentric);
        s.g_nodes[g[2]].identity_class = 7;
        assert_ne!(s.d_nodes[concentric].properties & super::CONCENTRIC_PROPERTY, 0);
        let bond = s.ladder_self_symmetric(circle, g[2], false).flatten();
        assert_eq!(bond.map(|h| s.bonds[h].d_node), Some(on_axis));
        s.geometry_mut(circle).kind = crate::model::kinds::GeometryKind::LINEAR_PATTERN;
        assert_eq!(s.ladder_self_symmetric(circle, g[2], false), None);
    }

    /// The point 1 has one star bond, whose axis is the line 3 and whose partner is the point 2. The point is not on
    /// the axis, thus the loop of `other_ladder_side_ss` gives no rung.
    #[test]
    fn the_star_bond_of_a_point_gives_the_axis_and_the_image() {
        let (s, g) = mirror();
        let stack = s.star_stack(g[0]);
        assert_eq!(stack.len(), 1);
        assert_eq!(s.star_axis(s.bonds[stack[0]].d_node), g[2]);
        assert_eq!(s.star_partner(stack[0]), g[1]);
        let mut index = 0;
        assert!(s.other_ladder_side_ss(g[0], &stack, &mut index, false).is_none());
        assert_eq!(index, 1);
        // With the byte +2176, the walk starts at the bottom and goes to the index −1.
        let mut index = 0;
        assert!(s.other_ladder_side_ss(g[0], &stack, &mut index, true).is_none());
        assert_eq!(index, -1);
    }

    /// The bond of the g node `g` of a new COINCIDENT between `g` and `other` (the application pointer `app`).
    fn coincident_bond(s: &mut System<TestApp>, app: usize, g: Id<GNode>, other: Id<GNode>) -> Id<Bond> {
        s.app.dimensions.insert(app, (DType::Coincident, 0.0));
        let d = s.add_d(AppPtr::from_addr(app), g, other).expect("a COINCIDENT");
        let [h1, h2] = s.d_nodes[d].bonds;
        if s.bonds[h1].g_node == g { h1 } else { h2 }
    }

    /// The point (1, 1) on the circle with the centre (0, 1) is the ladder bond. Its reflection about the x axis
    /// (the line 3) is the point (1, −1) on the circle with the centre (0, −1). A rung bond whose help points are
    /// identical to the reflected help points is the result, also at the bottom of the stack. With no such bond, the
    /// nearest bond is the result.
    #[test]
    fn the_rung_bond_of_a_circle_matches_the_reflected_help_points() {
        let (mut s, g) = mirror();
        let shapes = [
            (20, Shape::Point([1.0, 1.0])),
            (21, Shape::Circle([0.0, 1.0], 1.0)),
            (22, Shape::Point([-1.0, -1.0])),
            (23, Shape::Point([1.0, -1.0])),
            (24, Shape::Point([0.0, -2.0])),
            (25, Shape::Circle([0.0, -1.0], 1.0)),
        ];
        let mut nodes = Vec::new();
        for (app, shape) in shapes {
            s.app.shapes.insert(app, shape);
            nodes.push(s.add_g(AppPtr::from_addr(app)).unwrap());
        }
        let ladder = coincident_bond(&mut s, 30, nodes[0], nodes[1]);
        let far = coincident_bond(&mut s, 31, nodes[2], nodes[5]);
        let image = coincident_bond(&mut s, 32, nodes[3], nodes[5]);
        let near = coincident_bond(&mut s, 33, nodes[4], nodes[5]);
        let axis = g[2];
        assert_eq!(s.matching_rung_bond(ladder, &[image, far], axis), Some(image));
        assert_eq!(s.matching_rung_bond(ladder, &[near, far], axis), Some(near));
        assert_eq!(s.matching_rung_bond(ladder, &[far, near], axis), Some(near));
        assert_eq!(s.matching_rung_bond(ladder, &[far], axis), Some(far));
        assert_eq!(s.matching_rung_bond(ladder, &[], axis), None);
    }

    /// A COINCIDENT of a point and a line has no help points: the result is the top of the stack (the last push).
    #[test]
    fn the_rung_bond_of_a_point_and_a_line_is_the_top_of_the_stack() {
        let (mut s, g) = mirror();
        let ladder = coincident_bond(&mut s, 30, g[0], g[3]);
        let first = coincident_bond(&mut s, 31, g[1], g[3]);
        let second = coincident_bond(&mut s, 32, g[1], g[4]);
        assert_eq!(s.matching_rung_bond(ladder, &[first, second], g[2]), Some(second));
        assert_eq!(s.matching_rung_bond(ladder, &[], g[2]), None);
    }

    /// With no d node of a ladder type, the imply gives `false` and changes no list.
    #[test]
    fn the_imply_with_no_ladder_d_node_gives_false() {
        let (mut s, _) = mirror();
        let main = s.main;
        let mut hits = HashSet::new();
        let dimensions = s.partitions[main].dimensions;
        assert!(!s.sym_lad_imply_simple_constraints(main, dimensions, &mut hits));
        assert!(hits.is_empty());
    }
}
