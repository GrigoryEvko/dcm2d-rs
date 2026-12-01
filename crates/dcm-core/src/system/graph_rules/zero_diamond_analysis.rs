//! The zero diamonds with a start that is not a circle in `DCM2_zero_diamonds::impose_coincidents_from_stacks`
//! (0x37bbf0, decompiled lines 283 thru 607, the label `LABEL_29`): `find_directly_constrained_line` (0x366f90),
//! `DCM2_zero_diamonds::analyse_diamond` (0x378ce0), and the IDENTICAL of the two lines or of the two points (task
//! G.7).
//!
//! Measured with `gdb` (a census of the return sites of all calls of the three functions) in the 24 smallest
//! generated COMSOL models (`fuzz --profile comsol --size 30`) that stopped at the entry of this path:
//!
//! - Each diamond has two COINCIDENT bonds at its first two bonds, thus `find_directly_constrained_line` runs two
//!   times before `analyse_diamond`.
//! - `analyse_diamond` gives `true` for each of the 28 diamonds, with the diamond type 1 (10 times), 2 (12 times), and
//!   0 (6 times). Its output `a10` is 0, and its output `a12` is 1 one time.
//! - The type classes of the four bonds exist and have no contradiction. `trust_drag_excitations` gives 1.
//! - No geometry has a PGM frustum pointer (geometry +48), thus the call of slot 496 of the PGM frustum (0x378fc8)
//!   does not occur.
//! - Each diamond calls `DCM2_g_node::make_constraint` (0x5f12d0) with the type 8 at 0x37c72d, after
//!   `allowed_implication` and `collect_constraint_loops(0)` (1 in each model).
//!
//! The angle path of `analyse_diamond` (decompiled lines 607 thru 1290) is in the module `zero_diamond_angle`. The
//! decompiled variables that go from one step to the next are in [`DiamondState`].

use std::collections::HashSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::CircleLoopStep;
use super::zero_diamonds::ZeroDiamonds;
use crate::construct::geometry::BondGeometry;
use crate::construct::pattern_star::gm_make_line_identical;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::status::NodeStatus;
use crate::model::view::TransformSlots;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::temp_move_transforms::TempMoveTransforms;
use crate::system::type_classes::{FcState, GComp, TypeClass};
use crate::system::{Partition, System};

/// Bit 0 of the d node flag word +296: an identity d node
const D_IDENTITY: u32 = 1;
/// Bit 1 of the d node flag word +296: a d node between two fixed geometries, with its own slot 58
const D_BETWEEN_FIXED: u32 = 2;
/// `DCM_ZD_DEFAULT`: the library decides
const ZD_DEFAULT: i32 = 0;
/// `DCM_ZD_LINES`: the two lines become one line
const ZD_LINES: i32 = 1;
/// `DCM_ZD_POINTS`: the two points become one point
const ZD_POINTS: i32 = 2;
/// Bit 5 of the g node flag word +488, which the points path of the impose (`LABEL_47`) reads
const G_FLAG_488_BIT5: u32 = 0x20;
/// The d node type 9, which the bond loop of `analyse_diamond` (decompiled line 577) takes with the ANGLE
const D_TYPE_9: i32 = 9;

/// Panic with the name and the address of a function of this module that is not ported.
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) comes with task G.7")
}

/// A `DCM2_constraint_loop` (constructor 0x316480) with the name "zero_diamond" of
/// `impose_coincidents_from_stacks` (0x37bbf0, decompiled lines 459 thru 563). The constructor puts the loop into
/// the loop list of the partition (+256), and `clean_up_nodes` (0x640850) empties the list.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ZeroDiamondLoop {
    /// The calls on the loop, in their sequence: the PARALLEL path of two lines before the make, then the four d
    /// nodes of the diamond, the four paths, and the PARALLEL of slot 253 after the make. Each path is resolved to its
    /// d nodes at the time of its call.
    pub steps: Vec<CircleLoopStep>,
    /// The new IDENTICAL (or PARALLEL) of `add_implied` (0x317e60)
    pub implied: Id<DNode>,
}

/// The outputs of `DCM2_zero_diamonds::analyse_diamond` (0x378ce0).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(crate) struct DiamondAnalysis {
    /// The result: `false` if the diamond gives no constraint
    pub result: bool,
    /// The diamond type `*a9` (`DCM_diamond_type`): 0, `DCM_ZD_LINES` (1), or `DCM_ZD_POINTS` (2)
    pub kind: i32,
    /// The output `*a10`: the diamond is over-defined, and the bonds of `path` go to the constraint loop of kind 2
    pub over_defined: bool,
    /// The output `*a12`, which the impose gives to `make_constraint` as `a7`
    pub excited: bool,
    /// The stack `a11`, in its push sequence
    pub path: Vec<Id<Bond>>,
}

/// The state of the head of `analyse_diamond` (decompiled lines 256 thru 510): the decompiled variables that the
/// later steps read.
#[derive(Clone, Copy, Debug)]
struct Head {
    /// `v19`: one of the first two bonds is a DISTANCE (the type 0), or the classes path set it
    distance: bool,
    /// `v206`
    v206: bool,
    /// `v207`
    v207: bool,
    /// `v208`
    v208: bool,
    /// `*a12`
    excited: bool,
}

/// The decompiled variables of `analyse_diamond` (0x378ce0) that go from one step to the next. Each field has the name
/// of its decompiled variable.
#[derive(Debug, Default)]
pub(super) struct DiamondState {
    /// `v19`: one of the first two bonds is a DISTANCE. The steps from `LABEL_46` use it again for their own flag.
    pub v19: bool,
    /// `LOBYTE(v209)` of the head: no DISTANCE in the first two bonds
    pub no_distance: bool,
    /// `v203`: one of the four nodes is marked not resolvable
    pub v203: bool,
    /// `v206`
    pub v206: bool,
    /// `v207`
    pub v207: bool,
    /// `v208`
    pub v208: bool,
    /// `LOBYTE(v211[0])`
    pub v211: bool,
    /// `LOBYTE(v215)`
    pub v215: bool,
    /// `v219`: a bond of the found angle path has a variable
    pub v219: bool,
    /// `v48`: the diamond type
    pub v48: i32,
    /// `inserted.m128i_i32[0]`
    pub inserted: i32,
    /// `v212.m128i_i64[0]` at `LABEL_52`: the function `get_angle_path` (`true`), or null
    pub angle_function: bool,
    /// `v45`: the PARALLEL, PERPENDICULAR, ANGLE, or type 9 d node of the bond loop
    pub v45: Option<Id<DNode>>,
    /// `v209` from `LABEL_46`: the fixed set of `a5`
    pub f5: Option<Id<GNode>>,
    /// `v215` from `LABEL_46`: the fixed set of `a7`
    pub f7: Option<Id<GNode>>,
    /// The stack `v241` (`v210`) of `get_angle_path`, in the push order
    pub angle_stack: Vec<Id<Bond>>,
    /// The stack `v247` (`v205`) that goes to `a11`, in the push order
    pub stack: Vec<Id<Bond>>,
    /// `*a12`
    pub excited: bool,
}

impl DiamondState {
    /// `LABEL_118` (decompiled line 1440): `v206` becomes `v19`, `v212` null, and `inserted` 2. O(1).
    const fn label_118(&mut self) {
        self.v206 = self.v19;
        self.angle_function = false;
        self.inserted = 2;
    }

    /// `LABEL_172` (decompiled line 1357): `v212` null, `v19` becomes `v206`, and `inserted` 2. O(1).
    const fn label_172(&mut self) {
        self.angle_function = false;
        self.v19 = self.v206;
        self.inserted = 2;
    }

    /// `LABEL_422` (decompiled line 1582): `v211` false, `v206` true, and `v212` null. O(1).
    const fn label_422(&mut self) {
        self.v211 = false;
        self.v206 = true;
        self.angle_function = false;
    }
}

impl<F: Application> System<F> {
    /// The path `LABEL_29` of `impose_coincidents_from_stacks(system_dimension_list, a2)` (0x37bbf0, decompiled lines
    /// 283 thru 607) for the diamond k with the bonds `bonds` = [A, B, C, D] (the item k from the top of each stack).
    /// The middles are M1 (the node of A) and M2 (the other node of B), the start S is the other node of A, and the end
    /// E is the node of D. `same_points` is `have_same_singular_tangent_points` of the caller. The result is 1 if the
    /// diamond gives a new constraint, else 0. O(b) in the bonds of the four nodes, plus the callees.
    ///
    /// 1. If the d nodes of A and B are not DISTANCE bonds (the type 0), M1 and M2 become
    ///    [`Self::find_directly_constrained_line`] of (M1, M2, S, E) and of (M2, the new M1, S, E), and the flag
    ///    `not_direct` (`v82`) becomes `false`.
    /// 2. [`Self::analyse_diamond`]. With the result `false`, the diamond gives no constraint. If the output `a10` is
    ///    `true`, the nodes of the diamond and of the path are not resolvable: refer to
    ///    [`Self::mark_over_defined_diamond`].
    /// 3. The diamond type: refer to [`Self::diamond_type_of_impose`]. The type 1 (`DCM_ZD_LINES`) makes M1 and M2 one
    ///    line, and the type 2 makes S and E one point.
    /// 4. `allowed_implication` of the two nodes. Then `collect_constraint_loops(0)` and the make: refer to
    ///    [`Self::make_diamond_constraint`].
    ///
    /// # Panics
    ///
    /// For the panics of the steps.
    pub(super) fn impose_point_diamond(
        &mut self,
        p: Id<Partition>,
        zd: &mut ZeroDiamonds,
        bonds: [Id<Bond>; 4],
        same_points: bool,
        a2: bool,
    ) -> i32 {
        let [a, b, _, d] = bonds;
        let mut m1 = self.bonds[a].g_node;
        let s = self.other_node(a);
        let mut m2 = self.other_node(b);
        let e = self.bonds[d].g_node;
        let mut not_direct = true;
        let kind_of = |h: Id<Bond>| self.d_nodes[self.bonds[h].d_node].kind.0;
        if kind_of(a) != 0 && kind_of(b) != 0 {
            m1 = self.find_directly_constrained_line(m1, m2, s, e);
            m2 = self.find_directly_constrained_line(m2, m1, s, e);
            not_direct = false;
        }
        let analysis = self.analyse_diamond(bonds, [m1, s, m2, e]);
        if !analysis.result {
            if analysis.over_defined {
                self.mark_over_defined_diamond(p, bonds, [m1, s, m2, e], &analysis.path);
            }
            return 0;
        }
        let Some((kind, parallel)) =
            self.diamond_type_of_impose(zd, &analysis, [m1, s, m2, e], not_direct, same_points, a2)
        else {
            return 0;
        };
        let (first, second, g1, g2) = if kind == ZD_LINES {
            let first = if self.on_fixed(a) { bonds[1] } else { a };
            let second = if self.on_fixed(d) { bonds[2] } else { d };
            (first, second, m1, m2)
        } else {
            let (first, second) = self.point_bonds_of_impose(bonds, s, e);
            (first, second, s, e)
        };
        if !self.allowed_implication(g1, g2) {
            return 0;
        }
        self.make_diamond_constraint(p, bonds, [g1, g2], [first, second], kind, not_direct && parallel);
        1
    }

    /// The over-defined diamond of the impose (decompiled lines 323 thru 392): the output `a10` of
    /// [`Self::analyse_diamond`] is `true` and its result is `false`. O(n) in the bonds of `path`.
    ///
    /// 1. `collect_constraint_loops(2)`: with `true`, a `DCM2_constraint_loop` of the kind 1. Without option 1038700
    ///    (`FX2D_CONSTRAINT_LOOPS_PHASE_2`) the result is `false`.
    /// 2. Slot 232 (`set_status(NOT_RESOLVABLE, false)`) of M1, the d node of A, S, the d node of B, M2, the d node of
    ///    C, E, and the d node of D, in this sequence.
    /// 3. Each bond h of `path` from the top (the last push first): slot 232 of the g node of h, of the g node of its
    ///    pair, and of its d node.
    ///
    /// The manager slot 42 (`evaluation_exit_opportunity`) of the d node status `NOT_RESOLVABLE` is the base
    /// function, thus it has no effect.
    ///
    /// # Panics
    ///
    /// For the constraint loop of step 1.
    fn mark_over_defined_diamond(
        &mut self,
        p: Id<Partition>,
        bonds: [Id<Bond>; 4],
        [m1, s, m2, e]: [Id<GNode>; 4],
        path: &[Id<Bond>],
    ) {
        if self.collect_constraint_loops(p, 2) {
            not_ported(
                "the constraint loop of kind 1 of an over-defined zero diamond (a10 of analyse_diamond) in \
                 impose_coincidents_from_stacks",
                0x37_bbf0,
            );
        }
        let status = NodeStatus::NotResolvable as i32;
        for (g, h) in [m1, s, m2, e].into_iter().zip(bonds) {
            self.set_node_status(g, status);
            self.set_d_status(self.bonds[h].d_node, status);
        }
        for &h in path.iter().rev() {
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            self.set_node_status(self.bonds[h].g_node, status);
            self.set_node_status(self.bonds[pair].g_node, status);
            self.set_d_status(self.bonds[h].d_node, status);
        }
    }

    /// The diamond type of the impose (decompiled lines 399 thru 446) after `analyse_diamond` with the result `true`:
    /// the type and the flag `v81` (the type is 1), or `None` if the diamond gives no constraint. O(b) in the bonds of
    /// the two lines, plus the callees.
    ///
    /// The type 2 of `analyse_diamond` is the result. Else, if [`Self::distanced_lines`] of M1 and M2 is `true`: with
    /// `not_direct` false the type becomes 2, and with the type 0 the diamond gives no constraint. Else the type 0 gives
    /// no constraint with `not_direct` or `same_points`, and else the type is the answer of
    /// [`Self::analyse_ambiguous`]. Its answer 0 gives no constraint with `a2`, and else the type is the analysis of
    /// the library (`analyse_ambiguous_by_dcm`).
    fn diamond_type_of_impose(
        &mut self,
        zd: &mut ZeroDiamonds,
        analysis: &DiamondAnalysis,
        [m1, s, m2, e]: [Id<GNode>; 4],
        not_direct: bool,
        same_points: bool,
        a2: bool,
    ) -> Option<(i32, bool)> {
        let mut kind = analysis.kind;
        if kind == ZD_POINTS {
            return Some((kind, false));
        }
        if self.distanced_lines(zd, m1, m2) {
            if !not_direct {
                return Some((ZD_POINTS, false));
            }
            if kind == ZD_DEFAULT {
                return None;
            }
            return Some((kind, kind == ZD_LINES));
        }
        if kind == ZD_DEFAULT {
            if not_direct || same_points {
                return None;
            }
            let (answer, by_dcm) = self.analyse_ambiguous(m1, s, m2, e);
            kind = answer;
            if kind == ZD_DEFAULT {
                if a2 {
                    return None;
                }
                kind = by_dcm;
            }
        }
        Some((kind, kind == ZD_LINES))
    }

    /// The two bonds of the points path `LABEL_47` of the impose (decompiled lines 572 thru 605), from reading: the
    /// bonds whose d nodes get slot 58 (`prune(14)`) after the make. O(1).
    ///
    /// The flag `v87` is `true` if S has bit 5 of +488 and is fixed (+140 is 0), and E has no such bit or is not fixed.
    /// The first bond is D if the two ends of A are fixed, if `v87`, or if the d node of A is internal to a set (slot
    /// 262). Else it is A. In the same way the second bond is C or B. Then, if `requires_move(C, D)` gives 1 and
    /// `requires_move(A, B)` gives 2, the first bond is D and the second bond is C.
    fn point_bonds_of_impose(&self, [a, b, c, d]: [Id<Bond>; 4], s: Id<GNode>, e: Id<GNode>) -> (Id<Bond>, Id<Bond>) {
        let fixed = |g: Id<GNode>| self.g_nodes[g].fixed.0 == 0;
        let flagged = |g: Id<GNode>| self.g_nodes[g].flags & G_FLAG_488_BIT5 != 0;
        let v87 = if !flagged(s) || !fixed(s) {
            false
        } else if flagged(e) {
            !fixed(e)
        } else {
            true
        };
        let select = |h: Id<Bond>, other: Id<Bond>| {
            let both_fixed = fixed(self.bonds[h].g_node) && fixed(self.other_node(h));
            if both_fixed || v87 || self.internal_to_set(self.bonds[h].d_node) {
                other
            } else {
                h
            }
        };
        let (mut first, mut second) = (select(a, d), select(b, c));
        if self.diamond_requires_move(c, d) == 1 && self.diamond_requires_move(a, b) == 2 {
            second = c;
            first = d;
        }
        (first, second)
    }

    /// The make of the impose (decompiled lines 457 thru 569, `LABEL_68` thru `LABEL_74`), from reading. O(b) in the
    /// bonds of the two nodes, plus the make.
    ///
    /// 1. `collect_constraint_loops(0)`: with `true`, a `DCM2_constraint_loop` ("zero_diamond"). For the type 1 and two
    ///    parallel lines (the class +148, [`Self::g_parallel`]), `add_path(g1, g2, 1)`.
    /// 2. With `parallel` (`not_direct` and the type 1), `make_constraint(g1, PARALLEL, g2, list)`: a stop. Else
    ///    `make_constraint(g1, IDENTICAL, g2, list, null, &out, NOT_SPECIFIED, a12, true)`
    ///    ([`Self::make_identical_with_parallel`], whose slot 253 writes `out`), and with `out` null slot 253
    ///    (`add_implied_parallel(list, true, &out, true, NOT_SPECIFIED, false)`) of the new d node again. `a12` (the output `excited` of [`Self::analyse_diamond`]) goes to the third argument of slot 51
    ///    (`initialise`) of the new d node, which reads it only with the system byte +2722. The port has no such byte,
    ///    thus the make does not take `a12`.
    /// 3. Slot 58 (`prune(14)`) of the d nodes of the two bonds.
    /// 4. The loop: `add` of the four d nodes, `add_path` of the four pairs of the diamond (each with
    ///    `applies_to` of its bond), `add` of `out`, and `add_implied` of the new d node.
    ///
    /// # Panics
    ///
    /// For the PARALLEL of step 2, for a d node of step 3 with a helper object (+288) or between two fixed
    /// geometries, and for the panics of [`Self::make_identical`].
    fn make_diamond_constraint(
        &mut self,
        p: Id<Partition>,
        [a, b, c, d]: [Id<Bond>; 4],
        [g1, g2]: [Id<GNode>; 2],
        pruned: [Id<Bond>; 2],
        kind: i32,
        parallel: bool,
    ) {
        let looped = self.collect_constraint_loops(p, 0);
        let mut steps = Vec::new();
        if looped && kind == ZD_LINES && self.g_parallel(g1, g2) {
            // The path of step 1 reads the graph before the make.
            steps = self.add_path_steps(vec![CircleLoopStep::Path(g1, g2, GComp::DIRECTION)]);
        }
        if parallel {
            not_ported(
                "make_constraint (0x5f12d0) of the PARALLEL of the two lines of a zero diamond with an internal equal \
                 distance in impose_coincidents_from_stacks",
                0x37_bbf0,
            );
        }
        let list = self.partitions[p].system_dimensions;
        let (new, out) = self.make_identical_with_parallel(p, g1, g2, list);
        let out = out.or_else(|| self.add_implied_parallel_with(new, list, true, true));
        for h in pruned {
            let dh = self.bonds[h].d_node;
            assert!(
                self.d_nodes[dh].equal.is_none() && self.d_nodes[dh].flags & D_BETWEEN_FIXED == 0,
                "DCM2_d_node::prune (0x4145f0) of a d node with a helper object (+288) or between two fixed \
                 geometries in impose_coincidents_from_stacks (0x37bbf0) comes with task G.7"
            );
            let _ = self.prune_without_t_nodes(dh, NodeStatus::Pruned);
        }
        if !looped {
            return;
        }
        let pair = |h: Id<Bond>| self.bonds[h].pair.expect("a bond of a d node has a pair");
        for h in [a, b, c, d] {
            steps.push(CircleLoopStep::Add(self.bonds[h].d_node));
        }
        for (from, to) in [(a, pair(d)), (pair(a), b), (pair(b), c), (d, pair(c))] {
            let step = CircleLoopStep::Path(self.bonds[from].g_node, self.bonds[to].g_node, self.applies_to(from));
            steps.push(step);
        }
        if let Some(out) = out {
            steps.push(CircleLoopStep::Add(out));
        }
        let steps = self.add_path_steps(steps);
        self.partitions[p]
            .plan
            .zero_diamond_loops
            .push(ZeroDiamondLoop { steps, implied: new });
    }

    /// `find_directly_constrained_line(a1, a2, a3, a4)` (0x366f90, static): of the lines identical to the line `a1`,
    /// the line that the application constrains to the points or circles `a3` and `a4`. O(b²) in the bonds of the two
    /// ends.
    ///
    /// 1. The COINCIDENT bonds of `a3` and of `a4` (`store_all_bonds(6)`, [`Self::store_all_bonds_of_kind`]), each read
    ///    from the top.
    /// 2. Each bond of `a3` to a line L other than `a2` of the identity class (+144, more than 0) of `a1`: L gets the
    ///    flag. If L is `a1`, the flag `own3` stays `true` only if the d node is a system d node (slot 129,
    ///    [`Self::d_system`]).
    /// 3. Each bond of `a4` to a flagged line L: if L is `a1` and the d node is not a system d node, the flag `own4`
    ///    becomes `false`. L goes onto a list with its d node and with the first d node of step 2 (from the last push)
    ///    that touches L.
    /// 4. With `own3` and `own4` both `false`, or with no line in the list, the result is `a1`. Else the score starts at
    ///    `1 − own3` (with `own4`) or 1. Each line L of the list, from the last push: if its two d nodes are not
    ///    system d nodes, L is the result. Else its value is `1 − s3` if its d node to `a4` is a system d node (with
    ///    s3 = 1 if its d node to `a3` is a system d node), and 1 if not. A value more than the score makes L the
    ///    candidate (and the score becomes 1). The candidate, or `a1` with no candidate, is the result.
    pub(crate) fn find_directly_constrained_line(
        &self,
        a1: Id<GNode>,
        a2: Id<GNode>,
        a3: Id<GNode>,
        a4: Id<GNode>,
    ) -> Id<GNode> {
        let coincident = ConstraintKind::COINCIDENT;
        let (mut on_a3, mut on_a4) = (Vec::new(), Vec::new());
        self.store_all_bonds_of_kind(a3, coincident, None, &mut on_a3);
        self.store_all_bonds_of_kind(a4, coincident, None, &mut on_a4);
        let class = self.g_nodes[a1].identity_class;
        let line = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::LINE;
        let mut own3 = true;
        let mut flagged: Vec<Id<GNode>> = Vec::new();
        let mut d3: Vec<Id<DNode>> = Vec::new();
        for &h in on_a3.iter().rev() {
            let l = self.other_node(h);
            let c = self.g_nodes[l].identity_class;
            if !line(l) || c <= 0 || c != class || l == a2 {
                continue;
            }
            if l == a1 && !self.d_system(self.bonds[h].d_node) {
                own3 = false;
            }
            flagged.push(l);
            d3.push(self.bonds[h].d_node);
        }
        let mut own4 = true;
        // Each line of step 3 with its d node to `a4` and the first d node of step 2 that touches it.
        let mut lines = Vec::new();
        for &h in on_a4.iter().rev() {
            let l = self.other_node(h);
            if !line(l) || !flagged.contains(&l) {
                continue;
            }
            let dh = self.bonds[h].d_node;
            if l == a1 && !self.d_system(dh) {
                own4 = false;
            }
            let touching = d3.iter().rev().copied().find(|&x| {
                let [h1, h2] = self.d_nodes[x].bonds;
                self.bonds[h1].g_node == l || self.bonds[h2].g_node == l
            });
            lines.push((l, dh, touching));
        }
        if (!own4 && !own3) || lines.is_empty() {
            return a1;
        }
        let mut score = if own4 { 1 - i32::from(own3) } else { 1 };
        let mut candidate = None;
        for &(l, dh, touching) in lines.iter().rev() {
            let s3 = self.d_system(touching.expect("a flagged line has a COINCIDENT to a3"));
            let value = if self.d_system(dh) {
                1 - i32::from(s3)
            } else if !s3 {
                return l;
            } else {
                1
            };
            if score < value {
                score = 1;
                candidate = Some(l);
            }
        }
        candidate.unwrap_or(a1)
    }

    /// The type class of a bond: `DCM2_h_node::type_class()` (0x61ef70). The class of the bond item of the active tt
    /// (the type class data +72, its +16 + 8·tt), else slot 334 (`type_class(comp)`) of the g node of the bond with
    /// [`Self::applies_to`]. O(1).
    pub(crate) fn bond_type_class(&self, h: Id<Bond>, tt: u8) -> Option<Id<TypeClass>> {
        if let Some(&t) = self.type_classes.bond_items.get(&(h, tt)) {
            return Some(self.type_classes.items[t].class);
        }
        let comp = self.applies_to(h);
        self.type_classes.type_class(self.bonds[h].g_node, comp, tt)
    }

    /// `DCM2_type_class::type_class(1)` (0xb340a0) of `c`: the direction class of the first member of `c` for a kind
    /// with the direction bit, else `None`. O(1).
    fn direction_class_of(&self, c: Id<TypeClass>) -> Option<Id<TypeClass>> {
        let class = self.type_classes.class_unchecked(c);
        if !class.kind().has_sub_component(GComp::DIRECTION) {
            return None;
        }
        let &first = class.members.first()?;
        self.type_classes
            .type_class_unchecked(first, GComp::DIRECTION, class.tt)
    }

    /// `DCM2_type_class::excited_by_dimension()` (0x37ead0): the state is 2 or 1. O(1).
    fn excited_by_dimension(&self, c: Id<TypeClass>) -> bool {
        matches!(
            self.type_classes.class(c).state,
            FcState::Defined | FcState::PartiallyDefined
        )
    }

    /// `DCM2_g_node_util::zero_distance_to_point(a1, a2)` (0x608d70): `false` if `a2` is not a point. Else L > the
    /// distance of the value of `a2` (slot 169 with `true`) from the geometry of `a1`
    /// ([`crate::construct::identical::distance_to_point`]), with L the linear resolution (manager globals +88).
    /// `comisd` with `seta`: a NaN gives `false`. O(1).
    ///
    /// # Panics
    ///
    /// For a geometry of `a1` whose distance the port does not have (for example an ellipse): task G.7.
    fn zero_distance_to_point(&self, a1: Id<GNode>, a2: Id<GNode>) -> bool {
        if self.geometry(a2).kind != GeometryKind::POINT {
            return false;
        }
        let view = self.bond_globals().view;
        let p = self.bond_geometry(a2).value(&view);
        let distance = crate::construct::identical::distance_to_point(p, &self.bond_geometry(a1), &view)
            .unwrap_or_else(|| {
                not_ported(
                    &format!(
                        "DCM2_gm_distance_to_point (0x5c2ec0) of the geometry type {} in zero_distance_to_point",
                        self.geometry(a1).kind.0
                    ),
                    0x60_8d70,
                )
            });
        self.globals.resolutions.linear > distance
    }

    /// The direction class of `c` in [`Self::analyse_diamond_head`] ([`Self::direction_class_of`]). O(1).
    ///
    /// # Panics
    ///
    /// For a class with no direction class: the original reads it.
    fn direction_class_in_diamond(&self, c: Id<TypeClass>) -> Id<TypeClass> {
        self.direction_class_of(c).unwrap_or_else(|| {
            not_ported(
                "DCM2_type_class::type_class(1) (0xb340a0) of a class with no direction class in analyse_diamond",
                0x37_8ce0,
            )
        })
    }

    /// Slot 36 (`can_be_merged`) of the class `a` with `b`, or a panic with the error of the port. O(b).
    fn classes_can_be_merged(&mut self, a: Id<TypeClass>, b: Id<TypeClass>) -> bool {
        self.can_be_merged(a, b)
            .unwrap_or_else(|e| panic!("can_be_merged in analyse_diamond (0x378ce0) stops at {e}"))
    }

    /// The head of `analyse_diamond` (decompiled lines 256 thru 510): the type classes of A, of the pair of A, of the
    /// pair of B, and of D ([`Self::bond_type_class`]). O(b) in the items of the classes.
    ///
    /// 1. One of the first two bonds is a DISTANCE: `distance` is `true`. The opposite is `LOBYTE(v209)`
    ///    ([`DiamondState::no_distance`]).
    /// 2. With no class of A, `v208` is `true` and the other flags are `false`.
    /// 3. A contradiction of the class of A, no class or a contradiction of the classes of the two pairs, no class of D,
    ///    or a contradiction of the class of D: `v208` is `true`, `v206` and `v207` are `false`.
    /// 4. Else, with `distance`, the classes of A and of the pair of B become their direction classes.
    ///    `trust_drag_excitations` (0x27f220) is `true` in the port (the object at the system +3280 is null). Thus
    ///    slot 36 (`can_be_merged`) of the classes of A and of the pair of B gives `v208`. With `false`, `a12` becomes
    ///    `true` if one of the two classes or the direction class of the class of A is excited by a dimension
    ///    (`excited_by_dimension`, the state 1 or 2), else `excited_by_dimension` of the direction class of the class
    ///    of the pair of B, and `v206` becomes `true`.
    /// 5. If slot 36 of the classes of the pair of A and of D gives `false`: `v208` is `false`, `v207` is `true`, and
    ///    `a12` is `excited_by_dimension` of one of the two classes.
    ///
    /// The path with `trust_drag_excitations` false (decompiled lines 303 thru 343) is not in the port.
    ///
    /// # Panics
    ///
    /// For types tables that are not complete (a mark of the make), for a class with no direction class where the
    /// original reads one, and for the errors of slot 36.
    fn analyse_diamond_head(&mut self, [a, b, _, d]: [Id<Bond>; 4]) -> Head {
        let pair = |h: Id<Bond>| self.bonds[h].pair.expect("a bond of a d node has a pair");
        let kind_of = |h: Id<Bond>| self.d_nodes[self.bonds[h].d_node].kind.0;
        let distance = kind_of(a) == 0 || kind_of(b) == 0;
        let mut head = Head {
            distance,
            v206: false,
            v207: false,
            v208: true,
            excited: false,
        };
        let g = self.bonds[a].g_node;
        let p = self.partition_of(g);
        let tt = self.active_tt(p);
        let marks = self.type_classes.marks(p, tt);
        if !marks.is_empty() {
            not_ported(
                &format!(
                    "analyse_diamond with types tables that are not complete ({})",
                    marks.join(", ")
                ),
                0x37_8ce0,
            );
        }
        let tc = |h: Id<Bond>| self.bond_type_class(h, tt);
        let (Some(mut c16), c17, mut c18, c203) = (tc(a), tc(pair(a)), tc(pair(b)), tc(d)) else {
            return head;
        };
        let contra = |c: Id<TypeClass>| self.type_classes.class(c).includes_contradiction();
        let rejected = contra(c16)
            || c17.is_none_or(contra)
            || c18.is_none()
            || c203.is_none()
            || c18.is_some_and(contra)
            || c203.is_some_and(contra);
        let (Some(c17), Some(c203)) = (c17, c203) else {
            return head;
        };
        if rejected {
            return head;
        }
        if distance {
            c16 = self.direction_class_in_diamond(c16);
            c18 = Some(self.direction_class_in_diamond(c18.expect("the class of the pair of B")));
        }
        let c18 = c18.expect("the class of the pair of B");
        head.v208 = self.classes_can_be_merged(c16, c18);
        if !head.v208 {
            let excited = self.excited_by_dimension(c16)
                || self.excited_by_dimension(c18)
                || self.excited_by_dimension(self.direction_class_in_diamond(c16))
                || self.excited_by_dimension(self.direction_class_in_diamond(c18));
            head.excited = excited;
            head.v206 = true;
        }
        if !self.classes_can_be_merged(c17, c203) {
            head.excited = self.excited_by_dimension(c17) || self.excited_by_dimension(c203);
            head.v208 = false;
            head.v207 = true;
        }
        head
    }

    /// `DCM2_zero_diamonds::analyse_diamond(A, B, C, D, a5, a6, a7, a8, &type, &a10, stack, &a12)` (0x378ce0) with
    /// `a5` and `a7` the two lines and `a6` and `a8` the start and the end. O(b²) in the bonds of the four nodes, plus
    /// the callees.
    ///
    /// 1. The head: refer to [`Self::analyse_diamond_head`]. The PGM frustum part (`LABEL_9`, decompiled lines 382
    ///    thru 510) needs four geometries with a PGM frustum pointer (geometry +48). The port has no PGM geometry, thus
    ///    the part has no effect.
    /// 2. `v203`: [`Self::marked_not_resolvable`] of one of the four nodes.
    /// 3. The bonds of `a7` (`store_all_active`, from the top) to a node of the identity class of `a5`: refer to
    ///    [`Self::analyse_diamond_bond`]. A rejected bond gives the result `false`.
    /// 4. If `a5` and `a7` are not parallel, not perpendicular, and `v206` is `false`: the angle path
    ///    ([`Self::analyse_diamond_angle`]), then `v211` becomes `v206` and `v206` becomes `v215` (`LABEL_175`).
    ///    Else the type is `DCM_ZD_DEFAULT` and `v211` is `false` (`LABEL_45`).
    /// 5. The steps of `LABEL_46` ([`Self::analyse_diamond_fixed_sets`]) and of `LABEL_52`
    ///    ([`Self::analyse_diamond_tail`]).
    ///
    /// # Panics
    ///
    /// For the panics of the steps.
    pub(crate) fn analyse_diamond(
        &mut self,
        bonds: [Id<Bond>; 4],
        [a5, a6, a7, a8]: [Id<GNode>; 4],
    ) -> DiamondAnalysis {
        let head = self.analyse_diamond_head(bonds);
        let mut analysis = DiamondAnalysis {
            excited: head.excited,
            ..DiamondAnalysis::default()
        };
        let marked = [a5, a6, a7, a8].into_iter().any(|g| self.marked_not_resolvable(g));
        let mut stack = Vec::new();
        self.store_active_bonds(a7, None, &mut stack);
        let class = self.g_nodes[a5].identity_class;
        let mut found: Option<Id<DNode>> = None;
        for &h in stack.iter().rev() {
            let other = self.g_nodes[self.other_node(h)].identity_class;
            if other <= 0 || class != other {
                continue;
            }
            if !self.analyse_diamond_bond(self.bonds[h].d_node, head.distance, &mut found) {
                return analysis;
            }
        }
        let mut st = DiamondState {
            v19: head.distance,
            no_distance: !head.distance,
            v203: marked,
            v206: head.v206,
            v207: head.v207,
            v208: head.v208,
            v45: found,
            excited: head.excited,
            ..DiamondState::default()
        };
        let nodes = [a5, a6, a7, a8];
        if self.g_parallel(a5, a7) || self.perpendicular(a5, a7) || st.v206 {
            st.v211 = false;
            st.inserted = 0;
            st.v48 = ZD_DEFAULT;
        } else {
            self.analyse_diamond_angle(&mut st, nodes);
            st.v211 = st.v206;
            st.v206 = st.v215;
        }
        if self.analyse_diamond_fixed_sets(&mut st, nodes) {
            self.analyse_diamond_tail(&mut st, nodes, &mut analysis);
        }
        analysis.excited = st.excited;
        analysis
    }

    /// One bond of step 3 of [`Self::analyse_diamond`] (decompiled lines 535 thru 584) with its d node `d`. The result
    /// is `false` if the bond rejects the diamond. `found` is the d node `v45`. O(1).
    ///
    /// - A PARALLEL or a PERPENDICULAR: a different type of `found` rejects. Else it becomes `found`.
    /// - An ANGLE with no variable (+128) or the type 9: a `found` rejects. Else it becomes `found`.
    /// - A DISTANCE rejects if `distance` is `false`.
    /// - The other types do nothing.
    ///
    /// # Panics
    ///
    /// For an ANGLE with a variable: the count of slot 309 of the g node of the variable (decompiled line 560).
    fn analyse_diamond_bond(&self, d: Id<DNode>, distance: bool, found: &mut Option<Id<DNode>>) -> bool {
        let kind = self.d_nodes[d].kind.0;
        let angle = ConstraintKind::ANGLE.0;
        let single = match kind {
            k if k > 5 => k == D_TYPE_9,
            4 | 5 => {
                if found.is_some_and(|x| self.d_nodes[x].kind.0 != kind) {
                    return false;
                }
                *found = Some(d);
                return true;
            }
            0 => return distance,
            k if k == angle => {
                if self.dimension_has_variable(d) {
                    not_ported(
                        "slot 309 of the variable of an ANGLE in the bond loop of analyse_diamond",
                        0x37_8ce0,
                    );
                }
                true
            }
            _ => false,
        };
        if !single {
            return true;
        }
        if found.is_some() {
            return false;
        }
        *found = Some(d);
        true
    }

    /// The steps of `analyse_diamond` from `LABEL_46` thru `LABEL_52` (decompiled lines 1296 thru 1615). The result
    /// is `false` for `LABEL_121` (the result `false` of the analysis), else the steps of `LABEL_52` follow. O(b²) in
    /// the bonds of the two lines, plus the callees.
    ///
    /// 1. F5 and F7 (`v209` and `v215`) are the fixed sets of `a5` and `a7` ([`Self::fixed_set_node`]), and the stack
    ///    `v247` becomes empty. An `inserted` that is not 0 gives `v206` and `v19` true and `v212` null.
    /// 2. With F5 and F7: refer to [`Self::two_fixed_lines_of_analysis`].
    /// 3. Without `v19`: two concentric circles with a radius bond, each tangent to one of the two lines (refer to
    ///    [`Self::concentric_tangent_circles`]), give `v19` true and `LABEL_118`. Then with the fixed sets of the two
    ///    lines: `LABEL_118`. With one fixed set F of a line: the first COINCIDENT of the other line to a point with a
    ///    fixed set P, from the first push of the stack (`store_all_active`). If
    ///    [`Self::zero_distance_to_point`] of F and P is `false`, `v206` and `v19` become true, `v212` null, and
    ///    `inserted` 2, and the steps of `LABEL_52` follow.
    /// 4. `LABEL_50`: two parallel lines give `inserted` 1. Then `solve_to_fixed` of the two lines
    ///    ([`Self::lines_solve_to_parallel`]) gives `inserted` 1, and two perpendicular lines give `inserted` 2 with
    ///    `v212` the function `get_angle_path`. Each of the three makes `v206` and `v19` true.
    /// 5. With `v206`: if the angle path has no bond with a variable (`v219`), its stack goes onto the stack `v247`
    ///    from the top, and `LABEL_172` follows. Else `implied_pp_min_dist_static(a6, a8, a5, a7, null)` gives 0:
    ///    `v206` false, `v19` true, and `inserted` 2. Else `LABEL_422`.
    /// 6. Else with the d node `v45` of the bond loop: a PARALLEL gives `v206` and `v19` true and `inserted` 1. An
    ///    ANGLE or a PERPENDICULAR gives `v206` and `v19` true, `inserted` 2, and `v212` the function
    ///    `get_angle_path`. Another type gives `v206` true and `v19` and `v211` false. With no `v45`, `LABEL_422`.
    ///
    /// # Panics
    ///
    /// As [`Self::zero_distance_to_point`], and for the panics of the steps.
    fn analyse_diamond_fixed_sets(&self, st: &mut DiamondState, [a5, a6, a7, a8]: [Id<GNode>; 4]) -> bool {
        st.f5 = self.fixed_set_node(a5, None);
        st.f7 = self.fixed_set_node(a7, None);
        st.stack.clear();
        if st.inserted != 0 {
            st.v206 = true;
            st.v19 = true;
            st.angle_function = false;
            return true;
        }
        if let (Some(f5), Some(f7)) = (st.f5, st.f7) {
            return self.two_fixed_lines_of_analysis(st, [a5, a6, a7, a8], [f5, f7]);
        }
        if !st.v19 {
            if self.concentric_tangent_circles(a5, a7) {
                st.v19 = true;
                st.label_118();
                return true;
            }
            let f5 = self.fixed_set_node(a5, None);
            let f7 = self.fixed_set_node(a7, None);
            if f5.is_some() || f7.is_some() {
                st.v19 = f5.is_some() && f7.is_some();
                if st.v19 {
                    st.label_118();
                    return true;
                }
                let (line, fixed) = match (f5, f7) {
                    (Some(f), _) => (a7, f),
                    (None, f) => (a5, f.expect("one of the two lines has a fixed set")),
                };
                let mut stack = Vec::new();
                self.store_active_bonds_of_kind(line, ConstraintKind::COINCIDENT, None, &mut stack);
                // The original reads the stack from the index 0 (decompiled line 1486), the first push.
                let point = stack.iter().map(|&h| self.other_node(h)).find_map(|g| {
                    (self.geometry(g).kind == GeometryKind::POINT)
                        .then(|| self.fixed_set_node(g, None))
                        .flatten()
                });
                if let Some(point) = point
                    && !self.zero_distance_to_point(fixed, point)
                {
                    st.v206 = true;
                    st.v19 = true;
                    st.angle_function = false;
                    st.inserted = 2;
                    return true;
                }
            }
        }
        st.v19 = self.g_parallel(a5, a7);
        if st.v19 || self.lines_solve_to_parallel(a5, a7) {
            st.v19 = true;
            st.v206 = true;
            st.angle_function = false;
            st.inserted = 1;
            return true;
        }
        st.v19 = self.perpendicular(a5, a7);
        if st.v19 {
            st.v206 = true;
            st.angle_function = true;
            st.inserted = 2;
            return true;
        }
        if st.v206 {
            let v171 = st.v219;
            if !v171 {
                while let Some(h) = st.angle_stack.pop() {
                    st.stack.push(h);
                }
                st.label_172();
                return true;
            }
            if self.implied_pp_min_dist_static(a6, a8, a5, a7, None) == 0 {
                st.v206 = false;
                st.v19 = v171;
                st.angle_function = false;
                st.inserted = 2;
                return true;
            }
            st.label_422();
            return true;
        }
        let Some(v45) = st.v45 else {
            st.label_422();
            return true;
        };
        let kind = self.d_nodes[v45].kind;
        st.v206 = true;
        if kind == ConstraintKind::PARALLEL {
            st.v19 = true;
            st.angle_function = false;
            st.inserted = 1;
        } else {
            let angular = kind == ConstraintKind::ANGLE || kind == ConstraintKind::PERPENDICULAR;
            st.v19 = angular;
            st.angle_function = angular;
            if angular {
                st.inserted = 2;
            } else {
                st.v211 = false;
            }
        }
        true
    }

    /// The two fixed sets F5 and F7 of the two lines in step 2 of [`Self::analyse_diamond_fixed_sets`] (decompiled
    /// lines 1316 thru 1362). The result is `false` for `LABEL_121`. O(1).
    ///
    /// The fixed sets of `a6` and `a8` both, or two parallel lines, give `false`. With `v19`, `LABEL_118`. Else
    /// `DCM2_lines_intersect` of F5 and F7 gives `v206`: parallel sets give `false`. With x the intersection, the
    /// fixed set of `a6` (or else of `a8`) at a distance from x more than the linear resolution gives `false`. Else
    /// `LABEL_172`.
    fn two_fixed_lines_of_analysis(
        &self,
        st: &mut DiamondState,
        [a5, a6, a7, a8]: [Id<GNode>; 4],
        [f5, f7]: [Id<GNode>; 2],
    ) -> bool {
        let f6 = self.fixed_set_node(a6, None);
        let f8 = self.fixed_set_node(a8, None);
        if (f6.is_some() && f8.is_some()) || self.g_parallel(a5, a7) {
            return false;
        }
        if st.v19 {
            st.label_118();
            return true;
        }
        let view = self.bond_globals().view;
        let x = crate::construct::midstar::lines_intersect(&self.bond_geometry(f5), &self.bond_geometry(f7), &view);
        st.v206 = x.is_some();
        let Some(x) = x else {
            return false;
        };
        if let Some(g) = f6.or(f8)
            && (self.bond_geometry(g).value(&view) - x).length() > self.globals.resolutions.linear
        {
            return false;
        }
        st.label_172();
        true
    }

    /// The two calls of `DCM2_g_node_util::solve_to_fixed(g, copy, null, null)` (0x60afb0) of `LABEL_50` with the
    /// copies of the geometries of `a5` and `a7` (`DCM2_copy_geometry`), then `DCM2_geometries_parallel(copy5, copy7,
    /// L, A)`: `A > |d5 × d7|` with the directions of the solved copies (slot 172, normalised). O(b) in the bonds of
    /// the two lines.
    fn lines_solve_to_parallel(&self, a5: Id<GNode>, a7: Id<GNode>) -> bool {
        let Some(c5) = self.solve_line_to_fixed(a5) else {
            return false;
        };
        let Some(c7) = self.solve_line_to_fixed(a7) else {
            return false;
        };
        let view = self.bond_globals().view;
        crate::system::failure::rig::geometries_parallel(&c5, &c7, self.globals.resolutions.angular, &view)
    }

    /// `DCM2_g_node_util::solve_to_fixed(g, copy, null, null)` (0x60afb0) for a line `g`: the copy of the geometry of
    /// `g` (`DCM2_copy_geometry`, identity transforms) made identical to the line that the fixed nodes give to `g`
    /// ([`gm_make_line_identical`]), or `None` for the result `false`. O(b) in the COINCIDENT bonds of `g`, plus
    /// `angle_to_fixed`.
    ///
    /// 1. A fixed line (+140 is 0) that is not dragged directly: the line is the geometry of `g`.
    /// 2. The first COINCIDENT point of `g` from the top with a fixed set F that is not dragged directly: the fixed
    ///    node A of `angle_to_fixed(g)`, not dragged directly and parallel or perpendicular to `g`, gives the
    ///    direction of the line (slot 172 of A, turned by −90°, (y, −x), for a perpendicular A). The line goes
    ///    through the value of F. Else step 3 follows.
    /// 3. The first two COINCIDENT points of `g` from the top with fixed sets F1 and F2 that are not dragged
    ///    directly: the line through F1 with the unit vector from F2 to F1 (`D3U_normalise`) if `|F1 − F2|` is more
    ///    than the linear resolution, else `None`.
    ///
    /// Measured with `gdb` in the CAD model of the seed 1336 (size 30): for a fixed part child, the original reads the
    /// line 7 times in step 1 (the make of the copy).
    ///
    /// # Panics
    ///
    /// For a node that is not a line: the points, the circles, and the ellipses get the fixed set (task G.7).
    pub(super) fn solve_line_to_fixed(&self, g: Id<GNode>) -> Option<BondGeometry<'static>> {
        let own = self
            .bond_geometry(g)
            .detached("DCM2_g_node_util::solve_to_fixed", 0x60_afb0, "G.7");
        let copy = BondGeometry {
            slots: TransformSlots::default(),
            copy: true,
            ..own
        };
        self.solve_line_to_fixed_into(g, copy)
    }

    /// `DCM2_g_node_util::solve_to_fixed(g, geometry, null, null)` (0x60afb0) for a line `g` with the geometry
    /// `copy` of the caller: [`Self::solve_line_to_fixed`] with `copy` in place of the copy of the geometry of `g`.
    /// O(b) in the COINCIDENT bonds of `g`, plus `angle_to_fixed`.
    ///
    /// # Panics
    ///
    /// For a node that is not a line (task G.7).
    pub(crate) fn solve_line_to_fixed_into(
        &self,
        g: Id<GNode>,
        mut copy: BondGeometry<'static>,
    ) -> Option<BondGeometry<'static>> {
        assert!(
            self.geometry(g).kind == GeometryKind::LINE,
            "DCM2_g_node_util::solve_to_fixed (0x60afb0) of a node that is not a line comes with task G.7"
        );
        let view = self.bond_globals().view;
        let own = self
            .bond_geometry(g)
            .detached("DCM2_g_node_util::solve_to_fixed", 0x60_afb0, "G.7");
        let globals = self.bond_globals();
        let mut solved = |line: &BondGeometry<'_>| {
            gm_make_line_identical(&mut copy, line, &globals);
            Some(copy)
        };
        if self.g_nodes[g].fixed.0 == 0 && !self.being_dragged_directly(g, false) {
            return solved(&own);
        }
        let fixed_points = || {
            self.top_first(g, ConstraintKind::COINCIDENT)
                .into_iter()
                .filter_map(|h| {
                    let p = self.other_node(h);
                    if self.geometry(p).kind != GeometryKind::POINT {
                        return None;
                    }
                    self.fixed_set_node(p, None)
                        .filter(|&f| !self.being_dragged_directly(f, false))
                })
        };
        let line = |point, direction| BondGeometry::new(GeometryKind::LINE, GeometryValue::Line { point, direction });
        if let Some(f) = fixed_points().next()
            && let Some(a) = self.angle_to_fixed(g)
            && !self.being_dragged_directly(a, false)
            && (self.g_parallel(a, g) || self.perpendicular(a, g))
        {
            let u = self.bond_geometry(a).direction(&view);
            let u = if self.perpendicular(a, g) {
                Vec2::new(u.y, -u.x)
            } else {
                u
            };
            return solved(&line(self.bond_geometry(f).value(&view), u));
        }
        let mut points = fixed_points();
        let first = points.next()?;
        let second = points.next()?;
        let p1 = self.bond_geometry(first).value(&view);
        let v = p1 - self.bond_geometry(second).value(&view);
        if v.length() > self.globals.resolutions.linear {
            solved(&line(p1, v.normalised()))
        } else {
            None
        }
    }

    /// The TANGENT test of step 2 of [`Self::analyse_diamond_fixed_sets`] (decompiled lines 1365 thru 1432): a circle
    /// (the type 2 or 12) with a radius bond (the list +176 with a count, its +16) at a TANGENT of `a5`, and a circle
    /// with a radius bond and another identity class at a TANGENT of `a7`, that are concentric (+152). Each stack is
    /// read from the top. O(b²) in the TANGENT bonds of the two lines.
    fn concentric_tangent_circles(&self, a5: Id<GNode>, a7: Id<GNode>) -> bool {
        let tangent = ConstraintKind::TANGENT;
        let (mut s5, mut s7) = (Vec::new(), Vec::new());
        self.store_active_bonds_of_kind(a5, tangent, None, &mut s5);
        if s5.is_empty() {
            return false;
        }
        self.store_active_bonds_of_kind(a7, tangent, None, &mut s7);
        if s7.is_empty() {
            return false;
        }
        let radial = |g: Id<GNode>| {
            let node = &self.g_nodes[g];
            matches!(self.geometry(g).kind.0, 2 | 12)
                && node.radius_bonds.is_some()
                && node.radius_bond_counts.0[0] != 0
        };
        s5.iter()
            .rev()
            .map(|&h| self.other_node(h))
            .filter(|&g| radial(g))
            .any(|c5| {
                s7.iter().rev().map(|&h| self.other_node(h)).any(|c7| {
                    let class = self.g_nodes[c7].identity_class;
                    (class <= 0 || class != self.g_nodes[c5].identity_class) && radial(c7) && self.concentric(c5, c7)
                })
            })
    }

    /// `LABEL_52` and the end of `analyse_diamond` (decompiled lines 1616 thru 1752). O(b²) in the bonds of the start
    /// and the end, plus the callees.
    ///
    /// 1. A start that is a circle (the type 2 or 12) with no same singular tangent points
    ///    (`circles_and_lines_have_same_singular_tangent_points`) gives `LABEL_60`: the type `DCM_ZD_POINTS` and no
    ///    implied function.
    /// 2. Else with the fixed sets of the start and of the end: concentric (+152) ends give the result `false`. Else
    ///    refer to [`Self::fixed_ends_permit_points`]: `true` gives `LABEL_60`, `false` the result `false`.
    /// 3. Else `points_tan_and_coi_to_circle` of the start and the end, and of the end and the start
    ///    ([`Self::points_tan_and_coi_to_circle`]): `true` gives `LABEL_60`.
    /// 4. Else `implied_pp_min_dist_static(a6, a8, a5, a7, null)`: a result that is not 0 gives the type
    ///    `DCM_ZD_POINTS`, the implied function, and the same singular tangent points for the result 2. The result 0
    ///    gives the type `DCM_ZD_POINTS` with `v207`, else `v19` becomes `v211`.
    /// 5. With `v19`: `inserted` equal to the type rejects the diamond. Before, with `v206` and no same singular
    ///    tangent points, the function of `v212` and the implied function push onto the stack `v247`, its bonds go onto
    ///    `a11` from the top, and `a10` becomes `true` (with `v208`, only if `a11` is not empty). Else, with `v203`,
    ///    the result is `false`, and the type is `(inserted != 1) + 1`.
    /// 6. Without `v19`: `v203` rejects the diamond. Else the type is `(inserted != 1) + 1` for an `inserted` that is
    ///    not 0, and `(type != 2) + 1` for a type that is not 0.
    /// 7. The result is `true` if `inconsistent_effectively_fixed` (0x5e59d0) of `a5`, `a6`, `a7`, and `a8` is `false`
    ///    (decompiled lines 1746 thru 1752).
    ///
    /// # Panics
    ///
    /// For a start that is a circle, and for the panics of the callees.
    fn analyse_diamond_tail(
        &self,
        st: &mut DiamondState,
        [a5, a6, a7, a8]: [Id<GNode>; 4],
        analysis: &mut DiamondAnalysis,
    ) {
        let f6 = self.fixed_set_node(a6, None);
        let f8 = self.fixed_set_node(a8, None);
        let mut implied = false;
        let mut same_points = false;
        let circle = matches!(self.geometry(a6).kind.0, 2 | 12);
        let label_60 = if circle && !self.circles_and_lines_have_same_singular_tangent_points(a6, a8, a5, a7) {
            true
        } else if let (Some(f6), Some(f8)) = (f6, f8) {
            if self.concentric(a6, a8) || !self.fixed_ends_permit_points(st, f6, f8) {
                return;
            }
            true
        } else if self.points_tan_and_coi_to_circle(a6, a8) || self.points_tan_and_coi_to_circle(a8, a6) {
            true
        } else {
            let v79 = self.implied_pp_min_dist_static(a6, a8, a5, a7, None);
            if v79 != 0 {
                implied = true;
                st.v48 = ZD_POINTS;
                same_points = v79 == 2;
            } else if st.v207 {
                st.v48 = ZD_POINTS;
            } else {
                st.v19 = st.v211;
            }
            false
        };
        if label_60 {
            st.v48 = ZD_POINTS;
        }
        if st.v19 {
            if st.inserted == st.v48 {
                let v88 = st.v206 && !same_points;
                if v88 {
                    if st.angle_function {
                        let _ = self.get_angle_path(a5, a7, &mut st.stack, None);
                    }
                    if implied {
                        let _ = self.implied_pp_min_dist_static(a6, a8, a5, a7, Some(&mut st.stack));
                    }
                    while let Some(h) = st.stack.pop() {
                        analysis.path.push(h);
                    }
                    analysis.over_defined = if st.v208 { !analysis.path.is_empty() } else { v88 };
                }
                return;
            }
            if st.v203 {
                return;
            }
            st.v48 = i32::from(st.inserted != 1) + 1;
        } else {
            if st.v203 {
                return;
            }
            if st.inserted != 0 {
                st.v48 = i32::from(st.inserted != 1) + 1;
            } else if st.v48 != 0 {
                st.v48 = i32::from(st.v48 != ZD_POINTS) + 1;
            }
        }
        analysis.kind = st.v48;
        analysis.result = ![a5, a6, a7, a8]
            .into_iter()
            .any(|g| self.inconsistent_effectively_fixed(g));
    }

    /// The value reads of step 2 of [`Self::analyse_diamond_tail`] (decompiled lines 1635 thru 1670) for the fixed
    /// sets `f6` of the start and `f8` of the end: `true` for `LABEL_60`, `false` for the result `false`. O(1).
    ///
    /// u is the unit vector from the value of `f8` to the value of `f6` (slot 169, `D3U_normalise`). A fixed set F5
    /// of `a5` with `|u × d|` more than the angular resolution A (d the direction of F5, slot 172; `comisd` with `ja`)
    /// gives `false`. Else with no fixed set F7 of `a7` the result is `true`, and else the same test with F7 decides.
    fn fixed_ends_permit_points(&self, st: &DiamondState, f6: Id<GNode>, f8: Id<GNode>) -> bool {
        let view = self.bond_globals().view;
        let angular = self.globals.resolutions.angular;
        let q = self.bond_geometry(f8).value(&view);
        let p = self.bond_geometry(f6).value(&view);
        let u = (p - q).normalised();
        let across = |f: Id<GNode>| u.cross(self.bond_geometry(f).direction(&view)).abs() > angular;
        if st.f5.is_some_and(across) {
            return false;
        }
        st.f7.is_none_or(|f7| !across(f7))
    }

    /// `circles_and_lines_have_same_singular_tangent_points(a1, a2, a3, a4)` (0x366050, static).
    ///
    /// # Panics
    ///
    /// At the entry: the function comes with task G.7.
    fn circles_and_lines_have_same_singular_tangent_points(
        &self,
        a1: Id<GNode>,
        a2: Id<GNode>,
        a3: Id<GNode>,
        a4: Id<GNode>,
    ) -> bool {
        let _ = (a1, a2, a3, a4);
        not_ported(
            "circles_and_lines_have_same_singular_tangent_points in analyse_diamond",
            0x36_6050,
        )
    }

    /// `points_tan_and_coi_to_circle(a1, a2)` (0x368670, static): `false` if `a1` or `a2` is not a point. Else each
    /// COINCIDENT of `a1` to a line, and each TANGENT of that line to a circle C (the type 2 or 12), both from the top
    /// of the stack: a C with a radius that can not be zero ([`Self::implied_non_zero_radius`]) and a concentric point
    /// (`concentric_point(false)`) in the identity class of `a2` (more than 0) gives `true`. O(b²) in the bonds, plus
    /// the radius tests.
    fn points_tan_and_coi_to_circle(&self, a1: Id<GNode>, a2: Id<GNode>) -> bool {
        let point = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::POINT;
        if !point(a1) || !point(a2) {
            return false;
        }
        let class = self.g_nodes[a2].identity_class;
        let mut coincident = Vec::new();
        self.store_active_bonds_of_kind(a1, ConstraintKind::COINCIDENT, None, &mut coincident);
        for &h in coincident.iter().rev() {
            let line = self.other_node(h);
            if self.geometry(line).kind != GeometryKind::LINE {
                continue;
            }
            let mut tangent = Vec::new();
            self.store_active_bonds_of_kind(line, ConstraintKind::TANGENT, None, &mut tangent);
            for &t in tangent.iter().rev() {
                let circle = self.other_node(t);
                if !matches!(self.geometry(circle).kind.0, 2 | 12) || !self.implied_non_zero_radius(circle) {
                    continue;
                }
                let centre = self.concentric_point(circle, false);
                if centre.is_some_and(|c| {
                    let k = self.g_nodes[c].identity_class;
                    k > 0 && k == class
                }) {
                    return true;
                }
            }
        }
        false
    }

    /// `marked_not_resolvable(g)` (0x3635d0, static): `g` or one of its identicals (`stack_identicals`, through the
    /// active identity bonds) has the internal status 2 (`DCM2_s_node::status`). O(n + b) in the identicals.
    fn marked_not_resolvable(&self, g: Id<GNode>) -> bool {
        let mut identicals = std::collections::HashSet::new();
        self.flag_active_identicals(g, &mut identicals);
        identicals.into_iter().any(|x| self.s_status(x) == 2)
    }

    /// `on_fixed(h)` (0x362bd0, static): `true` if the two ends of `h` are fixed (+140 is 0), else slot 262
    /// (`internal_to_set`) of the d node of `h`. O(1).
    fn on_fixed(&self, h: Id<Bond>) -> bool {
        let fixed = |g: Id<GNode>| self.g_nodes[g].fixed.0 == 0;
        if fixed(self.bonds[h].g_node) && fixed(self.other_node(h)) {
            return true;
        }
        self.internal_to_set(self.bonds[h].d_node)
    }

    /// `requires_move(a1, a2)` (0x3665f0, static), not the function of the same name at 0xa269b0. O(1).
    ///
    /// The result is 0 if the other node of `a1` is not a point, if the node of `a1` is not a fixed line (+140 is 0),
    /// or if the other node of `a2` is not fixed. Else, with p1 the value (slot 50 with `true`) of the other node of
    /// `a1`, p2 the value of the node of `a2`, and L the linear resolution:
    ///
    /// - |p1 − p2| more than L gives 0 (`comisd` with `ja`, thus a NaN continues).
    /// - Else d1 is the distance of p1 from the line, and d2 the distance of p2 from the other node of `a2`
    ///   (`DCM2_gm_distance_to_point`). L more than |d1| and L more than |d2| gives 2 (`jbe`, then `ucomisd` with
    ///   `cmova`: a NaN gives 1). Else the result is 1.
    ///
    /// # Panics
    ///
    /// For a geometry whose distance the port does not have (for example an ellipse): task G.7.
    fn diamond_requires_move(&self, a1: Id<Bond>, a2: Id<Bond>) -> i32 {
        let point = self.other_node(a1);
        let line = self.bonds[a1].g_node;
        let fixed = |g: Id<GNode>| self.g_nodes[g].fixed.0 == 0;
        let far = self.other_node(a2);
        if self.geometry(point).kind != GeometryKind::POINT
            || self.geometry(line).kind != GeometryKind::LINE
            || !fixed(line)
            || !fixed(far)
        {
            return 0;
        }
        let view = self.bond_globals().view;
        let linear = self.globals.resolutions.linear;
        let p1 = self.bond_geometry(point).value(&view);
        let p2 = self.bond_geometry(self.bonds[a2].g_node).value(&view);
        if (p1 - p2).length() > linear {
            return 0;
        }
        let distance = |p: Vec2, g: Id<GNode>| {
            crate::construct::identical::distance_to_point(p, &self.bond_geometry(g), &view).unwrap_or_else(|| {
                not_ported(
                    &format!(
                        "DCM2_gm_distance_to_point (0x5c2ec0) of the geometry type {} in requires_move",
                        self.geometry(g).kind.0
                    ),
                    0x36_65f0,
                )
            })
        };
        let (d1, d2) = (distance(p1, line), distance(p2, far));
        if linear > d1.abs() && linear > d2.abs() { 2 } else { 1 }
    }

    /// `DCM2_zero_diamonds::distanced_lines(a1, a2)` (0x368f00): `true` if `a2` is possibly fixed or distanced
    /// ([`Self::possibly_fixed_or_distanced`], the flags +48 and +1128) and [`Self::distanced_via_coi_point`] of `a1`
    /// and `a2` is `true`, or if the same holds with `a1` and `a2` in the other order. O(b²).
    fn distanced_lines(&self, zd: &mut ZeroDiamonds, a1: Id<GNode>, a2: Id<GNode>) -> bool {
        (self.possibly_fixed_or_distanced(zd, a2) && self.distanced_via_coi_point(a1, a2))
            || (self.possibly_fixed_or_distanced(zd, a1) && self.distanced_via_coi_point(a2, a1))
    }

    /// `distanced_via_coi_point(a1, a2)` (0x362cd0, static): `false` if the parallel class (+148) of `a2` is 0. Else
    /// for each COINCIDENT of `a1` to a point P (from the top), and each COINCIDENT of P to a line L of the parallel
    /// class of `a2` that is not identical to `a1` or `a2` (from the top), [`Self::distanced_from`] of L and `a2`
    /// with an empty stack. A result `true` with at least one DISTANCE on the stack gives `true`. O(b²) in the bonds
    /// of the points, plus the callee.
    fn distanced_via_coi_point(&self, a1: Id<GNode>, a2: Id<GNode>) -> bool {
        let class = self.g_nodes[a2].classes[0];
        if class == 0 {
            return false;
        }
        let coincident = ConstraintKind::COINCIDENT;
        let mut points = Vec::new();
        self.store_active_bonds_of_kind(a1, coincident, None, &mut points);
        for &h in points.iter().rev() {
            let point = self.other_node(h);
            if self.geometry(point).kind != GeometryKind::POINT {
                continue;
            }
            let mut lines = Vec::new();
            self.store_active_bonds_of_kind(point, coincident, None, &mut lines);
            for &k in lines.iter().rev() {
                let line = self.other_node(k);
                let c = self.g_nodes[line].identity_class;
                let identical = c > 0 && (c == self.g_nodes[a1].identity_class || c == self.g_nodes[a2].identity_class);
                if self.geometry(line).kind != GeometryKind::LINE || identical || self.g_nodes[line].classes[0] != class
                {
                    continue;
                }
                let mut distances = Vec::new();
                if self.distanced_from(line, a2, Some(&mut distances)) && !distances.is_empty() {
                    return true;
                }
            }
        }
        false
    }

    /// `DCM2_g_node::distanced_from(a1, stack)` (0x5e8a80) of the line `this`: `true` if a walk from `this` along
    /// the active DISTANCE and COINCIDENT bonds gets to `a1`, with lines as the only middle nodes. A node that is
    /// not a line gives `false`. O(n + b) in the lines of the walk.
    ///
    /// The walk is depth first, in the sequence of the bond list of each line (the active bonds from the head). A
    /// line gets a flag when the walk goes into it, and a bond to a flagged node does nothing. The d node of each
    /// DISTANCE that the walk crosses goes onto `stack` before the walk examines its other node. The original does
    /// not remove a d node from the stack when a branch of the walk fails. The inner walk is the static part
    /// `distanced_from(a1, stack, flag, nodes)` (0x5e1060).
    pub(crate) fn distanced_from(
        &self,
        this: Id<GNode>,
        a1: Id<GNode>,
        mut stack: Option<&mut Vec<Id<DNode>>>,
    ) -> bool {
        if self.geometry(this).kind != GeometryKind::LINE {
            return false;
        }
        let mut flagged = HashSet::new();
        self.distanced_from_walk(this, a1, &mut stack, &mut flagged)
    }

    /// One line `g` of the walk of [`Self::distanced_from`] (0x5e1060): flag `g`, then each active bond of `g` from
    /// the head. O(n + b) in the lines that the walk can get to.
    fn distanced_from_walk(
        &self,
        g: Id<GNode>,
        a1: Id<GNode>,
        stack: &mut Option<&mut Vec<Id<DNode>>>,
        flagged: &mut HashSet<Id<GNode>>,
    ) -> bool {
        flagged.insert(g);
        for h in self.active_bonds(g) {
            let other = self.other_node(h);
            if flagged.contains(&other) {
                continue;
            }
            let d = self.bonds[h].d_node;
            let kind = self.d_nodes[d].kind;
            if kind == ConstraintKind::DISTANCE {
                if let Some(stack) = stack.as_deref_mut() {
                    stack.push(d);
                }
            } else if kind != ConstraintKind::COINCIDENT {
                continue;
            }
            if other == a1 {
                return true;
            }
            if self.geometry(other).kind == GeometryKind::LINE && self.distanced_from_walk(other, a1, stack, flagged) {
                return true;
            }
        }
        false
    }

    /// `DCM2_zero_diamonds::analyse_ambiguous(a1, a2, a3, a4, &type)` (0x369560) with the lines `a1` and `a3` and the
    /// points `a2` and `a4`: the answer of the application and the type of `analyse_ambiguous_by_dcm` (the output
    /// `type`). O(n + b) in the identicals, plus the callees.
    ///
    /// 1. `get_application_gnode` ([`Self::application_g_node`]) of `a1`, `a3`, `a2`, and `a4`, in this sequence. If
    ///    one of the four finds no node, the type is `analyse_ambiguous_by_dcm` of the four nodes, and the answer is 0
    ///    (`DCM_ZD_DEFAULT`) with no callback.
    /// 2. Else the type is `analyse_ambiguous_by_dcm` of the four application nodes A1, A2, A3, and A4. The answer is
    ///    `DCM2_frustum_wrapper::resolve_zero_diamond` (0x55d8e0) of the geometries of A1, A3, A2, and A4 (the two lines
    ///    first) with the type. The port has no PGM frustum (geometry +48), thus the wrapper calls the application
    ///    frustum (`DCM_resolve_zero_diamond`) only if the four geometries have an application pointer (+40), and else
    ///    gives 0.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::analyse_ambiguous_by_dcm`].
    fn analyse_ambiguous(&mut self, a1: Id<GNode>, a2: Id<GNode>, a3: Id<GNode>, a4: Id<GNode>) -> (i32, i32) {
        let found = (|| {
            Some([
                self.application_g_node(a1)?,
                self.application_g_node(a3)?,
                self.application_g_node(a2)?,
                self.application_g_node(a4)?,
            ])
        })();
        let Some([l1, l2, p1, p2]) = found else {
            return (ZD_DEFAULT, self.analyse_ambiguous_by_dcm(a1, a2, a3, a4));
        };
        let by_dcm = self.analyse_ambiguous_by_dcm(l1, p1, l2, p2);
        let apps = [l1, l2, p1, p2].map(|g| self.geometry(g).app);
        if apps.iter().any(|a| a.is_null()) {
            return (ZD_DEFAULT, by_dcm);
        }
        let answer = self.app.resolve_zero_diamond(
            apps[0],
            apps[1],
            apps[2],
            apps[3],
            dcm_types::ffi::DCM_diamond_type(by_dcm),
        );
        (answer.0, by_dcm)
    }

    /// `DCM2_g_node_util::get_application_gnode(g, &out)` (0x606de0): of the identicals of `g`, the application node
    /// with the smallest creation number that is not 0, or `None`. O(n + b) in the identicals.
    ///
    /// 1. The identicals of `g` without the system identity d nodes ([`Self::identicals_for_application`] with `true`,
    ///    `DCM2_g_node::stack_identicals(stack, null, true)`), from the top of the stack. A node counts if slot 57
    ///    (`non_application_node`, [`Self::non_application_node`]) is `false`. A non-application node counts only for a
    ///    geometry with the PGM frustum bit (+32 bit 1), which the port does not have. Of the nodes that count, the
    ///    node with the smallest creation number (slot 22) that is not 0 is the result. With equal numbers, the first
    ///    node from the top stays.
    /// 2. With no result, the same with all the identity d nodes (`stack_identicals(stack, null, false)`).
    ///
    /// # Panics
    ///
    /// For a node that counts and whose creation number needs slot 310 (a geometry with a type bit of 0xA703800).
    fn application_g_node(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        [true, false].into_iter().find_map(|no_system| {
            let mut best: Option<(i32, Id<GNode>)> = None;
            for &x in self.identicals_for_application(g, no_system).iter().rev() {
                if self.non_application_node(x) {
                    continue;
                }
                let number = self
                    .creation_number(x)
                    .unwrap_or_else(|e| panic!("get_application_gnode (0x606de0) stops at {e}"));
                if number != 0 && best.is_none_or(|(b, _)| number < b) {
                    best = Some((number, x));
                }
            }
            best.map(|(_, x)| x)
        })
    }

    /// `DCM2_g_node::stack_identicals(stack, null, a3)` (0x5fc540, with `DCM2_g_node_util::stack_identicals`,
    /// 0x606310): `g`, then in depth first sequence each node that an identity d node (bit 0 of +296) of an active
    /// bond connects. With `no_system` (`a3`), a system d node (slot 129, [`Self::d_system`]) does not connect. The
    /// result is the stack in its push sequence: `g` is at the bottom. O(n + b) in the identicals.
    fn identicals_for_application(&self, g: Id<GNode>, no_system: bool) -> Vec<Id<GNode>> {
        fn walk<F: Application>(
            s: &System<F>,
            g: Id<GNode>,
            no_system: bool,
            stack: &mut Vec<Id<GNode>>,
            flagged: &mut std::collections::HashSet<Id<GNode>>,
        ) {
            stack.push(g);
            flagged.insert(g);
            for h in s.active_bonds(g) {
                let d = s.bonds[h].d_node;
                if s.d_nodes[d].flags & D_IDENTITY == 0 || (no_system && s.d_system(d)) {
                    continue;
                }
                let other = s.other_node(h);
                if !flagged.contains(&other) {
                    walk(s, other, no_system, stack, flagged);
                }
            }
        }
        let mut stack = Vec::new();
        walk(self, g, no_system, &mut stack, &mut std::collections::HashSet::new());
        stack
    }

    /// Slot 57 of a g node: `non_application_node()`. O(1).
    ///
    /// The base form `DCM2_g_node::non_application_node` (0x5e4680) is `true` for a split child (slot 2 of the split
    /// data +112 gives the `DCM2_split_child_data`), else `!external` of the geometry (slot 7, 0x2741c0: bit 0 or bit 3
    /// of +32). The port writes only bit 0 of +32 (`!internal`), thus the base form is `internal`. The angular, set,
    /// symmetric pair, equal size, and numeric nodes of the port have their own slot 57, which gives `true` (0x35c7c0,
    /// 0x911330, 0xae24d0, 0x47f770).
    pub(crate) fn non_application_node(&self, g: Id<GNode>) -> bool {
        let node = &self.g_nodes[g];
        self.split_parent(g).is_some()
            || node.angular.is_some()
            || node.set.is_some()
            || node.symmetric_pair.is_some()
            || node.equal_size.is_some()
            || node.subdiagram.is_some()
            || self.geometry(g).internal
    }

    /// `DCM2_zero_diamonds::analyse_ambiguous_by_dcm(a1, a2, a3, a4)` (0x3691b0) with the lines `a1` and `a3` and the
    /// points (or circles) `a2` and `a4`: the type that the library proposes, `DCM_ZD_LINES` (1) or `DCM_ZD_POINTS`
    /// (2). O(b) in the SYMMETRY bonds of `a2` and `a4`.
    ///
    /// The reads use the view of the partition (`bond_globals`). L is the linear resolution (manager globals +88).
    ///
    /// 1. `DCM2_temp_move_transforms::apply_to(a1, a3, a2, a4)` (0x6ff650, [`Self::temp_move_apply_to`]) acts only
    ///    with the last command 4 or 7. The inline constructor writes 1 into the byte +1088 (the decompiled line 38),
    ///    thus each node of a move and evaluate loses its move transform for the reads (slot 241), and the destructor
    ///    gives it back after the step 4.
    /// 2. v = slot 169 of `a2` minus slot 169 of `a4` (the values, `a4` first). If `L > |v|` (`comisd` with `jbe` at
    ///    0x3692f4) and `DCM2_distance_between_lines(a1, a3, &d)` ([`Self::distance_between_lines`]) is `false` or
    ///    `|d| > L` (`ja` at 0x36932d), the type is 2.
    /// 3. With a SYMMETRIC count (global data +52) that is not 0 and one of `a2` and `a4` a point: the SYMMETRY bonds
    ///    of `a2` (`store_all_active(40)`) with `check_symmetry` ([`Self::check_symmetry`]) of `a1` and `a4`, then of
    ///    `a3` and `a4`. Else the SYMMETRY bonds of `a4` with `a1` and `a2`, then `a3` and `a2`. A `true` gives the
    ///    type 1.
    /// 4. Else d1 and d3 are slot 52 (`line_direction(true, true)`) of `a1` and `a3` (`a3` first). The type is 2 if
    ///    `|d1 · d3| < 1/√2` (`comisd` with `jbe` at 0x369504), and 1 if not.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::temp_move_apply_to`] and of [`Self::check_symmetry`].
    fn analyse_ambiguous_by_dcm(&mut self, a1: Id<GNode>, a2: Id<GNode>, a3: Id<GNode>, a4: Id<GNode>) -> i32 {
        let mut temp = TempMoveTransforms::reapplying();
        self.temp_move_apply_to(&mut temp, [Some(a1), Some(a3), Some(a2), Some(a4)]);
        let kind = self.ambiguous_by_dcm_reads(a1, a2, a3, a4);
        self.temp_move_release(temp);
        kind
    }

    /// The steps 2 thru 4 of [`Self::analyse_ambiguous_by_dcm`] (0x3691b0): the reads between `apply_to` and the
    /// destructor. O(b) in the SYMMETRY bonds of `a2` and `a4`.
    fn ambiguous_by_dcm_reads(&self, a1: Id<GNode>, a2: Id<GNode>, a3: Id<GNode>, a4: Id<GNode>) -> i32 {
        let p = self.partition_of(a1);
        let view = self.bond_globals().view;
        let linear = self.globals.resolutions.linear;
        let q = self.bond_geometry(a4).value(&view);
        let v = self.bond_geometry(a2).value(&view) - q;
        if !crate::branch::jbe(linear, v.length()) {
            let distance = self.distance_between_lines(a1, a3);
            if distance.is_none_or(|d| !crate::branch::jbe(d, linear)) {
                return ZD_POINTS;
            }
        }
        let point = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::POINT;
        if self.partitions[p].global_data.symmetric != 0 && (point(a2) || point(a4)) {
            let symmetry = |g: Id<GNode>| {
                let mut stack = Vec::new();
                self.store_active_bonds_of_kind(g, ConstraintKind::SYMMETRY, None, &mut stack);
                stack
            };
            let s2 = symmetry(a2);
            if self.check_symmetry(&s2, a1, a4) || self.check_symmetry(&s2, a3, a4) {
                return ZD_LINES;
            }
            let s4 = symmetry(a4);
            if self.check_symmetry(&s4, a1, a2) || self.check_symmetry(&s4, a3, a2) {
                return ZD_LINES;
            }
        }
        let d3 = self.bond_geometry(a3).line_direction(&view, true, true);
        let d1 = self.bond_geometry(a1).line_direction(&view, true, true);
        if crate::branch::jbe(std::f64::consts::FRAC_1_SQRT_2, d1.dot(d3).abs()) {
            ZD_LINES
        } else {
            ZD_POINTS
        }
    }

    /// `DCM2_distance_between_lines(a1, a2, &d)` (0x5c01e0): the distance of two parallel lines, or `None` for the
    /// result `false` (`d` 0.0). O(1).
    ///
    /// The two geometries are lines, and the angular resolution A (manager globals +96) is more than `|d1 × d2|`
    /// (slot 172, `a2` first; `comisd` with `jbe` at 0x5c028a). Then b = slot 51 of `a1` minus slot 51 of `a2`, and m
    /// = 0.5 · (d1 + d2) with slot 52 (`line_direction(true, true)`). If `A > |m|` (`jbe` at 0x5c038b), m becomes
    /// 0.5 · (d1 − d2). The result is `|b × m|`. Each pair of reads has `a2` first.
    pub(crate) fn distance_between_lines(&self, a1: Id<GNode>, a2: Id<GNode>) -> Option<f64> {
        let line = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::LINE;
        if !line(a1) || !line(a2) {
            return None;
        }
        let view = self.bond_globals().view;
        let angular = self.globals.resolutions.angular;
        let (g1, g2) = (self.bond_geometry(a1), self.bond_geometry(a2));
        let u2 = g2.direction(&view);
        let u1 = g1.direction(&view);
        if crate::branch::jbe(angular, u1.cross(u2).abs()) {
            return None;
        }
        let q = g2.line_base_point(&view);
        let b = g1.line_base_point(&view) - q;
        let d2 = g2.line_direction(&view, true, true);
        let d1 = g1.line_direction(&view, true, true);
        let mut m = (d1 + d2) * 0.5;
        if !crate::branch::jbe(angular, m.length()) {
            let d2 = g2.line_direction(&view, true, true);
            let d1 = g1.line_direction(&view, true, true);
            m = (d1 - d2) * 0.5;
        }
        Some(b.cross(m).abs())
    }

    /// `check_symmetry(stack, a2, a3)` (0x366b70, static): `true` if a SYMMETRY bond of the stack (from the top) has
    /// a star partner P that is coincident to `a2` (`coincident_to`), with an axis (`star_third_node`) that is
    /// perpendicular to `a2`, and with `a3` and P on the same side of the axis. O(s·b) in the bonds.
    ///
    /// The side test: with the axis base point b (slot 51) and the axis direction u (slot 52, `(true, true)`), the
    /// product `((P − b) × u) · ((a3 − b) × u)` is more than 0.0 (`comisd` with `jbe` at 0x366d3d). The values of
    /// `a3` and P are slot 50 (the point value), `a3` first.
    ///
    /// # Panics
    ///
    /// For a value of slot 50 of a geometry that is not a point.
    fn check_symmetry(&self, stack: &[Id<Bond>], a2: Id<GNode>, a3: Id<GNode>) -> bool {
        let view = self.bond_globals().view;
        let point_value = |g: Id<GNode>| {
            assert!(
                self.geometry(g).kind == GeometryKind::POINT,
                "slot 50 of a geometry that is not a point in check_symmetry (0x366b70) comes with task G.7"
            );
            self.bond_geometry(g).value(&view)
        };
        stack.iter().rev().any(|&h| {
            let Some(star) = self.symmetry_star_of_d(self.bonds[h].d_node) else {
                return false;
            };
            let Some(partner) = self.star_partner_of(star, self.bonds[h].g_node) else {
                return false;
            };
            if !self.coincident_to(partner, a2) {
                return false;
            }
            let axis = self.star_third_node(star);
            if !self.perpendicular(axis, a2) {
                return false;
            }
            let e = point_value(a3);
            let q = point_value(partner);
            let axis = self.bond_geometry(axis);
            let b = axis.line_base_point(&view);
            let u = axis.line_direction(&view, true, true);
            let first = (e - b).cross(u);
            let second = (q - b).cross(u);
            !crate::branch::jbe(second * first, 0.0)
        })
    }
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::view::ApplyState;
    use crate::system::System;
    use crate::system::nodes::{Bond, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// The zero diamond of the generated model of the seed 3638: the points 1 and 2 are each on the two lines 3 and 4,
    /// which are not parallel. Each node has its own identity class. The apply state is 1, the state of a new
    /// partition of the original (`set_apply_transforms(1)` of the partition constructor).
    fn points() -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.globals.apply_state = ApplyState(1);
        let shapes = [
            Shape::Point([0.3, 0.7]),
            Shape::Point([0.24, 1.21]),
            Shape::Line([0.3, 0.7], [-0.06, 0.49]),
            Shape::Line([0.42, 0.67], [-0.04, 2.75]),
        ];
        for (a, shape) in (1..).zip(shapes) {
            s.app.shapes.insert(a, shape);
        }
        let g: Vec<_> = (1..=4).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        for (a, x, y) in [(10, g[0], g[2]), (11, g[1], g[2]), (12, g[0], g[3]), (13, g[1], g[3])] {
            s.app.dimensions.insert(a, (DType::Coincident, 0.0));
            let d = s.add_d(AppPtr::from_addr(a), x, y).expect("a constraint");
            s.activate(d);
        }
        for (&x, class) in g.iter().zip([1, 2, 3, 4]) {
            s.g_nodes[x].identity_class = class;
        }
        (s, g)
    }

    #[test]
    fn a_line_with_no_identical_line_is_the_directly_constrained_line() {
        let (s, g) = points();
        assert_eq!(s.find_directly_constrained_line(g[2], g[3], g[0], g[1]), g[2]);
        assert_eq!(s.find_directly_constrained_line(g[3], g[2], g[0], g[1]), g[3]);
    }

    #[test]
    fn the_search_finds_one_diamond_of_two_points() {
        let (s, g) = points();
        let zd = s.find_zero_diamonds(&g);
        assert_eq!(zd.stacks.iter().map(Vec::len).collect::<Vec<_>>(), [1, 1, 1, 1]);
    }

    #[test]
    fn two_lines_that_are_not_parallel_go_thru_the_angle_path_and_the_distance_checker() {
        let (mut s, g) = points();
        s.g_nodes[g[2]].classes[0] = 3;
        s.g_nodes[g[3]].classes[0] = 4;
        let (bonds, nodes) = diamond(&s, &g);
        let analysis = s.analyse_diamond(bonds, nodes);
        assert!(analysis.result);
        assert_eq!(analysis.kind, 0);
        assert!(!analysis.over_defined && analysis.path.is_empty());
    }

    #[test]
    fn an_over_defined_diamond_makes_its_nodes_and_its_path_not_resolvable() {
        use crate::model::status::NodeStatus;
        let (mut s, g) = points();
        let (bonds, nodes) = diamond(&s, &g);
        let main = s.main;
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        let path = [bonds[0]];
        s.mark_over_defined_diamond(main, bonds, nodes, &path);
        let status = NodeStatus::NotResolvable as i32;
        for x in nodes {
            assert_eq!(s.g_nodes[x].s_status[k], status);
        }
        for h in bonds {
            assert_eq!(s.d_nodes[s.bonds[h].d_node].s_status[k], status);
        }
        let other = s.other_node(bonds[0]);
        assert_eq!(s.g_nodes[other].s_status[k], status, "the pair of a bond of the path");
    }

    /// The four bonds and the four nodes of the one diamond of the model [`points`], as the impose gives them to
    /// `analyse_diamond`: the lines M1 and M2, the start S, and the end E.
    fn diamond(s: &System<TestApp>, g: &[Id<GNode>]) -> ([Id<Bond>; 4], [Id<GNode>; 4]) {
        let zd = s.find_zero_diamonds(g);
        let bonds = [0, 1, 2, 3].map(|j| zd.stacks[j][0]);
        let m1 = s.bonds[bonds[0]].g_node;
        let start = s.other_node(bonds[0]);
        let m2 = s.other_node(bonds[1]);
        let end = s.bonds[bonds[3]].g_node;
        (bonds, [m1, start, m2, end])
    }

    #[test]
    fn the_angle_path_ends_at_a_line_parallel_to_the_other_line() {
        let (mut s, g) = points();
        s.app.shapes.insert(5, Shape::Line([0.0, 0.0], [1.0, 1.0]));
        let l5 = s.add_g(AppPtr::from_addr(5)).unwrap();
        s.app.dimensions.insert(14, (DType::Angle, 0.5));
        let d = s.add_d(AppPtr::from_addr(14), g[2], l5).expect("an angle");
        s.activate(d);
        s.g_nodes[l5].identity_class = 5;
        s.g_nodes[l5].classes[0] = 7;
        s.g_nodes[g[3]].classes[0] = 7;
        let mut stack = Vec::new();
        let (found, variable) = s.get_angle_path(g[2], g[3], &mut stack, None);
        assert!(found && !variable);
        assert_eq!(stack, [s.d_nodes[d].bonds[0]]);
        let mut stack = Vec::new();
        assert_eq!(s.get_angle_path(g[3], g[0], &mut stack, None), (false, false));
        assert!(stack.is_empty());
    }

    #[test]
    fn a_distance_of_the_start_to_the_end_is_an_implied_distance() {
        let (mut s, g) = points();
        for (line, class) in [(g[2], 3), (g[3], 4)] {
            s.g_nodes[line].classes[0] = class;
        }
        assert_eq!(s.implied_pp_min_dist_static(g[0], g[1], g[2], g[3], None), 0);
        s.app.dimensions.insert(15, (DType::Distance, 0.5));
        let d = s.add_d(AppPtr::from_addr(15), g[0], g[1]).expect("a distance");
        s.activate(d);
        let mut stack = Vec::new();
        assert_eq!(
            s.implied_pp_min_dist_static(g[0], g[1], g[2], g[3], Some(&mut stack)),
            1
        );
        assert_eq!(stack, [s.d_nodes[d].bonds[0]]);
    }

    #[test]
    fn a_line_with_two_fixed_points_is_fixed_by_points() {
        let (mut s, g) = points();
        assert!(s.line_fixed_by_points(g[2]).is_none());
        s.fix(g[0]);
        s.fix(g[1]);
        let (p, q, m, n) = s.line_fixed_by_points(g[2]).expect("two fixed points");
        assert_eq!((m, n), (g[0], g[1]));
        assert_eq!((p, q), (Vec2::new(0.3, 0.7), Vec2::new(0.24, 1.21)));
    }

    #[test]
    fn two_lines_at_a_small_angle_are_ambiguous_lines_with_no_answer_of_the_application() {
        let (mut s, g) = points();
        assert_eq!(s.application_g_node(g[2]), Some(g[2]));
        assert_eq!(s.analyse_ambiguous(g[2], g[0], g[3], g[1]), (0, 1));
    }

    #[test]
    fn two_lines_at_a_large_angle_make_the_points_one_point() {
        let (mut s, g) = points();
        s.app.shapes.insert(4, Shape::Line([0.42, 0.67], [2.0, 0.1]));
        s.read_geometry(g[3], true);
        assert_eq!(s.analyse_ambiguous_by_dcm(g[2], g[0], g[3], g[1]), 2);
    }

    #[test]
    fn the_distance_between_two_parallel_lines_is_the_distance_of_the_base_points_across_the_lines() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.globals.apply_state = ApplyState(1);
        s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(2, Shape::Line([3.0, 0.5], [-1.0, 0.0]));
        s.app.shapes.insert(3, Shape::Line([0.0, 1.0], [0.0, 1.0]));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        assert_eq!(s.distance_between_lines(g[0], g[1]), Some(0.5));
        assert_eq!(s.distance_between_lines(g[0], g[2]), None);
    }

    /// `DCM2_g_node_util::distanced` (0x603cf0) of the two points: their COINCIDENT lines 3 and 4 are distanced if a
    /// DISTANCE joins them (`distanced_from`), or if the two lines are fixed and parallel.
    #[test]
    fn two_points_are_distanced_by_their_coincident_lines() {
        use crate::system::nodes::FixedState;
        let (mut s, g) = points();
        assert!(!s.g_node_util_distanced(g[0], g[1]));
        for &line in &g[2..] {
            s.g_nodes[line].classes[0] = 5;
        }
        assert!(!s.g_node_util_distanced(g[0], g[1]), "the lines are not fixed");
        for &line in &g[2..] {
            s.g_nodes[line].fixed = FixedState::FIXED;
        }
        assert!(s.g_node_util_distanced(g[0], g[1]));
        let (mut s, g) = points();
        s.app.dimensions.insert(15, (DType::Distance, 0.5));
        let d = s.add_d(AppPtr::from_addr(15), g[2], g[3]).expect("a distance");
        s.activate(d);
        assert!(s.g_node_util_distanced(g[0], g[1]));
    }

    #[test]
    fn two_lines_of_one_parallel_class_are_distanced_only_with_a_distance_class() {
        let (mut s, g) = points();
        for &line in &g[2..] {
            s.g_nodes[line].classes[0] = 5;
        }
        assert_eq!(s.implied_pp_min_dist_static(g[0], g[1], g[2], g[3], None), 0);
        for &line in &g[2..] {
            s.g_nodes[line].classes[3] = 7;
        }
        let mut stack = Vec::new();
        assert_eq!(
            s.implied_pp_min_dist_static(g[0], g[1], g[2], g[3], Some(&mut stack)),
            1
        );
        // The bond of the end to the line, then the bond of the start to the other line.
        let ends: Vec<_> = stack.iter().map(|&h| s.bonds[h].g_node).collect();
        assert_eq!(ends, [g[1], g[0]]);
    }
}
