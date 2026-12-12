//! `prune_symmetries` (0xa51c90) with `DCM2_sym_sym_ladder` (0xa99c50), and `DCM2_prune_centre_part_symmetries`
//! (0xa96c60) with `prune_centre_part_symmetries` (0xa91de0), in `DCM2_prune_implied_by_symmetry` (0xa810c0, task B.4,
//! part v).
//!
//! The static `sym_sym_ladder` (0xa939f0) is a full port, with its recursion, its prunes, its SYMMETRIC,
//! PERPENDICULAR, PARALLEL, and IDENTICAL constraints, the concentric points of circle images, and the stop byte.
//! `DCM2_constraints_implied_by_symmetry` (0xa7ca30) also calls it, with the system dimension list (refer to the
//! module `implied_by_symmetry`). `DCM2_imply_sym_sym_ladder_alignments` is a full port, with the alignable pairs of
//! the module `alignable_pairs`. `prune_centre_part_symmetries` reads the graph and changes nothing in each measured
//! call. Its branches that can lead to an act stop with a named panic.
//!
//! Measured with `gdb` (a breakpoint on the call sites 0xa813a0, 0xa81540, and 0xa813bd, on each call instruction of
//! the rules, on the graph functions, and on the branch points of the two static functions):
//!
//! - `x2_comsol_mirror`, `b4_comsol`, `b4_symmetric_points`, `b4s_symmetric_lines`, `j1_b4_journal`, and
//!   `s5_add_d3_stub`: each rule gives 0, calls no frustum function, and gets no hit on `make_constraint`, `prune`,
//!   erase, the node counter 0x663950, `set_status`, or `passify`. Each end of each symmetry star has one active
//!   symmetry: the star itself. The ends are two points or two lines, and the axis is a line.
//! - 2367 generated models with a SYMMETRIC constraint (both profiles, 2101 with a call of `sym_sym_ladder` and 2032
//!   with a call of `prune_centre_part_symmetries`): the COMSOL models and most CAD models give the same calls, and
//!   no act. A sample of 39 models (the 8 COMSOL models of the class "agree" that reach the rules, `cad` 132,
//!   `comsol` 13512, and 29 random models) gives the same branches. Only `comsol` 13512 has a point with two
//!   symmetries, and its second symmetry gives no rung.
//! - The 67 COMSOL models of the class "agree" with a SYMMETRIC constraint stay in the class "agree" with the port of
//!   this module.
//! - Nine CAD models (3141, 4878, 593, 5905, 7913, 12245, 12348, 12848, and 15946) have rungs that pass the class
//!   tests of `sym_sym_ladder` (the call of `concentric` at 0xa940e5). The first pass (`self_symmetric` of gact
//!   gives 1), the self symmetry of goth, and a second axis of goth with the class of the axis of gact select these
//!   rungs. In `cad` 12848 the ladder then prunes rungs in 21 calls (`DCM2_star_d_node::prune` from 0xa953a8, which
//!   prunes two type 40 d nodes with the status 14) and calls itself. Refer to [`System::sym_sym_level`] for the 22
//!   CAD models of this path.
//! - In 22 CAD models gact has a CONCENTRIC bond to an ellipse, and the ellipse has no SYMMETRY bond.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::alignable_pairs::{AlignResult, AlignablePair};
use super::symmetry_ladder::SYSTEM_BUDGET;
use crate::construct::three_ended::reflect_dir;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::model::status::NodeStatus;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};

/// The internal type 41 (`AXIS_SYMMETRY`): the star d node of a symmetry star on the axis
const AXIS_SYMMETRY: i32 = 41;
/// The budget step of `sym_sym_ladder` (0xa93a6c): 2260 for each level
const LEVEL_BUDGET: i32 = 2260;
/// The bit 0 of the d node flag word (+296): an identity
const D_IDENTITY: u32 = 1;
/// The bond type 1 of `store_bonds_along` (0xa91e69): the bit 1 of the d node properties (+284)
const ALONG_CONCENTRIC: u32 = 1;
/// The limit of `|u % a4|` in `DCM2_g_node_util::axis_of_pair` (0x609c80): the axis direction u of a line must be
/// approximately parallel to the reflected direction a4
const AXIS_OF_PAIR_COSINE: f64 = 0.707;

/// The nodes of one rung that the loop of `sym_sym_ladder` (0xa939f0) selects: the input of the three class tests
/// at 0xa94078.
#[derive(Clone, Copy, Debug)]
struct Rung {
    /// The axis of the selected symmetry of gact (v218)
    axis_a: Id<GNode>,
    /// The axis of the selected symmetry of goth (v45)
    axis_b: Id<GNode>,
    /// The image of gact (v216)
    side_a: Id<GNode>,
    /// The image of goth (v205)
    side_b: Id<GNode>,
    /// The type 40 d node of the symmetry of gact (v206): `None` in the first pass
    d_a: Option<Id<DNode>>,
    /// The type 40 d node of the symmetry of goth (v42): `None` if goth is symmetric to itself about the axis of gact
    d_b: Option<Id<DNode>>,
    /// The byte a8 of `DCM2_imply_sym_sym_ladder_alignments` (the stack byte `var_1140`): for a rung with an end
    /// that is symmetric to itself, `true` if that end is a circle (the type 2 or 12) or is perpendicular to the axis
    /// of the rung. Else `false` (the result of the failed `self_symmetric` of goth).
    negative: bool,
}

/// The bytes a5, a6, and a8 of `DCM2_imply_sym_sym_ladder_alignments` (0x268880). The three calls in
/// `sym_sym_ladder` give (false, true) for the list mode (0xa94aa5), (true, false) for the mode with no list
/// (0xa9534f), and (false, false) for a rung with no next axis (0xa942f2), each with the byte a8 of the rung.
#[derive(Clone, Copy, Debug)]
struct LadderAlignments {
    /// a5: `align_non_aligned_pairs` only tests the signs and sets no alignment
    check_only: bool,
    /// a6: a contradiction makes the four SYMMETRIC d nodes not resolvable
    unresolvable: bool,
    /// a8: a negative pair goes at the end of the pairs
    negative: bool,
}

/// The state that the levels of one call of `DCM2_sym_sym_ladder` (0xa99c50) share.
struct LadderCall<'a> {
    /// The system dimension list (a10). With a list (`DCM2_constraints_implied_by_symmetry`), the ladder makes the
    /// SYMMETRIC constraints of the rungs. Without a list (`prune_symmetries`), it prunes the rungs.
    list: Option<Id<NodeList<DNode>>>,
    /// The three visited stacks (a4, a5, a6): gact, goth, and the axis of each level, in the sequence of the pushes.
    /// No level pops its nodes.
    visited: Vec<[Id<GNode>; 3]>,
    /// The levels of the recursion at this time, for the budget of the system (+2672)
    depth: i32,
    /// The flag (a8): the nodes of the walks of `collect_active_symmetries` and the stars of the rungs
    flagged: &'a mut HashSet<Id<GNode>>,
    /// The stop byte (a9): the IDENTICAL of the images of a rung sets it. Then each level ends after its rung.
    stop: bool,
}

impl<F: Application> System<F> {
    /// The static `prune_symmetries(local, gd)` (0xa51c90, the calls at 0xa813a0 and 0xa81540) on the local list.
    /// The result is the OR of the results of the ladders. O(d·s²·b) for d d nodes, s symmetries of an end, and b
    /// bonds of a node.
    ///
    /// For each type 41 d node of `local` (in its sequence) whose first bond is active: a `DCM2_flag` on slot 288
    /// (`symmetry_star`), then `DCM2_sym_sym_ladder(axis, gact, goth, stack, flag, null, null, d)` (0xa99c50), which
    /// calls the static `sym_sym_ladder` (0xa939f0, [`Self::sym_sym_ladder`]) with three new visited stacks and the
    /// top level byte 1. Then the flag goes off the nodes of the stack (from its top) and off the star. The axis is
    /// the node of the first bond of the d node, gact is slot 282, and goth is slot 283.
    ///
    /// The flag of the port is a set of g nodes that starts with the star. The stack of the original holds the stars
    /// that the ladder flags, and the flags go at the end. Thus the set of the port is local to one star.
    ///
    /// # Panics
    ///
    /// As [`Self::sym_sym_ladder`].
    pub(in crate::system) fn prune_symmetries(&mut self, local: &[Id<DNode>]) -> bool {
        let mut result = false;
        for &d in local {
            let first = self.d_nodes[d].bonds[0];
            if self.d_nodes[d].kind.0 != AXIS_SYMMETRY || self.bonds[first].passive {
                continue;
            }
            let star = self
                .symmetry_star_of_d(d)
                .expect("a type 41 d node is a star d node of a symmetry star (slot 288)");
            let (gact, goth, _) = self.symmetry_star_nodes(d);
            let axis = self.bonds[first].g_node;
            let mut flagged = HashSet::from([star]);
            result |= self.sym_sym_ladder(axis, gact, goth, &mut flagged, None, d, None);
        }
        result
    }

    /// `DCM2_sym_sym_ladder(axis, gact, goth, stack, flag, stop, list, d)` (0xa99c50): the static `sym_sym_ladder`
    /// (0xa939f0, [`Self::sym_sym_level`]) with three new visited stacks and the top level byte 1. O(s²·b) for each
    /// level, and one level more for each rung that goes on.
    ///
    /// `list` is the system dimension list of `DCM2_constraints_implied_by_symmetry` (0xa7ca30), or `None` for
    /// `prune_symmetries` (0xa51c90). `d` is the type 41 d node of the star (a11 of the top level). The stop byte (a6,
    /// `stop`) goes to 1 after the IDENTICAL of the images of a rung (refer to [`Self::sym_sym_list_rung`]). Then each
    /// level ends after that rung, and the caller ends its loop. The set `flagged` is the flag (a5): the walks of
    /// `collect_active_symmetries` and the stars of the rungs use it.
    ///
    /// # Panics
    ///
    /// As [`Self::sym_sym_level`].
    #[allow(clippy::too_many_arguments)]
    pub(super) fn sym_sym_ladder(
        &mut self,
        axis: Id<GNode>,
        gact: Id<GNode>,
        goth: Id<GNode>,
        flagged: &mut HashSet<Id<GNode>>,
        list: Option<Id<NodeList<DNode>>>,
        d: Id<DNode>,
        stop: Option<&mut bool>,
    ) -> bool {
        let mut call = LadderCall {
            list,
            visited: Vec::new(),
            depth: 0,
            flagged,
            stop: false,
        };
        let result = self.sym_sym_level(&mut call, axis, gact, goth, Some(d), true);
        if let Some(stop) = stop {
            *stop = call.stop;
        }
        result
    }

    /// One level of the static `sym_sym_ladder(axis, gact, goth, ..., flag, stop, list, from, top)` (0xa939f0). The
    /// result is the OR of the results of the rungs. O(s²·b) plus the levels of the rungs.
    ///
    /// 1. If gact and goth have one identity class (+144, more than 0), the result is 0.
    /// 2. The budget of the system (+2672) goes down by 2260 for the level. Below the top level, with the manager
    ///    globals byte +19 ("use best code"), the result is 0 if the 4-argument `allowed_implication(gact, goth,
    ///    axis, SYMMETRIC)` (0x5e7dd0) is false. Gact, goth, and the axis go onto the three visited stacks.
    /// 3. A = `collect_active_symmetries(gact, flag)` and B = `collect_active_symmetries(goth, flag)` (0xadef90,
    ///    [`Self::collect_active_symmetries`]), each read from its top. With a list, S is
    ///    `DCM2_g_node::symmetry_bond(gact, goth, axis, null)` (0xade560, [`Self::symmetry_bond`]).
    /// 4. The first pass (v219 = −1): for each bond of B whose axis Y (slot 287) makes gact symmetric to itself
    ///    (`self_symmetric(Y, true, null)`, slot 261), the rung has Y for the two axes, gact as the image of gact, the
    ///    star partner of the bond as the image of goth, and the d node of the bond as the symmetry of goth.
    /// 5. Then for each bond of A, with its axis X, its d node, and its star partner P (the image of gact): if goth is
    ///    symmetric to itself about X, the rung is (X, X, P, goth) with no symmetry of goth. Else the first bond of B
    ///    whose axis has the identity class of X (more than 0) gives (X, X, P, its star partner). Else the first bond
    ///    of B whose axis Y gives `symmetric_with(Y, X, axis)` (0xade860) gives (X, Y, P, its star partner). Else no
    ///    rung.
    /// 6. Each rung goes to [`Self::sym_sym_rung`]. The selection of a rung reads the graph after the acts of the
    ///    rungs before it. After a rung that sets the stop byte (the test of the loop and LABEL_49), the level ends.
    ///
    /// The byte a8 of the alignments of a rung ([`Rung::negative`], `var_1140` at 0xa93fc1, 0xa94412, 0xa952aa, and
    /// 0xa957af) is set for the rungs of the steps 4 and 5 with an end that is symmetric to itself: that end (gact in
    /// the step 4, goth in the step 5) is a circle or is perpendicular to the axis of the rung. The other rungs get the
    /// failed result of `self_symmetric` (0xa93d7f), thus `false`. The growth of a stack of more than 128 items also
    /// writes `var_1140` (0xa95807, 0xa958cb, 0xa959ac). The port does not copy that write.
    ///
    /// Measured with `gdb` (554 calls in the 39 models of the sample, and the 6 recorded scenarios): the identity
    /// classes of gact and goth are different (for example 7 and 6, the axis 2, in `b4_comsol`). Each end has one
    /// active symmetry (the star itself), except in `comsol` 13512 (A of 2 bonds and B of 1, or A of 1 and B of 2).
    /// In `x2_comsol_mirror`, the self symmetry of a point goth walks through two other points of its identity class
    /// ([`Self::centre_on_line`]). In the 22 CAD models with rungs after the class tests (for example 593, 3141,
    /// 12848, and 27006), the two axes of each such rung have one class, and the axis is not symmetric to itself
    /// about the axis of gact. In 19 of them, `symmetric_to` gives null, and `axis_of_pair` gives null in the list
    /// mode. Only 12848, 23573, and 27006 act: 42, 6, and 27 SYMMETRIC constraints of lines in the list mode, 9
    /// SYMMETRIC constraints of the axes of `axis_of_pair` in 27006, and 21, 3, and 9 prunes in the mode with no
    /// list.
    ///
    /// # Panics
    ///
    /// If the budget becomes negative (the sticky byte +2676), and as [`Self::sym_sym_rung`].
    fn sym_sym_level(
        &mut self,
        call: &mut LadderCall<'_>,
        axis: Id<GNode>,
        gact: Id<GNode>,
        goth: Id<GNode>,
        from: Option<Id<DNode>>,
        top: bool,
    ) -> bool {
        let class = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        if class(self, gact) > 0 && class(self, goth) == class(self, gact) {
            return false;
        }
        assert!(
            SYSTEM_BUDGET - (call.depth + 1) * LEVEL_BUDGET >= 0,
            "the end of the budget (+2672) in sym_sym_ladder (0xa939f0) comes with task B.4"
        );
        if !top
            && self.globals.use_best_code
            && !self.allowed_implication_about(gact, goth, axis, ConstraintKind::SYMMETRIC)
        {
            return false;
        }
        call.depth += 1;
        call.visited.push([gact, goth, axis]);
        let mut a = Vec::new();
        self.collect_active_symmetries(gact, call.flagged, &mut a);
        a.reverse();
        let mut b = Vec::new();
        self.collect_active_symmetries(goth, call.flagged, &mut b);
        b.reverse();
        let start = call.list.and_then(|_| self.symmetry_bond(gact, goth, axis, None));
        let star_axis = |s: &Self, h: Id<Bond>| s.star_axis(s.bonds[h].d_node);
        let negative =
            |s: &Self, g: Id<GNode>, x: Id<GNode>| matches!(s.geometry(g).kind.0, 2 | 12) || s.perpendicular(g, x);
        let mut result = false;
        for &hb in &b {
            let y = star_axis(self, hb);
            if !self.self_symmetric(gact, y) {
                continue;
            }
            let rung = Rung {
                axis_a: y,
                axis_b: y,
                side_a: gact,
                side_b: self.star_partner(hb),
                d_a: None,
                d_b: Some(self.bonds[hb].d_node),
                negative: negative(self, gact, y),
            };
            result |= self.sym_sym_rung(call, axis, goth, rung, start, from);
            if call.stop {
                call.depth -= 1;
                return result;
            }
        }
        for &ha in &a {
            let x = star_axis(self, ha);
            let side_a = self.star_partner(ha);
            let selected = if self.self_symmetric(goth, x) {
                Some((x, goth, None, negative(self, goth, x)))
            } else if let Some(&hb) = b.iter().find(|&&hb| {
                let c = class(self, star_axis(self, hb));
                c > 0 && class(self, x) == c
            }) {
                Some((x, self.star_partner(hb), Some(self.bonds[hb].d_node), false))
            } else {
                b.iter().find_map(|&hb| {
                    let y = star_axis(self, hb);
                    self.symmetric_with(y, x, axis)
                        .then(|| (y, self.star_partner(hb), Some(self.bonds[hb].d_node), false))
                })
            };
            let Some((axis_b, side_b, d_b, negative)) = selected else {
                continue;
            };
            let rung = Rung {
                axis_a: x,
                axis_b,
                side_a,
                side_b,
                d_a: Some(self.bonds[ha].d_node),
                d_b,
                negative,
            };
            result |= self.sym_sym_rung(call, axis, goth, rung, start, from);
            if call.stop {
                break;
            }
        }
        call.depth -= 1;
        result
    }

    /// The steps of `sym_sym_ladder` (0xa939f0) for one rung about `axis` (0xa93f4e thru 0xa941d6). The result is the
    /// part of the rung in the result of the level. O(b) plus the level of the rung.
    ///
    /// 1. The d node stack of the constraint loop: the third star d node (+544) of the star of S (refer to
    ///    [`Self::sym_sym_level`]). In the second pass, also the third star d nodes of the symmetries of gact and of
    ///    goth.
    /// 2. The class tests: the rung gives the next bond (LABEL_35) if the identity class (+144, more than 0) of an
    ///    axis of the rung is the class of `axis`, or if the class of the image of gact is the class of goth.
    /// 3. The rung gives the next bond if the image of gact is concentric (0x48d0f0) to goth and the two have the
    ///    alias 0 (geometry slot 3: a point or a circle), if the two images have one identity class, or if they are
    ///    concentric with the alias 0.
    /// 4. N is the next axis. If the two axes of the rung have one identity class: N is `axis` if `axis` is
    ///    symmetric to itself about the axis X of gact (slot 261 with an out bond, which a line does not write). Else
    ///    N is `symmetric_to(axis, X, true, &d, false, false)` (0xae0730,
    ///    [`Self::symmetric_to_through_all_with_d`]), and d goes onto the d node stack. Else N is `axis`.
    /// 5. With no list and no N, the rung gives the next bond. With a list and N: [`Self::sym_sym_list_rung`]. With
    ///    no list: [`Self::sym_sym_prune_rung`]. With a list and no N: [`Self::sym_sym_axis_rung`].
    ///
    /// # Panics
    ///
    /// If `axis` is not a line in the step 4 (the out bond of `self_symmetric`), and as the three functions of the
    /// step 5.
    fn sym_sym_rung(
        &mut self,
        call: &mut LadderCall<'_>,
        axis: Id<GNode>,
        goth: Id<GNode>,
        rung: Rung,
        start: Option<Id<DNode>>,
        from: Option<Id<DNode>>,
    ) -> bool {
        let same = |s: &Self, g: Id<GNode>, other: Id<GNode>| {
            let c = s.g_nodes[g].identity_class;
            c > 0 && c == s.g_nodes[other].identity_class
        };
        // Slot 3 of the geometry (`alias`, decompiled lines 633 thru 645): a circle passes as a point.
        let point = |s: &Self, g: Id<GNode>| s.alias_point(g);
        let mut stack: Vec<Id<DNode>> = start.map(|d| self.ladder_third(d)).into_iter().collect();
        if let Some(d_a) = rung.d_a {
            stack.push(self.ladder_third(d_a));
            stack.extend(rung.d_b.map(|d| self.ladder_third(d)));
        }
        let Rung {
            axis_a,
            axis_b,
            side_a,
            side_b,
            ..
        } = rung;
        if same(self, axis_a, axis) || same(self, axis_b, axis) || same(self, side_a, goth) {
            return false;
        }
        if (self.concentric(side_a, goth) && point(self, side_a) && point(self, goth))
            || same(self, side_a, side_b)
            || (self.concentric(side_a, side_b) && point(self, side_a) && point(self, side_b))
        {
            return false;
        }
        let same_axes = same(self, axis_b, axis_a);
        let next = if same_axes {
            assert!(
                self.geometry(axis).kind == GeometryKind::LINE,
                "self_symmetric (slot 261) with the out bond of the axis {axis:?} that is not a line, in \
                 sym_sym_ladder (0xa939f0), comes with task B.4"
            );
            if self.self_symmetric(axis, axis_a) {
                Some(axis)
            } else {
                let (next, d) = self.symmetric_to_through_all_with_d(axis, axis_a);
                stack.extend(d);
                next
            }
        } else {
            Some(axis)
        };
        match (call.list, next) {
            (None, None) => false,
            (Some(list), Some(n)) => self.sym_sym_list_rung(call, list, rung, n, &stack, from),
            (None, Some(n)) => self.sym_sym_prune_rung(call, rung, n, same_axes, from),
            (Some(list), None) => self.sym_sym_axis_rung(call, list, axis, rung, &stack, from),
        }
    }

    /// The list mode of a rung with the next axis N (0xa943c8 thru 0xa94ae7, the decompiled lines 731 to 867 and
    /// LABEL_159). O(b) plus the level of the rung.
    ///
    /// 1. The rung gives the next bond if `first_visit` ([`Self::sym_sym_first_visit`]) is false, or if an image has
    ///    the identity class of N.
    /// 2. D = the static `symmetry_bond(image of gact, image of goth, N)` (0xa8d830, [`Self::ladder_symmetry_bond`]).
    /// 3. With no D: if the images have different types, or are circles (the type 2 or 12) of one type with no equal
    ///    radius (`equal_radius(image of goth, false)`, 0x48d110), each circle image becomes `a_concentric_point(list,
    ///    false, null)` (0x5ffdc0, [`Self::a_concentric_point`]) for the rest of the rung. Then, if an image is
    ///    symmetric to itself about N (slot 261 with `(N, false, null)`) and `allowed_implication(images)`:
    ///    `make_constraint(image of gact, IDENTICAL, image of goth, list, null, null, NOT_SPECIFIED, false, true)`
    ///    ([`Self::make_identical`]), the result 1, and the stop byte (a9) 1, thus the ladder ends. Else, if
    ///    `allowed_implication(images, N, SYMMETRIC)` (the 4-argument function) is false, the rung gives the next
    ///    bond. Else `make_constraint(image of gact, image of goth, SYMMETRIC, list, N, true, null, true,
    ///    NOT_SPECIFIED, 3, false)` ([`Self::make_symmetric_constraint`]), the result is 1, and D is the first star d
    ///    node (+528) of its star. With `collect_constraint_loops(0)`, the constraint loop "DCM2_sym_sym_ladder" has
    ///    the d node stack, the d node `from`, and the new SYMMETRIC.
    /// 4. The star of D gets the flag. The result gets `DCM2_imply_sym_sym_ladder_alignments(from, symmetry of gact,
    ///    symmetry of goth, D, false, true, null, a8)` ([`Self::imply_sym_sym_ladder_alignments`]) and the level of
    ///    (N, image of gact, image of goth) with D as `from`.
    ///
    /// # Panics
    ///
    /// As [`Self::imply_sym_sym_ladder_alignments`] and the makes.
    fn sym_sym_list_rung(
        &mut self,
        call: &mut LadderCall<'_>,
        list: Id<NodeList<DNode>>,
        rung: Rung,
        n: Id<GNode>,
        stack: &[Id<DNode>],
        from: Option<Id<DNode>>,
    ) -> bool {
        let Rung {
            side_a,
            side_b,
            d_a,
            d_b,
            ..
        } = rung;
        let class = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        let cn = class(self, n);
        if !self.sym_sym_first_visit(call, side_a, side_b, n)
            || (cn > 0 && (class(self, side_a) == cn || class(self, side_b) == cn))
        {
            return false;
        }
        let mut result = false;
        let (mut side_a, mut side_b) = (side_a, side_b);
        let d = if let Some(d) = self.ladder_symmetry_bond(side_a, side_b, n) {
            d
        } else {
            let kind = |s: &Self, g: Id<GNode>| s.geometry(g).kind.0;
            let circle = |t: i32| matches!(t, 2 | 12);
            let (ta, tb) = (kind(self, side_a), kind(self, side_b));
            if ta != tb || (circle(ta) && !self.equal_radius_classes(side_a, side_b)) {
                if circle(ta) {
                    side_a = self.a_concentric_point(side_a, list);
                }
                if circle(kind(self, side_b)) {
                    side_b = self.a_concentric_point(side_b, list);
                }
            }
            if (self.self_symmetric_with(side_a, n, false) || self.self_symmetric_with(side_b, n, false))
                && self.allowed_implication(side_a, side_b)
            {
                let p = self.partition_of(side_a);
                self.make_identical(p, side_a, side_b, list);
                call.stop = true;
                return true;
            }
            if !self.allowed_implication_about(side_a, side_b, n, ConstraintKind::SYMMETRIC) {
                return false;
            }
            let symmetric = self.make_symmetric_constraint(side_a, side_b, n, list);
            self.sym_sym_loop(symmetric, stack, from);
            result = true;
            let star = self.d_nodes[symmetric]
                .star
                .expect("a SYMMETRIC d node has its star after its make");
            self.star_d_nodes(star)[0]
        };
        call.flagged.insert(self.rung_star(d));
        let alignments = LadderAlignments {
            check_only: false,
            unresolvable: true,
            negative: rung.negative,
        };
        result |= self.imply_sym_sym_ladder_alignments(from, d_a, d_b, d, alignments).0;
        result | self.sym_sym_level(call, n, side_a, side_b, Some(d), false)
    }

    /// The mode with no list of a rung with the next axis N (0xa94b38 thru 0xa94ae7, the decompiled lines 870 to
    /// 1112). The result is the result of the level of the rung. O(b) plus the level of the rung.
    ///
    /// 1. D = the static `symmetry_bond(image of gact, image of goth, N)` ([`Self::ladder_symmetry_bond`]).
    /// 2. With no D: if the two axes of the rung have one class and a passive symmetry of the image of gact makes the
    ///    two images symmetric about N ([`Self::passive_rung_symmetry`]), the step 4 follows. Else the rung gives the
    ///    next bond.
    /// 3. With D and `from`: `DCM2_imply_sym_sym_ladder_alignments(from, symmetry of gact, symmetry of goth, D, true,
    ///    false, &out, a8)` (0xa9534f), whose result the original ignores. If out is set (a contradiction), the rung
    ///    gives the next bond. Then a prune
    ///    with the status 14 (`DCM2_star_d_node::prune`, slot 58): if the two axes have one class, D if its star has
    ///    no flag. Else the symmetry of gact if its star has no flag, or else the symmetry of goth if its star has no
    ///    flag. The star of D gets the flag.
    /// 4. The stars of the two symmetries of the rung get the flag. If `first_visit` is true, the level of (N, image
    ///    of gact, image of goth) with D (or null) as `from` follows.
    ///
    /// The stack of the original (a7) holds the flagged stars, and `prune_symmetries` removes their flags at the end.
    ///
    /// # Panics
    ///
    /// As [`Self::imply_sym_sym_ladder_alignments`] and the prune.
    fn sym_sym_prune_rung(
        &mut self,
        call: &mut LadderCall<'_>,
        rung: Rung,
        n: Id<GNode>,
        same_axes: bool,
        from: Option<Id<DNode>>,
    ) -> bool {
        let Rung {
            side_a,
            side_b,
            d_a,
            d_b,
            ..
        } = rung;
        let found = self.ladder_symmetry_bond(side_a, side_b, n);
        if let Some(d) = found {
            let alignments = LadderAlignments {
                check_only: true,
                unresolvable: false,
                negative: rung.negative,
            };
            if self.imply_sym_sym_ladder_alignments(from, d_a, d_b, d, alignments).1 {
                return false;
            }
            let flagged = |s: &Self, call: &LadderCall<'_>, x: Id<DNode>| call.flagged.contains(&s.rung_star(x));
            let pruned = if same_axes {
                (!flagged(self, call, d)).then_some(d)
            } else {
                match d_a {
                    Some(x) if !flagged(self, call, x) => Some(x),
                    _ => d_b.filter(|&x| !flagged(self, call, x)),
                }
            };
            if let Some(x) = pruned {
                self.prune_symmetry_star_d_with(x, NodeStatus::Pruned);
            }
            call.flagged.insert(self.rung_star(d));
        } else if !same_axes || !self.passive_rung_symmetry(side_a, side_b, n) {
            return false;
        }
        for x in [d_a, d_b].into_iter().flatten() {
            call.flagged.insert(self.rung_star(x));
        }
        self.sym_sym_first_visit(call, side_a, side_b, n) && self.sym_sym_level(call, n, side_a, side_b, found, false)
    }

    /// The list mode of a rung with no next axis (0xa941fb thru 0xa94ae7, the decompiled lines 1114 to 1226). O(b)
    /// plus the level of the rung.
    ///
    /// 1. r = `DCM2_gm_reflect_dir(u, X)` (0x5c87e0) of the direction u of `axis` (slot 52 with `(true, true)`) in
    ///    the axis X of gact. N = `DCM2_g_node_util::axis_of_pair(image of gact, image of goth, &h, r)` (0x609c80,
    ///    [`Self::axis_of_pair`]). With no N, the rung gives the next bond.
    /// 2. D is the d node of h. Its star gets the flag. The result gets `DCM2_imply_sym_sym_ladder_alignments(from,
    ///    symmetry of gact, symmetry of goth, D, false, false, &out, a8)` (0xa942f2). If out is set (a contradiction),
    ///    the rung gives the next bond.
    /// 3. If N is not perpendicular to `axis`, one image is perpendicular to X and the other is parallel to X, and
    ///    `allowed_implication(axis, N)`: `make_constraint(axis, PERPENDICULAR, N, list, null, null, NOT_SPECIFIED,
    ///    false, true)` (0x5f12d0, [`Self::make_pp_constraint`]) and the result 1.
    /// 4. Else if the class c of `axis` (+144) is 0 or less, or is not the class of N or of X: with the 4-argument
    ///    `allowed_implication(N, axis, X, SYMMETRIC)`, the SYMMETRIC of N and `axis` about X ([`Self::make_symmetric_constraint`])
    ///    and the result 1. With `collect_constraint_loops(0)`, the constraint loop has the d node stack and `from`.
    ///    Then, if `axis` is parallel to X and `allowed_implication(N, axis)`, the new PARALLEL of N and `axis` (made
    ///    only here) joins the loop. The SYMMETRIC is the implied member.
    /// 5. Else if `axis` is not perpendicular to X and `allowed_implication(axis, X)`: the rung gives the next bond
    ///    if `axis` is parallel to X or the two are fixed (+140 is 0). Else the PERPENDICULAR of `axis` and X, and the
    ///    result 1.
    /// 6. If `first_visit` is true, the level of (N, image of gact, image of goth) with D as `from` follows.
    ///
    /// The result 1 of the steps 3 thru 5 is the byte v184 of the decompiled code (LABEL_260): with a list and no N,
    /// it is 1.
    ///
    /// # Panics
    ///
    /// As [`Self::imply_sym_sym_ladder_alignments`] and the makes.
    fn sym_sym_axis_rung(
        &mut self,
        call: &mut LadderCall<'_>,
        list: Id<NodeList<DNode>>,
        axis: Id<GNode>,
        rung: Rung,
        stack: &[Id<DNode>],
        from: Option<Id<DNode>>,
    ) -> bool {
        let Rung {
            axis_a,
            side_a,
            side_b,
            d_a,
            d_b,
            ..
        } = rung;
        let view = self.bond_globals().view;
        let u = self.bond_geometry(axis).line_direction(&view, true, true);
        let x_direction = self.bond_geometry(axis_a).line_direction(&view, true, true);
        let reflected = reflect_dir(u, x_direction);
        let Some((n, h)) = self.axis_of_pair(side_a, side_b, reflected) else {
            return false;
        };
        let d = self.bonds[h].d_node;
        call.flagged.insert(self.rung_star(d));
        let alignments = LadderAlignments {
            check_only: false,
            unresolvable: false,
            negative: rung.negative,
        };
        let (mut result, contradiction) = self.imply_sym_sym_ladder_alignments(from, d_a, d_b, d, alignments);
        if contradiction {
            return result;
        }
        let crossed = |s: &Self| {
            (s.perpendicular(side_a, axis_a) && s.same_parallel_class(side_b, axis_a))
                || (s.perpendicular(side_b, axis_a) && s.same_parallel_class(side_a, axis_a))
        };
        let c = self.g_nodes[axis].identity_class;
        if !self.perpendicular(n, axis) && crossed(self) && self.allowed_implication(axis, n) {
            let p = self.partition_of(axis);
            self.make_pp_constraint(p, list, axis, n, false);
            result = true;
        } else if c <= 0 || (c != self.g_nodes[n].identity_class && c != self.g_nodes[axis_a].identity_class) {
            if self.allowed_implication_about(n, axis, axis_a, ConstraintKind::SYMMETRIC) {
                let symmetric = self.make_symmetric_constraint(n, axis, axis_a, list);
                let p = self.partition_of_d(symmetric);
                if self.collect_constraint_loops(p, 0) {
                    let parallel = (self.same_parallel_class(axis, axis_a) && self.allowed_implication(n, axis))
                        .then(|| self.make_pp_constraint(self.partition_of(n), list, n, axis, true));
                    let mut members = stack.to_vec();
                    members.extend(from);
                    members.extend(parallel);
                    members.push(symmetric);
                    self.partitions[p].plan.symmetry_star_loops.push(members);
                }
                result = true;
            }
        } else if !self.perpendicular(axis, axis_a) && self.allowed_implication(axis, axis_a) {
            let fixed = |s: &Self, g: Id<GNode>| s.g_nodes[g].fixed.0 == 0;
            if self.same_parallel_class(axis, axis_a) || (fixed(self, axis) && fixed(self, axis_a)) {
                return result;
            }
            let p = self.partition_of(axis);
            self.make_pp_constraint(p, list, axis, axis_a, false);
            result = true;
        }
        if !self.sym_sym_first_visit(call, side_a, side_b, n) {
            return result;
        }
        result | self.sym_sym_level(call, n, side_a, side_b, Some(d), false)
    }

    /// The constraint loop "DCM2_sym_sym_ladder" of a new SYMMETRIC d node `implied` (0xa95018 and 0xa956e6): if
    /// `collect_constraint_loops(0)` (0x316130) is true, the loop has the d nodes of `stack`, the d node `from`, and
    /// `implied` (`add_implied`). The port keeps the members in [`super::super::plan::PlanState::symmetry_star_loops`].
    /// O(m) for m members.
    fn sym_sym_loop(&mut self, implied: Id<DNode>, stack: &[Id<DNode>], from: Option<Id<DNode>>) {
        let p = self.partition_of_d(implied);
        if !self.collect_constraint_loops(p, 0) {
            return;
        }
        let mut members = stack.to_vec();
        members.extend(from);
        members.push(implied);
        self.partitions[p].plan.symmetry_star_loops.push(members);
    }

    /// The symmetry star of the type 40 d node `d` (slot 288). O(1).
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a symmetry star.
    fn rung_star(&self, d: Id<DNode>) -> Id<GNode> {
        self.symmetry_star_of_d(d)
            .expect("a d node of a rung of sym_sym_ladder is a star d node of a symmetry star")
    }

    /// The third star d node (+544) of the star of the type 40 d node `d`: the type 41 d node that the stack of the
    /// constraint loop of `sym_sym_ladder` gets. O(1).
    fn ladder_third(&self, d: Id<DNode>) -> Id<DNode> {
        self.star_d_nodes(self.rung_star(d))[2]
    }

    /// The static `first_visit(a, b, n, s4, s5, s6)` (0xa8d650) with the visited stacks of `call`: `false` if a level
    /// with an axis of the class of `n` (+144, more than 0) had the pair (`a`, `b`). O(l) in the levels.
    ///
    /// For each level (G, H, axis) with the class of `n`: if G has the class of `a`, the result is `false` if H has
    /// the class of `b`, or if `a`, `b`, and H have one class. If G has the class of `b` (and not of `a`), the result is
    /// `false` if H has the class of `a`. Each class is more than 0. If `a` is a point, a circle, or the type 12, the
    /// result is also `false` if G is concentric to `a` and H to `b`, or G to `b` and H to `a` (0x48d0f0).
    fn sym_sym_first_visit(&self, call: &LadderCall<'_>, a: Id<GNode>, b: Id<GNode>, n: Id<GNode>) -> bool {
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let (ca, cb, cn) = (class(a), class(b), class(n));
        let centre = matches!(self.geometry(a).kind.0, 0 | 2 | 12);
        !call.visited.iter().any(|&[g, h, axis]| {
            let c_axis = class(axis);
            if c_axis <= 0 || c_axis != cn {
                return false;
            }
            let (cg, ch) = (class(g), class(h));
            if cg > 0 && ch > 0 {
                if cg == ca && (ch == cb || (ca == cb && ca == ch)) {
                    return true;
                }
                if cg != ca && cg == cb && ch == ca {
                    return true;
                }
            }
            centre
                && ((self.concentric(g, a) && self.concentric(h, b))
                    || (self.concentric(g, b) && self.concentric(h, a)))
        })
    }

    /// The static `symmetry_bond(a, b, axis)` (0xa8d830): the d node of the first bond of
    /// `collect_active_symmetries(a)` (with a new flag, read from its top) whose axis has the class of `axis` (+144,
    /// more than 0), and whose star partner has the class of `b` (more than 0), or is concentric (0x48d0f0) to `b`
    /// with the geometry type of `b`. O(b) in the bonds of the walk.
    ///
    /// This function is not `DCM2_g_node::symmetry_bond` (0xade560, [`Self::symmetry_bond`]).
    fn ladder_symmetry_bond(&self, a: Id<GNode>, b: Id<GNode>, axis: Id<GNode>) -> Option<Id<DNode>> {
        let mut stack = Vec::new();
        self.collect_active_symmetries(a, &mut HashSet::new(), &mut stack);
        stack.iter().rev().find_map(|&h| {
            let d = self.bonds[h].d_node;
            let c = self.g_nodes[self.star_axis(d)].identity_class;
            if c <= 0 || c != self.g_nodes[axis].identity_class {
                return None;
            }
            self.partner_matches(self.star_partner(h), b).then_some(d)
        })
    }

    /// The partner test of the static `symmetry_bond` (0xa8d830) and of the passive walk of `sym_sym_ladder`: `q`
    /// has the class of `b` (+144, more than 0), or `q` is concentric to `b` (0x48d0f0) with the geometry type of
    /// `b`. O(1).
    ///
    /// The type test is slot 3 of the geometries (`alias`, [`GeometryKind::class_alias`]): a point and a circle of
    /// one concentric class pass it. Measured with `gdb` in the `matrix` session of the seed 2140: in the second
    /// level of the ladder of the star of the points 2 and 6, the static `symmetry_bond` of the point 3, a circle C,
    /// and the axis 11 finds the SYMMETRIC of the points 3 and 4 about 11, because the point 4 and the circle C have
    /// the concentric class 15. With the type of the geometry, the port made the SYMMETRIC of 3 and 4 about 11 again
    /// in each pass, `prune_identical` pruned it, and the rules did not end.
    fn partner_matches(&self, q: Id<GNode>, b: Id<GNode>) -> bool {
        let c = self.g_nodes[q].identity_class;
        (c > 0 && c == self.g_nodes[b].identity_class)
            || (self.concentric(q, b) && self.geometry(q).kind.class_alias() == self.geometry(b).kind.class_alias())
    }

    /// `true` if slot 3 of the geometry of `g` (`alias`, [`GeometryKind::class_alias`]) gives 0: a point, a circle,
    /// a fixed-radius circle, or a circular pattern. O(1).
    fn alias_point(&self, g: Id<GNode>) -> bool {
        self.geometry(g).kind.class_alias() == GeometryKind::POINT
    }

    /// The passive walk of `sym_sym_ladder` (0xa95146 thru 0xa95250): `collect_passive_symmetries(a)` (0xadf450, with
    /// a new flag, [`Self::collect_passive_symmetries`]), read from its top. The result is `true` for the first
    /// bond whose axis has the class of `n` (+144, more than 0) and whose star partner passes
    /// [`Self::partner_matches`] with `b`. O(b) in the bonds of the walk.
    fn passive_rung_symmetry(&self, a: Id<GNode>, b: Id<GNode>, n: Id<GNode>) -> bool {
        let mut stack = Vec::new();
        self.collect_passive_symmetries(a, &mut HashSet::new(), &mut stack);
        stack.iter().rev().any(|&h| {
            let c = self.g_nodes[self.star_axis(self.bonds[h].d_node)].identity_class;
            c > 0 && c == self.g_nodes[n].identity_class && self.partner_matches(self.star_partner(h), b)
        })
    }

    /// `DCM2_g_node::collect_passive_symmetries(stack, flag)` (0xadf450) of `g`: the walk of
    /// [`Self::collect_active_symmetries`] through the first (active count, +16) bonds of each node, with the identity
    /// bonds (bit 0 of d +296) and the CONCENTRIC bonds (the type 2) between two nodes of the alias 0 (geometry slot 3). Each node pushes
    /// the bonds of the type 40 after its active bonds (the passive bonds), in the sequence of the list. A node in
    /// `flagged` does nothing, and each node leaves `flagged` at its end. O(b) in the bonds of the walk.
    pub(super) fn collect_passive_symmetries(
        &self,
        g: Id<GNode>,
        flagged: &mut HashSet<Id<GNode>>,
        out: &mut Vec<Id<Bond>>,
    ) {
        if !flagged.insert(g) {
            return;
        }
        let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds);
        let count = usize::try_from(self.g_nodes[g].bond_counts.0[0]).unwrap_or(0);
        let point = |x: Id<GNode>| self.alias_point(x);
        for &h in bonds.iter().take(count) {
            let d = &self.d_nodes[self.bonds[h].d_node];
            let other = self.other_node(h);
            if d.flags & D_IDENTITY != 0 || (point(g) && d.kind == ConstraintKind::CONCENTRIC && point(other)) {
                self.collect_passive_symmetries(other, flagged, out);
            }
        }
        out.extend(
            bonds
                .iter()
                .skip(count)
                .filter(|&&h| self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::SYMMETRY),
        );
        flagged.remove(&g);
    }

    /// `DCM2_g_node_util::axis_of_pair(a, b, &h, r)` (0x609c80): the axis (slot 287) of the first bond h of
    /// `collect_active_symmetries(a)` (with a new flag, read from its top) whose star partner has the class of `b`
    /// (+144, more than 0) or is concentric to `b` (0x48d0f0). If `a` is a line, the axis direction u (slot 52 with
    /// `(true, true)`) must also give `|u % r| >= 0.707`. The result is (axis, h), or `None`. O(b) in the bonds of the
    /// walk.
    fn axis_of_pair(&self, a: Id<GNode>, b: Id<GNode>, r: d3u::geom::Vec2) -> Option<(Id<GNode>, Id<Bond>)> {
        let mut stack = Vec::new();
        self.collect_active_symmetries(a, &mut HashSet::new(), &mut stack);
        let view = self.bond_globals().view;
        let cb = self.g_nodes[b].identity_class;
        stack.iter().rev().find_map(|&h| {
            let q = self.star_partner(h);
            let c = self.g_nodes[q].identity_class;
            if !((c > 0 && c == cb) || self.concentric(q, b)) {
                return None;
            }
            let x = self.star_axis(self.bonds[h].d_node);
            if self.geometry(a).kind != GeometryKind::LINE {
                return Some((x, h));
            }
            let u = self.bond_geometry(x).line_direction(&view, true, true);
            (u.dot(r).abs() >= AXIS_OF_PAIR_COSINE).then_some((x, h))
        })
    }

    /// `DCM2_imply_sym_sym_ladder_alignments(a1, a2, a3, a4, a5, a6, a7, a8)` (0x268880) with the d nodes `a1`
    /// (`from`), `a2` and `a3` (the symmetries of the rung), and `a4`, and the bytes of `bytes`. The result is
    /// (the result of the function, the output byte a7). O(1) calls of the pair functions.
    ///
    /// S1 thru S4 are the SYMMETRIC d nodes (+560 of the star) of the four d nodes. The function returns 0 with no act
    /// if `a1` is null, if gact of the star of `a1` is not a line or an ellipse (the type without bit 1 is 1), if `a2`
    /// and `a3` are null, if an end of S1 or of S4 has the internal status 2 (`DCM2_s_node::status`), or if the class
    /// tests of the ends do not find the partners. a7 becomes 0 after the test of gact.
    ///
    /// The partners: g1 and g2 are the ends of S1, g3 and g4 the ends of S4. Each class (+144) must be more than 0.
    ///
    /// - With S2 and S3: the partner of each of g1 thru g4 is the first end of S2 or S3 (the ends of S2 first) with
    ///   its class. The parallel pairs are (g, partner) for each g that is not its partner, in the sequence g1 thru g4.
    /// - With one of them (S, with the ends e1 and e2): the partners m1 of g1 and m2 of g2 are the first of g3, g4,
    ///   e1, and e2 with the class. A `DCM2_auto_reset_flag` marks m1 and m2. A is g3, or g4 if g3 is marked, and B is
    ///   e1, or e2 if e1 is marked. The parallel pairs are (g1, m1), (g2, m2), and (A, B), each if its two nodes are
    ///   different.
    ///
    /// Then the symmetric pairs of S1, S2, S3, and S4 (each that is not null), and a negative pair with a8. If no
    /// symmetric pair has a sign ([`Self::pair_sign`]), the result is 0 with no act. Else
    /// [`Self::align_non_aligned_pairs`] with a5. Its result 0 gives 1 and its result 1 gives 0. Its result 2 (a
    /// contradiction) gives 0: with a6, `set_symmetry_not_resolvable` ([`Self::set_symmetry_not_resolvable`]) of S1,
    /// S2, S3, and S4 (each that is not null). Then a7 becomes 1.
    ///
    /// Measured with `gdb` in `cad` 12848, 23573, and 27006 (411 calls): each call makes the pairs, and no symmetric
    /// pair has a sign.
    ///
    /// # Panics
    ///
    /// As [`Self::pair_set_from_physical`].
    fn imply_sym_sym_ladder_alignments(
        &mut self,
        a1: Option<Id<DNode>>,
        a2: Option<Id<DNode>>,
        a3: Option<Id<DNode>>,
        a4: Id<DNode>,
        bytes: LadderAlignments,
    ) -> (bool, bool) {
        let Some(a1) = a1 else {
            return (false, false);
        };
        let (gact, _, _) = self.symmetry_star_nodes(a1);
        if self.geometry(gact).kind.0 & !2 != 1 {
            return (false, false);
        }
        let Some(mut pairs) = self.ladder_alignable_pairs(a1, a2, a3, a4) else {
            return (false, false);
        };
        if bytes.negative {
            pairs.push(AlignablePair::Negative);
        }
        if !pairs.iter().any(|&p| p.is_symmetric() && self.pair_sign(p) != 0) {
            return (false, false);
        }
        match self.align_non_aligned_pairs(&pairs, bytes.check_only) {
            AlignResult::Aligned => (true, false),
            AlignResult::Open => (false, false),
            AlignResult::Contradiction => {
                if bytes.unresolvable {
                    for &pair in &pairs {
                        if let AlignablePair::Symmetric(s) = pair {
                            self.set_symmetry_not_resolvable(s);
                        }
                    }
                }
                (false, true)
            }
        }
    }

    /// The pairs of `DCM2_imply_sym_sym_ladder_alignments` (0x268880) before the negative pair: the parallel pairs of
    /// the partners and the symmetric pairs, or `None` for a return with no act. Refer to
    /// [`Self::imply_sym_sym_ladder_alignments`]. O(1).
    fn ladder_alignable_pairs(
        &self,
        a1: Id<DNode>,
        a2: Option<Id<DNode>>,
        a3: Option<Id<DNode>>,
        a4: Id<DNode>,
    ) -> Option<Vec<AlignablePair>> {
        let origin = |d: Id<DNode>| {
            self.g_nodes[self.rung_star(d)]
                .star
                .as_ref()
                .expect("a star g node has its data")
                .origin
        };
        let ends = |d: Id<DNode>| self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let s1 = origin(a1);
        let (s2, s3) = (a2.map(origin), a3.map(origin));
        let s4 = origin(a4);
        if s2.is_none() && s3.is_none() {
            return None;
        }
        let [g1, g2] = ends(s1);
        let [g3, g4] = ends(s4);
        if [g1, g2, g3, g4].into_iter().any(|g| self.s_status(g) == 2) {
            return None;
        }
        let partner = |g: Id<GNode>, pool: &[Id<GNode>]| {
            let c = class(g);
            if c > 0 {
                pool.iter().copied().find(|&e| class(e) == c)
            } else {
                None
            }
        };
        let mut pairs = Vec::new();
        let mut parallel = |a: Id<GNode>, b: Id<GNode>| {
            if a != b {
                pairs.push(AlignablePair::Parallel(a, b));
            }
        };
        if let (Some(x), Some(y)) = (s2, s3) {
            let pool = [ends(x), ends(y)].concat();
            let m1 = partner(g1, &pool)?;
            let m2 = partner(g2, &pool)?;
            let m3 = partner(g3, &pool)?;
            let m4 = partner(g4, &pool)?;
            for (g, m) in [(g1, m1), (g2, m2), (g3, m3), (g4, m4)] {
                parallel(g, m);
            }
        } else {
            let [e1, e2] = ends(s2.or(s3).expect("S2 or S3 is not null"));
            let pool = [g3, g4, e1, e2];
            let m1 = partner(g1, &pool)?;
            let m2 = partner(g2, &pool)?;
            let marked = [m1, m2];
            let side_a = if marked.contains(&g3) { g4 } else { g3 };
            let side_b = if marked.contains(&e1) { e2 } else { e1 };
            parallel(g1, m1);
            parallel(g2, m2);
            parallel(side_a, side_b);
        }
        pairs.extend(
            [Some(s1), s2, s3, Some(s4)]
                .into_iter()
                .flatten()
                .map(AlignablePair::Symmetric),
        );
        Some(pairs)
    }

    /// `DCM2_g_node::collect_active_symmetries(stack, flag)` (0xadef90) of `g`: push the active SYMMETRY bonds (the
    /// type 40) of `g` onto `out`, in the sequence of the list, and continue on the other node of each identity bond
    /// (bit 0 of d +296) and of each CONCENTRIC bond between two nodes of the alias 0 (geometry slot 3). O(b) for b
    /// bonds of the walk, more if a node is on two paths.
    ///
    /// The walk does nothing for a node in `flagged`. Else the node goes into `flagged` at the start and leaves it at
    /// the end, thus the flag stops a cycle only: a node on two paths gets two walks.
    ///
    /// This function is not `store_all_active(40)` (0x5ea880): it pushes a bond to a node of the same identity
    /// class, and it follows the CONCENTRIC bonds.
    pub(super) fn collect_active_symmetries(
        &self,
        g: Id<GNode>,
        flagged: &mut HashSet<Id<GNode>>,
        out: &mut Vec<Id<Bond>>,
    ) {
        if !flagged.insert(g) {
            return;
        }
        let point = |x: Id<GNode>| self.geometry(x).kind.class_alias() == GeometryKind::POINT;
        for h in self.active_bonds(g) {
            let d = &self.d_nodes[self.bonds[h].d_node];
            let other = self.other_node(h);
            if d.kind == ConstraintKind::SYMMETRY {
                out.push(h);
            } else if d.flags & D_IDENTITY != 0 || (point(g) && d.kind == ConstraintKind::CONCENTRIC && point(other)) {
                self.collect_active_symmetries(other, flagged, out);
            }
        }
        flagged.remove(&g);
    }

    /// `DCM2_prune_centre_part_symmetries(list, a2)` (0xa96c60, the call at 0xa813bd) on `system_dimension_list`, in
    /// its sequence. The result is the OR of the results of the rule. O(d·b²).
    ///
    /// For each type 41 d node with an active first bond, with slot 304 (`active_centre_component`, 0x9cb590) true,
    /// and whose gact (slot 282) is not a line: the static `prune_centre_part_symmetries(gact, goth, axis, a2)`
    /// (0xa91de0, [`Self::prune_centre_part_symmetries`]). The axis is the node of the first bond, and goth is slot
    /// 283.
    ///
    /// # Panics
    ///
    /// As [`Self::prune_centre_part_symmetries`].
    pub(in crate::system) fn prune_centre_part_symmetry_list(&mut self, list: &[Id<DNode>], a2: bool) -> bool {
        let mut result = false;
        for &d in list {
            let first = self.d_nodes[d].bonds[0];
            if self.bonds[first].passive || self.d_nodes[d].kind.0 != AXIS_SYMMETRY || !self.star_active_centre(d) {
                continue;
            }
            let (gact, goth, _) = self.symmetry_star_nodes(d);
            if self.geometry(gact).kind != GeometryKind::LINE {
                let axis = self.bonds[first].g_node;
                result |= self.prune_centre_part_symmetries(gact, goth, axis, a2);
            }
        }
        result
    }

    /// The static `prune_centre_part_symmetries(gact, goth, axis, a4)` (0xa91de0). The result is 0 in each path of
    /// the port. O(b²) for b bonds of the walks.
    ///
    /// 1. The SYMMETRY bonds of the concentric set of gact (`store_bonds_along(1, 40)`, 0x5ed340,
    ///    [`Self::store_bonds_along`]), with `keep_active_centres` (0xa91990): only the active bonds whose d node has
    ///    slot 304 true stay, in the same sequence.
    /// 2. For each such bond from the top of the stack: if goth is concentric (`DCM2_g_node::concentric`, 0x48d0f0)
    ///    with the star partner of the bond, slot 304 of its d node is true, and the axis of the d node (slot 287)
    ///    has the identity class of `axis` (more than 0), the d node is a candidate. The candidate with the largest
    ///    `DCM2_rate_part` (0x8473f0, more than the last largest, from −1) is the best.
    /// 3. For each CONCENTRIC bond of gact (`store_all_active(2)`, 0x5ea880) to an ellipse: the active SYMMETRY bonds
    ///    of the ellipse (`store_all_active(40)`).
    /// 4. Each candidate other than the best, whose first bond is on a point, a circle, or the type 12 if `a4` is
    ///    true (on other types if `a4` is false), gets slot 267 (`prune_centre_component`, 0x9cb710), and the result
    ///    is 1.
    ///
    /// With one candidate, that candidate is the best: its rate is the sum of the creation numbers (g node slot 22,
    /// 0x5e5290, not negative) of the two ends divided by 2n + 1 (n from the system +2696, +36), plus 50, 40, or 28
    /// minus the geometry type, thus more than −1. Thus the step 4 does nothing.
    ///
    /// Measured with `gdb` (399 calls with `a4` true in the 39 models of the sample, and the 6 recorded scenarios):
    /// gact and goth are points, and the step 2 gives one candidate, the star itself (the rates 28.19 thru 50.43). In
    /// 22 CAD models (for example 132), gact has a CONCENTRIC bond to an ellipse, and the ellipse has no SYMMETRY bond
    /// (the call at 0xa921a5 and no call at 0xa921cb).
    ///
    /// # Panics
    ///
    /// For a SYMMETRY bond of an ellipse in the step 3 (the star partner at 0xa921cb, the walk of the ellipse
    /// symmetries): task B.4. For two candidates or more if one of them passes the test of the step 4 (the prune at
    /// 0xa9215b): task B.4. The port has no `DCM2_rate_part`, thus this panic is wider than the act of the original,
    /// which does not prune the best candidate.
    fn prune_centre_part_symmetries(&self, gact: Id<GNode>, goth: Id<GNode>, axis: Id<GNode>, a4: bool) -> bool {
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let mut bonds = self.store_bonds_along(gact, ALONG_CONCENTRIC, ConstraintKind::SYMMETRY);
        bonds.retain(|&h| !self.bonds[h].passive && self.star_active_centre(self.bonds[h].d_node));
        let candidates: Vec<Id<DNode>> = bonds
            .iter()
            .rev()
            .filter(|&&h| {
                let d = self.bonds[h].d_node;
                self.concentric(goth, self.star_partner(h))
                    && self.star_active_centre(d)
                    && class(axis) > 0
                    && class(self.star_axis(d)) == class(axis)
            })
            .map(|&h| self.bonds[h].d_node)
            .collect();
        let mut concentric = Vec::new();
        self.store_active_bonds_of_kind(gact, ConstraintKind::CONCENTRIC, None, &mut concentric);
        for h in concentric.into_iter().rev() {
            let other = self.other_node(h);
            if self.geometry(other).kind != GeometryKind::ELLIPSE {
                continue;
            }
            let mut stars = Vec::new();
            self.store_active_bonds_of_kind(other, ConstraintKind::SYMMETRY, None, &mut stars);
            assert!(
                stars.is_empty(),
                "the SYMMETRY bonds of the ellipse {other:?} concentric to {gact:?} in prune_centre_part_symmetries \
                 (0xa921cb) come with task B.4"
            );
        }
        let point_like = |d: Id<DNode>| {
            let g = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            let kind = self.geometry(g).kind.0;
            kind == GeometryKind::FIXED_RADIUS_CIRCLE.0 || kind & !2 == 0
        };
        assert!(
            candidates.len() < 2 || candidates.iter().all(|&d| point_like(d) != a4),
            "the prune_centre_component (0xa9215b) of the candidates {candidates:?} of prune_centre_part_symmetries \
             (0xa91de0) comes with task B.4"
        );
        false
    }

    /// `DCM2_g_node::store_bonds_along(along, kind, stack)` (0x5ed340, with `store_bonds_along2`, 0x5e29b0) of `g`:
    /// the bonds of the type `kind` of the set of `g` along the bond type `along`, in the sequence of the pushes.
    /// O(n + b) for n nodes and b bonds of the walk.
    ///
    /// The walk flags `g`. Each bond of `g` (also a passive bond) goes onto the stack if its other node is not
    /// flagged, its d node is not ignored (`DCM2_d_node::ignore`, 0x40b290), has the type `kind`, and is not an along
    /// bond (the bit `along` of d +284). Then the walk continues on the other node of each active along bond. At the
    /// end, a second walk removes the flags.
    ///
    /// This function is not `store_active_along` (0x5eb570): that function reads the active bonds only, with no type
    /// and no `ignore`.
    pub(super) fn store_bonds_along(&self, g: Id<GNode>, along: u32, kind: ConstraintKind) -> Vec<Id<Bond>> {
        let mut flagged = HashSet::new();
        let mut stack = Vec::new();
        self.store_bonds_along_walk(g, along, kind, &mut flagged, &mut stack);
        stack
    }

    /// One node of [`Self::store_bonds_along`] (`store_bonds_along2` with a stack).
    fn store_bonds_along_walk(
        &self,
        g: Id<GNode>,
        along: u32,
        kind: ConstraintKind,
        flagged: &mut HashSet<Id<GNode>>,
        stack: &mut Vec<Id<Bond>>,
    ) {
        if !flagged.insert(g) {
            return;
        }
        let along_bond = |h: Id<Bond>| (self.d_nodes[self.bonds[h].d_node].properties >> along) & 1 != 0;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if !flagged.contains(&self.other_node(h))
                && !self.d_ignore(d)
                && self.d_nodes[d].kind == kind
                && !along_bond(h)
            {
                stack.push(h);
            }
        }
        for h in self.active_bonds(g) {
            if along_bond(h) {
                self.store_bonds_along_walk(self.other_node(h), along, kind, flagged, stack);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use d3u::geom::Vec2;
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::{LadderAlignments, LadderCall};
    use crate::model::arena::Id;
    use crate::model::kinds::ConstraintKind;
    use crate::system::System;
    use crate::system::nodes::{Bond, DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the shapes 1, 2, ... in this sequence. Each g node gets its own identity class, from 1.
    fn system(shapes: &[Shape]) -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (a, &shape) in (1..).zip(shapes) {
            s.app.shapes.insert(a, shape);
        }
        let g: Vec<_> = (1..=shapes.len())
            .map(|a| s.add_g(AppPtr::from_addr(a)).unwrap())
            .collect();
        for (class, &x) in (1..).zip(&g) {
            s.g_nodes[x].identity_class = class;
        }
        (s, g)
    }

    /// The active d node `a` of the type `kind` between `x` and `y`.
    fn constraint(s: &mut System<TestApp>, a: usize, kind: DType, x: Id<GNode>, y: Id<GNode>) -> Id<DNode> {
        s.app.dimensions.insert(a, (kind, 0.0));
        let d = s.add_d(AppPtr::from_addr(a), x, y).expect("a d node");
        s.activate(d);
        d
    }

    /// The SYMMETRIC `a` of `x` and `y` about `axis`, with its star. The result is the type 41 star d node.
    fn symmetric(s: &mut System<TestApp>, a: usize, x: Id<GNode>, y: Id<GNode>, axis: Id<GNode>) -> Id<DNode> {
        s.app.dimensions.insert(a, (DType::Symmetric, 0.0));
        let d = s.add_d3(AppPtr::from_addr(a), x, y, axis).expect("a SYMMETRIC");
        s.prepare_symmetric_for_resolve(d, true);
        s.star_d_nodes(s.d_nodes[d].star.expect("the star"))[2]
    }

    /// The points 1 and 2 symmetric about the line 3 (the x axis). The points have the concentric classes (+152) 1
    /// and 2.
    fn points_star() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let (mut s, g) = system(&[
            Shape::Point([0.5, 1.0]),
            Shape::Point([0.5, -1.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
        ]);
        let d3 = symmetric(&mut s, 10, g[0], g[1], g[2]);
        s.g_nodes[g[0]].classes[1] = 1;
        s.g_nodes[g[1]].classes[1] = 2;
        (s, g, d3)
    }

    /// The vertical lines 1 and 2 symmetric about the line 3 (the x axis). The parallel classes (+148) make the two
    /// lines perpendicular to the axis, thus each line is symmetric to itself about the axis.
    fn perpendicular_lines() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let (mut s, g) = system(&[
            Shape::Line([1.0, 0.0], [0.0, 1.0]),
            Shape::Line([2.0, 0.0], [0.0, 1.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
        ]);
        let d3 = symmetric(&mut s, 10, g[0], g[1], g[2]);
        s.g_nodes[g[0]].classes[0] = -2;
        s.g_nodes[g[1]].classes[0] = -2;
        s.g_nodes[g[2]].classes[0] = 2;
        (s, g, d3)
    }

    /// The points 1 and 2 symmetric about the line 3, the circles 4 and 5 symmetric about the same line, a CONCENTRIC
    /// of 1 and 4, and a CONCENTRIC of 2 and 5. The concentric classes (+152) are 1 for 1 and 4, and 2 for 2 and 5.
    fn concentric_stars() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let (mut s, g) = system(&[
            Shape::Point([0.5, 1.0]),
            Shape::Point([0.5, -1.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Circle([0.5, 1.0], 0.25),
            Shape::Circle([0.5, -1.0], 0.25),
        ]);
        constraint(&mut s, 11, DType::Concentric, g[3], g[0]);
        constraint(&mut s, 12, DType::Concentric, g[4], g[1]);
        let d3 = symmetric(&mut s, 10, g[0], g[1], g[2]);
        symmetric(&mut s, 13, g[3], g[4], g[2]);
        for (x, class) in [(0, 1), (3, 1), (1, 2), (4, 2)] {
            s.g_nodes[g[x]].classes[1] = class;
        }
        (s, g, d3)
    }

    /// The d node types of the bonds, in the sequence of the bonds.
    fn kinds(s: &System<TestApp>, bonds: &[Id<Bond>]) -> Vec<i32> {
        bonds.iter().map(|&h| s.d_nodes[s.bonds[h].d_node].kind.0).collect()
    }

    /// The collect of [`System::collect_active_symmetries`] from `g` with no flagged node.
    fn collect(s: &System<TestApp>, g: Id<GNode>) -> Vec<Id<Bond>> {
        let mut flagged = HashSet::new();
        let mut out = Vec::new();
        s.collect_active_symmetries(g, &mut flagged, &mut out);
        assert!(flagged.is_empty(), "the walk removes its flags");
        out
    }

    /// The circle 4 has no SYMMETRY bond, but the CONCENTRIC to the point 1 (two nodes of the alias 0) takes the walk
    /// to the star bond of the point. The CONCENTRIC of the ellipse 5 (the alias 3) and the circle is not a path. The
    /// COINCIDENT of the point 6 and the point 1 takes the walk only with its identity bit (bit 0 of +296). A flagged
    /// node gives nothing.
    #[test]
    fn the_collect_goes_through_an_identity_and_a_concentric_of_two_centres() {
        let (mut s, g) = system(&[
            Shape::Point([0.5, 1.0]),
            Shape::Point([0.5, -1.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Circle([0.5, 1.0], 0.25),
            Shape::Ellipse([0.5, 1.0], [1.0, 0.0], 0.5, 0.25),
            Shape::Point([0.5, 1.0]),
        ]);
        constraint(&mut s, 11, DType::Concentric, g[3], g[0]);
        constraint(&mut s, 12, DType::Concentric, g[4], g[3]);
        let coincident = constraint(&mut s, 14, DType::Coincident, g[5], g[0]);
        symmetric(&mut s, 10, g[0], g[1], g[2]);
        let star_bond = collect(&s, g[0]);
        assert_eq!(kinds(&s, &star_bond), [40], "the star bond of the point");
        assert_eq!(collect(&s, g[3]), star_bond);
        assert_eq!(
            collect(&s, g[4]),
            [],
            "the CONCENTRIC of the ellipse (alias 3) is not a path"
        );
        assert_ne!(
            s.d_nodes[coincident].flags & 1,
            0,
            "a COINCIDENT of two points is an identity"
        );
        assert_eq!(collect(&s, g[5]), star_bond, "an identity is a path");
        s.d_nodes[coincident].flags &= !1;
        assert_eq!(collect(&s, g[5]), [], "a COINCIDENT with no identity bit is not a path");
        let mut flagged = HashSet::from([g[0]]);
        let mut out = Vec::new();
        s.collect_active_symmetries(g[3], &mut flagged, &mut out);
        assert!(out.is_empty(), "a flagged node stops the walk");
        assert_eq!(flagged, HashSet::from([g[0]]));
    }

    /// The measured path: each end has one symmetry, the star itself. The axis of the bond of goth has the class of
    /// the axis, thus the rung goes to the next bond, and the result is 0.
    #[test]
    fn the_ladder_of_a_single_star_gives_0() {
        let (mut s, g, d3) = points_star();
        assert!(!s.prune_symmetries(&[d3]));
        let mut flagged = HashSet::new();
        assert!(!s.sym_sym_ladder(g[2], g[0], g[1], &mut flagged, None, d3, None));
        assert!(flagged.is_empty());
        // Two ends in one identity class: the result is 0 before the walk.
        s.g_nodes[g[1]].identity_class = 1;
        assert!(!s.sym_sym_ladder(g[2], g[0], g[1], &mut flagged, None, d3, None));
    }

    /// Two lines perpendicular to the axis: the first pass and the self symmetry of goth give the rungs on the axis,
    /// and the class of the axis gives the next bond.
    #[test]
    fn a_self_symmetric_end_gives_a_rung_on_the_axis() {
        let (mut s, g, d3) = perpendicular_lines();
        assert!(s.self_symmetric(g[0], g[2]) && s.self_symmetric(g[1], g[2]));
        assert!(!s.prune_symmetries(&[d3]));
    }

    /// With no identity class on the axis, the rungs pass the three class tests. But the images of each rung are the
    /// two ends of the star, thus they have one identity class, and the ladder gives 0 with no act.
    #[test]
    fn a_rung_of_the_star_itself_gives_no_act() {
        let (mut s, g, d3) = perpendicular_lines();
        s.g_nodes[g[2]].identity_class = 0;
        let count = s.d_nodes.len();
        assert!(!s.prune_symmetries(&[d3]));
        let list = s.partitions[s.partition_of_d(d3)].system_dimensions;
        let mut flagged = HashSet::new();
        let mut stop = true;
        assert!(!s.sym_sym_ladder(g[2], g[0], g[1], &mut flagged, Some(list), d3, Some(&mut stop)));
        assert!(!stop, "the ladder clears the stop byte");
        assert_eq!(s.d_nodes.len(), count, "no new d node");
    }

    /// The static `symmetry_bond` finds the star bond of the point 1 with the partner 2 about the axis 3. Another
    /// partner or an axis of another class gives `None`.
    #[test]
    fn the_static_symmetry_bond_reads_the_partner_and_the_axis_class() {
        let (mut s, g, d3) = points_star();
        let star = s.symmetry_star_of_d(d3).expect("the star");
        let found = s.ladder_symmetry_bond(g[0], g[1], g[2]).expect("the star bond");
        assert_eq!(s.rung_star(found), star);
        assert_eq!(s.d_nodes[found].kind, ConstraintKind::SYMMETRY);
        assert_eq!(s.ladder_symmetry_bond(g[0], g[2], g[2]), None);
        s.g_nodes[g[2]].identity_class = 0;
        assert_eq!(s.ladder_symmetry_bond(g[0], g[1], g[2]), None);
    }

    /// The passive walk pushes the passive SYMMETRY bonds only, and the active walk the active bonds only.
    #[test]
    fn the_passive_collect_reads_the_bonds_after_the_active_count() {
        let (mut s, g, _) = points_star();
        let active = collect(&s, g[0]);
        assert_eq!(kinds(&s, &active), [40]);
        let mut passive = Vec::new();
        s.collect_passive_symmetries(g[0], &mut HashSet::new(), &mut passive);
        assert_eq!(passive, []);
        assert!(!s.passive_rung_symmetry(g[0], g[1], g[2]));
        s.passify_bond(active[0]);
        assert_eq!(collect(&s, g[0]), []);
        s.collect_passive_symmetries(g[0], &mut HashSet::new(), &mut passive);
        assert_eq!(passive, active);
        assert!(s.passive_rung_symmetry(g[0], g[1], g[2]));
    }

    /// A level with the pair (1, 2) about an axis of the class of 3 makes the pair and its reverse a second visit.
    /// Another axis class is a first visit.
    #[test]
    fn first_visit_finds_a_pair_of_an_earlier_level() {
        let (s, g, _) = points_star();
        let mut flagged = HashSet::new();
        let call = LadderCall {
            list: None,
            visited: vec![[g[0], g[1], g[2]]],
            depth: 1,
            flagged: &mut flagged,
            stop: false,
        };
        assert!(!s.sym_sym_first_visit(&call, g[0], g[1], g[2]));
        assert!(!s.sym_sym_first_visit(&call, g[1], g[0], g[2]));
        assert!(s.sym_sym_first_visit(&call, g[0], g[2], g[2]));
        assert!(s.sym_sym_first_visit(&call, g[0], g[1], g[0]));
    }

    /// For a point, `axis_of_pair` gives the axis of the star with no direction test. For a line, the axis direction
    /// must be approximately parallel to the reflected direction.
    #[test]
    fn axis_of_pair_tests_the_direction_of_a_line() {
        let (s, g, _) = points_star();
        let (axis, _) = s.axis_of_pair(g[0], g[1], Vec2::new(0.0, 1.0)).expect("the axis");
        assert_eq!(axis, g[2]);
        assert!(s.axis_of_pair(g[0], g[2], Vec2::new(1.0, 0.0)).is_none());
        let (s, g, _) = perpendicular_lines();
        assert_eq!(s.axis_of_pair(g[0], g[1], Vec2::new(1.0, 0.0)).map(|x| x.0), Some(g[2]));
        assert_eq!(s.axis_of_pair(g[0], g[1], Vec2::new(0.6, 0.8)), None);
    }

    /// The alignments of a rung give 0 with no `from`, and for a star whose gact is not a line or an ellipse.
    #[test]
    fn the_ladder_alignments_return_early() {
        let bytes = LadderAlignments {
            check_only: false,
            unresolvable: true,
            negative: false,
        };
        let none = (false, false);
        let (mut s, g, d3) = points_star();
        let star = s.symmetry_star_of_d(d3).expect("the star");
        let d40 = s.star_d_nodes(star)[0];
        assert_eq!(
            s.imply_sym_sym_ladder_alignments(None, Some(d40), None, d40, bytes),
            none
        );
        assert_eq!(s.geometry(g[0]).kind.0, 0);
        assert_eq!(
            s.imply_sym_sym_ladder_alignments(Some(d3), Some(d40), None, d40, bytes),
            none
        );
        let (mut s, _, d3) = perpendicular_lines();
        let star = s.symmetry_star_of_d(d3).expect("the star");
        let d40 = s.star_d_nodes(star)[0];
        assert_eq!(
            s.imply_sym_sym_ladder_alignments(Some(d3), None, None, d40, bytes),
            none
        );
        assert_eq!(
            s.imply_sym_sym_ladder_alignments(Some(d3), Some(d40), None, d40, bytes),
            none
        );
    }

    /// The walk along the CONCENTRIC from the circle finds the star bond of the point 1 and of the circle itself (the
    /// CONCENTRIC is an along bond and is not stored). A passive bond of the type also goes onto the stack.
    #[test]
    fn the_along_walk_stores_the_bonds_of_the_type_also_the_passive_bonds() {
        let (mut s, g, _) = concentric_stars();
        let along = s.store_bonds_along(g[3], 1, ConstraintKind::SYMMETRY);
        assert_eq!(kinds(&s, &along), [40, 40]);
        let ends: Vec<_> = along.iter().map(|&h| s.bonds[h].g_node).collect();
        assert_eq!(ends, [g[3], g[0]], "the circle first, then the point");
        assert_eq!(s.store_bonds_along(g[3], 1, ConstraintKind::CONCENTRIC), []);
        s.passify_bond(along[1]);
        assert_eq!(
            s.store_bonds_along(g[0], 1, ConstraintKind::SYMMETRY),
            [along[1], along[0]]
        );
    }

    /// The measured path of the centre rule: the star is the only candidate, thus the result is 0.
    #[test]
    fn the_centre_rule_of_a_single_star_gives_0() {
        let (mut s, g, d3) = points_star();
        assert!(s.star_active_centre(d3));
        assert!(!s.prune_centre_part_symmetry_list(&[d3], true));
        assert!(!s.prune_centre_part_symmetries(g[0], g[1], g[2], true));
    }

    /// Two concentric stars about one axis are two candidates. Each is on a point or a circle, thus with `a4` false
    /// no candidate gets the prune, and with `a4` true the rule stops by name.
    #[test]
    #[should_panic(expected = "of prune_centre_part_symmetries (0xa91de0) comes with task B.4")]
    fn two_candidates_on_centres_stop_the_centre_rule() {
        let (s, g, _) = concentric_stars();
        assert!(!s.prune_centre_part_symmetries(g[0], g[1], g[2], false));
        s.prune_centre_part_symmetries(g[0], g[1], g[2], true);
    }
}
