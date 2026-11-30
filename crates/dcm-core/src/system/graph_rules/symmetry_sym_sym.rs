//! `prune_symmetries` (0xa51c90) with `DCM2_sym_sym_ladder` (0xa99c50), and `DCM2_prune_centre_part_symmetries`
//! (0xa96c60) with `prune_centre_part_symmetries` (0xa91de0), in `DCM2_prune_implied_by_symmetry` (0xa810c0, task B.4,
//! part v).
//!
//! The two rules read the graph and change nothing in each measured call. The port has their read-only paths up to
//! the measured frontier and some branches more that only select nodes. Each branch that can lead to an act stops
//! with a named panic.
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
//!   prunes two type 40 d nodes with the status 14) and calls itself. None of these models is in the class "agree",
//!   and the port stops at the named panic of the class tests.
//! - In 22 CAD models gact has a CONCENTRIC bond to an ellipse, and the ellipse has no SYMMETRY bond.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::symmetry_ladder::SYSTEM_BUDGET;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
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

// The port has no recursion of `sym_sym_ladder`, thus the budget of the system goes down by one level only.
const _: () = assert!(SYSTEM_BUDGET - LEVEL_BUDGET >= 0);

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
    /// The flag of the port is a set of g nodes that starts with the star. The ladder of the port puts no node on
    /// the stack, thus the set has no effect after the call.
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
            result |= self.sym_sym_ladder(axis, gact, goth, &mut flagged);
        }
        result
    }

    /// The static `sym_sym_ladder(axis, gact, goth, ..., flag, null, null, d, true)` (0xa939f0) at the top level,
    /// with no list (a10) and no out byte (a9). The result is 0 in each path of the port. O(s²·b).
    ///
    /// 1. If gact and goth have one identity class (+144, more than 0), the result is 0.
    /// 2. The budget of the system (+2672) goes down by 2260 (it is not negative, refer to
    ///    [`super::symmetry_ladder`]). Gact, goth, and the axis go onto the three visited stacks.
    /// 3. A = `collect_active_symmetries(gact, flag)` and B = `collect_active_symmetries(goth, flag)` (0xadef90,
    ///    [`Self::collect_active_symmetries`]), each read from its top.
    /// 4. The first pass (v219 = −1): for each bond of B whose axis (slot 287) makes gact symmetric to itself
    ///    (`self_symmetric(axis, true, null)`, slot 261 and the node data slot 41), the rung has the axis of the bond
    ///    for the two axes, gact as the image of gact, and the star partner of the bond as the image of goth.
    /// 5. Then for each bond of A, with its axis X and its star partner P (the image of gact): if goth is symmetric
    ///    to itself about X, the rung is (X, X, P, goth). Else the first bond of B whose axis has the identity class
    ///    of X (more than 0) gives (X, X, P, its star partner). Else the first bond of B whose axis Y gives
    ///    `symmetric_with(Y, X, axis)` (0xade860) gives (X, Y, P, its star partner). Else no rung.
    /// 6. Each rung goes to the class tests ([`Self::sym_sym_class_tests`]).
    ///
    /// The selections read the graph only. In the CAD models of the module doc, the step 4, the first branch of the
    /// step 5, and the second branch with the axis of a second symmetry give rungs whose class tests give no next
    /// bond.
    ///
    /// Measured with `gdb` (554 calls in the 39 models of the sample, and the 6 recorded scenarios): the identity
    /// classes of gact and goth are different (for example 7 and 6, the axis 2, in `b4_comsol`). Each end has one
    /// active symmetry (the star itself), except in `comsol` 13512 (A of 2 bonds and B of 1, or A of 1 and B of 2).
    /// `self_symmetric` gives 0 in each call of the step 4 and of the step 5. The bond of B with the class of X is
    /// the bond of the star itself, thus X is the axis, and the first class test gives the next bond. In `comsol`
    /// 13512, the second symmetry of gact finds no bond of B, and `symmetric_with` gives 0. In `x2_comsol_mirror`,
    /// the self symmetry of a point goth walks through two other points of its identity class
    /// ([`Self::centre_on_line`]).
    ///
    /// # Panics
    ///
    /// As [`Self::sym_sym_class_tests`], [`Self::self_symmetric`], and [`Self::symmetric_with`].
    pub(super) fn sym_sym_ladder(
        &self,
        axis: Id<GNode>,
        gact: Id<GNode>,
        goth: Id<GNode>,
        flagged: &mut HashSet<Id<GNode>>,
    ) -> bool {
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        if class(gact) > 0 && class(goth) == class(gact) {
            return false;
        }
        let mut a = Vec::new();
        self.collect_active_symmetries(gact, flagged, &mut a);
        a.reverse();
        let mut b = Vec::new();
        self.collect_active_symmetries(goth, flagged, &mut b);
        b.reverse();
        let star_axis = |h: Id<Bond>| self.star_axis(self.bonds[h].d_node);
        for &hb in &b {
            let y = star_axis(hb);
            if self.self_symmetric(gact, y) {
                let rung = Rung {
                    axis_a: y,
                    axis_b: y,
                    side_a: gact,
                    side_b: self.star_partner(hb),
                };
                self.sym_sym_class_tests(axis, goth, rung);
            }
        }
        for &ha in &a {
            let x = star_axis(ha);
            let side_a = self.star_partner(ha);
            let selected = if self.self_symmetric(goth, x) {
                Some((x, goth))
            } else if let Some(&hb) = b.iter().find(|&&hb| class(x) > 0 && class(star_axis(hb)) == class(x)) {
                Some((x, self.star_partner(hb)))
            } else {
                b.iter()
                    .map(|&hb| (hb, star_axis(hb)))
                    .find(|&(_, y)| self.symmetric_with(y, x, axis))
                    .map(|(hb, y)| (y, self.star_partner(hb)))
            };
            if let Some((axis_b, side_b)) = selected {
                let rung = Rung {
                    axis_a: x,
                    axis_b,
                    side_a,
                    side_b,
                };
                self.sym_sym_class_tests(axis, goth, rung);
            }
        }
        false
    }

    /// The three class tests of `sym_sym_ladder` (0xa94078 thru 0xa940d2) for one rung about `axis`: the rung gives
    /// the next bond (LABEL_35) if the identity class (+144, more than 0) of the axis of gact or of the axis of goth
    /// is the class of `axis`, or if the class of the image of gact is the class of `goth`. O(1).
    ///
    /// Measured: in the recorded scenarios and in the COMSOL models, each rung has the axis of the star as the axis
    /// of gact, thus the first test gives the next bond. In the nine CAD models of the module doc, some rungs pass the
    /// three tests (for example the axis classes 12 and 12 with the axis 13, and the image class 7 with goth 11, in
    /// `cad` 3141).
    ///
    /// # Panics
    ///
    /// If the three tests give no next bond: the `concentric` tests at 0xa940e5, the self symmetry of the axis,
    /// `symmetry_bond`, `DCM2_imply_sym_sym_ladder_alignments`, the `prune(14)` at the decompiled lines 948, 953, and
    /// 969, and the recursion come with task B.4.
    fn sym_sym_class_tests(&self, axis: Id<GNode>, goth: Id<GNode>, rung: Rung) {
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let same = |g: Id<GNode>, other: Id<GNode>| class(g) > 0 && class(g) == class(other);
        if same(rung.axis_a, axis) || same(rung.axis_b, axis) || same(rung.side_a, goth) {
            return;
        }
        let Rung {
            axis_a,
            axis_b,
            side_a,
            side_b,
        } = rung;
        panic!(
            "the rung of the axes {axis_a:?} and {axis_b:?} and the images {side_a:?} and {side_b:?} of \
             sym_sym_ladder (0xa939f0) after the class tests (concentric at 0xa940e5, the prune of a rung, and the \
             recursion) comes with task B.4"
        );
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

    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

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
        assert!(!s.sym_sym_ladder(g[2], g[0], g[1], &mut flagged));
        assert!(flagged.is_empty());
        // Two ends in one identity class: the result is 0 before the walk.
        s.g_nodes[g[1]].identity_class = 1;
        assert!(!s.sym_sym_ladder(g[2], g[0], g[1], &mut flagged));
    }

    /// Two lines perpendicular to the axis: the first pass and the self symmetry of goth give the rungs on the axis,
    /// and the class of the axis gives the next bond.
    #[test]
    fn a_self_symmetric_end_gives_a_rung_on_the_axis() {
        let (mut s, g, d3) = perpendicular_lines();
        assert!(s.self_symmetric(g[0], g[2]) && s.self_symmetric(g[1], g[2]));
        assert!(!s.prune_symmetries(&[d3]));
    }

    /// With no identity class on the axis, the rung of the first pass passes the three class tests, and the ladder
    /// stops by name.
    #[test]
    #[should_panic(expected = "of sym_sym_ladder (0xa939f0) after the class tests")]
    fn a_rung_after_the_class_tests_stops() {
        let (mut s, g, d3) = perpendicular_lines();
        s.g_nodes[g[2]].identity_class = 0;
        s.prune_symmetries(&[d3]);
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
