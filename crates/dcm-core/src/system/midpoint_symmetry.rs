//! `DCM2_replace_midpoints_with_symmetry` (0x6ef160): the rule of `prune_overconstrained` (0x644410, decompiled line
//! 1243) that can change the star of a MIDPOINT d node into a SYMMETRIC d node about a new axis line (task B.4).
//!
//! The rule walks the system dimension list (+144) from its head. For each MIDSTAR_CEN star d node (the type 48) that
//! is not passive, it asks `DCM2_midpt_star::leave_as_midpoint` (0x6eeaa0) of the star. Each star with the answer
//! `false` puts its MIDPOINT d node (star +552) onto a stack. After the walk, `DCM2_midpoint_d_node::replace_star`
//! (0x6e6610) runs on each d node of the stack, the last push first. The result is `true` (a start again of the
//! rules) if the stack was not empty. The first argument of the rule (the dimension list, +104) is not read.
//!
//! # The measures (with `gdb` on the original)
//!
//! - The six recorded scenarios with a MIDPOINT (`b4_midpoint_points`, `b4_midpoint_lines`, `b4_comsol`,
//!   `b4e_comsol_shared_end`, `j1_b4_journal`, and `x1_walks_midpoint`): 1, 1, 2, 2, 2, and 1 calls of
//!   `leave_as_midpoint`. In each call, the centre of the star has one active bond (its MIDSTAR_CEN), and the result
//!   is `true`. The rule gives `false`.
//! - The generated CAD models `cad_10230_30` and `cad_14865_30`: the centre has two active bonds in 3 and 6 calls.
//!   The second bond goes to a different star. `my_set` of the centre and of `gact_node` of the two stars is null,
//!   `circular_closed_patterned` is `false`, `being_dragged_directly` of the centre is `false` (`true` in one call of
//!   `cad_14865_30`, then `find_common_circle` is `false`), slot 165 (`resolvable`) of the centre gives 0, and
//!   `coincident_to(centre, line_through_points(gact, goth))` is `false`. Thus the result is `false`, and
//!   `replace_star` runs.
//!
//! # The path of `replace_star`
//!
//! `get_midpt_axis` (0x6e5c30) makes a new line g node through the centre (the identity class from system +2508 and
//! the parallel class from +2512), a COINCIDENT of the new line and the centre, and a PERPENDICULAR of the line
//! through the two ends and the new line. Then `replace_star` makes the SYMMETRIC of the two ends about the new line
//! (`make_constraint` 0x5f0ff0 with the star component 3), and its activate makes the symmetry star. In the type
//! classes: two type nodes for the new line, the bond items of the three new d nodes, the rigid star items, the erase
//! of the two star items of the midpoint star, and `delete_type_nodes` of the midpoint star. Then
//! `DCM2_idimension_system::process_new_star` (0x4afde0) runs `DCM2_constrained_to_excited::process_new_star`
//! (0x4afc50), because option 10510 is 1: in `cad_14865_30`, the class of `gact_node` has the state 3, and
//! `class_now_defined` and `solve_from_fully_defining` run. Then the midpoint star and its three star d nodes go
//! (slot 21), and the MIDSTAR_CEN count (global data +92) decreases by 1. The MIDPOINT keeps the SYMMETRIC at +328 and
//! the COINCIDENT at +336, and the SYMMETRIC keeps the MIDPOINT at +344. After the start again, `split_angular` of the
//! new line makes the SYMMETRIC again.
//!
//! Measured with `gdb` in the CAD seeds 6954, 10764, 11838, and 981 (1, 6, 2, and 3 calls of `replace_star`): each
//! call makes a new line (the flag of `get_midpt_axis` is 1) and the PERPENDICULAR, and no call reaches
//! `class_now_defined` (0x4a3910).

use std::collections::HashSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::nodes::{Bond, DNode, GNode, Geometry};
use super::type_classes::{FcState, GComp};
use super::{Partition, System};
use crate::branch::{jb, jbe};
use crate::measure::dimension_points::gm_near_point;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list, nodes_of};
use crate::model::status::NodeStatus;

/// The constraint type 42: the bond of a pattern star (`store_all_active(42)` of `circular_closed_patterned`).
const PATTERN_STAR_BOND: i32 = 42;
/// The type bits of a set geometry (+28 of the geometry) that `leave_as_midpoint` tests at 0x6ef07d.
const SET_TYPE_BITS: u32 = 0x0400_0380;
/// The double at 0xba0cd8 (0x3fe6a09e667f3bcc) of `get_midpt_axis`: one bit less than the nearest double to the
/// square root of 0.5.
const AXIS_COSINE: f64 = f64::from_bits(0x3fe6_a09e_667f_3bcc);
/// The depth at which `mstar_check_resolvable` (0x6e50e0) gives 0
const MSTAR_DEPTH_LIMIT: i32 = 6;
/// The code 4 of slot 165 (`resolvable`): the node is resolvable
const RESOLVABLE: i32 = 4;

impl<F: Application> System<F> {
    /// `DCM2_replace_midpoints_with_symmetry(dimension_list, system_dimension_list)` (0x6ef160) on the partition `p`.
    /// The result is `true` if a star changes, which starts the rules again. O(d) in the d nodes of the system
    /// dimension list, plus the tests of each star.
    ///
    /// 1. Each d node of the system dimension list from its head, with the type 48 (`MIDSTAR_CEN`): the inline test of
    ///    `DCM2_d_node::passive` (slot 106) skips it if its first bond and the pair of that bond are passive (+52 is 1).
    /// 2. Slot 297 of the d node (`DCM2_d_node::midpt_star`, 0x3fe340) is slot 279 (`star_node`): the star g node of
    ///    its second bond ([`Self::star_of_d`]). A null star goes to the next d node.
    /// 3. If [`Self::leave_as_midpoint`] of the star is `false`, the MIDPOINT d node of the star (+552) goes onto the
    ///    stack.
    /// 4. [`Self::replace_star`] of each d node of the stack, the last push first.
    ///
    /// # Panics
    ///
    /// As [`Self::leave_as_midpoint`] and [`Self::replace_star`] (task B.4).
    pub(crate) fn replace_midpoints_with_symmetry(&mut self, p: Id<Partition>) -> bool {
        let list = self.partitions[p].system_dimensions;
        let mut stack = Vec::new();
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            if self.d_nodes[d].kind != ConstraintKind::MIDSTAR_CEN {
                continue;
            }
            let h1 = self.d_nodes[d].bonds[0];
            let h2 = self.bonds[h1].pair.expect("a star d node has the other bond (+64)");
            if self.bonds[h1].passive && self.bonds[h2].passive {
                continue;
            }
            let Some(star) = self.star_of_d(d) else {
                continue;
            };
            if !self.leave_as_midpoint(star) {
                let origin = self.g_nodes[star]
                    .star
                    .as_ref()
                    .expect("a star g node has its data")
                    .origin;
                stack.push(origin);
            }
        }
        let changed = !stack.is_empty();
        while let Some(d) = stack.pop() {
            self.replace_star(d);
        }
        changed
    }

    /// `DCM2_midpt_star::leave_as_midpoint()` (0x6eeaa0) of the star `star`: `true` if the MIDPOINT d node keeps its
    /// star. O(n + b) in the identicals of the centre, plus slot 165.
    ///
    /// The centre C is the g node of the first bond of the third star d node (star +544), A is `gact_node`, and O is
    /// `goth_node`.
    ///
    /// 1. `DCM2_g_node::store_all_active(stack, null)` (0x5e85d0, [`Self::store_active_bonds`]) of C. With one bond
    ///    on the stack (the dword compare at 0x6eeb08), the result is `true`. This is the measured path of each
    ///    recorded scenario with a MIDPOINT.
    /// 2. If `my_set` of C is null: the result is `false` if the star (slot 297) of the d node of an active bond has
    ///    a set for its two ends. `my_set` is null for each node of the port ([`Self::my_set`]), thus the walk
    ///    gives no result.
    /// 3. `false` if `circular_closed_patterned(O, A, null, null)` ([`Self::circular_closed_patterned`]).
    /// 4. If C, or `graph_node` of C, or a member of a set graph node (the type bits 0x4000380) is
    ///    `being_dragged_directly(false)`: `false` if `find_common_circle(null)` (0x6e5a70,
    ///    [`Self::find_common_circle`]).
    /// 5. With R the set of C, or C: if slot 165 (`resolvable(null, stack, true, null)`) of R is not 0, the result is
    ///    the bias test (`LABEL_61`, [`Self::midpoint_bias_test`]).
    /// 6. Else `false` unless C, A, and O are points, `line_through_points(A, O, null, null, true)` gives a line L,
    ///    and `coincident_to(C, L, null, null)` is `true`. Then `mstar_check_resolvable` (0x6e50e0) decides, and
    ///    the result `true` goes to the bias test.
    ///
    /// The `false` of the steps 3 thru 6 is the dword of the result of `circular_closed_patterned`, which is 0.
    ///
    /// Measured with `gdb` in the CAD seeds 6956, 2999, and 12012: each call has two or more active bonds,
    /// `circular_closed_patterned` gives 0, C is not dragged, slot 165 gives a code that is not 0, and
    /// `resolving_bias` gives 1. Thus the result is `true`.
    ///
    /// # Panics
    ///
    /// For a set graph node (task B.4). As [`Self::circular_closed_patterned`], [`Self::mstar_check_resolvable`],
    /// and slot 165.
    fn leave_as_midpoint(&mut self, star: Id<GNode>) -> bool {
        let data = self.g_nodes[star].star.as_ref().expect("a star g node has its data");
        let centre_d = data.d_nodes[2].expect("a midpoint star has its third star d node (+544)");
        let centre = self.bonds[self.d_nodes[centre_d].bonds[0]].g_node;
        let mut active = Vec::new();
        self.store_active_bonds(centre, None, &mut active);
        if active.len() == 1 {
            return true;
        }
        let (gact, goth) = (self.gact_node(star), self.goth_node(star));
        if self.circular_closed_patterned(goth, gact) {
            return false;
        }
        let graph = self.my_set(centre).unwrap_or(centre);
        let dragged = self.being_dragged_directly(centre, false) || self.being_dragged_directly(graph, false);
        assert!(
            dragged || self.geometry(graph).type_bit & SET_TYPE_BITS == 0,
            "the members of a set graph node in DCM2_midpt_star::leave_as_midpoint (0x6ef07d) come with task B.4"
        );
        if dragged && self.find_common_circle(star) {
            return false;
        }
        let resolved = self.my_set(centre).unwrap_or(centre);
        if self.resolvable(resolved, true, true).0 != 0 {
            return self.midpoint_bias_test(resolved, gact, goth);
        }
        let point = |s: &Self, g: Id<GNode>| s.geometry(g).kind == GeometryKind::POINT;
        if !point(self, centre) || !point(self, gact) || !point(self, goth) {
            return false;
        }
        let Some(line) = self.line_through_points(gact, goth) else {
            return false;
        };
        if !self.coincident_to(centre, line) {
            return false;
        }
        let mut flagged = HashSet::new();
        for g in [gact, goth, line] {
            flagged.extend(self.stack_identicals(g));
        }
        let mut passive = Vec::new();
        let acted = self.mstar_check_resolvable(centre, &mut passive, &mut flagged, 0);
        while let Some((h, before)) = passive.pop() {
            self.activate_bond(h);
            let list = self.g_nodes[self.bonds[h].g_node].bonds;
            move_to_list(&mut self.bonds, &mut self.bond_lists, h, Some(list), before);
        }
        acted && self.midpoint_bias_test(resolved, gact, goth)
    }

    /// The static `mstar_check_resolvable(g, bonds, places, flag, nodes, depth)` (0x6e50e0) of
    /// `DCM2_midpt_star::leave_as_midpoint`: `true` if `g` becomes resolvable after the passive steps of
    /// [`Self::mstar_resolve_node`] on it or on the nodes after it. O(b⁶) in the bonds, plus slot 165.
    ///
    /// 1. The depth 6 gives `false`. Else `g` gets the flag (and goes on the stack of the nodes to reset). A set of
    ///    `g` (`my_set`) gives `false`.
    /// 2. With n the active count of `g` (+16): if the freedoms of its geometry (`DCM2_gm_degrees_of_freedom`) are n
    ///    or more and slot 165 (`resolvable(null, null, true, null)`) gives 4, `mstar_resolve_node(g)`, and the result
    ///    is `true`.
    /// 3. Else each of the first n bonds of the list of `g`, the last first: a bond that is not passive, to a node
    ///    with no flag, whose d node has the type 1, 2, or 4 to 7, or the type 0 and is not a system d node (slot
    ///    129), gives the function on the other node at the depth plus 1. The results are not read.
    /// 4. Then with m the new active count: if n is more than m, the freedoms are m or more, and slot 165 gives 4,
    ///    `mstar_resolve_node(g)`, and the result is `true`. Else `false`.
    ///
    /// # Panics
    ///
    /// As [`Self::resolvable_code`].
    fn mstar_check_resolvable(
        &mut self,
        g: Id<GNode>,
        passive: &mut Vec<(Id<Bond>, Option<Id<Bond>>)>,
        flagged: &mut HashSet<Id<GNode>>,
        depth: i32,
    ) -> bool {
        if depth == MSTAR_DEPTH_LIMIT {
            return false;
        }
        flagged.insert(g);
        if self.my_set(g).is_some() {
            return false;
        }
        let freedoms = i64::from(self.geometry(g).kind.freedoms());
        let n = self.g_nodes[g].bond_counts.0[0];
        if freedoms >= i64::from(n) && self.resolvable_code(g) == RESOLVABLE {
            self.mstar_resolve_node(g, passive);
            return true;
        }
        for h in self.active_bonds(g).into_iter().rev() {
            if self.bonds[h].passive {
                continue;
            }
            let other = self.other_node(h);
            if flagged.contains(&other) {
                continue;
            }
            let d = self.bonds[h].d_node;
            let go = match self.d_nodes[d].kind.0 {
                0 => {
                    let p = self.partition_of_d(d);
                    self.d_nodes[d].links.list_field() != Some(self.partitions[p].system_dimensions)
                }
                1 | 2 | 4..=7 => true,
                _ => false,
            };
            if go {
                self.mstar_check_resolvable(other, passive, flagged, depth + 1);
            }
        }
        let m = self.g_nodes[g].bond_counts.0[0];
        if n > m && freedoms >= i64::from(m) && self.resolvable_code(g) == RESOLVABLE {
            self.mstar_resolve_node(g, passive);
            return true;
        }
        false
    }

    /// The static `mstar_resolve_node(g, bonds, places)` (0x6e4b00): each of the first n bonds of the list of `g`
    /// (n the active count, +16), from the head. O(b).
    ///
    /// - For a star d node (slot 324): `DCM2_star_d_node::other_two_bonds` (0x9cc0a0) gives the two other star d nodes
    ///   of its star, and the bond of each on its end geometry becomes passive.
    /// - Else the pair of the bond (the bond on the other node) becomes passive.
    ///
    /// Each passive step is `passify_bond` (0x6e4920): the place of the bond (its next bond, or null for the head of
    /// its list) and the bond go on the two stacks, and then `DCM2_h_node::passify`. The caller makes the bonds active
    /// again, the last first, each at its place.
    fn mstar_resolve_node(&mut self, g: Id<GNode>, passive: &mut Vec<(Id<Bond>, Option<Id<Bond>>)>) {
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            let targets = match self.star_of_d(d) {
                Some(star) => self.star_other_two(star, d).map(|x| self.d_nodes[x].bonds[0]).to_vec(),
                None => vec![self.bonds[h].pair.expect("a bond of a d node has a pair")],
            };
            for t in targets {
                let list = self.g_nodes[self.bonds[t].g_node].bonds;
                let place = (self.bond_lists[list].head() != Some(t))
                    .then(|| self.bonds[t].links.next())
                    .flatten();
                self.passify_bond(t);
                passive.push((t, place));
            }
        }
    }

    /// `DCM2_star_d_node::other_two_bonds(&a, &b)` (0x9cc0a0) of the star d node `d` of `star`: with C the end of the
    /// third star d node (+544), the two end d nodes (+528, +536) if the end of `d` is C, else the partner d node of
    /// `d` (`DCM2_star_node::partner_bond`) and the third d node. O(1).
    fn star_other_two(&self, star: Id<GNode>, d: Id<DNode>) -> [Id<DNode>; 2] {
        let nodes = self.g_nodes[star]
            .star
            .as_ref()
            .expect("a star g node has its data")
            .d_nodes;
        let [d1, d2, d3] = nodes.map(|x| x.expect("a star g node has three star d nodes"));
        let end = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        if self.bonds[self.d_nodes[d3].bonds[0]].g_node == end {
            [d1, d2]
        } else {
            let partner = if d == d1 {
                d2
            } else {
                assert!(
                    d == d2,
                    "partner_bond (DCM2_star_node, 0x9cd2b0) of a d node that is not an end of the star gives null"
                );
                d1
            };
            [partner, d3]
        }
    }

    /// `DCM2_midpt_star::find_common_circle(null)` (0x6e5a70) of the midpoint star `star`: `true` if a circle is
    /// coincident to the centre and to the two ends. O(b·k) in the COINCIDENT bonds of the centre and of the ends.
    ///
    /// The result is `false` unless `gact_node` A is a point (type 0). Then each bond of
    /// `store_all_active(COINCIDENT)` (0x5ea880) of the centre (the g node of the first bond of the third star d
    /// node), from the top of the stack: the other node K, if it is a circle (the types 2 and 12), gives `true` if
    /// `coincident_to(A, K)` and `coincident_to(O, K)` (0x5ef070, [`Self::coincident_to`]), with O the `goth_node`.
    fn find_common_circle(&self, star: Id<GNode>) -> bool {
        let a = self.gact_node(star);
        if self.geometry(a).kind != GeometryKind::POINT {
            return false;
        }
        let o = self.goth_node(star);
        let centre = self.star_third_node(star);
        self.active_stack(centre, ConstraintKind::COINCIDENT)
            .into_iter()
            .any(|h| {
                let k = self.other_node(h);
                matches!(self.geometry(k).kind.0, 2 | 12) && self.coincident_to(a, k) && self.coincident_to(o, k)
            })
    }

    /// The bias test of `leave_as_midpoint` (`LABEL_61`, 0x6ef00d thru 0x6ef12d) for the node `r` and the ends `gact`
    /// and `goth` of the star. O(b) in the bonds of `gact`.
    ///
    /// The result is `true` unless `resolving_bias(null)` of `r` is 2 ([`Self::resolving_bias_kind`]) and
    /// `resolving_bias_compare` (0x6077c0, with the linear resolution) of `r` with `gact`, and then of `r` with
    /// `goth`, is negative. Then the result is `true` if `constrained_directly_to(DISTANCE, goth, false)` of `gact`
    /// finds no d node.
    fn midpoint_bias_test(&self, r: Id<GNode>, gact: Id<GNode>, goth: Id<GNode>) -> bool {
        if self.resolving_bias_kind(r) != 2 {
            return true;
        }
        let tol = self.globals.resolutions.linear;
        let worse = |g: Id<GNode>| self.bias_of(r).compare(&self.bias_of(g), tol) < 0;
        if !worse(gact) || !worse(goth) {
            return true;
        }
        self.constrained_directly_to(gact, ConstraintKind::DISTANCE, goth, false)
            .is_none()
    }

    /// `DCM2_g_node::circular_closed_patterned(a, null, null)` (0x7c0930) of `g`: the stack of the active bonds of the
    /// type 42 of `g` (`store_all_active(42)`), from the top. A bond whose pattern node (`DCM2_h_node::pattern_node`,
    /// [`Self::bond_pattern_node`]) is a circular pattern (17) with the integer +540 not 0 goes to
    /// `DCM2_g_node::patterned(a, P, null, null, null, false)`. The first `true` of that call gives `true`. Else
    /// `false`. O(n + b) in the identicals of `g`.
    ///
    /// # Panics
    ///
    /// For a bond to a circular pattern with +540 not 0: `DCM2_g_node::patterned` (0x7c0470) comes with task B.4.
    pub(crate) fn circular_closed_patterned(&self, g: Id<GNode>, a: Id<GNode>) -> bool {
        for h in self.active_stack(g, ConstraintKind(PATTERN_STAR_BOND)) {
            let Some(pattern) = self.bond_pattern_node(h) else {
                continue;
            };
            let count = self.g_nodes[pattern].pattern.as_ref().map_or(0, |x| x.int_540);
            if self.geometry(pattern).kind == GeometryKind::CIRCULAR_PATTERN && count != 0 {
                panic!(
                    "DCM2_g_node::patterned (0x7c0470) of the g node {a:?} in circular_closed_patterned (0x7c0930) \
                     comes with task B.4"
                );
            }
        }
        false
    }

    /// `DCM2_midpt_star::equivalent(b)` (0x6e5730) of the midpoint star `a`: the ends of the two stars are equivalent
    /// (`DCM2_g_node::equivalent`), in the same sequence or crossed. O(1).
    ///
    /// With A1 and O1 the ends of `a` (`gact_node` and `goth_node`), and A2 and O2 the ends of `b`: `false` unless A1
    /// is a line. Then `true` if E(A1, A2) and E(O1, O2), or E(A1, O2) and E(O1, A2).
    pub(crate) fn midpoint_stars_equivalent(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let (a1, a2) = (self.gact_node(a), self.gact_node(b));
        if self.geometry(a1).kind != GeometryKind::LINE {
            return false;
        }
        let (o1, o2) = (self.goth_node(a), self.goth_node(b));
        (self.equivalent(a1, a2) && self.equivalent(o1, o2)) || (self.equivalent(a1, o2) && self.equivalent(o1, a2))
    }

    /// The support pair of `equivalent_supports` (0x924960, decompiled lines 86 thru 135) with a DISTANCE (the
    /// effective type 0) to `line` and a MIDSTAR_CEN (48) to the midpoint star `star`. O(b) in the COINCIDENT bonds
    /// of the ends of the star.
    ///
    /// 1. `false` unless `line` is a line.
    /// 2. If the first end A of the star is a line: `parallel(A, line)` and `parallel(O, line)` (0x48d0b0,
    ///    [`Self::g_parallel`]), with O the second end.
    /// 3. Else `false` unless A is a point. Then `true` if `line_through_points(A, O, null, null, true)` gives a line
    ///    L and `perpendicular(L, line)` (0x48d0d0) is `true`.
    pub(crate) fn line_equivalent_to_midpoint_star(&self, line: Id<GNode>, star: Id<GNode>) -> bool {
        if self.geometry(line).kind != GeometryKind::LINE {
            return false;
        }
        let (a, o) = (self.gact_node(star), self.goth_node(star));
        match self.geometry(a).kind {
            GeometryKind::LINE => self.g_parallel(a, line) && self.g_parallel(o, line),
            GeometryKind::POINT => self
                .line_through_points(a, o)
                .is_some_and(|l| self.perpendicular(l, line)),
            _ => false,
        }
    }

    /// `DCM2_midpoint_d_node::replace_star()` (0x6e6610) of the MIDPOINT d node `d`: the change of its star into a
    /// SYMMETRIC d node about an axis line. O(b) in the bonds of the centre, plus the new star.
    ///
    /// 1. A d node with no star (+312) returns.
    /// 2. The axis: [`Self::midpoint_axis`] (`get_midpt_axis`, 0x6e5c30). Its COINCIDENT goes to +336.
    /// 3. `make_constraint(g1, g2, SYMMETRIC, D, axis, true, null, true, NOT_SPECIFIED, 3, false)` (0x5f0ff0,
    ///    [`Self::make_symmetric_constraint`]) with the g nodes of the two bonds and the system dimension list D. The
    ///    SYMMETRIC goes to +328, and +344 of the SYMMETRIC gets `d`. Slot 210 of the star d nodes of its initialise
    ///    makes the rigid star items of the type classes ([`Self::update_type_classes_of_d`]).
    /// 4. With a new axis line: `process_new_star(symmetry_star)` (0x4afde0, [`Self::process_new_star`]).
    /// 5. If bit 7 of the flag word +228 of `d` is clear, the bit 7 of the SYMMETRIC and of the three star d nodes of
    ///    its star becomes clear. No state in the port: only the constraint loops read that bit.
    /// 6. The MIDSTAR_CEN count of the global data of the star (+92) decreases by 1. Slot 21 (`erase`) of the three
    ///    star d nodes (+528, +536, +544), from the first. Then +312 of the MIDPOINT becomes null, and slot 21 of
    ///    the star g node.
    /// 7. `collect_constraint_loops(1)` (0x316130). If it is true, the original makes the constraint loop
    ///    "midpoint_d_node::replace_star".
    ///
    /// # Panics
    ///
    /// As [`Self::midpoint_axis`] and [`Self::process_new_star`], and if `collect_constraint_loops(1)` is true (the
    /// constraint loop, task B.4).
    fn replace_star(&mut self, d: Id<DNode>) {
        let Some(star) = self.d_nodes[d].star else {
            return;
        };
        let p = self.partition_of_d(d);
        let list = self.partitions[p].system_dimensions;
        let axis = self.midpoint_axis(d);
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let symmetric = self.make_symmetric_constraint(g1, g2, axis.line, list);
        if let Some(new_star) = self.d_nodes[symmetric].star {
            for x in self.star_d_nodes(new_star) {
                self.update_type_classes_of_d(p, x);
            }
        }
        self.midpoint_symmetries.insert(
            d,
            MidpointSymmetry {
                symmetric,
                coincident: axis.coincident,
            },
        );
        self.symmetric_midpoints.insert(symmetric, d);
        if axis.made {
            let new_star = self.d_nodes[symmetric]
                .star
                .expect("the activate of a SYMMETRIC d node makes its star");
            self.process_new_star(p, new_star);
        }
        self.erase_midpoint_star(p, d, star);
        assert!(
            !self.collect_constraint_loops(p, 1),
            "the constraint loop midpoint_d_node::replace_star (0x6e67d4) comes with task B.4"
        );
    }

    /// Step 6 of [`Self::replace_star`] (0x6e66f0 thru 0x6e67c0): the erase of the midpoint star `star` of `d`. O(b)
    /// in the bond items of the classes.
    ///
    /// The base erase of a star d node (slot 21, 0x414e70) is the erase of a node of the system dimension list
    /// ([`Self::erase_between_fixed`]). The erase of each bond deletes its type class data first: the star items of
    /// the first star d node go ([`Self::erase_bond_items`]). The erase of the star g node deletes its type nodes
    /// (`delete_type_nodes`), then [`Self::erase_star_g_node`].
    fn erase_midpoint_star(&mut self, p: Id<Partition>, d: Id<DNode>, star: Id<GNode>) {
        self.partitions[p].global_data.midstar_centres -= 1;
        for x in self.star_d_nodes(star) {
            let [first, second] = self.d_nodes[x].bonds;
            self.erase_bond_items(second);
            self.erase_bond_items(first);
            self.erase_between_fixed(x);
        }
        self.d_nodes[d].star = None;
        let classes = &mut self.type_classes;
        classes.type_nodes.retain(|&(node, _, _), &mut class| {
            if node == star
                && let Some(c) = classes.classes.get_mut(class)
            {
                c.members.retain(|&m| m != star);
            }
            node != star
        });
        self.erase_star_g_node(star);
    }

    /// `DCM2_midpoint_d_node::get_midpt_axis(&coincident, &line, &made)` (0x6e5c30) of the MIDPOINT d node `d`. O(b)
    /// in the bonds of the centre and of the two ends.
    ///
    /// With A and O the g nodes of the two bonds of `d`, C the centre (+320), and D the system dimension list:
    ///
    /// 1. L = `line_through_points(A, O, null, null, true)` ([`Self::line_through_points`]).
    /// 2. With L: the search of an axis in the bonds of C ([`Self::existing_midpoint_axis`]). A found axis is the
    ///    result, with its COINCIDENT, and no new line.
    /// 3. Else the new line ([`Self::new_midpoint_axis_line`]), `made` = true, and
    ///    `make_constraint(line, COINCIDENT, C, D, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0).
    /// 4. With L: if A, O, or L is not fixed (+140 is not 0), or if `|direction of the new line % slot 52 of L|` is
    ///    not more than the angular resolution (`jbe`): `make_constraint(L, PERPENDICULAR, line, D, null, null,
    ///    NOT_SPECIFIED, false, true)` (0x5f12d0). Its class update is `update_parallel_class(line, −class of L)`.
    ///
    /// Each `make_constraint` of 0x5f12d0 is 0x5f0ff0 with a5 set ([`Self::make_constraint`]): the initialise
    /// writes the alignment (slot 258) and the bond items of the type classes (slot 210).
    ///
    /// # Panics
    ///
    /// As [`Self::existing_midpoint_axis`] and [`Self::new_midpoint_axis_line`].
    fn midpoint_axis(&mut self, d: Id<DNode>) -> MidpointAxis {
        let [h1, h2] = self.d_nodes[d].bonds;
        let (a, o) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let centre = self.d_nodes[d].extra[0].expect("a MIDPOINT d node has its third point at +320");
        let p = self.partition_of_d(d);
        let list = self.partitions[p].system_dimensions;
        let l = self.line_through_points(a, o);
        if let Some(l) = l
            && let Some(found) = self.existing_midpoint_axis(centre, a, o, l)
        {
            return found;
        }
        let (line, direction) = self.new_midpoint_axis_line(p, centre, a, o);
        let coincident = self.make_constraint(line, centre, ConstraintKind::COINCIDENT, list);
        self.set_alignment(coincident);
        self.update_type_classes_of_new_d(p, coincident);
        if let Some(l) = l {
            let free = |s: &Self, g: Id<GNode>| s.g_nodes[g].fixed.0 != 0;
            let near_normal = || {
                let view = self.bond_globals().view;
                let dl = self.bond_geometry(l).line_direction(&view, true, true);
                jbe(direction.dot(dl).abs(), self.globals.resolutions.angular)
            };
            if free(self, a) || free(self, o) || free(self, l) || near_normal() {
                let perpendicular = self.make_constraint(l, line, ConstraintKind::PERPENDICULAR, list);
                self.set_alignment(perpendicular);
                self.update_type_classes_of_new_d(p, perpendicular);
                let class = self.g_nodes[l].classes[0];
                self.update_parallel_class(p, line, class.wrapping_neg());
            }
        }
        MidpointAxis {
            line,
            coincident: Some(coincident),
            made: true,
        }
    }

    /// The search of `get_midpt_axis` (0x6e5c30, decompiled lines 76 thru 194) for an axis line of the centre `c`:
    /// each bond of `c` from the head, with the line L through the ends `a` and `o`. O(b) in the bonds of `c`.
    ///
    /// A bond of a COINCIDENT d node whose other node M is a line with `perpendicular(M, L)` (0x48d0d0) is a
    /// candidate. M is the axis if `a` or `o` is not a point. Else, with B and U the base point (slot 51) and the
    /// direction (slot 52) of M, and P and Q the positions (slot 50) of `a` and `o`, and the linear resolution r:
    ///
    /// 1. M is not the axis if `((P − B) * U)·((Q − B) * U)` is more than `−r·r` (the two points are on one side).
    /// 2. With a fixed set (`fixed_set`, 0x5e6aa0) of M, `a`, and `o`: B, U, P, and Q come again from the geometries
    ///    of the fixed sets, and v = (P − B) * U. M is not the axis if `|(Q − B) * U + v|` is more than 2r. Else, if
    ///    `|P − Q|` is more than r, M is the axis if `|!normalise(P − Q) * U|` is not more than the angular
    ///    resolution. Else M is the axis if `|v|` is not more than r.
    /// 3. Else, with the positions of the step 1: M is the axis if `|P − Q|` is not more than r, or if
    ///    `angular + 0.7071067811865475` is not more than `|!normalise(P − Q) % U|`.
    ///
    /// Each compare is `jbe` or `ja` in the disassembly: a NaN goes to the axis. A passive bond of the axis gets slot
    /// 203 of its d node (`DCM2_d_node::unprune`, 0x413ab0). Here `*` is the cross product (0xb5f1a0), `%` the dot
    /// product (0xb5f160), and `!` gives (y, −x) (0xb5f1e0).
    ///
    /// # Panics
    ///
    /// For the unprune of a d node with a helper (+288): task B.4.
    fn existing_midpoint_axis(
        &mut self,
        c: Id<GNode>,
        a: Id<GNode>,
        o: Id<GNode>,
        l: Id<GNode>,
    ) -> Option<MidpointAxis> {
        let view = self.bond_globals().view;
        let (r, angular) = (self.globals.resolutions.linear, self.globals.resolutions.angular);
        let list = self.g_nodes[c].bonds;
        let found = nodes_of(&self.bonds, &self.bond_lists, list).into_iter().find(|&h| {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind != ConstraintKind::COINCIDENT {
                return false;
            }
            let m = self.other_node(h);
            if self.geometry(m).kind != GeometryKind::LINE || !self.perpendicular(m, l) {
                return false;
            }
            let point = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::POINT;
            if !point(a) || !point(o) {
                return true;
            }
            let values = |line: Id<GNode>, x: Id<GNode>, y: Id<GNode>| {
                let gm = self.bond_geometry(line);
                (
                    gm.line_base_point(&view),
                    gm.line_direction(&view, true, true),
                    self.bond_geometry(x).value(&view),
                    self.bond_geometry(y).value(&view),
                )
            };
            let (b, u, pa, po) = values(m, a, o);
            let side = (pa - b).cross(u);
            if !jbe(side * (po - b).cross(u), -r * r) {
                return false;
            }
            let fixed = [m, a, o].map(|g| self.fixed_set_node(g, None));
            if let [Some(fm), Some(fa), Some(fo)] = fixed {
                let (b, u, pa, po) = values(fm, fa, fo);
                let v = (pa - b).cross(u);
                if !jbe(((po - b).cross(u) + v).abs(), r + r) {
                    return false;
                }
                let w = pa - po;
                if w.length() > r {
                    return jbe(perp(w.normalised()).cross(u).abs(), angular);
                }
                return jbe(v.abs(), r);
            }
            let w = pa - po;
            jbe(w.length(), r) || jbe(angular + AXIS_COSINE, perp(w.normalised()).dot(u).abs())
        })?;
        let d = self.bonds[found].d_node;
        if self.bonds[found].passive {
            self.unprune_d_node(d);
        }
        Some(MidpointAxis {
            line: self.other_node(found),
            coincident: Some(d),
            made: false,
        })
    }

    /// `DCM2_d_node::unprune()` (slot 203, 0x413ab0) of `d` with no helper (+288): `make_active` activates the first
    /// bond (+120) and its pair (+64), and slot 29 writes the status 1 (`UNRESOLVED`). The test of the pre-resolved
    /// ends does not occur in `prune_overconstrained`, because no node is pre-resolved there. O(1).
    ///
    /// # Panics
    ///
    /// For a d node with a helper (+288): task B.4.
    pub(crate) fn unprune_d_node(&mut self, d: Id<DNode>) {
        assert!(
            self.d_nodes[d].equal.is_none(),
            "DCM2_d_node::unprune (0x413ab0) of a d node with a helper (+288) in get_midpt_axis (0x6e615a) comes \
             with task B.4"
        );
        let [h1, h2] = self.d_nodes[d].bonds;
        self.activate_bond(h1);
        self.activate_bond(h2);
        self.set_d_status(d, NodeStatus::Unresolved as i32);
    }

    /// The new axis line of `get_midpt_axis` (0x6e5c30, decompiled lines 196 thru 244) through the centre `c` of a
    /// MIDPOINT d node, with the ends `a` and `o`. The result is the line and its direction. O(1) plus the type classes.
    ///
    /// 1. With r the linear resolution: P = `DCM2_gm_near_point(&q, C, A, null)` and Q = `DCM2_gm_near_point(&q, C,
    ///    O, null)` (0x5ccef0, [`gm_near_point`]), the near points on `a` and `o`. X = slot 169 of C (`value(true)`).
    /// 2. The direction is `!normalise(P − Q)` if `r > |P − Q|` is false (`ja` not taken, thus `jbe`), or if
    ///    `|X − P| < r` (`jb`). Else it is
    ///    `normalise(X − P)`.
    /// 3. `DCM2_line(X, direction)` (0x5c9c10), and the g node constructor (0x5e4ee0) with the type 1 at the head of
    ///    the unknown list (+56): the geometry is internal and takes the next creation number.
    /// 4. Slot 194 (`DCM2_g_node::initialise`, 0x5fa9b0, [`Self::initialise_g_node`]). With
    ///    `modify_type_classes`, its `create_new_type_classes` (0xb39630) makes the classes of the tt 0 and 1
    ///    ([`Self::create_new_type_classes_of_node`]).
    /// 5. The identity class (+144) is +2508 + 1, and the parallel class (+148) is +2512 + 1. `store_in_cache` has no
    ///    state in the port.
    fn new_midpoint_axis_line(
        &mut self,
        p: Id<Partition>,
        c: Id<GNode>,
        a: Id<GNode>,
        o: Id<GNode>,
    ) -> (Id<GNode>, Vec2) {
        let view = self.bond_globals().view;
        let r = self.globals.resolutions.linear;
        let gc = self.bond_geometry(c);
        let (pa, _, _) = gm_near_point(&gc, &self.bond_geometry(a), &view, r);
        let (po, _, _) = gm_near_point(&gc, &self.bond_geometry(o), &view, r);
        let x = gc.value(&view);
        let direction = if jbe(r, (pa - po).length()) || jb((x - pa).length(), r) {
            perp((pa - po).normalised())
        } else {
            (x - pa).normalised()
        };
        let mut geometry = Geometry::new(GeometryKind::LINE, AppPtr::NULL, true);
        geometry.internal = true;
        geometry.cached = Some(GeometryValue::Line { point: x, direction });
        let bonds = self.bond_lists.insert(NodeList::new());
        let line = self.insert_g_node(geometry, bonds);
        let unknown = self.partitions[p].unknown;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, line, Some(unknown), None);
        self.set_creation_number(line);
        self.initialise_g_node(p, line);
        if self.modify_type_classes(p) {
            self.create_new_type_classes_of_node(p, line, 0);
            self.create_new_type_classes_of_node(p, line, 1);
        }
        let plan = &mut self.partitions[p].plan;
        plan.identity_count += 1;
        plan.class_counts.0 += 1;
        let (identity, parallel) = (plan.identity_count, plan.class_counts.0);
        self.g_nodes[line].identity_class = identity;
        self.g_nodes[line].classes[0] = parallel;
        (line, direction)
    }

    /// `DCM2_idimension_system::process_new_star(star)` (0x4afde0) for the new symmetry star `star` of `p`. O(1).
    ///
    /// With the manager globals byte +16, option 1038100, or option 10510 above 0 ([`Self::type_class_gate`]):
    /// `DCM2_constrained_to_excited::process_new_star` (0x4afc50). Its classes are `DCM2_g_node::type_class()`
    /// (0xb39120, the class of `g_comp` in the active tt) of the third node of the star (Z), of `gact_node` (A), and
    /// of `goth_node` (O). The function returns if the state of Z is 2, 3, or 4, or if the state of A is not 2 or 3,
    /// or if the state of O is 4. (The original tests the state of A two times, where O is the second one.) Else
    /// `class_now_defined` (0x4a3910) of A and of O, then `solve_from_fully_defining` (0x4af340) of the type class
    /// item of the first bond of the first star d node (+528), with the class of Z.
    ///
    /// The constructor (0x49aed0) and the destructor (0x49b3f0) of the analysis object change no state of the
    /// system that the port keeps: the ints of the v node lists are scratch values of the analysis.
    ///
    /// # Panics
    ///
    /// For the solve functions of `solve_from_fully_defining` (two points with the class of O in the state 2 or 3,
    /// or other geometries: task B.4), and for the reads of the classes
    /// ([`super::type_classes::TypeClasses::type_class`]).
    fn process_new_star(&self, p: Id<Partition>, star: Id<GNode>) {
        if !self.type_class_gate() {
            return;
        }
        let tt = self.active_tt(p);
        let state = |g: Id<GNode>| {
            let comp = GComp::of_kind(self.geometry(g).kind);
            let class = self
                .type_classes
                .type_class(g, comp, tt)
                .expect("DCM2_type_class::fc_state (0xb327a0) reads the class of a node of a new star");
            self.type_classes.classes[class].state
        };
        let defined = |s: FcState| matches!(s, FcState::Defined | FcState::Fixed | FcState::Frozen);
        if defined(state(self.star_third_node(star))) {
            return;
        }
        let (gact, goth) = (self.gact_node(star), self.goth_node(star));
        let a = state(gact);
        let o = state(goth);
        if !matches!(a, FcState::Defined | FcState::Fixed) || o == FcState::Frozen {
            return;
        }
        // `class_now_defined` (0x4a3910) only pushes a class of the state 2 or 3 onto the stacks and the flagged
        // nodes (+1104, +2200) of the analysis object. `solve_from_fully_defining` (0x4af340) of the item of a point
        // `gact` (the component 512) takes the case 40 of its switch: the axis class is not flagged (its state is not
        // 2 or 3), thus the result is 0 if the class of `goth` is not flagged. Measured with `gdb` in the CAD seeds
        // 13128 and 6297 (8 and 7 calls): the component is 512, `equivalence_constraining` gives 0,
        // `star_has_component` gives 0x201, and no solve function of the analysis runs.
        let point = self.geometry(gact).kind == GeometryKind::POINT && self.geometry(goth).kind == GeometryKind::POINT;
        if point && !matches!(o, FcState::Defined | FcState::Fixed) {
            return;
        }
        panic!(
            "solve_from_fully_defining (0x4af340) of DCM2_constrained_to_excited::process_new_star (0x4afc50) with \
             the classes in the states {a:?} and {o:?} comes with task B.4"
        );
    }
}

/// The objects of a MIDPOINT d node after `replace_star` (0x6e6610).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct MidpointSymmetry {
    /// The SYMMETRIC d node of the two ends about the axis (+328)
    pub symmetric: Id<DNode>,
    /// The COINCIDENT d node of the axis and the centre (+336) of `get_midpt_axis`
    pub coincident: Option<Id<DNode>>,
}

/// The result of `get_midpt_axis` (0x6e5c30).
#[derive(Clone, Copy, Debug)]
struct MidpointAxis {
    /// The axis line (the result of the function)
    line: Id<GNode>,
    /// The COINCIDENT of the axis and the centre (the first output). The second output (the line through the two
    /// ends with the new PERPENDICULAR) is only for the constraint loop of `replace_star`.
    coincident: Option<Id<DNode>>,
    /// `true` for a new axis line (the third output)
    made: bool,
}

/// `D3U_vec2::operator!` (0xb5f1e0): the vector (y, −x).
fn perp(v: Vec2) -> Vec2 {
    Vec2::new(v.y, -v.x)
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::perp;
    use crate::model::arena::Id;
    use crate::model::geometry::GeometryValue;
    use crate::model::kinds::ConstraintKind;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// The points 1 and 2, the point 3 (the centre), and the point 4, with a MIDPOINT d node of the points 1, 2, and 3
    /// and its star. The point 4 and the DISTANCE 11 to the centre are for a second active bond.
    fn midpoint_with_star() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (a, xy) in [(1, [0.0, 0.0]), (2, [4.0, 1.0]), (3, [2.0, 0.5]), (4, [3.0, 3.0])] {
            s.app.shapes.insert(a, Shape::Point(xy));
        }
        s.app.dimensions.insert(10, (DType::Midpoint, 0.0));
        s.app.dimensions.insert(11, (DType::Distance, 1.0));
        let g: Vec<_> = (1..=4).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]).expect("a midpoint");
        s.prepare_midpoint_for_resolve(d, true);
        (s, g, d)
    }

    #[test]
    fn a_centre_with_one_active_bond_keeps_the_midpoint_star() {
        let (mut s, _, d) = midpoint_with_star();
        let p = s.partition_of_d(d);
        let star = s.d_nodes[d].star;
        assert!(!s.replace_midpoints_with_symmetry(p), "the rule changes nothing");
        assert_eq!(s.d_nodes[d].star, star);
    }

    #[test]
    fn a_passive_centre_star_d_node_is_not_asked() {
        let (mut s, g, d) = midpoint_with_star();
        let p = s.partition_of_d(d);
        let distance = s.add_d(AppPtr::from_addr(11), g[2], g[3]).expect("a distance");
        s.activate(distance);
        let star = s.d_nodes[d].star.expect("the star");
        let centre = s.g_nodes[star]
            .star
            .as_ref()
            .and_then(|x| x.d_nodes[2])
            .expect("the MIDSTAR_CEN");
        for h in s.d_nodes[centre].bonds {
            s.passify_bond(h);
        }
        assert!(!s.replace_midpoints_with_symmetry(p));
    }

    #[test]
    fn a_centre_with_two_active_bonds_and_a_resolvable_code_keeps_the_star() {
        let (mut s, g, d) = midpoint_with_star();
        let p = s.partition_of_d(d);
        let distance = s.add_d(AppPtr::from_addr(11), g[2], g[3]).expect("a distance");
        s.activate(distance);
        let star = s.d_nodes[d].star;
        assert_ne!(s.resolvable(g[2], true, true).0, 0, "slot 165 of the centre");
        assert!(!s.replace_midpoints_with_symmetry(p), "the bias test keeps the star");
        assert_eq!(s.d_nodes[d].star, star);
    }

    #[test]
    fn two_midpoint_stars_of_equivalent_lines_are_equivalent_in_each_sequence() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        s.app.shapes.insert(2, Shape::Line([0.0, 3.0], [1.0, 0.0]));
        s.app.shapes.insert(3, Shape::Point([0.0, 2.0]));
        s.app.dimensions.insert(10, (DType::Midpoint, 0.0));
        s.app.dimensions.insert(11, (DType::Midpoint, 0.0));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d1 = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]).expect("a midpoint");
        let d2 = s.add_d3(AppPtr::from_addr(11), g[1], g[0], g[2]).expect("a midpoint");
        s.prepare_midpoint_for_resolve(d1, true);
        s.prepare_midpoint_for_resolve(d2, true);
        let (a, b) = (s.d_nodes[d1].star.unwrap(), s.d_nodes[d2].star.unwrap());
        assert!(s.midpoint_stars_equivalent(a, a));
        assert!(s.midpoint_stars_equivalent(a, b), "the crossed sequence");
        assert!(!s.line_equivalent_to_midpoint_star(a, a), "a star is not a line");
    }

    #[test]
    fn replace_star_makes_a_symmetric_about_a_new_axis_through_the_centre() {
        let (mut s, g, d) = midpoint_with_star();
        let p = s.partition_of_d(d);
        let star = s.d_nodes[d].star.expect("the midpoint star");
        let count = s.partitions[p].global_data.midstar_centres;
        let (a1, a2) = (s.temporary_d_list(p), s.temporary_d_list(p));
        s.update_type_classes_from_constraints(p, a1, a2);
        s.replace_star(d);
        assert_eq!(s.d_nodes[d].star, None, "the MIDPOINT loses its star");
        assert!(!s.g_nodes.contains(star), "the midpoint star goes");
        assert_eq!(s.partitions[p].global_data.midstar_centres, count - 1);
        let m = s.midpoint_symmetries[&d];
        assert_eq!(s.symmetric_midpoints[&m.symmetric], d);
        let symmetric = &s.d_nodes[m.symmetric];
        assert_eq!(symmetric.kind, ConstraintKind::SYMMETRIC);
        let axis = symmetric.extra[0].expect("the axis of the SYMMETRIC");
        assert!(symmetric.star.is_some(), "the activate makes the symmetry star");
        let coincident = m.coincident.expect("the COINCIDENT of the axis and the centre");
        let ends = s.d_nodes[coincident].bonds.map(|h| s.bonds[h].g_node);
        assert_eq!(ends, [axis, g[2]]);
        // The ends (0, 0) and (4, 1) give the direction !normalise((0, 0) − (4, 1)) through the centre (2, 0.5).
        let Some(GeometryValue::Line { point, direction }) = s.geometry(axis).cached else {
            panic!("the axis is a line");
        };
        assert_eq!(point, Vec2::new(2.0, 0.5));
        assert_eq!(direction, perp(Vec2::new(-4.0, -1.0).normalised()));
        assert_eq!(s.g_nodes[axis].identity_class, s.partitions[p].plan.identity_count);
    }

    #[test]
    fn a_dragged_centre_with_no_common_circle_goes_to_the_resolvable_test() {
        let (mut s, g, d) = midpoint_with_star();
        let p = s.partition_of_d(d);
        let distance = s.add_d(AppPtr::from_addr(11), g[2], g[3]).expect("a distance");
        s.activate(distance);
        s.init_drag(g[2], 0);
        s.set_drag_status(g[2], 1);
        let star = s.d_nodes[d].star.expect("the midpoint star");
        assert!(!s.find_common_circle(star), "no circle is coincident to the centre");
        assert!(!s.replace_midpoints_with_symmetry(p), "the bias test keeps the star");
    }
}
