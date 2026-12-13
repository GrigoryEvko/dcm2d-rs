//! The simultaneous case of a rigid set in `analyse_set`: `solve_set_simultaneous_case` (0x4f0720), with
//! `solve_angle_fixed` (0x4e4c00), `prune_excess_cois` (0x4ee120), `detect_singular_tangency` (0x4d7370),
//! `solve_singular` (0x4e3860), `solve_set_single_bond` (0x4e2910), and `DCM2_equivalent_set::collect_all` (0x4e2760).
//!
//! The bonds of the members of the set that `analyse_set_bond` gave 6 are on the stack S (the stack +0 of
//! `DCM2_ctf_bond_stacks`). The function finds whether these bonds together give the position of the set, and moves
//! the set if they do. A stack of the original is a `Vec` with its top at the end.

use std::collections::HashSet;

use super::equivalences::Make;
use super::fixed_pattern::temporary_line;
use super::set::SetStacks;
use super::{bond_type, not_ported};
use crate::measure::derivative::normalise;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::transform::Transform2d;
use crate::numeric::identity::ParallelMode;
use crate::system::System;
use crate::system::failure::rig::geometries_parallel;
use crate::system::nodes::{Bond, DNode, FixedState, GNode};
use dcm_frustum::app::Application;

/// The key of option 10170 (`FSOLVE_ALL_OVER_RIGID`)
const SOLVE_ALL_OVER_RIGID: i32 = 10170;

/// Bit 0 of the flag word +296 of a d node: an identity
const D_IDENTITY: u32 = 1;

/// The type bits of a member that `solve_angle_fixed` gives the direction of the set (0xF407A)
const ANGLED_MEMBER_BITS: u32 = 0xF_407A;

/// The bonds that the loop of `solve_set_simultaneous_case` takes from S: `v191[0]`, `v191[1]`, and `v192`
type Ends = [Option<Id<Bond>>; 3];

impl<F: Application> System<F> {
    /// `DCM2_constrained_to_fixed::solve_set_simultaneous_case(set, used, stacks)` (0x4f0720) of a rigid set, with
    /// `analysis` the set of the analysis (+56). The result is 1 (solved), 0 (nothing), or −1 (`analyse_set` stops).
    /// O(b² + m) for b bonds and m members.
    ///
    /// 1. The result is 0 with no option 10170 (`solve_over_rigid_sets_not_as_pre_v48`) or no bond on S. N is the
    ///    integer +48 of the set before the analysis.
    /// 2. `solve_angle_fixed` ([`Self::ctf_solve_angle_fixed`]) gives the direction D. With no result D is a component
    ///    of 5 in N. No bond on S gives 0.
    /// 3. `prune_excess_cois(set, S, P, L, D)` ([`Self::ctf_prune_excess_cois`]) with the prune stack P and a new
    ///    stack L. No bond on S gives 0.
    /// 4. The needed rows R: with no D, 3 for no component of 0x41 in N and else 1. With D, a component of 0x41 gives
    ///    0 (L stays out of S), and else L goes onto S (from its top) and R is 2.
    /// 5. `sort_set_bonds_in_importance(S, D)`. No bond on S: L goes onto S and the result is 0.
    /// 6. With D, each bond of S from the top whose d node is a star d node of the types 40 and 41: if the geometries of
    ///    its star (`gact_node`, `goth_node`, and the first end of the third star d node +544) are angle symmetric
    ///    (`DCM2_geometries_angle_symmetric` with A), slot 268 of the d node (`prune_angle_component`) and the d node
    ///    goes onto the angle stack. Else L goes onto S and the result is −1.
    /// 7. Bonds come from the top of S into the ends E (three places). A passive bond (slot 106) stays in its place,
    ///    and the next bond writes over it. Each other bond adds the rows of its d node (slot 64) minus
    ///    `n_internal_freedom_constraints` to the count C. The loop stops when R ≤ C or S is empty.
    /// 8. With D: `detect_singular_tangency(E, set, C)`. Without "use best code" (the manager globals byte +19),
    ///    `solve_singular(set, E, D, used, P)` that gives `true` gives 1.
    /// 9. C < R: `solve_set_single_bond(set, E0)` ([`Self::ctf_solve_set_single_bond`]) if E1 is empty, else 0.
    ///
    /// # Panics
    ///
    /// For the paths that the port does not have (task K.3): `sort_set_bonds_in_importance` of two or more bonds,
    /// `remove_redundant_bonds` (0x4e3c30, "use best code"), a fourth bond in the ends, and the construction of the
    /// set with C ≥ R (0x4f0c86: the copies of the set geometry, `DCM2_rigid_set_g_g_compute` or
    /// `DCM2_rigid_set_g_compute`, the numeric subdiagram, and `classify_unused_bonds`).
    pub(super) fn ctf_solve_set_simultaneous_case(
        &mut self,
        set: Id<GNode>,
        analysis: Option<Id<GNode>>,
        used: &mut Vec<Id<DNode>>,
        stacks: &mut SetStacks,
    ) -> i32 {
        if !self.globals.options.flag(SOLVE_ALL_OVER_RIGID) || stacks.simultaneous.is_empty() {
            return 0;
        }
        let number = self.g_nodes[set].number;
        let direction = self.ctf_solve_angle_fixed(set, &mut stacks.simultaneous, used) || number & 5 != 0;
        if stacks.simultaneous.is_empty() {
            return 0;
        }
        let mut excess = Vec::new();
        self.ctf_prune_excess_cois(
            set,
            analysis,
            &mut stacks.simultaneous,
            &mut stacks.prune,
            &mut excess,
            direction,
        );
        if stacks.simultaneous.is_empty() {
            return 0;
        }
        let all = number & 0x41;
        let needed = if !direction {
            if all == 0 { 3 } else { 1 }
        } else if all != 0 {
            return 0;
        } else {
            move_stack(&mut excess, &mut stacks.simultaneous);
            2
        };
        self.ctf_sort_set_bonds_in_importance(&mut stacks.simultaneous, direction);
        if stacks.simultaneous.is_empty() {
            move_stack(&mut excess, &mut stacks.simultaneous);
            return 0;
        }
        if direction && !self.ctf_angle_symmetric_stars(stacks) {
            move_stack(&mut excess, &mut stacks.simultaneous);
            return -1;
        }
        let mut ends: Ends = [None; 3];
        let mut rows = 0;
        let mut n = 0;
        while let Some(h) = stacks.simultaneous.pop() {
            if n == ends.len() {
                not_ported(
                    "a fourth bond of solve_set_simultaneous_case (the write after v192)",
                    0x4f_0a50,
                );
            }
            ends[n] = Some(h);
            let d = self.bonds[h].d_node;
            if self.ctf_d_passive(d) {
                continue;
            }
            n += 1;
            if self.globals.use_best_code {
                not_ported("remove_redundant_bonds of solve_set_simultaneous_case", 0x4e_3c30);
            }
            rows += self.d_nodes[d].rows - self.n_internal_freedom_constraints(d);
            if needed <= rows {
                break;
            }
        }
        if direction {
            self.ctf_detect_singular_tangency(&ends, set, &mut rows);
        }
        let first = ends[0].expect("the loop of solve_set_simultaneous_case takes one bond from a stack with bonds");
        if !self.globals.use_best_code && self.ctf_solve_singular(set, &ends, direction, used, &mut stacks.prune) {
            return 1;
        }
        if rows < needed {
            return if ends[1].is_none() {
                i32::from(self.ctf_solve_set_single_bond(set, first))
            } else {
                0
            };
        }
        not_ported(
            "the construction of a rigid set with sufficient rows in solve_set_simultaneous_case",
            0x4f_0c86,
        )
    }

    /// The loop of step 6 of [`Self::ctf_solve_set_simultaneous_case`] (decompiled lines 1069 thru 1129) over the
    /// bonds of S from the top. The result is `false` for a star that is not angle symmetric. O(b).
    fn ctf_angle_symmetric_stars(&mut self, stacks: &mut SetStacks) -> bool {
        let count = stacks.simultaneous.len();
        for i in 0..count {
            let h = stacks.simultaneous[count - 1 - i];
            let d = self.bonds[h].d_node;
            if !matches!(self.d_nodes[d].kind.0, 40 | 41) {
                continue;
            }
            let star = self
                .star_of_d(d)
                .expect("a d node of the types 40 and 41 is a star d node (slot 279)");
            let third = self.star_d_nodes(star)[2];
            let axis = self.bonds[self.d_nodes[third].bonds[0]].g_node;
            let (gact, goth) = (self.gact_node(star), self.goth_node(star));
            if !self.ctf_geometries_angle_symmetric(gact, goth, axis) {
                return false;
            }
            self.ctf_prune_angle_component(d);
            stacks.angle.push(d);
        }
        true
    }

    /// `DCM2_constrained_to_fixed::sort_set_bonds_in_importance(S, D)` (0x4d2860). With one bond or none the function
    /// does nothing. O(1).
    ///
    /// # Panics
    ///
    /// With two or more bonds: task K.3.
    fn ctf_sort_set_bonds_in_importance(&mut self, stack: &mut [Id<Bond>], direction: bool) {
        let _ = direction;
        if stack.len() > 1 {
            not_ported("sort_set_bonds_in_importance of two or more bonds", 0x4d_2860);
        }
    }

    /// `DCM2_constrained_to_fixed::solve_angle_fixed(set, S, used)` (0x4e4c00): the direction of the set from two
    /// points on two lines of the same identity class. O(b + m).
    ///
    /// 1. Each bond of S, from the top, leaves S: a bond whose other node does not have all its components fixed and
    ///    has a component of 5 goes onto the stack A, and each other bond onto the stack B. Then B goes back onto S
    ///    (from its top). The bonds of A do not go back.
    /// 2. The result is `false` if the set has all its components fixed or A is empty.
    /// 3. The bonds of A from the top: a bond of a member point to a line. The first one gives the point p1 (geometry
    ///    slot 50, `value(true)`) and the line L1. A later one whose line has an identity class (+144) more than 0
    ///    that is the class of L1 gives the point p2. If |p1 − p2| > L (`comisd` with `ja`, thus a NaN goes to the
    ///    next bond), the line through p1 with the direction `D3U_normalise(p2 − p1)` gets
    ///    `DCM2_t_make_parallel(line, L1, T)`, the set moves with T (`transforming_set` and slot 236), and the set gets
    ///    the component 4.
    /// 4. Then each member with a type bit of 0xF407A and no component of 5, from the head of the member list, gets
    ///    `solve_equivalences_matching(member, ANGLED, make_angled, 4)`. The d nodes of the first and of the second
    ///    bond go onto `used` in this sequence and get `mark_single_bond_used`. The result is `true`.
    fn ctf_solve_angle_fixed(&mut self, set: Id<GNode>, stack: &mut Vec<Id<Bond>>, used: &mut Vec<Id<DNode>>) -> bool {
        let mut angled = Vec::new();
        let mut other = Vec::new();
        while let Some(h) = stack.pop() {
            let o = self.other_node(h);
            if !self.ctf_all_components_fixed(o) && self.g_nodes[o].number & 5 != 0 {
                angled.push(h);
            } else {
                other.push(h);
            }
        }
        move_stack(&mut other, stack);
        if self.ctf_all_components_fixed(set) || angled.is_empty() {
            return false;
        }
        let view = self.bond_globals().view;
        let linear = self.bond_globals().linear;
        let mut first: Option<(Id<Bond>, Id<GNode>, d3u::geom::Vec2)> = None;
        let mut second = None;
        for &h in angled.iter().rev() {
            let g = self.bonds[h].g_node;
            let o = self.other_node(h);
            if self.geometry(g).kind != GeometryKind::POINT || self.geometry(o).kind != GeometryKind::LINE {
                continue;
            }
            let Some((_, line, p1)) = first else {
                first = Some((h, o, self.bond_geometry(g).value(&view)));
                continue;
            };
            let class = self.g_nodes[o].identity_class;
            if !(class > 0 && class == self.g_nodes[line].identity_class) {
                continue;
            }
            let p2 = self.bond_geometry(g).value(&view);
            if crate::branch::jbe((p1 - p2).length(), linear) {
                continue;
            }
            second = Some((h, p2));
            break;
        }
        let (Some((h1, line, p1)), Some((h2, p2))) = (first, second) else {
            return false;
        };
        let through = temporary_line(p1, normalise(p2 - p1));
        let mut t = Transform2d::IDENTITY;
        self.t_make_parallel_geometries(&through, &self.bond_geometry(line), ParallelMode::Nearest, &mut t);
        self.ctf_transforming_set(set);
        self.transform_geometry(set, &t);
        self.ctf_set_int(set, self.g_nodes[set].number | 4);
        for m in self.set_members(set) {
            if self.geometry(m).type_bit & ANGLED_MEMBER_BITS != 0 && self.g_nodes[m].number & 5 == 0 {
                self.ctf_matching_one(m, bond_type::ANGLED, Make::Angled, 4, None);
            }
        }
        let (d1, d2) = (self.bonds[h1].d_node, self.bonds[h2].d_node);
        used.push(d1);
        used.push(d2);
        self.ctf_mark_used(d1);
        self.ctf_mark_used(d2);
        true
    }

    /// `DCM2_constrained_to_fixed::prune_excess_cois(set, S, P, L, D)` (0x4ee120): the identities and the rigid
    /// distances of two lines that a fixed line already gives. O(b² + m).
    ///
    /// F is the fixed member of the set (+576, `fixed_gn`) if it is a line and the set is the set of the analysis or
    /// there is none, else null. The stack Q has the PARALLEL bonds of S, from the top. Each bond h of S leaves S, from
    /// the top, and goes onto the stack K. Only an identity, or a rigid DISTANCE (the type 0 with bit 0 of +232), of a
    /// member line to a fixed line O (`all_components_fixed`) does more:
    ///
    /// - With no D, Q must have a bond x of the same two nodes. Else h leaves K, and the last bond of the search (the
    ///   bottom of Q, or h for an empty Q) goes onto L.
    /// - With F: if O and F have the same parallel class, the two geometries are parallel (`DCM2_geometries_parallel`
    ///   with L and A), and the d node is satisfied (slot 107), the d node gets slot 58 (`prune(14)`), the top of K
    ///   leaves K, and the d node goes onto the stack E.
    /// - With no F: a free set (+140) or a set that is not the set of the analysis moves with the transform of the
    ///   identity (`DCM2_t_make_identical(member, O)`). Then each bond of L, from the top: if the other node of x (or of
    ///   h) has the parallel class of O (`DCM2_g_node::parallel`), the member and O are parallel, and the d node of the
    ///   bond is satisfied, it gets slot 58 (`prune(14)`), the top of K leaves K, and the d node goes onto E. The other
    ///   bonds go back onto L in their sequence. Then F is O.
    ///
    /// At the end each d node of E, from the top, gets slot 203 (`unprune`) and goes onto P, and K goes back onto S.
    ///
    /// # Panics
    ///
    /// For the move of a set with a rigid DISTANCE (`DCM2_t_make_parallel` and `DCM2_t_l_l_d`, 0x4ee861): task K.3.
    fn ctf_prune_excess_cois(
        &mut self,
        set: Id<GNode>,
        analysis: Option<Id<GNode>>,
        stack: &mut Vec<Id<Bond>>,
        prune: &mut Vec<Id<DNode>>,
        excess: &mut Vec<Id<Bond>>,
        direction: bool,
    ) {
        let mut fixed_line = if analysis.is_none_or(|a| a == set) {
            self.app_set_data(set)
                .fixed_member
                .filter(|&f| self.geometry(f).kind == GeometryKind::LINE)
        } else {
            None
        };
        let parallels: Vec<Id<Bond>> = stack
            .iter()
            .rev()
            .copied()
            .filter(|&h| self.d_nodes[self.bonds[h].d_node].kind.0 == 4)
            .collect();
        let mut kept = Vec::new();
        let mut pruned = Vec::new();
        let view = self.bond_globals().view;
        let angular = self.bond_globals().angular;
        while let Some(h) = stack.pop() {
            kept.push(h);
            let d = self.bonds[h].d_node;
            let node = &self.d_nodes[d];
            let identity = node.flags & D_IDENTITY != 0;
            let rigid_distance = node.kind.0 == 0 && node.rigid;
            if !(identity || rigid_distance) {
                continue;
            }
            let g = self.bonds[h].g_node;
            let o = self.other_node(h);
            if self.geometry(g).kind != GeometryKind::LINE
                || self.geometry(o).kind != GeometryKind::LINE
                || !self.ctf_all_components_fixed(o)
            {
                continue;
            }
            let mut x = h;
            if !direction {
                if let Some(&found) = parallels
                    .iter()
                    .rev()
                    .find(|&&p| self.bonds[p].g_node == g && self.other_node(p) == o)
                {
                    x = found;
                } else {
                    kept.pop();
                    excess.push(parallels.first().copied().unwrap_or(h));
                    continue;
                }
            }
            if let Some(f) = fixed_line {
                if self.same_parallel_class(o, f)
                    && geometries_parallel(&self.bond_geometry(g), &self.bond_geometry(f), angular, &view)
                    && self.ctf_d_satisfied(d)
                {
                    self.ctf_prune_14(d);
                    kept.pop();
                    pruned.push(d);
                }
                continue;
            }
            if self.g_nodes[set].fixed != FixedState::FIXED || analysis.is_some_and(|a| a != set) {
                if !identity {
                    not_ported(
                        "the move of a set with a rigid DISTANCE of two lines in prune_excess_cois (DCM2_t_l_l_d)",
                        0x4e_e861,
                    );
                }
                let t = self.t_make_identical_to(g, &self.bond_geometry(o));
                self.ctf_transforming_set(set);
                self.transform_geometry(set, &t);
            }
            let mut back = Vec::new();
            while let Some(e) = excess.pop() {
                if self.same_parallel_class(self.other_node(x), o) {
                    let de = self.bonds[e].d_node;
                    if geometries_parallel(&self.bond_geometry(g), &self.bond_geometry(o), angular, &view)
                        && self.ctf_d_satisfied(de)
                    {
                        self.ctf_prune_14(de);
                        kept.pop();
                        pruned.push(de);
                        continue;
                    }
                }
                back.push(e);
            }
            move_stack(&mut back, excess);
            fixed_line = Some(o);
        }
        while let Some(d) = pruned.pop() {
            self.unprune_d_node_any(d);
            prune.push(d);
        }
        move_stack(&mut kept, stack);
    }

    /// Slot 107 of a d node (`satisfied(null, null, null)`): the star cases of a symmetry star and of a pattern star,
    /// else [`Self::d_node_satisfied`]. O(1).
    pub(super) fn ctf_d_satisfied(&self, d: Id<DNode>) -> bool {
        if self.symmetry_star_of_d(d).is_some() {
            self.symmetry_star_satisfied(d)
        } else if self.pattern_star_of_d(d).is_some() {
            self.pattern_star_satisfied(d)
        } else {
            self.d_node_satisfied(d)
        }
    }

    /// `DCM2_constrained_to_fixed::detect_singular_tangency(E, set, C)` (0x4d7370): each pair of the ends (E0 with E1
    /// and E2, then E1 with E2, until an empty end) of a COINCIDENT and a TANGENT. The TANGENT must have a circle (the
    /// types 2 and 12) in the set and a line M at its other end, and the COINCIDENT a point in the set and a line N at
    /// its other end. If the point is coincident to the circle (`DCM2_g_node::coincident_to`) and M and N have the
    /// same parallel class, C decreases by 1. "In the set" is `my_set(false)` of the end. O(b).
    fn ctf_detect_singular_tangency(&self, ends: &Ends, set: Id<GNode>, rows: &mut i32) {
        let in_set = |g: Id<GNode>| self.my_set(g) == Some(set);
        let ends_of = |d: Id<DNode>| {
            let [h1, h2] = self.d_nodes[d].bonds;
            (self.bonds[h1].g_node, self.bonds[h2].g_node)
        };
        for a in 0..2 {
            let Some(ha) = ends[a] else {
                return;
            };
            let da = self.bonds[ha].d_node;
            for hb in ends.iter().skip(a + 1).map_while(|h| *h) {
                let db = self.bonds[hb].d_node;
                let (ka, kb) = (self.d_nodes[da].kind.0, self.d_nodes[db].kind.0);
                let (coincident, tangent) = match (ka, kb) {
                    (7, 6) => (db, da),
                    (6, 7) => (da, db),
                    _ => continue,
                };
                let (t1, t2) = ends_of(tangent);
                let (circle, m) = if in_set(t1) {
                    (t1, t2)
                } else if in_set(t2) {
                    (t2, t1)
                } else {
                    continue;
                };
                if !matches!(self.geometry(circle).kind.0, 2 | 12) || self.geometry(m).kind != GeometryKind::LINE {
                    continue;
                }
                let (c1, c2) = ends_of(coincident);
                let (point, n) = if in_set(c1) {
                    (c1, c2)
                } else if in_set(c2) {
                    (c2, c1)
                } else {
                    continue;
                };
                if self.geometry(point).kind == GeometryKind::POINT
                    && self.geometry(n).kind == GeometryKind::LINE
                    && self.coincident_to(point, circle)
                    && self.same_parallel_class(m, n)
                {
                    *rows -= 1;
                }
            }
        }
    }

    /// `DCM2_constrained_to_fixed::solve_singular(set, E0, E1, E2, D, used, P)` (0x4e3860): two bonds that a singular
    /// configuration solves. The result is `false` with no D, with no E1, with E2, or for a first d node that is not a
    /// COINCIDENT. O(m).
    ///
    /// - Two COINCIDENTs of two member points to two lines of the same parallel class: the set moves with
    ///   `DCM2_rigid_set_g_compute(E0, root, false, true, T)` (the root of `DCM2_rigid_set_g_root(E0, true)`). The
    ///   result is slot 107 of the second d node. With `true`, the first d node gets `mark_single_bond_used` and goes
    ///   onto `used`, and the second onto P.
    /// - Else the second d node must be an identity of a member line M2 to a line O2, and the first a bond of a member
    ///   line M1 of the parallel class of M2 to a point. If M2 and O2 are parallel (`DCM2_geometries_parallel` with L
    ///   and A), the set moves with `DCM2_t_make_identical(M2, O2)`. The result is slot 107 of the first d node. With
    ///   `true`, the second d node gets `mark_single_bond_used` and goes onto `used`, and the first onto P.
    fn ctf_solve_singular(
        &mut self,
        set: Id<GNode>,
        ends: &Ends,
        direction: bool,
        used: &mut Vec<Id<DNode>>,
        prune: &mut Vec<Id<DNode>>,
    ) -> bool {
        let (Some(h1), Some(h2)) = (ends[0], ends[1]) else {
            return false;
        };
        if !direction {
            return false;
        }
        let (d1, d2) = (self.bonds[h1].d_node, self.bonds[h2].d_node);
        let (g1, o1) = (self.bonds[h1].g_node, self.other_node(h1));
        let (g2, o2) = (self.bonds[h2].g_node, self.other_node(h2));
        if ends[2].is_some() || self.d_nodes[d1].kind.0 != 6 {
            return false;
        }
        let kind = |g: Id<GNode>| self.geometry(g).kind;
        let (point, line) = (GeometryKind::POINT, GeometryKind::LINE);
        if self.d_nodes[d2].kind.0 == 6 && kind(g1) == point {
            if kind(g2) != point || kind(o1) != line || kind(o2) != line {
                return false;
            }
            if self.same_parallel_class(o1, o2) {
                let root = self.rigid_set_g_root(h1);
                let mut t = Transform2d::IDENTITY;
                self.rigid_set_g_compute(h1, root, false, true, &mut t);
                self.ctf_transforming_set(set);
                self.transform_geometry(set, &t);
                let satisfied = self.ctf_d_satisfied(d2);
                if satisfied {
                    self.ctf_mark_used(d1);
                    used.push(d1);
                    prune.push(d2);
                }
                return satisfied;
            }
        }
        if self.d_nodes[d2].flags & D_IDENTITY == 0
            || kind(g1) != line
            || kind(g2) != line
            || kind(o1) != point
            || !self.same_parallel_class(g1, g2)
        {
            return false;
        }
        let view = self.bond_globals().view;
        let angular = self.bond_globals().angular;
        let target = self.bond_geometry(o2);
        if !geometries_parallel(&self.bond_geometry(g2), &target, angular, &view) {
            return false;
        }
        let t = self.t_make_identical_to(g2, &target);
        self.ctf_transforming_set(set);
        self.transform_geometry(set, &t);
        let satisfied = self.ctf_d_satisfied(d1);
        if satisfied {
            self.ctf_mark_used(d2);
            used.push(d2);
            prune.push(d1);
        }
        satisfied
    }

    /// `DCM2_constrained_to_fixed::solve_set_single_bond(set, h)` (0x4e2910): one identity of a member M to a fixed
    /// node O. O(m + b).
    ///
    /// 1. The result is `false` for a d node that is not an identity (bit 0 of +296), for an O that does not have all
    ///    its components fixed, and for an O that is not a point or a line. A line needs a component of 5 in the set;
    ///    manager slot 21 (`configuring_state`) is the base function (measured with `gdb` in the `pgm` seed 40), thus
    ///    slot 24 (`initial_model_satisfied`) is not asked.
    /// 2. The set moves with `DCM2_t_make_identical(M, O)` (`transforming_set` and slot 236), and the d node gets
    ///    `mark_single_bond_used`.
    /// 3. A point: `DCM2_equivalent_set::collect_all` ([`Self::ctf_collect_equivalent_set`]) with the CONCENTRIC
    ///    bonds of M in the set gives the stack X. Each node of X, from the top, gets the component 2. Then
    ///    `solve_equivalences_matching(M, CONCENTRIC, make_concentric, 2)` and the set gets the component 0x40.
    /// 4. A line: X with the ANGLED bonds. M gets the component 1, then `fix_and_solve_identity(M, null)`. Each line of
    ///    X, from the top, with the parallel class of M and not all its components fixed, gets the integer 1 and
    ///    `solve_equivalences_matching(line, IDENTICAL, make_identical, 1)`.
    ///
    /// The result is `true` after step 3 or 4.
    fn ctf_solve_set_single_bond(&mut self, set: Id<GNode>, h: Id<Bond>) -> bool {
        let d = self.bonds[h].d_node;
        if self.d_nodes[d].flags & D_IDENTITY == 0 {
            return false;
        }
        let o = self.other_node(h);
        if !self.ctf_all_components_fixed(o) {
            return false;
        }
        let kind = self.geometry(o).kind;
        let line_with_direction = kind == GeometryKind::LINE && self.g_nodes[set].number & 5 != 0;
        if kind != GeometryKind::POINT && !line_with_direction {
            return false;
        }
        let m = self.bonds[h].g_node;
        let t = self.t_make_identical_to(m, &self.bond_geometry(o));
        self.ctf_transforming_set(set);
        self.transform_geometry(set, &t);
        self.ctf_mark_used(d);
        if kind == GeometryKind::POINT {
            let stack = self.ctf_collect_equivalent_set(m, bond_type::CONCENTRIC, set);
            for &x in stack.iter().rev() {
                self.ctf_set_int(x, self.g_nodes[x].number | 2);
            }
            self.ctf_matching_one(m, bond_type::CONCENTRIC, Make::Concentric, 2, None);
            self.ctf_set_int(set, self.g_nodes[set].number | 0x40);
            return true;
        }
        let stack = self.ctf_collect_equivalent_set(m, bond_type::ANGLED, set);
        self.ctf_set_int(m, self.g_nodes[m].number | 1);
        self.ctf_fix_and_solve_identity(m, &mut Vec::new());
        for &x in stack.iter().rev() {
            if self.geometry(x).kind == GeometryKind::LINE
                && self.same_parallel_class(x, m)
                && !self.ctf_all_components_fixed(x)
            {
                self.ctf_set_int(x, 1);
                self.ctf_matching_one(x, bond_type::IDENTICAL, Make::Identical, 1, None);
            }
        }
        true
    }

    /// `DCM2_equivalent_set::collect_all(g)` (0x4e2760) with the bond type `kind` and the set `set`: `g` gets the flag
    /// and goes onto the stack. Then each active bond of `g`, from the head, whose d node has the property bit `kind`
    /// (+284) and whose other node has no flag and is a member of `set` (`my_set(false)`) continues the walk at the
    /// other node. The result is the stack (its top at the end). O(b) in the bonds of the walk.
    fn ctf_collect_equivalent_set(&self, g: Id<GNode>, kind: u32, set: Id<GNode>) -> Vec<Id<GNode>> {
        let mut flag = HashSet::new();
        let mut stack = Vec::new();
        self.ctf_collect_all(g, kind, set, &mut flag, &mut stack);
        stack
    }

    /// The recursion of [`Self::ctf_collect_equivalent_set`]. O(b).
    fn ctf_collect_all(
        &self,
        g: Id<GNode>,
        kind: u32,
        set: Id<GNode>,
        flag: &mut HashSet<Id<GNode>>,
        stack: &mut Vec<Id<GNode>>,
    ) {
        flag.insert(g);
        stack.push(g);
        for h in self.active_bonds(g) {
            let properties = self.d_nodes[self.bonds[h].d_node].properties;
            if (properties >> kind) & 1 == 0 {
                continue;
            }
            let other = self.other_node(h);
            if !flag.contains(&other) && self.my_set(other) == Some(set) {
                self.ctf_collect_all(other, kind, set, flag, stack);
            }
        }
    }
}

/// Move each entry of the stack `from` onto the stack `to`, from the top of `from`: the loops of the original that pop
/// one stack and push the other. The sequence of the entries is opposite in `to`. O(n).
fn move_stack<T>(from: &mut Vec<T>, to: &mut Vec<T>) {
    while let Some(x) = from.pop() {
        to.push(x);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;

    #[test]
    fn a_moved_stack_has_the_opposite_sequence_and_the_source_is_empty() {
        let (mut from, mut to) = (vec![1, 2, 3], vec![0]);
        move_stack(&mut from, &mut to);
        assert!(from.is_empty());
        assert_eq!(to, [0, 3, 2, 1]);
    }

    #[test]
    fn a_set_with_no_bond_on_the_stack_gives_0_and_does_not_move() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([1.0, 2.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let p = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let unknown = s.partitions[s.main].unknown;
        let set = s.new_internal_set(unknown);
        s.add_to_set(p, set);
        let mut used = Vec::new();
        let mut stacks = SetStacks::default();
        assert_eq!(s.ctf_solve_set_simultaneous_case(set, None, &mut used, &mut stacks), 0);
        assert!(used.is_empty());
        assert_eq!(s.g_nodes[set].number, 0);
    }

    #[test]
    fn the_equivalent_set_walks_only_the_bonds_of_the_property_into_the_same_set() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([1.0, 2.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let p = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let unknown = s.partitions[s.main].unknown;
        let set = s.new_internal_set(unknown);
        s.add_to_set(p, set);
        assert_eq!(s.ctf_collect_equivalent_set(p, bond_type::CONCENTRIC, set), [p]);
    }
}
