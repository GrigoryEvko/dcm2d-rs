//! The circle paths of the node resolve (task G.7): CIRC, the identity class test, and the tangent tests of
//! `resolve_level` (notes section 114.3), and the concentric point of `move_supports` (notes section 115.8).

use dcm_frustum::app::Application;

use super::{AMBIGUOUS_ROOT, RESOLVED, is_circle};
use crate::construct::bond::BondData;
use crate::construct::dispatch::{GeometrySolver, SolverGeometry};
use crate::measure::dimension_points::gm_near_point_with_globals;
use crate::measure::roots::CircleRoot;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::system::edit::status_slot;
use crate::system::failure::FlaggedNodes;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::{Partition, System};

/// The constraint type `TANGENT` (7) of the first bond of the circle in `move_supports`.
const TANGENT: i32 = 7;
/// The constraint type `CONCENTRIC` (2).
const CONCENTRIC: i32 = 2;
/// The bit of +296 of a d node for a bond between two identical classes (`set_identity`).
const D_IDENTITY: u32 = 1;
/// The internal status 1 of a point that `unresolved_concentric_point` gives.
const STATUS_1: i32 = 1;
/// The constraint type `COINCIDENT` (6).
const COINCIDENT: i32 = 6;
/// The key of option 10050 (`FALLOW_ZERO_RADIUS`).
const ALLOW_ZERO_RADIUS: i32 = 10_050;
/// The star type 40 of the circle path of `resolve_level`.
const STAR_40: i32 = 40;
/// The bond type 1 of `fixed_set` in `undesirable_circle_resolve` (0x913e79): the property bit 1 (d +284), a
/// `CONCENTRIC`.
const CONCENTRIC_BONDS: u32 = 1;
/// The type bits of `DCM2_d_node::general_concentric` (0x405f20): a clear bit of 0xBFFFFCBFFFFFFFFE for the type
/// t − 2 (`sar` with the bit test), thus the types 2, 40, 42, 43, and 64.
const NOT_GENERAL_CONCENTRIC: u64 = 0xBFFF_FCBF_FFFF_FFFE;
/// The type bits (+28) of a geometry whose transform `undesirable_circle_resolve` keeps (slot 341) before its
/// geometry solver moves the geometry (the `test` at 0x913f4a)
const SAVED_TRANSFORM_TYPES: u32 = 0x058F_C7FF;

/// `DCM2_d_node::general_concentric()` (0x405f20): `true` for the types 2 (`CONCENTRIC`), 40, 42, 43, and 64. The
/// compare of t − 2 with 0x3E is unsigned, thus the types less than 2 give `false`. O(1).
const fn general_concentric(kind: i32) -> bool {
    let shift = kind.wrapping_sub(2) as u32;
    shift <= 0x3E && (NOT_GENERAL_CONCENTRIC >> shift) & 1 == 0
}

impl<F: Application> System<F> {
    /// CIRC of `resolve_level` (0x915740 thru 0x915838, notes section 114.3) for a variable circle `g` with the two
    /// support ends `e1` and `e2`. The result is the level of a return, or `None` for the jump to GEN (0x914d58).
    /// O(b) in the bonds of the support d nodes.
    ///
    /// With c1 and c2 the results of `would_be_to_circle_centre` of the bonds h1 and h2 of `g`, in this order:
    ///
    /// 1. 0 if c1 and `general_concentric(d2)`, or if c2 and `general_concentric(d1)`.
    /// 2. If the partners are `equivalent` and c1 = c2: 0 if c1, else 0 if `circle_resolvable_to_2_equivalent` is
    ///    `false`.
    /// 3. If the partners are not `equivalent`, have the same identity class (+144) more than 0, and c1 = c2: 0 if
    ///    `point_resolvable_to_2_identical` is `false`.
    /// 4. 0 for d1 of the type 40 with `effective_type(d2)` 0, or `effective_type(d1)` 0 with d2 of the type 40. The
    ///    original reads `effective_type(d2)` first only if d1 has the type 40.
    /// 5. 5 if `undesirable_circle_resolve(h1, h2)`, else `None`.
    ///
    /// Measured in `c8_radius_drag`: the circle with a CONCENTRIC (d1, 2 rows) to the fixed centre and a COINCIDENT
    /// (d2, 1 row) to the point gives c1 = 1, c2 = 0, and `undesirable_circle_resolve` 0. Thus GEN follows.
    pub(super) fn circle_level(&mut self, g: Id<GNode>, e1: super::End, e2: super::End) -> Option<i32> {
        let (h1, h2) = (self.stack_bond(e1), self.stack_bond(e2));
        let c1 = self.would_be_to_circle_centre(h1, g);
        let c2 = self.would_be_to_circle_centre(h2, g);
        let (t1, t2) = (self.d_nodes[e1.d].kind.0, self.d_nodes[e2.d].kind.0);
        if (c1 && general_concentric(t2)) || (c2 && general_concentric(t1)) {
            return Some(0);
        }
        let same = c1 == c2;
        let (g1, g2) = (e1.other, e2.other);
        if self.equivalent(g1, g2) && same && (c1 || !self.circle_resolvable_to_2_equivalent(e1, e2)) {
            return Some(0);
        }
        if !self.equivalent(g1, g2)
            && self.same_identity_class(g1, g2)
            && same
            && !self.point_resolvable_to_2_identical(e1, e2)
        {
            return Some(0);
        }
        let et = |s: &Self, d| s.d_effective_type(d).0;
        if (t1 == STAR_40 && et(self, e2.d) == 0) || (et(self, e1.d) == 0 && t2 == STAR_40) {
            return Some(0);
        }
        self.undesirable_circle_resolve(e1, e2).then_some(5)
    }

    /// The path k = 3 of `resolve_level` for the circle `g` (0x9152d0 thru 0x915583) with the ends `e` in the read
    /// order of the stack. O(b) in the bonds of `g`, plus the functions of the steps.
    ///
    /// With w1 to w3 the results of `would_be_to_circle_centre` of the bonds h1 to h3 of `g`, o1 to o3 the partners,
    /// and E(a, b) = `equivalent(a, b)`:
    ///
    /// 1. 0 if E(o1, o2) and E(o1, o3).
    /// 2. 0 if E(o1, o2), no w1, no w2, and `circle_resolvable_to_2_equivalent(h1, h2)` is `false`. The same for
    ///    (o2, o3) with w2, w3, and (h2, h3).
    /// 3. If E(o3, o1) with no w1 and no w3: 0 if `circle_resolvable_to_2_equivalent(h3, h1)` is `false`. Else 0 if
    ///    w1, w2, and w3 are all set.
    /// 4. 0 if `DCM2_unresolvable_circle(g, h1, h2, h3)` (0xb65ac0, [`Self::unresolvable_circle`]) is `true`.
    /// 5. 5 if [`Self::tangent_lines_share_a_point`] (the walk of the tangent lines at 0x9160c3). Measured with `gdb`
    ///    in `x2_comsol_circles` (abort 4295): the circle has a TANGENT to a circle and a TANGENT to a line.
    /// 6. Then [`Self::circle_three_tail`].
    ///
    /// The original also calls `constrained_to` (0x5e7860) for the pairs (o1, o2), (o2, o3), and (o3, o1) here. These
    /// calls have no side effect, and only the step 6 reads their results.
    ///
    /// Measured with `gdb` in `x2_comsol_model1` (step 762, the circle of the arc with a COINCIDENT to a line, the
    /// TANGENT to a line, and a COINCIDENT to a point, at the 337th abort test of the solve): w1 = 1 and w3 = 0, the
    /// three `equivalent` tests give `false`, `DCM2_unresolvable_circle` gives `false`, the circle has 3 active bonds,
    /// and the result is 2.
    ///
    /// # Panics
    ///
    /// As [`Self::unresolvable_circle`].
    pub(super) fn circle_three_level(&mut self, g: Id<GNode>, e: [super::End; 3], want: bool) -> i32 {
        let h = e.map(|x| self.stack_bond(x));
        let w = h.map(|x| self.would_be_to_circle_centre(x, g));
        let o = e.map(|x| x.other);
        let eq12 = self.equivalent(o[0], o[1]);
        if eq12 && self.equivalent(o[0], o[2]) {
            return 0;
        }
        if eq12 && !w[0] && !w[1] && !self.circle_resolvable_to_2_equivalent(e[0], e[1]) {
            return 0;
        }
        if self.equivalent(o[1], o[2]) && !w[1] && !w[2] && !self.circle_resolvable_to_2_equivalent(e[1], e[2]) {
            return 0;
        }
        if self.equivalent(o[2], o[0]) && !w[0] && !w[2] {
            if !self.circle_resolvable_to_2_equivalent(e[2], e[0]) {
                return 0;
            }
        } else if w.iter().all(|&x| x) {
            return 0;
        }
        if self.unresolvable_circle(g, h) {
            return 0;
        }
        if self.tangent_lines_share_a_point(g) {
            return 5;
        }
        self.circle_three_tail(g, o, want)
    }

    /// The walk of the tangent lines of `resolve_level` with k = 3 for the circle `g` (0x9160c3, decompiled lines
    /// 1559 thru 1671). O(t²·c·p) in the TANGENT bonds of `g`, the COINCIDENT bonds of a line, and those of a point.
    ///
    /// The TANGENT stack of `g` (`store_all_active(7)`, [`Self::active_stack`]) must have more than one bond. Each
    /// pair (i, j) with i < j in the read order of the stack, whose partners L1 and L2 are lines, reads the
    /// COINCIDENT stack of L1. The result is `true` for a point partner P of that stack whose COINCIDENT stack has
    /// more than two bonds, with a partner in the identity class (+144, more than 0) of `g` and a partner in the
    /// class of L2. The original looks for the second partner again after each first partner, thus the sequence of
    /// the two searches does not change the result.
    fn tangent_lines_share_a_point(&self, g: Id<GNode>) -> bool {
        let tangents = self.active_stack(g, ConstraintKind::TANGENT);
        if tangents.len() <= 1 {
            return false;
        }
        let is_line = |x: Id<GNode>| self.geometry(x).kind == GeometryKind::LINE;
        let partners: Vec<_> = tangents.iter().map(|&t| self.other_node(t)).collect();
        let in_class = |stack: &[Id<Bond>], class: i32| {
            class > 0
                && stack
                    .iter()
                    .any(|&h| self.g_nodes[self.other_node(h)].identity_class == class)
        };
        let shared = |l1: Id<GNode>, l2: Id<GNode>| {
            self.active_stack(l1, ConstraintKind::COINCIDENT).into_iter().any(|c| {
                let p = self.other_node(c);
                if self.geometry(p).kind != GeometryKind::POINT {
                    return false;
                }
                let points = self.active_stack(p, ConstraintKind::COINCIDENT);
                points.len() > 2
                    && in_class(&points, self.g_nodes[g].identity_class)
                    && in_class(&points, self.g_nodes[l2].identity_class)
            })
        };
        partners
            .iter()
            .enumerate()
            .any(|(i, &l1)| is_line(l1) && partners[i + 1..].iter().any(|&l2| is_line(l2) && shared(l1, l2)))
    }

    /// The end of the path k = 3 of `resolve_level` for the circle `g` after the TANGENT stack (0x915524 thru
    /// 0x915583, and 0x9163ba thru 0x916465) with the partners `o`. O(b) in the bonds of `g`.
    ///
    /// 1. With 3 active bonds (+16 of the bond list): the walk of the active bonds from the head. A TANGENT or a
    ///    DISTANCE to an alias parametric node (`an_alias_parametric`, 0x591380) adds 1 to the count A. Else a
    ///    COINCIDENT or a DISTANCE to a point adds 1 to the count P. The result is 2 if P is 2 and A is 1.
    /// 2. Without `want`: 1.
    /// 3. 2 if `resolvable(null, null, true, null)` (slot 165, [`Self::resolvable_code`]) of the graph node of o1,
    ///    then o2, then o3 is not 0.
    /// 4. Else (0x9155aa thru 0x9156d1) with u1 to u3 the results of slot 94 (`unmovable(null)`,
    ///    [`Self::unmovable`]) of o1 to o3, and c12, c23, and c31 the results of `constrained_to(a, b, false)`
    ///    ([`Self::constrained_to_one_way`]) of the graph nodes of (o1, o2), (o2, o3), and (o3, o1):
    ///    - 1 if u1, u2, and u3.
    ///    - 1 if c12, c23, and c31.
    ///    - 1 if u1, u2, c23, and c31.
    ///    - 1 if u2, u3, c12, and c31.
    ///    - 2 − (c12 ∧ c23 ∧ u1) if u3.
    ///    - Else 2 (`LABEL_116`).
    ///
    /// Slot 94 reads the g node of the bond (h +64, then +8, then +24). Slot 165 and `constrained_to` read
    /// `graph_node` of that node (0x5e52e0: the set of its list, [`Self::my_set`], else the node). The original calls
    /// `constrained_to` at 0x91530c thru 0x915337, before the `equivalent` tests. The calls have no side effect, thus the port
    /// calls them here.
    ///
    /// Measured with `gdb` in the CAD seed 3448 (two calls): slot 165 gives 0 for the three partners, c12 is null,
    /// c23 and c31 are the same d node, u1 is 0, and the result is 2.
    fn circle_three_tail(&mut self, g: Id<GNode>, o: [Id<GNode>; 3], want: bool) -> i32 {
        let bonds = self.active_bonds(g);
        if bonds.len() == 3 {
            let (mut points, mut aliases) = (0, 0);
            for &x in &bonds {
                let t = self.d_nodes[self.bonds[x].d_node].kind;
                let other = self.other_node(x);
                let measure = t == ConstraintKind::DISTANCE;
                if (t == ConstraintKind::TANGENT || measure) && self.an_alias_parametric(other) {
                    aliases += 1;
                } else if (t == ConstraintKind::COINCIDENT || measure)
                    && self.geometry(other).kind == GeometryKind::POINT
                {
                    points += 1;
                }
            }
            if points == 2 && aliases == 1 {
                return 2;
            }
        }
        if !want {
            return 1;
        }
        let graph = o.map(|x| self.my_set(x).unwrap_or(x));
        if graph.into_iter().any(|x| self.resolvable_code(x) != 0) {
            return 2;
        }
        let [u1, u2, u3] = o.map(|x| self.unmovable(x));
        let c12 = self.constrained_to_one_way(graph[0], graph[1]).is_some();
        let c23 = self.constrained_to_one_way(graph[1], graph[2]).is_some();
        let c31 = self.constrained_to_one_way(graph[2], graph[0]).is_some();
        let both = c12 && c23;
        if (u1 && u2 && u3) || (both && c31) || (u1 && u2 && c23 && c31) || (u2 && u3 && c12 && c31) {
            return 1;
        }
        if u3 {
            return 2 - i32::from(both && u1);
        }
        2
    }

    /// `DCM2_g_node::constrained_to(b, false)` (0x5e7860) of `a`: the d node of the first active bond from the
    /// resolvable set of `a` (from the top of its stack) to a node of the resolvable set of `b`, or `None`. With the
    /// argument `false`, the original does not search from the set of `b`. O((n + b) log n) in the two sets.
    pub(crate) fn constrained_to_one_way(&self, a: Id<GNode>, b: Id<GNode>) -> Option<Id<DNode>> {
        let set_a = self.resolvable_set(a);
        let in_b: FlaggedNodes = self.resolvable_set(b).into_iter().collect();
        self.bond_into(&set_a, &in_b)
    }

    /// The identity class test of `resolve_level` for a point or a circle that is not variable (`LABEL_289`, 0x915abb
    /// thru 0x915ae3, notes section 114.3). It follows the test of `equivalent` partners. O(1).
    ///
    /// The result is `true` (the level 0) if the partners `g1` and `g2` have the same identity class (+144) more than
    /// 0, and `point_resolvable_to_2_identical` gives `false`. Else the code goes to GEN (0x914d58).
    ///
    /// # Panics
    ///
    /// As [`Self::point_resolvable_to_2_identical`].
    pub(super) fn identical_partners_level(&self, e1: super::End, e2: super::End) -> bool {
        self.same_identity_class(e1.other, e2.other) && !self.point_resolvable_to_2_identical(e1, e2)
    }

    /// The compare of the identity classes (+144) in `resolve_level` (0x915abb and 0x915ac9): the class of `g1` is
    /// more than 0 and is the class of `g2`. O(1).
    fn same_identity_class(&self, g1: Id<GNode>, g2: Id<GNode>) -> bool {
        let class = self.g_nodes[g1].identity_class;
        class > 0 && self.g_nodes[g2].identity_class == class
    }

    /// The bond of the stack of `resolve_level` for the end `e`: the bond of the d node whose other bond (+64) is
    /// on the partner `e.other`. O(1).
    ///
    /// The bond is not always on the node of the stack. A bond of a node in the same identity class can be on the
    /// stack too. Measured with `gdb` in `x2_comsol_model1` (step 762): the first bond of the circle of the arc is
    /// the bond of its centre point (the type 0) with a COINCIDENT to a line. Thus `would_be_to_circle_centre` reads
    /// that point, which is an alias point.
    pub(super) fn stack_bond(&self, e: super::End) -> Id<Bond> {
        let [h1, h2] = self.d_nodes[e.d].bonds;
        if self.bonds[h1].g_node == e.other { h2 } else { h1 }
    }

    /// `circle_resolvable_to_2_equivalent(h1, h2)` (0x913a20) of the ends `e1` and `e2`, with h1 and h2 the bonds of
    /// the stack ([`Self::stack_bond`]) and d1 and d2 their d nodes. O(1).
    ///
    /// 1. `true` if d1 or d2 has the type 12 (`EQUAL_RADIUS`).
    /// 2. If d1 and d2 are minimum-distance bonds (`DCM2_d_node::min_dist_bond`, 0x4077a0: bit 6 of the root +244 is
    ///    clear): with k the identity class (+144) of the partner of h1, `true` if k is 0 or less, else `true` if the
    ///    partner of h2 has a different class.
    /// 3. Else `false` if [`Self::dm_to_same_side`] of the node of h1, the two partners, and the dimension data (slot
    ///    40) of d1 and d2 gives `true`, else `true`.
    ///
    /// # Panics
    ///
    /// As [`Self::dm_to_same_side`].
    fn circle_resolvable_to_2_equivalent(&self, e1: super::End, e2: super::End) -> bool {
        let (d1, d2) = (e1.d, e2.d);
        if self.d_nodes[d1].kind.0 == 12 || self.d_nodes[d2].kind.0 == 12 {
            return true;
        }
        let min_dist = |d: Id<DNode>| CircleRoot(self.d_nodes[d].circle_roots[1]).is_minimum_distance();
        if min_dist(d1) && min_dist(d2) {
            let class = self.g_nodes[e1.other].identity_class;
            return class <= 0 || self.g_nodes[e2.other].identity_class != class;
        }
        let c = self.bonds[self.stack_bond(e1)].g_node;
        !self.dm_to_same_side(c, [e1, e2])
    }

    /// `DCM2_dm_to_same_side(C, P1, P2, D1, D2)` (0x38d150) for the circle C and the ends `e` (the partners P1 and P2,
    /// the dimension data D1 and D2 of their d nodes): `true` if the two touch points are at the same side of the
    /// centre of C. O(1).
    ///
    /// 1. s1 is the help vector of D1 for C (`help_point_available(C)` and `help_vector(C)`,
    ///    [`Self::dimension_vector`]). Without one, s1 is the point on C of `DCM2_gm_near_point(&q, P1, C, null)`
    ///    (0x5ccef0).
    /// 2. s2 is the same for D2 and P2.
    /// 3. With c the centre of C (slot 53 with `true`), the result is `(s1 − c) · (s2 − c) > 0.0`
    ///    (`D3U_vec2::operator%`). A NaN gives `false`.
    ///
    /// `help_point_available(C)` finds the end of the data with the frustum pointer of C (`matches_fp`). The port finds
    /// the first end whose g node is C.
    ///
    /// # Panics
    ///
    /// If C is not a circle (slot 53 of another type, task G.7). For a help parameter (task T.4), and as
    /// [`gm_near_point_with_globals`].
    fn dm_to_same_side(&self, c: Id<GNode>, e: [super::End; 2]) -> bool {
        assert!(
            is_circle(self.geometry(c).kind),
            "DCM2_dm_to_same_side (0x38d150) of circle_resolvable_to_2_equivalent with a geometry of the type {} \
             comes with task G.7",
            self.geometry(c).kind.0
        );
        let globals = self.bond_globals();
        let circle = self.bond_geometry(c);
        let touch = |x: super::End| {
            let ends = self.d_nodes[x.d].bonds.map(|b| self.bonds[b].g_node);
            self.dimension_vector(x.d, c, ends).unwrap_or_else(|| {
                let partner = self.bond_geometry(x.other);
                gm_near_point_with_globals(&partner, &circle, globals.linear, &globals).0
            })
        };
        let s1 = touch(e[0]);
        let s2 = touch(e[1]);
        let centre = circle.value(&globals.view);
        (s1 - centre).dot(s2 - centre) > 0.0
    }

    /// `point_resolvable_to_2_identical(h1, h2)` (0x9136f0) of the ends `e1` and `e2`, with h1 and h2 the bonds of
    /// the stack ([`Self::stack_bond`]): `false` unless the two partners are alias parametrics
    /// (`an_alias_parametric`, 0x591380). A point, a line, and a circle are not. Then the bonds A =
    /// `DCM2_bond_data(g1, p1, dim_end(h1), 0.0)` and B (0x2bb7c0), and the result is `DCM2_r_pp_papa(A, B) != −1`.
    /// `DCM2_r_pp_papa` (0x78bbc0) gives 0 for two different partners (the compare of the geometry pointers +8), else
    /// refer to [`crate::construct::points_lines::two_bonds::r_pp_papa_one_curve`]. O(k) in the iterations of the two
    /// relaxes.
    fn point_resolvable_to_2_identical(&self, e1: super::End, e2: super::End) -> bool {
        let (p1, p2) = (e1.other, e2.other);
        if !self.an_alias_parametric(p1) || !self.an_alias_parametric(p2) {
            return false;
        }
        if p1 != p2 {
            return true;
        }
        let globals = self.bond_globals();
        let bond = |e: super::End| {
            let h = self.stack_bond(e);
            let d = self.bonds[h].d_node;
            BondData::with_root(
                Some(self.bond_geometry(self.bonds[h].g_node)),
                Some(self.bond_geometry(e.other)),
                Some(self.d_nodes[d].data),
                self.d_nodes[d].bonds[0] == h,
                0,
                0.0,
                globals,
            )
        };
        crate::construct::points_lines::two_bonds::r_pp_papa_one_curve(&bond(e1), &bond(e2)) != -1
    }

    /// `undesirable_circle_resolve(h1, h2)` (0x913d70) of the ends `e1` and `e2` of a circle. O(n + b) in the nodes
    /// of the two walks of `fixed_set`.
    ///
    /// 1. If d1 has 2 rows (slot 64) and d2 has 1 row, the two ends change places.
    /// 2. The result is `false` unless the first d node has 1 row and the type 7 (`TANGENT`), and the second d node
    ///    has 2 rows and the type 2 (`CONCENTRIC`).
    /// 3. F1 = `fixed_set(1, false)` ([`Self::fixed_set_along`], 0x5fffe0) of the partner of the first end. The
    ///    result is `false` unless that partner is a line (the type 1). The original reads the type after the walk,
    ///    and the walk has no side effect.
    /// 4. If F1 exists: the result is `false` if slot 340 (`geometrically_equivalent`,
    ///    [`Self::geometrically_equivalent`]) of the line with the component `applies_to` of the other bond (h +64)
    ///    and F1 gives `false`.
    /// 5. F2 = `fixed_set(1, false)` of the partner of the second end. The result is `false` without F2.
    /// 6. The result is `false` if slot 340 of that partner with the component of its bond and F2 gives `true`.
    /// 7. Else [`Self::undesirable_concentric_compute`] (0x913f2f) gives the result.
    ///
    /// Measured with `gdb`: in `x2_comsol_model1`, the third of the three calls (step 762) passes the step 2, and
    /// F1 and F2 are null. In `x2_comsol_circles`, the calls 4, 5, and 6 of 14 pass the step 2, and F1 and F2 are
    /// null. Each call gives 0. In the CAD seed 15507, the one call has a point partner of the CONCENTRIC with a
    /// fixed point F2. Slot 340 gets the component 512, and the result is 0.
    ///
    /// # Panics
    ///
    /// As [`Self::geometrically_equivalent`] and [`Self::undesirable_concentric_compute`].
    fn undesirable_circle_resolve(&mut self, e1: super::End, e2: super::End) -> bool {
        let (mut a, mut b) = (e1, e2);
        if self.d_rows(a.d) == 2 && self.d_rows(b.d) == 1 {
            (a, b) = (b, a);
        }
        if self.d_rows(b.d) != 2 || self.d_rows(a.d) != 1 {
            return false;
        }
        if self.d_nodes[a.d].kind.0 != TANGENT || self.d_nodes[b.d].kind.0 != CONCENTRIC {
            return false;
        }
        let fixed_line = self.fixed_set_along(a.other, CONCENTRIC_BONDS);
        if self.geometry(a.other).kind != GeometryKind::LINE {
            return false;
        }
        if let Some(f1) = fixed_line
            && !self.geometrically_equivalent(a.other, self.applies_to(self.partner_bond(a)), f1)
        {
            return false;
        }
        let Some(f2) = self.fixed_set_along(b.other, CONCENTRIC_BONDS) else {
            return false;
        };
        if self.geometrically_equivalent(b.other, self.applies_to(self.partner_bond(b)), f2) {
            return false;
        }
        self.undesirable_concentric_compute(a, b, f2)
    }

    /// The step 7 of [`Self::undesirable_circle_resolve`] (0x913f2f thru 0x91405d) for the TANGENT end `a`, the
    /// CONCENTRIC end `b`, and the fixed set `f2` of the CONCENTRIC partner P (`b.other`): `true` if the geometry
    /// solver cannot construct the circle after P moves onto `f2`. O(1) plus the construction.
    ///
    /// With h1 and h2 the bonds of the stack of `a` and `b`, and C the node of h1 (h1 +8, then +24):
    ///
    /// 1. If the type bits (+28) of the geometry of C have a bit of 0x58FC7FF, slot 341 (`save_transform`) of C.
    /// 2. The solver `(2, geometry of C)` (0x58a920): +1656 = 0, +1657 = 1, and the root 0.
    /// 3. Slot 326 (`load_into_bond`) of the d node of h1 with the node C and the value, then the same for h2 with its
    ///    own node ([`Self::load_into_bond_of_node`]). The original ignores the two results.
    /// 4. `DCM2_g_node::transform_to_coincide(P, f2, 512)` (0x591bc0): the component 512 does not read the root of
    ///    `relative_alignment_root`, and `DCM2_geometry::make_equivalent` (0x5c7fe0) calls
    ///    `DCM2_gm_make_concentric(P, f2)` ([`Self::gm_make_concentric`]). The move of P stays after the function.
    /// 5. `compute()` (0x590e60) of the solver. The result is `true` if the status is 0 (`Failed`).
    /// 6. Slot 342 (`restore_transform`) of C after the step 1.
    ///
    /// The bonds of the original point to the geometries. Thus the bond of h2 reads P after its move, and the port
    /// loads P into that bond again. The solver of the port moves a copy of the geometry of C, which the step 6 of
    /// the original makes equal to the geometry before the step 2. The construction writes the help parameters of
    /// the d nodes, and the cache of the inversion answer (+372) of C stays, as in the original.
    ///
    /// # Panics
    ///
    /// For a geometry of C with no bit of 0x58FC7FF: the construction then moves C (task G.7). For a question of the
    /// construction to the frustum about a node that is not C (task G.7). As the loader and the construction.
    fn undesirable_concentric_compute(&mut self, a: super::End, b: super::End, f2: Id<GNode>) -> bool {
        const FUNCTION: &str = "undesirable_circle_resolve";
        const ADDRESS: u32 = 0x91_3f2f;
        let (h1, h2) = (self.stack_bond(a), self.stack_bond(b));
        let c = self.bonds[h1].g_node;
        assert!(
            self.geometry(c).type_bit & SAVED_TRANSFORM_TYPES != 0,
            "the solver of undesirable_circle_resolve (0x913f2f) moves a geometry with no saved transform: task G.7"
        );
        let (b1, _) = self.load_into_bond_of_node(h1, true);
        let b1 = b1.detached(FUNCTION, ADDRESS, "B.3");
        let (b2, _) = self.load_into_bond_of_node(h2, true);
        let mut b2 = b2.detached(FUNCTION, ADDRESS, "B.3");
        self.gm_make_concentric(b.other, f2);
        b2.fixed = Some(self.bond_geometry(b.other).detached(FUNCTION, ADDRESS, "B.3"));
        let own = [h1, h2].map(|h| self.bonds[h].g_node);
        let mut solver = GeometrySolver::new(vec![b1, b2]);
        solver.set_geometry(SolverGeometry::Other(Box::new(self.bond_geometry(c))));
        solver.geometry_inversion = self.geometry(c).inversion_376;
        let mut t = Transform2d::IDENTITY;
        let (status, cache) = if own == [c, c] {
            self.compute_answering(&mut solver, &mut t, c)
        } else {
            (solver.compute(&mut t), None)
        };
        let data = [0, 1].map(|i| solver.bonds[i].dimension);
        drop(solver);
        if let Some(word) = cache {
            self.geometry_mut(c).flags_372 = word;
        }
        self.store_bond_help_parameters(h1, data[0]);
        self.store_bond_help_parameters(h2, data[1]);
        status == TStatus::Failed
    }

    /// The other bond (h +64) of the bond of the stack of the end `e`: the bond of the d node on the partner. O(1).
    fn partner_bond(&self, e: super::End) -> Id<Bond> {
        self.bonds[self.stack_bond(e)]
            .pair
            .expect("a bond of a d node has the other bond of the d node (+64)")
    }
    /// `DCM2_idimension_system::update_ambiguous_roots()` (0x63c930), also inline in path B of
    /// `re_evaluate_compute` (0x64fb4f thru 0x64fb80). O(n) in the nodes of `resolved_list`.
    ///
    /// If the global data +12 (the count of the circles) or +208 (the count of the linear inequality e nodes, which
    /// `DCM2_linear_inequality_e_node::initialise`, 0x65bd70, increments) is not 0, [`Self::update_ambiguous_roots`]
    /// runs on each node of `resolved_list`, from the head. Measured with `gdb` in the ineq session 57: the
    /// incremental `re_evaluate` after the inequalities recalculates the root combinations of a point, and the root
    /// of the combination with the distance changes from 2 to 1.
    pub fn update_ambiguous_roots_of_partition(&mut self, p: Id<Partition>) {
        let data = &self.partitions[p].global_data;
        if data.circles == 0 && data.linear_inequalities == 0 {
            return;
        }
        let resolved = self.partitions[p].resolved;
        for g in nodes_of(&self.g_nodes, &self.g_lists, resolved) {
            self.update_ambiguous_roots(g);
        }
    }

    /// `DCM2_g_node::update_ambiguous_roots()` (0x5f62b0). O(n) in the bonds of the node, with the root function.
    ///
    /// 1. If the roots (+128) exist and their byte +48 is 0 (the node has root combinations of inequalities),
    ///    `calculate_roots` with the allowed roots 0.
    /// 2. Else a circle (the types 2 and 12) with 3 active bonds (+168, its +16), `n_active_cf` 0, and a current
    ///    root more than 0 with the bit 0x200: `calculate_roots` with the allowed roots 2.
    ///
    /// `n_active_cf` (0x60e660) reads the count +16 of the list at +344, which is null for each node of the slice.
    /// The apply-transforms state does not change: the call gives `false` for the flag of `DCM2_apply_transforms`.
    /// The result of the original is not used by its two callers. The flag `keep` is null (`xor esi, esi` at
    /// 0x5f6323), thus the port gives no flag.
    pub fn update_ambiguous_roots(&mut self, g: Id<GNode>) {
        if self.g_nodes[g].root_combinations.is_some() {
            // `DCM2_roots::calculate` reads the slots 38 and 39 of the node: a resolved set has its own supports and
            // its own root function.
            if self.g_nodes[g].set.is_some() {
                self.set_calculate_roots_in_state(g, None);
            } else {
                self.calculate_roots(g, 0);
            }
            return;
        }
        let node = &self.g_nodes[g];
        let root = node.root_number;
        if is_circle(self.geometry(g).kind) && node.bond_counts.0[0] == 3 && root > 0 && root & AMBIGUOUS_ROOT != 0 {
            self.calculate_roots(g, 2);
        }
    }

    /// `DCM2_g_node::implied_zero_radius()` (0x9171f0) of the circle `g`: the centre of `g` is on a line that is
    /// tangent to `g`, thus the radius must be 0. O(n + b) in the nodes and bonds of the walks.
    ///
    /// 1. `concentric_point(false)` ([`Self::concentric_point`]) gives the centre point. With no centre, or with a
    ///    resolved centre (`DCM2_s_node::resolved`, the status 6 thru 15), the result is `false`.
    /// 2. Each bond of the bond list (+168) of `g` from the head, also a passive bond, with a TANGENT d node to a
    ///    line that is not resolved: if the line has a COINCIDENT to the identity class of the centre
    ///    ([`Self::all_coincident_to`]), the result is `true`.
    /// 3. Else `false`.
    ///
    /// Measured with `gdb` in `x2_comsol_model1` (the tenth `re_evaluate`): `add_implied_perpendicular` (0x9d978d)
    /// calls it for the circle of the arc, and the result is `false`.
    #[must_use]
    pub(crate) fn implied_zero_radius(&self, g: Id<GNode>) -> bool {
        let resolved = |x: Id<GNode>| (6..=15).contains(&self.g_status(x));
        let Some(centre) = self.concentric_point(g, false) else {
            return false;
        };
        if resolved(centre) {
            return false;
        }
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .any(|h| {
                let line = self.other_node(h);
                self.d_nodes[self.bonds[h].d_node].kind.0 == TANGENT
                    && self.geometry(line).kind == GeometryKind::LINE
                    && !resolved(line)
                    && self.all_coincident_to(line, centre)
            })
    }

    /// The circle rule of `determine_resolve_level` for the code 2 (0x908a00, the decompiled lines 47 thru 63 and
    /// 188 thru 222, notes section 104.1). O(n) in the bonds.
    ///
    /// 1. With option 10050 off: 0 if [`Self::implied_zero_radius`] (0x9171f0) is true.
    /// 2. With an active count of 0 or less: 1.
    /// 3. With the manager globals byte +19 clear: the first active bond with the type `COINCIDENT`, or 1 if none.
    ///    With the byte +19 set: the first active bond that is not `to_circle_centre` ([`Self::to_circle_centre`]), or
    ///    1 if none.
    /// 4. 3 if `resolvable` (slot 165) of the node at the other end of that bond gives a code that is not 0, else 1.
    pub(super) fn circle_resolve_level(&mut self, g: Id<GNode>) -> i32 {
        if !self.globals.options.flag(ALLOW_ZERO_RADIUS) && self.implied_zero_radius(g) {
            return 0;
        }
        let bonds = self.active_bonds(g);
        if bonds.is_empty() {
            return 1;
        }
        // The decompiled lines 188 thru 196: with the manager globals byte +19 ("use best code"), the first active
        // bond that is not `to_circle_centre` (0x61dce0) goes to LABEL_2, whatever its type. A node whose active
        // bonds are all to the centre gives 1.
        let first = if self.globals.use_best_code {
            bonds.iter().find(|&&h| !self.to_circle_centre(h))
        } else {
            bonds
                .iter()
                .find(|&&h| self.d_nodes[self.bonds[h].d_node].kind.0 == COINCIDENT)
        };
        let Some(&h) = first else {
            return 1;
        };
        let partner = self.other_node(h);
        if self.resolvable_code(partner) != 0 { 3 } else { 1 }
    }

    /// `DCM2_g_node::resolve_internal()` (slot 173, 0x8fed20): `DCM2_r_node::resolve` (slot 157, 0x942ae0) of the r
    /// node of each of the first (active count, read again after each node) radius bonds of +176, from the head.
    /// That function writes the status 11 into the slot of the apply-transforms state (`DCM2_s_node::set_status`).
    /// Then the cf node of the variable of the r node (+128) becomes passive (`DCM2_ap_node::passify`), if the r node
    /// has a variable. Measured with `gdb` in the wide model of seed 19488: the resolve of the circle of an arc length
    /// passifies the cf node of its internal r node. O(n) in the radius bonds.
    pub(crate) fn resolve_internal(&mut self, g: Id<GNode>) {
        let Some(list) = self.g_nodes[g].radius_bonds else {
            return;
        };
        let mut h = self.radius_bond_lists[list].head();
        let mut i = 0;
        while i < self.g_nodes[g].radius_bond_counts.0[0] {
            let Some(cur) = h else { break };
            let r = self.radius_bonds[cur].r_node;
            h = self.radius_bonds[cur].links.next();
            self.r_resolve(r);
            i += 1;
        }
    }

    /// Slot 157 of an r node (`resolve`): `DCM2_r_node::resolve` (0x942ae0) writes the status 11 into the slot of the
    /// apply-transforms state. Then the cf node of the variable of the r node (+128, `DCM_add_vr`) becomes passive
    /// (`DCM2_ap_node::passify`), if the r node has a variable. Slot 157 of a renormalise r node (0x943460) also
    /// passifies its hren node. O(1).
    pub(crate) fn r_resolve(&mut self, r: Id<crate::system::nodes::RNode>) {
        if self.r_renormalised(r) {
            self.renormalise_resolve(r);
            return;
        }
        let k = status_slot(self.globals.apply_state.0);
        self.r_nodes[r].s_status[k] = RESOLVED;
        if let Some(v) = self.r_nodes[r].variable {
            self.set_dimension_cf_passive(v, true);
        }
    }

    /// The body of the loop over the bonds B of `resolve_level` for one d node b with no variable (0x9167f7 thru
    /// 0x916875 and 0x916d68 thru 0x916d90, notes section 114.3). O(b) in the bonds of the two ends of b.
    ///
    /// `an_internal_equal_dimension` is false in the slice. With the manager globals byte +19 ("use best code")
    /// clear, only a point with two `COINCIDENT` bonds and a `TANGENT` b goes on (0x916d68 thru 0x916dfa). Let b1
    /// and b2 be the g nodes of the two bonds of b, and p1 and p2 the partners of the two bonds of the point. If no
    /// call `constrained_directly_to(x, DISTANCE, y, false)` with x in (b1, b2) and y in (p1, p2) finds a d node, in
    /// this order, the result is `true`. The caller then does `set_s_index(4)` and gives the level 1 (`LABEL_533`).
    /// The other cases give `false`.
    ///
    /// Measured in `c8_fillet`: the end point 4 on the line 1 and on the circle 3, with the TANGENT of the line 1
    /// and the circle 3, gives `true`.
    ///
    /// # Panics
    ///
    /// With the byte +19 set and the g2 globals byte +8 (correct s indices) clear, a `TANGENT` b goes to
    /// `level_0_tangent_supports` (0x913c00): an open item of task G.7.
    pub(super) fn tangent_tests(
        &self,
        g: Id<GNode>,
        b: Id<crate::system::nodes::DNode>,
        e1: super::End,
        e2: super::End,
    ) -> bool {
        if self.d_nodes[b].kind.0 != TANGENT {
            return false;
        }
        if !self.globals.use_best_code {
            let coincident = |e: super::End| self.d_nodes[e.d].kind.0 == COINCIDENT;
            if self.geometry(g).kind != GeometryKind::POINT || !coincident(e1) || !coincident(e2) {
                return false;
            }
            let [h1, h2] = self.d_nodes[b].bonds;
            let (b1, b2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            let distance = ConstraintKind::DISTANCE;
            return [(b1, e1.other), (b1, e2.other), (b2, e1.other), (b2, e2.other)]
                .into_iter()
                .all(|(x, y)| self.constrained_directly_to(x, distance, y, false).is_none());
        }
        if !self.globals.correct_s_indices_required {
            panic!("level_0_tangent_supports of the tangent tests of resolve_level (0x916860) comes with task G.7");
        }
        false
    }

    /// `DCM2_g_node::constrained_directly_to(kind, other, active)` (0x5e75f0) on `g`: the d node of the first bond
    /// of the bond list of `g` (+168, from the head) with the partner `other` and the type `kind` (d +236). With
    /// `active`, the walk skips each passive bond (h +52 = 1). O(b) in the bonds of `g`.
    ///
    /// A bond with no pair has no partner, thus it does not agree. The original reads the partner of each bond
    /// (h +64), and each bond of the bond list of a g node has one.
    pub(crate) fn constrained_directly_to(
        &self,
        g: Id<GNode>,
        kind: ConstraintKind,
        other: Id<GNode>,
        active: bool,
    ) -> Option<Id<crate::system::nodes::DNode>> {
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .filter(|&h| !active || !self.bonds[h].passive)
            .filter(|&h| self.bonds[h].pair.is_some_and(|pair| self.bonds[pair].g_node == other))
            .map(|h| self.bonds[h].d_node)
            .find(|&d| self.d_nodes[d].kind == kind)
    }

    /// The circle branch of `DCM2_g_node_data::move_supports` (0x90e85e thru 0x90e8d0, notes section 115.8). The
    /// caller moved the partner `c` to U. O(n) in the nodes that `unresolved_concentric_point` walks.
    ///
    /// If `c` is a circle (the types 2 and 12) with two active bonds, and the first bond is `TANGENT` and the second
    /// bond is `CONCENTRIC`, then `unresolved_concentric_point` finds a point. That point also goes to U, if it is
    /// resolvable now.
    pub(super) fn move_concentric_point(&mut self, p: Id<Partition>, c: Id<GNode>, unknown: Id<NodeList<GNode>>) {
        if !is_circle(self.geometry(c).kind) || self.g_nodes[c].bond_counts.0[0] != 2 {
            return;
        }
        let bonds = self.active_bonds(c);
        let kind = |i: usize| self.d_nodes[self.bonds[bonds[i]].d_node].kind.0;
        if kind(0) != TANGENT || kind(1) != CONCENTRIC {
            return;
        }
        // `DCM2_auto_reset_flag` (0x90e8a0): the flag clears on each node at the end of the call.
        let mut flagged = Vec::new();
        if let Some(q) = self.unresolved_concentric_point(c, &mut flagged) {
            self.move_now_resolvable_to_unknown_list(p, q, unknown);
        }
    }

    /// `unresolved_concentric_point(g, F)` (0x90e530). The result is a point that is not resolved, in a chain of
    /// `CONCENTRIC` bonds (or bonds with the bit 1 of d +296) from `g`. O(n) in the nodes of the chain.
    ///
    /// A point (the type 0) with the internal status 1 is the result. Else the node gets the flag F, and each active
    /// bond of the node to an active pair bond of a point or a circle without F gives a recursive call. The first
    /// result that is not resolved is the result. The slice has no sets, thus `my_set` gives null.
    fn unresolved_concentric_point(&self, g: Id<GNode>, flagged: &mut Vec<Id<GNode>>) -> Option<Id<GNode>> {
        if self.geometry(g).kind == GeometryKind::POINT && self.g_status(g) == STATUS_1 {
            return Some(g);
        }
        flagged.push(g);
        let list = self.g_nodes[g].bonds;
        let mut h = self.bond_lists[list].head();
        let mut i = 0;
        let mut n = self.g_nodes[g].bond_counts.0[0];
        while i < n {
            let Some(cur) = h else { break };
            h = self.bonds[cur].links.next();
            i += 1;
            let Some(pair) = self.bonds[cur].pair else { continue };
            if self.bonds[pair].passive {
                continue;
            }
            let other = self.bonds[pair].g_node;
            let kind = self.geometry(other).kind;
            if flagged.contains(&other) || !(is_circle(kind) || kind == GeometryKind::POINT) {
                continue;
            }
            let d = &self.d_nodes[self.bonds[cur].d_node];
            if d.kind.0 != CONCENTRIC && d.flags & D_IDENTITY == 0 {
                continue;
            }
            let found = self.unresolved_concentric_point(other, flagged);
            if let Some(q) = found
                && self.g_status(q) != RESOLVED
            {
                return Some(q);
            }
            n = self.g_nodes[g].bond_counts.0[0];
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::kinds::ConstraintKind;
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};
    use crate::system::type_classes::GComp;

    /// A circle with `n` DISTANCE bonds to `n` points. Each bond is active, and each d node has one row.
    fn circle_with_bonds(n: usize) -> (System<TestApp>, Id<GNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        let c = s.add_g(AppPtr::from_addr(1)).expect("add_g gives a node");
        for i in 0..n {
            let x = 3.0 + f64::from(u8::try_from(i).expect("a small count"));
            s.app.shapes.insert(10 + i, Shape::Point([x, 0.0]));
            let q = s.add_g(AppPtr::from_addr(10 + i)).expect("add_g gives a node");
            s.app.dimensions.insert(100 + i, (DType::Distance, 1.0));
            let d = s.add_d(AppPtr::from_addr(100 + i), c, q).expect("add_d gives a node");
            s.d_nodes[d].rows = 1;
        }
        let count = i32::try_from(n).expect("a small count");
        s.g_nodes[c].bond_counts.0[0] = count;
        (s, c)
    }

    #[test]
    fn a_circle_with_four_bonds_gives_the_case_4_and_with_five_the_case_2() {
        use crate::resolve::s_index::{SIndex, SIndexCase};
        // Four bonds of a geometry that is not a point and not an ellipse: `LABEL_39`, the case 4 (2.0).
        let (mut s, c) = circle_with_bonds(4);
        assert_eq!(s.calculate_s_index(c), SIndex::new(SIndexCase::LARGE));
        // Five bonds: the `default` of the switch, the case 2 with 0.0.
        let (mut s, c) = circle_with_bonds(5);
        let index = s.calculate_s_index(c);
        assert_eq!(index.case, SIndexCase::ZERO);
        assert_eq!(index.value.to_bits(), 0.0_f64.to_bits());
    }

    #[test]
    fn the_stack_bond_of_an_end_can_be_on_a_different_node() {
        // The centre point 2 of the circle 1 has a COINCIDENT to the line 3. The bond of the end with the partner 3 is
        // the bond of the point, not a bond of the circle (measured in `x2_comsol_model1`, step 762).
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        s.app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        let [c, p, l] = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("add_g gives a node"));
        s.app.dimensions.insert(10, (DType::Coincident, 0.0));
        let d = s.add_d(AppPtr::from_addr(10), p, l).expect("add_d gives a node");
        let h = s.stack_bond(super::super::End { d, other: l });
        assert_eq!(s.bonds[h].g_node, p);
        assert_ne!(s.bonds[h].g_node, c);
        assert_eq!(s.other_node(h), l);
        // The other end gives the bond of the line.
        let h = s.stack_bond(super::super::End { d, other: p });
        assert_eq!(s.bonds[h].g_node, l);
    }

    #[test]
    fn calculate_roots_with_no_support_writes_the_root_0() {
        let (mut s, c) = circle_with_bonds(0);
        s.g_nodes[c].root_number = 0x201;
        assert!(s.calculate_roots(c, 2));
        assert_eq!(s.g_nodes[c].root_number, 0);
        s.g_nodes[c].root_number = 0x201;
        assert!(s.calculate_roots(c, 0));
        assert_eq!(s.g_nodes[c].root_number, 0);
    }

    #[test]
    fn a_negative_root_does_not_go_to_the_node() {
        // The code 31 with 3 supports gives the root −1 (0x907f40).
        let (mut s, c) = circle_with_bonds(3);
        s.g_nodes[c].resolvable_type = 31;
        s.g_nodes[c].root_number = 5;
        assert!(!s.calculate_roots(c, 0));
        assert_eq!(s.g_nodes[c].root_number, 5);
        // The allowed roots 2: −1 has the bit 0x200, thus the result is true and the root stays.
        assert!(s.calculate_roots(c, 2));
        assert_eq!(s.g_nodes[c].root_number, 5);
    }

    #[test]
    fn update_ambiguous_roots_skips_a_root_without_the_bit_0x200() {
        let (mut s, c) = circle_with_bonds(3);
        s.g_nodes[c].root_number = 0x1FF;
        s.update_ambiguous_roots(c);
        assert_eq!(s.g_nodes[c].root_number, 0x1FF);
    }

    #[test]
    fn update_ambiguous_roots_skips_a_circle_with_two_bonds() {
        let (mut s, c) = circle_with_bonds(2);
        s.g_nodes[c].root_number = 0x201;
        s.update_ambiguous_roots(c);
        assert_eq!(s.g_nodes[c].root_number, 0x201);
    }

    #[test]
    fn update_ambiguous_roots_calculates_the_roots_of_three_bonds() {
        // The code 31 makes the root −1, thus no root function runs. −1 has the bit 0x200, thus the root stays.
        let (mut s, c) = circle_with_bonds(3);
        s.g_nodes[c].resolvable_type = 31;
        s.g_nodes[c].root_number = 0x201;
        s.update_ambiguous_roots(c);
        assert_eq!(s.g_nodes[c].root_number, 0x201);
    }

    #[test]
    fn update_ambiguous_roots_takes_the_root_of_three_bonds() {
        let (mut s, c) = circle_with_bonds(3);
        let bonds = s.active_bonds(c);
        let h = [bonds[0], bonds[1], bonds[2]];
        assert!(s.a_variable_circle(c));
        // The three points are on one line, thus DCM2_variable_circle_set_g_g_g_root finds no root.
        assert_eq!(s.g_g_g_g_root_keep(h, None), -1);
        s.g_nodes[c].root_number = 0x201;
        s.update_ambiguous_roots(c);
    }

    #[test]
    fn the_tangent_test_of_a_fillet_end_point_needs_no_distance_between_the_ends() {
        // The end point 4 of `c8_fillet`: COINCIDENT with the line 1 and with the circle 3, and the TANGENT of the
        // line and the circle.
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(3, Shape::Circle([3.4, 0.6], 0.45));
        s.app.shapes.insert(4, Shape::Point([3.5, 0.05]));
        let [l, c, p] = [1, 3, 4].map(|a| s.add_g(AppPtr::from_addr(a)).expect("add_g gives a node"));
        s.app.dimensions.insert(10, (DType::Tangent, 0.0));
        s.app.dimensions.insert(12, (DType::Coincident, 0.0));
        s.app.dimensions.insert(13, (DType::Coincident, 0.0));
        let t = s.add_d(AppPtr::from_addr(10), l, c).expect("add_d gives a node");
        let d1 = s.add_d(AppPtr::from_addr(12), p, l).expect("add_d gives a node");
        let d2 = s.add_d(AppPtr::from_addr(13), p, c).expect("add_d gives a node");
        let e1 = super::super::End { d: d1, other: l };
        let e2 = super::super::End { d: d2, other: c };
        assert!(s.tangent_tests(p, t, e1, e2));
        assert!(!s.tangent_tests(p, d1, e1, e2), "the d node b is not a TANGENT");
        assert!(!s.tangent_tests(c, t, e1, e2), "the node is not a point");
        assert_eq!(
            s.constrained_directly_to(p, ConstraintKind::COINCIDENT, c, false),
            Some(d2)
        );
        assert_eq!(s.constrained_directly_to(l, ConstraintKind::DISTANCE, c, false), None);
        s.app.dimensions.insert(14, (DType::Distance, 1.0));
        let d = s.add_d(AppPtr::from_addr(14), c, l).expect("add_d gives a node");
        assert_eq!(
            s.constrained_directly_to(l, ConstraintKind::DISTANCE, c, false),
            Some(d)
        );
        assert!(!s.tangent_tests(p, t, e1, e2));
        let h = s.d_nodes[d].bonds[1];
        s.passify_bond(h);
        assert_eq!(s.constrained_directly_to(l, ConstraintKind::DISTANCE, c, true), None);
    }

    #[test]
    fn general_concentric_has_the_types_2_40_42_43_and_64() {
        let types: Vec<i32> = (-3..80).filter(|&t| super::general_concentric(t)).collect();
        assert_eq!(types, [2, 40, 42, 43, 64]);
    }

    #[test]
    fn the_circle_path_of_the_radius_drag_goes_to_gen() {
        // `c8_radius_drag`: the centre 1, the circle 2, and the point 3 on the circle.
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Circle([0.05, 0.0], 2.4));
        s.app.shapes.insert(3, Shape::Point([1.5, 2.1]));
        s.app.shapes.insert(4, Shape::Line([0.0, 3.0], [1.0, 0.0]));
        let [o, c, q, l] = [1, 2, 3, 4].map(|a| s.add_g(AppPtr::from_addr(a)).expect("add_g gives a node"));
        let add = |s: &mut System<TestApp>, a: usize, kind: DType, x, y, rows| {
            s.app.dimensions.insert(a, (kind, 0.0));
            let d = s.add_d(AppPtr::from_addr(a), x, y).expect("add_d gives a node");
            s.d_nodes[d].rows = rows;
            d
        };
        let concentric = add(&mut s, 10, DType::Concentric, o, c, 2);
        let coincident = add(&mut s, 11, DType::Coincident, q, c, 1);
        let tangent = add(&mut s, 12, DType::Tangent, l, c, 1);
        let end = |d, other| super::super::End { d, other };
        assert_eq!(s.circle_level(c, end(concentric, o), end(coincident, q)), None);
        assert_eq!(s.circle_level(c, end(coincident, q), end(concentric, o)), None);
        // c1 with a general concentric d2: the level 0.
        assert_eq!(s.circle_level(c, end(concentric, o), end(concentric, o)), Some(0));
        // A TANGENT to a point is not undesirable: only a TANGENT to a line goes on.
        assert!(!s.undesirable_circle_resolve(end(coincident, q), end(concentric, o)));
        assert!(!s.undesirable_circle_resolve(end(concentric, o), end(concentric, o)));
        s.d_nodes[tangent].rows = 2;
        assert!(!s.undesirable_circle_resolve(end(tangent, l), end(concentric, o)));
        assert!(!s.point_resolvable_to_2_identical(end(concentric, o), end(coincident, q)));
    }

    #[test]
    fn two_partners_in_one_identity_class_give_the_level_0() {
        // A point with a DISTANCE to each of two points.
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        s.app.shapes.insert(3, Shape::Point([0.0, 1.0]));
        let [p, a, b] = [1, 2, 3].map(|i| s.add_g(AppPtr::from_addr(i)).expect("add_g gives a node"));
        s.app.dimensions.insert(10, (DType::Distance, 1.0));
        s.app.dimensions.insert(11, (DType::Distance, 1.0));
        let d1 = s.add_d(AppPtr::from_addr(10), p, a).expect("add_d gives a node");
        let d2 = s.add_d(AppPtr::from_addr(11), p, b).expect("add_d gives a node");
        let end = |d, other| super::super::End { d, other };
        let (ea, eb) = (end(d1, a), end(d2, b));
        assert!(!s.identical_partners_level(ea, eb), "the class 0 is not a class");
        s.g_nodes[a].identity_class = 2;
        assert!(!s.identical_partners_level(ea, eb));
        s.g_nodes[b].identity_class = 2;
        assert!(s.identical_partners_level(ea, eb));
        assert!(s.identical_partners_level(eb, ea));
        let main = s.main;
        assert_eq!(s.level_two_bonds(main, p, (ea, eb), false, true), 0);
        s.g_nodes[a].identity_class = -2;
        s.g_nodes[b].identity_class = -2;
        assert!(!s.identical_partners_level(ea, eb), "a negative class is not a class");
    }

    #[test]
    fn an_equal_radius_makes_a_circle_resolvable_to_two_equivalents() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        s.app.shapes.insert(2, Shape::Circle([5.0, 0.0], 2.0));
        let [a, b] = [1, 2].map(|i| s.add_g(AppPtr::from_addr(i)).expect("add_g gives a node"));
        s.app.dimensions.insert(10, (DType::EqualRadius, 0.0));
        s.app.dimensions.insert(11, (DType::Distance, 1.0));
        let equal = s.add_d(AppPtr::from_addr(10), a, b).expect("add_d gives a node");
        let distance = s.add_d(AppPtr::from_addr(11), a, b).expect("add_d gives a node");
        let end = |d, other| super::super::End { d, other };
        assert!(s.circle_resolvable_to_2_equivalent(end(equal, b), end(distance, b)));
        assert!(s.circle_resolvable_to_2_equivalent(end(distance, b), end(equal, b)));
    }

    /// A circle C at the origin with the radius 1, with a DISTANCE to each of the points (3, 0), (−3, 0), and
    /// (3, 0.5). The result is the system, C, the three points, and the three ends of C.
    fn circle_with_three_distances() -> (System<TestApp>, Id<GNode>, [Id<GNode>; 3], [super::super::End; 3]) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        s.app.shapes.insert(2, Shape::Point([3.0, 0.0]));
        s.app.shapes.insert(3, Shape::Point([-3.0, 0.0]));
        s.app.shapes.insert(4, Shape::Point([3.0, 0.5]));
        let [c, p1, p2, p3] = [1, 2, 3, 4].map(|i| s.add_g(AppPtr::from_addr(i)).expect("add_g gives a node"));
        let points = [p1, p2, p3];
        let ends = [10, 11, 12].map(|app| {
            s.app.dimensions.insert(app, (DType::Distance, 2.0));
            let p = points[app - 10];
            let d = s.add_d(AppPtr::from_addr(app), c, p).expect("add_d gives a node");
            super::super::End { d, other: p }
        });
        (s, c, points, ends)
    }

    #[test]
    fn two_minimum_distances_compare_the_identity_classes_of_the_partners() {
        let (mut s, _, p, e) = circle_with_three_distances();
        for x in e {
            s.d_nodes[x.d].circle_roots[1] = 1;
        }
        assert!(
            s.circle_resolvable_to_2_equivalent(e[0], e[1]),
            "the class 0 is not a class"
        );
        s.g_nodes[p[0]].identity_class = 3;
        s.g_nodes[p[1]].identity_class = 3;
        assert!(!s.circle_resolvable_to_2_equivalent(e[0], e[1]));
        s.g_nodes[p[1]].identity_class = 4;
        assert!(s.circle_resolvable_to_2_equivalent(e[0], e[1]));
    }

    #[test]
    fn a_distance_that_is_not_a_minimum_compares_the_sides_of_the_near_points() {
        let (mut s, c, _, e) = circle_with_three_distances();
        // The bit 6 of the root +244 of the first d node: not a minimum-distance bond.
        s.d_nodes[e[0].d].circle_roots[1] = 0x41;
        // The near points (1, 0) and (−1, 0) are at opposite sides of the centre.
        assert!(s.circle_resolvable_to_2_equivalent(e[0], e[1]));
        assert!(!s.dm_to_same_side(c, [e[0], e[1]]));
        // The near points (1, 0) and approximately (0.99, 0.16) are at the same side.
        assert!(!s.circle_resolvable_to_2_equivalent(e[0], e[2]));
        assert!(s.dm_to_same_side(c, [e[2], e[0]]));
    }

    /// A circle with a CONCENTRIC (2 rows) to a point and a TANGENT (1 row) to a line, as in `x2_comsol_model1`
    /// (step 762). The result is the system, the point, the line, and the two ends of the circle.
    fn tangent_and_concentric() -> (System<TestApp>, Id<GNode>, Id<GNode>, [super::super::End; 2]) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Circle([0.05, 0.0], 2.4));
        s.app.shapes.insert(4, Shape::Line([0.0, 3.0], [1.0, 0.0]));
        let [o, c, l] = [1, 2, 4].map(|a| s.add_g(AppPtr::from_addr(a)).expect("add_g gives a node"));
        s.app.dimensions.insert(10, (DType::Concentric, 0.0));
        s.app.dimensions.insert(12, (DType::Tangent, 0.0));
        let concentric = s.add_d(AppPtr::from_addr(10), o, c).expect("add_d gives a node");
        let tangent = s.add_d(AppPtr::from_addr(12), l, c).expect("add_d gives a node");
        s.d_nodes[concentric].rows = 2;
        s.d_nodes[tangent].rows = 1;
        let end = |d, other| super::super::End { d, other };
        // The CONCENTRIC first: the two ends change places.
        (s, o, l, [end(concentric, o), end(tangent, l)])
    }

    #[test]
    fn a_tangent_to_a_line_with_a_concentric_and_no_fixed_set_is_not_undesirable() {
        let (mut s, o, l, [e1, e2]) = tangent_and_concentric();
        assert_eq!(s.fixed_set_along(o, super::CONCENTRIC_BONDS), None);
        assert_eq!(s.fixed_set_along(l, super::CONCENTRIC_BONDS), None);
        assert!(!s.undesirable_circle_resolve(e1, e2));
        assert!(!s.undesirable_circle_resolve(e2, e1));
    }

    #[test]
    fn a_fixed_concentric_partner_equivalent_to_its_fixed_set_is_not_undesirable() {
        let (mut s, o, _, [e1, e2]) = tangent_and_concentric();
        s.g_nodes[o].fixed = crate::system::nodes::FixedState::FIXED;
        let fixed = s
            .fixed_set_along(o, super::CONCENTRIC_BONDS)
            .expect("the fixed point is its fixed set");
        assert!(s.geometrically_equivalent(o, GComp::POSITION, fixed));
        assert!(!s.undesirable_circle_resolve(e1, e2));
    }

    #[test]
    fn a_fixed_tangent_line_equivalent_to_its_fixed_set_goes_on_to_the_concentric_partner() {
        let (mut s, _, l, [e1, e2]) = tangent_and_concentric();
        s.g_nodes[l].fixed = crate::system::nodes::FixedState::FIXED;
        assert!(s.fixed_set_along(l, super::CONCENTRIC_BONDS).is_some());
        assert!(
            !s.undesirable_circle_resolve(e1, e2),
            "the concentric partner has no fixed set"
        );
    }

    #[test]
    fn a_concentric_partner_away_from_its_fixed_set_moves_onto_it_before_the_solver() {
        let (mut s, o, _, [e1, e2]) = tangent_and_concentric();
        // A fixed point F at (0.5, 0) with a COINCIDENT to the concentric partner o at (0, 0).
        s.app.shapes.insert(5, Shape::Point([0.5, 0.0]));
        let f = s.add_g(AppPtr::from_addr(5)).expect("add_g gives a node");
        s.g_nodes[f].fixed = crate::system::nodes::FixedState::FIXED;
        s.app.dimensions.insert(13, (DType::Coincident, 0.0));
        s.add_d(AppPtr::from_addr(13), o, f).expect("add_d gives a node");
        let fixed = s
            .fixed_set_along(o, super::CONCENTRIC_BONDS)
            .expect("the COINCIDENT gives the fixed set of o");
        assert!(!s.geometrically_equivalent(o, GComp::POSITION, fixed));
        let c = s.bonds[s.stack_bond(e1)].g_node;
        let view = s.bond_globals().view;
        let circle = |s: &System<TestApp>| {
            let g = s.bond_geometry(c);
            (g.value(&view), g.radius(&view))
        };
        let before = circle(&s);
        // With no identity class, the two bonds go to the centre (+129): the rigid table of two bonds fails.
        assert!(s.undesirable_circle_resolve(e1, e2));
        let moved = s.bond_geometry(o).value(&view);
        assert_eq!(moved, d3u::geom::Vec2::new(0.5, 0.0), "o stays on F");
        assert_eq!(circle(&s), before, "the circle does not move");
        // With an identity class, only the CONCENTRIC goes to the centre: `variable_circle_compute_from_two` finds the
        // circle at (0.5, 0) that touches the line y = 3.
        s.g_nodes[c].identity_class = 1;
        assert!(!s.undesirable_circle_resolve(e1, e2));
        assert_eq!(circle(&s), before, "the circle does not move");
    }

    #[test]
    fn geometrically_equivalent_compares_only_the_listed_components() {
        let (s, o, l, _) = tangent_and_concentric();
        // The range 512 thru 520 is a bit test of 0x185: 513 and 515 thru 518 give `false` with no compare.
        for k in [0, 2, 513, 515, 516, 517, 518, 521, 1026, 0x4002] {
            assert!(!s.geometrically_equivalent(o, GComp(k), o), "the component {k}");
        }
        assert!(s.geometrically_equivalent(o, GComp::POSITION, o));
        assert!(s.geometrically_equivalent(l, GComp::DIRECTION, l));
        assert!(s.geometrically_equivalent(l, GComp(1025), l));
    }

    #[test]
    fn the_partition_update_needs_a_circle_count() {
        let (mut s, c) = circle_with_bonds(3);
        s.g_nodes[c].root_number = 0x201;
        let p = s.main;
        let list = s.partitions[p].resolved;
        crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, c, Some(list), None);
        s.partitions[p].global_data.circles = 0;
        s.update_ambiguous_roots_of_partition(p);
        assert_eq!(s.g_nodes[c].root_number, 0x201);
    }

    /// The three ends of the circle of [`circle_with_bonds`] in the order of its active bonds.
    fn three_ends(s: &System<TestApp>, c: Id<GNode>) -> [super::super::End; 3] {
        let bonds = s.active_bonds(c);
        [0, 1, 2].map(|i| super::super::End {
            d: s.bonds[bonds[i]].d_node,
            other: s.other_node(bonds[i]),
        })
    }

    #[test]
    fn three_equivalent_partners_give_the_level_0() {
        let (mut s, c) = circle_with_bonds(3);
        let e = three_ends(&s, c);
        for x in e {
            s.g_nodes[x.other].classes[1] = 4;
        }
        assert_eq!(s.circle_three_level(c, e, true), 0);
    }

    #[test]
    fn three_partners_that_are_not_equivalent_go_to_unresolvable_circle() {
        // The three point partners give the code 0 of `DCM2_unresolvable_circle`. They are not concentric, thus the
        // root of the three bonds follows. The three bonds load with the byte "to the centre", thus the code of the
        // root is 153664, which the switch does not have: the root −1 makes the circle unresolvable, and the level 0.
        let (mut s, c) = circle_with_bonds(3);
        let e = three_ends(&s, c);
        assert_eq!(s.circle_three_level(c, e, true), 0);
    }

    #[test]
    fn the_tail_counts_the_points_and_the_aliases() {
        let (mut s, c) = circle_with_bonds(3);
        let o = three_ends(&s, c).map(|x| x.other);
        assert_eq!(
            s.circle_three_tail(c, o, false),
            1,
            "three points are not two points and one alias"
        );
    }

    #[test]
    fn equivalent_reads_the_concentric_class_of_a_point_and_the_parallel_class_of_a_line() {
        let (mut s, c) = circle_with_bonds(2);
        let [a, b] = [0, 1].map(|i| s.other_node(s.active_bonds(c)[i]));
        assert!(!s.equivalent(a, b));
        s.g_nodes[a].classes[1] = 3;
        s.g_nodes[b].classes[1] = 3;
        assert!(s.equivalent(a, b));
        s.g_nodes[b].classes[1] = 0;
        assert!(!s.equivalent(a, b) && s.equivalent(a, a));
        s.g_nodes[a].classes[0] = 5;
        s.g_nodes[b].classes[0] = 5;
        assert!(!s.equivalent(a, b), "the parallel class does not decide for a point");
    }
}
