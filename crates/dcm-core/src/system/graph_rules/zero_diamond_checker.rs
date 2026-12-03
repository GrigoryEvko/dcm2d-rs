//! `DCM2_pp_distanced_checker` of `implied_pp_min_dist_static` (0x378b90): the test of `analyse_diamond` (0x378ce0)
//! that a distance of the start and the end of a zero diamond is implied (task G.7).
//!
//! `implied_pp_min_dist_static` makes a new checker for each call, thus no cache of the checker goes from one call to
//! the next. `order_stacks` (0x377810) has one checker for all its diamonds. The checker keeps its bond stacks and
//! fixed sets in caches by identity class (+1112, +1128, +1160, +1168, and +1176), and the results of
//! `effectively_distanced_via_coi_lines` by concentric classes (+1080). The port keeps the fixed sets and the results,
//! and makes each bond stack again. The stacks of one class do not change during one call, but in `order_stacks` the
//! stacks of two nodes of one class can differ (an open item).
//!
//! Measured with `gdb` (a census of the calls inside `analyse_diamond`) in 22 generated COMSOL models: 91 calls of
//! `implied_pp_min_dist_core`. `implied_pp_min_dist_test1` gives 0 (89 calls), `radius_implies_pp_distance` gives 0
//! (168 calls), `fixed_path_implies_pp_distance` gives 1 (14 calls) or 0 (154 calls), `zero_diamond_misc_case_11`,
//! `effectively_distanced_via_coi_lines`, and `pattern_implies_pp_distance` give 0 (77 calls each). No call of
//! `effectively_distanced`, `symmetry_implies_pp_distance`, `midpoint_implies_pp_distance`, `distanced_from`, or
//! `implied_non_zero_radius` occurs.

use std::collections::{HashMap, HashSet};

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::System;
use crate::system::failure::rig;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::patterns::{PatternTree, only_points};

/// Bit 0 of the d node flag word +296: an identity d node (`identity_dnode`, 0x5ead40)
const D_IDENTITY: u32 = 1;
/// The type bits (+28) of a node that the coincident filters of the checker do not take
const PARAMETRIC_TYPE_BITS: u32 = 0x000D_0070;
/// The d node type 42: the bond of a pattern node, which `stack_pattern_nodes` (0x375660) reads
const PATTERN_BOND: ConstraintKind = ConstraintKind(42);

/// Panic with the name and the address of a function of this module that is not ported.
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) comes with task G.7")
}

/// The filters of the bond stacks of the checker (`store_all_active<filter>`).
#[derive(Clone, Copy, PartialEq, Eq)]
enum Filter {
    /// `DCM2_pp_coincident` (0x36ee20): a COINCIDENT to a node with no type bit of 0xD0070
    Coincident,
    /// `DCM2_pp_coi_or_dist_no_equal_dist` (0x36f7f0): `Coincident`, or a DISTANCE that is not an internal equal
    /// dimension
    CoincidentOrDistance,
    /// `DCM2_pp_dimension_type<0>` (0x36bcf0): a DISTANCE
    Distance,
    /// `DCM2_pp_dist_no_equal_dist` (0x36e4d0): a DISTANCE that is not an internal equal dimension
    DistanceNoEqual,
    /// `DCM2_pp_dimension_type<40>`: a SYMMETRY
    Symmetry,
    /// `DCM2_pp_dimension_type<47>`: a `MIDSTAR_END`
    MidstarEnd,
}

/// The state of one `DCM2_pp_distanced_checker` (constructor 0x3748b0).
pub(super) struct Checker {
    /// The byte +1096: the global data counts DISTANCE constraints (+40 is more than 0)
    any_distances: bool,
    /// The SYMMETRIC count of the global data (+52) is not 0
    symmetric: bool,
    /// The count of the midpoint stars of the global data (+92) is not 0
    midstar_centres: bool,
    /// The SYMMETRY stacks (+1136) of the identity classes, from the top
    symmetry_stacks: HashMap<i32, Vec<Id<Bond>>>,
    /// The fixed sets (+1176) of the identity classes
    fixed_sets: HashMap<i32, Option<Id<GNode>>>,
    /// The results of `effectively_distanced_via_coi_lines` with no stack (the hash table +1080), by the smaller and
    /// the larger concentric class (+152) of the two ends
    coi_lines: HashMap<(i32, i32), i32>,
    /// The `MIDSTAR_END` stacks (+1144) of the identity classes, from the top
    midpoint_stacks: HashMap<i32, Vec<Id<Bond>>>,
}

impl<F: Application> System<F> {
    /// `implied_pp_min_dist_static(a1, a2, a3, a4, stack)` (0x378b90, static): a new checker for the global data of
    /// `a1`, and its `implied_pp_min_dist_core` ([`Self::implied_pp_min_dist_core`]). O(b³) in the bonds near the
    /// four nodes.
    pub(super) fn implied_pp_min_dist_static(
        &self,
        a1: Id<GNode>,
        a2: Id<GNode>,
        a3: Id<GNode>,
        a4: Id<GNode>,
        stack: Option<&mut Vec<Id<Bond>>>,
    ) -> i32 {
        let mut checker = self.new_checker(a1);
        self.implied_pp_min_dist_core(&mut checker, [a1, a2, a3, a4], stack)
    }

    /// A new `DCM2_pp_distanced_checker` (0x3748b0) for the global data of the partition of `g`. O(1).
    pub(super) fn new_checker(&self, g: Id<GNode>) -> Checker {
        let gd = &self.partitions[self.partition_of(g)].global_data;
        Checker {
            any_distances: gd.distances > 0,
            symmetric: gd.symmetric != 0,
            midstar_centres: gd.midstar_centres != 0,
            symmetry_stacks: HashMap::new(),
            fixed_sets: HashMap::new(),
            coi_lines: HashMap::new(),
            midpoint_stacks: HashMap::new(),
        }
    }

    /// `DCM2_pp_distanced_checker::fixed_set(g)` (0x370bc0): `DCM2_g_node::fixed_set` with the cache of the identity
    /// class of `g`. O(n + b) for the first node of a class.
    fn checker_fixed_set(&self, c: &mut Checker, g: Id<GNode>) -> Option<Id<GNode>> {
        let class = self.g_nodes[g].identity_class;
        if class <= 0 {
            return self.fixed_set_node(g, None);
        }
        *c.fixed_sets
            .entry(class)
            .or_insert_with(|| self.fixed_set_node(g, None))
    }

    /// `DCM2_pp_distanced_checker::implied_pp_min_dist_core(a1, a2, a3, a4, stack)` (0x377720). O(b³).
    ///
    /// 1. The fixed sets F1 of `a1` and F2 of `a2`. Two fixed sets that are not identical
    ///    (`DCM2_geometry::identical(F1, F2, L, A, false)`) give 1.
    /// 2. With the DISTANCE count of the global data, `implied_pp_min_dist_test1(x, y)` gives 1 for the result 1,
    ///    with y = `a2` if `a2` has a fixed set, else y = `a1` (and x the other node).
    /// 3. Else `implied_pp_distance(a1, a2, a3, a4, stack)` ([`Self::implied_pp_distance`]).
    fn implied_pp_min_dist_core(
        &self,
        c: &mut Checker,
        [a1, a2, a3, a4]: [Id<GNode>; 4],
        stack: Option<&mut Vec<Id<Bond>>>,
    ) -> i32 {
        if self.core_head(c, a1, a2) == 1 {
            return 1;
        }
        self.implied_pp_distance(c, [a1, a2], [Some(a3), Some(a4)], stack)
    }

    /// Steps 1 and 2 of [`Self::implied_pp_min_dist_core`]: 1 if the fixed sets or `implied_pp_min_dist_test1` decide
    /// the result, else 0. O(b³).
    fn core_head(&self, c: &mut Checker, a1: Id<GNode>, a2: Id<GNode>) -> i32 {
        let f1 = self.checker_fixed_set(c, a1);
        let f2 = self.checker_fixed_set(c, a2);
        if let (Some(f1), Some(f2)) = (f1, f2) {
            let view = self.bond_globals().view;
            let r = self.globals.resolutions;
            if !rig::identical(
                &self.bond_geometry(f1),
                &self.bond_geometry(f2),
                r.linear,
                r.angular,
                &view,
            ) {
                return 1;
            }
        }
        let (x, y) = if f2.is_some() { (a1, a2) } else { (a2, a1) };
        i32::from(c.any_distances && self.implied_pp_min_dist_test1(c, x, y) == 1)
    }

    /// `DCM2_pp_distanced_checker::implied_pp_distance(a1, a2, a3, a4, stack)` (0x3775c0): the flagged form
    /// ([`Self::implied_pp_distance_flagged`]) with a new flag and a stack of g nodes. The destructor clears the flag.
    /// O(b³) for each level of the SYMMETRY recursion.
    fn implied_pp_distance(
        &self,
        c: &mut Checker,
        nodes: [Id<GNode>; 2],
        others: [Option<Id<GNode>>; 2],
        stack: Option<&mut Vec<Id<Bond>>>,
    ) -> i32 {
        let mut flagged = HashSet::new();
        self.implied_pp_distance_flagged(c, nodes, others, &mut flagged, stack)
    }

    /// `DCM2_pp_distanced_checker::implied_pp_distance(a1, a2, a3, a4, nodes, flag, stack)` (0x3768e0): the first test
    /// with a result that is not 0. `a3` and `a4` can be null in the SYMMETRY recursion. O(b³) for each level of the
    /// recursion.
    ///
    /// The tests: `radius_implies_pp_distance(a1, a2)`, `fixed_path_implies_pp_distance(a1, a2, a3, a4)`,
    /// `zero_diamond_misc_case_11(a1, a2)` (the result 1), `effectively_distanced_via_coi_lines(a1, a2)`,
    /// `fixed_path_implies_pp_distance(a2, a1, a3, a4)`, `radius_implies_pp_distance(a2, a1)`, then
    /// [`Self::symmetry_implies_pp_distance`] with the SYMMETRIC count of the global data (+52),
    /// [`Self::midpoint_implies_pp_distance`] of `a1` and then of `a2` (each with `a1` and `a2`) with the count of the
    /// midpoint stars (+92), and last `pattern_implies_pp_distance(a1, a2)`.
    ///
    /// # Panics
    ///
    /// For the panics of the tests.
    fn implied_pp_distance_flagged(
        &self,
        c: &mut Checker,
        [a1, a2]: [Id<GNode>; 2],
        others: [Option<Id<GNode>>; 2],
        flagged: &mut HashSet<Id<GNode>>,
        mut stack: Option<&mut Vec<Id<Bond>>>,
    ) -> i32 {
        let r = self.implied_pp_distance_head(c, [a1, a2], others, stack.as_deref_mut());
        if r != 0 {
            return r;
        }
        if c.symmetric {
            let r = self.symmetry_implies_pp_distance(c, [a1, a2], others, flagged, stack);
            if r != 0 {
                return r;
            }
        }
        if c.midstar_centres
            && (self.midpoint_implies_pp_distance(c, a1, [a1, a2])
                || self.midpoint_implies_pp_distance(c, a2, [a1, a2]))
        {
            return 1;
        }
        i32::from(self.pattern_implies_pp_distance(a1, a2))
    }

    /// `DCM2_pp_distanced_checker::midpoint_implies_pp_distance(g, a1, a2)` (0x3711a0, the part of 0x3717e0 after the
    /// test of the count of the midpoint stars): `true` if a midpoint star of `g` has its centre in the identity class
    /// of `a1` or of `a2`, and two of its three points are distanced. O(m·b²) for m midpoint stars of `g`.
    ///
    /// 1. The `MIDSTAR_END` stack of `g` (`store_all_active<DCM2_pp_dimension_type<47>>`, the cache +1144 by
    ///    identity class), read from the top. Slot 28 of `g` at the entry has no effect.
    /// 2. For each bond, the star S (slot 297 of its d node) and its centre M (the end of the third star d node, +544):
    ///    if M has an identity class more than 0 that is the class of `a1` or of `a2`, the result is `true` if
    ///    `DCM2_g_node_util::distanced` gives `true` for (gact, goth), (M, goth), or (gact, M), in this sequence.
    /// 3. Else the result is `false`.
    fn midpoint_implies_pp_distance(&self, c: &mut Checker, g: Id<GNode>, [a1, a2]: [Id<GNode>; 2]) -> bool {
        let class = self.g_nodes[g].identity_class;
        let stack = if class <= 0 {
            self.checker_stack(g, Filter::MidstarEnd)
        } else {
            c.midpoint_stacks
                .entry(class)
                .or_insert_with(|| self.checker_stack(g, Filter::MidstarEnd))
                .clone()
        };
        let class_of = |n: Id<GNode>| self.g_nodes[n].identity_class;
        stack.into_iter().any(|h| {
            let star = self
                .star_of_d(self.bonds[h].d_node)
                .expect("a MIDSTAR_END d node has its star (slot 297)");
            let m = self.star_third_node(star);
            let k = class_of(m);
            if k <= 0 || (k != class_of(a1) && k != class_of(a2)) {
                return false;
            }
            let (gact, goth) = (self.gact_node(star), self.goth_node(star));
            self.g_node_util_distanced(gact, goth)
                || self.g_node_util_distanced(m, goth)
                || self.g_node_util_distanced(gact, m)
        })
    }

    /// `DCM2_pp_distanced_checker::symmetry_implies_pp_distance(a1, a2, a3, a4, nodes, flag, stack)` (0x376a40, the
    /// part of 0x3775a0 after the test of the SYMMETRIC count). O(s²·r) for s SYMMETRY bonds and r the cost of the
    /// recursion.
    ///
    /// 1. `a1`, `a2`, and their identicals get the flag (`set_flag_on_identicals`, 0x5efc50).
    /// 2. S1 and S2 are the SYMMETRY stacks of `a1` and `a2` (`store_all_active<DCM2_pp_dimension_type<40>>`, the
    ///    cache +1136 by identity class), each read from the top. With an axis A (slot 287) of a bond, a3' and a4' are
    ///    the nodes symmetric to `a3` and `a4` about A (`symmetric_to(A, true, null, false, false)`,
    ///    [`Self::symmetric_to_by_query`]), or null for a null node.
    /// 3. Each bond h of S1 with the axis A and a star partner P with no flag: if `a2` is symmetric to itself about A
    ///    (`self_symmetric(A, false, null)`, [`Self::self_symmetric_with`]), the recursion of (P, `a2`, a3', a4')
    ///    gives 1 with h on the stack. Else each bond k of S2 whose axis has the identity class of A (more than 0) and
    ///    whose star partner Q has no flag: the recursion of (P, Q, a3', a4') gives 1 with h, then k, on the stack.
    /// 4. Each bond k of S2 with the axis A and a star partner Q with no flag: if `a1` is symmetric to itself about A,
    ///    the recursion of (`a1`, Q, a3', a4') gives 1 with k on the stack.
    /// 5. Else the result is 0.
    ///
    /// # Panics
    ///
    /// For the panics of the recursion, of [`Self::self_symmetric_with`], and of [`Self::symmetric_to_by_query`].
    fn symmetry_implies_pp_distance(
        &self,
        c: &mut Checker,
        [a1, a2]: [Id<GNode>; 2],
        [a3, a4]: [Option<Id<GNode>>; 2],
        flagged: &mut HashSet<Id<GNode>>,
        mut stack: Option<&mut Vec<Id<Bond>>>,
    ) -> i32 {
        self.flag_active_identicals(a1, flagged);
        self.flag_active_identicals(a2, flagged);
        let s1 = self.checker_symmetry_stack(c, a1);
        let s2 = self.checker_symmetry_stack(c, a2);
        let axis_of = |h: Id<Bond>| {
            self.symmetry_axis(self.bonds[h].d_node)
                .expect("a SYMMETRY d node has an axis (slot 287)")
        };
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let mirrored = |axis: Id<GNode>| {
            [
                a3.and_then(|g| self.symmetric_to_by_query(g, axis)),
                a4.and_then(|g| self.symmetric_to_by_query(g, axis)),
            ]
        };
        for &h in &s1 {
            let axis = axis_of(h);
            let p = self.star_partner(h);
            if flagged.contains(&p) {
                continue;
            }
            if self.self_symmetric_with(a2, axis, false) {
                let others = mirrored(axis);
                if self.implied_pp_distance_flagged(c, [p, a2], others, flagged, stack.as_deref_mut()) != 0 {
                    if let Some(stack) = stack {
                        stack.push(h);
                    }
                    return 1;
                }
                continue;
            }
            for &k in &s2 {
                let k_class = class(axis_of(k));
                if k_class <= 0 || class(axis) != k_class {
                    continue;
                }
                let q = self.star_partner(k);
                if flagged.contains(&q) {
                    continue;
                }
                let others = mirrored(axis);
                if self.implied_pp_distance_flagged(c, [p, q], others, flagged, stack.as_deref_mut()) != 0 {
                    if let Some(stack) = stack {
                        stack.push(h);
                        stack.push(k);
                    }
                    return 1;
                }
            }
        }
        for &k in &s2 {
            let axis = axis_of(k);
            let q = self.star_partner(k);
            if flagged.contains(&q) || !self.self_symmetric_with(a1, axis, false) {
                continue;
            }
            let others = mirrored(axis);
            if self.implied_pp_distance_flagged(c, [a1, q], others, flagged, stack.as_deref_mut()) != 0 {
                if let Some(stack) = stack {
                    stack.push(k);
                }
                return 1;
            }
        }
        0
    }

    /// The SYMMETRY stack of `g` from the top, with the cache +1136 of the identity class (more than 0) of `g`. O(n +
    /// b) for the first node of a class.
    fn checker_symmetry_stack(&self, c: &mut Checker, g: Id<GNode>) -> Vec<Id<Bond>> {
        let class = self.g_nodes[g].identity_class;
        if class <= 0 {
            return self.checker_stack(g, Filter::Symmetry);
        }
        c.symmetry_stacks
            .entry(class)
            .or_insert_with(|| self.checker_stack(g, Filter::Symmetry))
            .clone()
    }

    /// The first six tests of [`Self::implied_pp_distance_flagged`], up to the second radius test: the first result
    /// that is not 0, else 0. O(b³).
    fn implied_pp_distance_head(
        &self,
        c: &mut Checker,
        [a1, a2]: [Id<GNode>; 2],
        others: [Option<Id<GNode>>; 2],
        mut stack: Option<&mut Vec<Id<Bond>>>,
    ) -> i32 {
        let r = self.radius_implies_pp_distance(a1, a2, stack.as_deref_mut());
        if r != 0 {
            return r;
        }
        let r = self.fixed_path_implies_pp_distance(c, [a1, a2], others, stack.as_deref_mut());
        if r != 0 {
            return r;
        }
        if self.zero_diamond_misc_case_11(c, a1, a2) {
            return 1;
        }
        let r = self.effectively_distanced_via_coi_lines(c, a1, a2, stack.as_deref_mut());
        if r != 0 {
            return r;
        }
        let r = self.fixed_path_implies_pp_distance(c, [a2, a1], others, stack.as_deref_mut());
        if r != 0 {
            return r;
        }
        self.radius_implies_pp_distance(a2, a1, stack)
    }

    /// The bonds of `store_all_active<filter>(g, stack, from)` in the push order. O(n + b) in the identicals of `g`.
    ///
    /// Each active bond of `g` from the head, except the bonds of the d node `from`: an identity d node (bit 0 of +296)
    /// takes the walk to the other node, without that d node. Each other bond that the filter takes goes onto the
    /// stack, if the identity class (+144) of `g` is not more than 0 or is not the class of the other node.
    fn checker_store(&self, g: Id<GNode>, filter: Filter, from: Option<Id<DNode>>, stack: &mut Vec<Id<Bond>>) {
        let class = self.g_nodes[g].identity_class;
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(d) == from {
                continue;
            }
            let other = self.other_node(h);
            if self.d_nodes[d].flags & D_IDENTITY != 0 {
                self.checker_store(other, filter, Some(d), stack);
                continue;
            }
            let kind = self.d_nodes[d].kind;
            let coincident =
                kind == ConstraintKind::COINCIDENT && self.geometry(other).kind.type_bit() & PARAMETRIC_TYPE_BITS == 0;
            let distance = kind == ConstraintKind::DISTANCE;
            let taken = match filter {
                Filter::Coincident => coincident,
                Filter::CoincidentOrDistance => coincident || (distance && !self.an_internal_equal_dimension(d)),
                Filter::Distance => distance,
                Filter::DistanceNoEqual => distance && !self.an_internal_equal_dimension(d),
                Filter::Symmetry => kind == ConstraintKind::SYMMETRY,
                Filter::MidstarEnd => kind == ConstraintKind::MIDSTAR_END,
            };
            if taken && (class <= 0 || class != self.g_nodes[other].identity_class) {
                stack.push(h);
            }
        }
    }

    /// The stack of [`Self::checker_store`] from the top (the last push first). O(n + b).
    fn checker_stack(&self, g: Id<GNode>, filter: Filter) -> Vec<Id<Bond>> {
        let mut stack = Vec::new();
        self.checker_store(g, filter, None, &mut stack);
        stack.reverse();
        stack
    }

    /// `DCM2_pp_distanced_checker::implied_pp_min_dist_test1(a1, a2)` (0x371800). O(b³).
    ///
    /// For each bond of the COINCIDENT or DISTANCE stack of `a1` (the cache +1160), from the top, with the other
    /// node N:
    ///
    /// - A COINCIDENT, or a DISTANCE with a variable, to a line N: a definitely non-zero DISTANCE of N to `a2`
    ///   ([`Self::definitely_non_zero_distance_bond_between`]) gives 1.
    /// - A DISTANCE with no variable to a line N, with the value v (slot 95): for |v| more than the linear resolution
    ///   L, N coincident to `a2` gives 1; else a definitely non-zero DISTANCE of N to `a2` gives 1. Then with fixed sets
    ///   of `a2` and of N, `|v − dist(a2, N)|` more than L gives 1 (`DCM2_gm_distance_to_point` of the value of `a2`).
    /// - A DISTANCE with no variable to a point N: another DISTANCE of N (the stack of no equal distances, the cache
    ///   +1128) to a node of the identity class of `a2` gives 1.
    ///
    /// Else the result is 0.
    fn implied_pp_min_dist_test1(&self, c: &mut Checker, a1: Id<GNode>, a2: Id<GNode>) -> i32 {
        let view = self.bond_globals().view;
        let linear = self.globals.resolutions.linear;
        for h in self.checker_stack(a1, Filter::CoincidentOrDistance) {
            let d = self.bonds[h].d_node;
            let n = self.other_node(h);
            let line = self.geometry(n).kind == GeometryKind::LINE;
            if self.d_nodes[d].kind != ConstraintKind::DISTANCE || self.dimension_has_variable(d) {
                if line && self.definitely_non_zero_distance_bond_between(n, a2).is_some() {
                    return 1;
                }
                continue;
            }
            if !line {
                if self.geometry(n).kind != GeometryKind::POINT {
                    continue;
                }
                let class = self.g_nodes[a2].identity_class;
                let found = self.checker_stack(n, Filter::DistanceNoEqual).into_iter().any(|k| {
                    let other = self.g_nodes[self.other_node(k)].identity_class;
                    self.bonds[k].d_node != d && other > 0 && other == class
                });
                if found {
                    return 1;
                }
                continue;
            }
            let v = self.solved_value(d);
            if v.abs() > linear {
                if self.coincident_to(n, a2) {
                    return 1;
                }
            } else if self.definitely_non_zero_distance_bond_between(n, a2).is_some() {
                return 1;
            }
            if self.checker_fixed_set(c, a2).is_some() && self.checker_fixed_set(c, n).is_some() {
                let p = self.bond_geometry(a2).value(&view);
                let distance = crate::system::star::gm_distance_to_point(p, &self.bond_geometry(n), &view);
                if (v - distance).abs() > linear {
                    return 1;
                }
            }
        }
        0
    }

    /// `DCM2_pp_distanced_checker::fixed_path_implies_pp_distance(a1, a2, a3, a4, stack)` (0x370cd0). O(b) in the
    /// COINCIDENT and DISTANCE bonds of `a1`, plus the fixed sets.
    ///
    /// With F2 the fixed set of `a2`, each bond of the COINCIDENT or DISTANCE stack of `a1` (the cache +1160) from the
    /// top, with the other node N:
    ///
    /// - N in the identity class of `a2` gives 1, and the bond goes onto `stack`.
    /// - A COINCIDENT with F2, where N is not identical to `a3` or `a4`, and N has a fixed set that is not coincident
    ///   to F2 (`DCM2_geometries_coincident`), gives 1.
    ///
    /// Else the result is 0.
    fn fixed_path_implies_pp_distance(
        &self,
        c: &mut Checker,
        [a1, a2]: [Id<GNode>; 2],
        [a3, a4]: [Option<Id<GNode>>; 2],
        stack: Option<&mut Vec<Id<Bond>>>,
    ) -> i32 {
        let bonds = self.checker_stack(a1, Filter::CoincidentOrDistance);
        let f2 = self.checker_fixed_set(c, a2);
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        for h in bonds {
            let n = self.other_node(h);
            let k = class(n);
            if k > 0 && class(a2) == k {
                if let Some(stack) = stack {
                    stack.push(h);
                }
                return 1;
            }
            let Some(f2) = f2 else {
                continue;
            };
            if self.d_nodes[self.bonds[h].d_node].kind != ConstraintKind::COINCIDENT {
                continue;
            }
            // A null `a3` or `a4` of the SYMMETRY recursion is not compared (decompiled lines 215 thru 227).
            if k > 0 && [a3, a4].into_iter().flatten().any(|x| k == class(x)) {
                continue;
            }
            if let Some(fixed) = self.checker_fixed_set(c, n)
                && !self.geometries_coincident(fixed, f2)
            {
                return 1;
            }
        }
        0
    }

    /// `DCM2_geometries_coincident(g1, g2, L, A)` (0x5c4ab0) of the geometries of two nodes. O(1).
    ///
    /// Two geometries of the same type give `DCM2_geometry::identical(g1, g2, L, A, false)`. Else the geometry of the
    /// smaller type must be a point (else `false`): L is more than its distance to the other geometry
    /// (`DCM2_gm_distance_to_point` for a line, a circle, and the type 12).
    ///
    /// # Panics
    ///
    /// For an ellipse or an offset ellipse at a point.
    pub(crate) fn geometries_coincident(&self, g1: Id<GNode>, g2: Id<GNode>) -> bool {
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        let (t1, t2) = (self.geometry(g1).kind.0, self.geometry(g2).kind.0);
        if t1 == t2 {
            return rig::identical(
                &self.bond_geometry(g1),
                &self.bond_geometry(g2),
                r.linear,
                r.angular,
                &view,
            );
        }
        let (point, other, t) = if t1 > t2 { (g2, g1, t2) } else { (g1, g2, t1) };
        if t != 0 {
            return false;
        }
        let p = self.bond_geometry(point).value(&view);
        let distance = match self.geometry(other).kind.0 {
            1 | 2 | 12 => crate::system::star::gm_distance_to_point(p, &self.bond_geometry(other), &view),
            3 | 19 => not_ported(
                "the ellipse distance of DCM2_geometries_coincident in fixed_path_implies_pp_distance",
                0x5c_4ab0,
            ),
            _ => 999.0,
        };
        r.linear > distance
    }

    /// `DCM2_pp_distanced_checker::radius_implies_pp_distance(a1, a2, stack)` (0x371fa0): 0 if no radial bond of
    /// `a1` goes to a node c concentric to `a2` ([`Self::radius_implied_node`]). Else `2 − implied_non_zero_radius(c)`
    /// ([`Self::implied_non_zero_radius`]). With `stack`, the bond goes onto the stack, and `DCM2_find_path` with
    /// `DCM2_g_node_util::all_connected` pushes the path from c to `a2` before the radius test. O(b⁴).
    ///
    /// # Panics
    ///
    /// For such a node with `stack`: `DCM2_find_path` and `all_connected` (task G.7).
    fn radius_implies_pp_distance(&self, a1: Id<GNode>, a2: Id<GNode>, stack: Option<&mut Vec<Id<Bond>>>) -> i32 {
        let Some(c) = self.radius_implied_node(a1, a2) else {
            return 0;
        };
        if stack.is_some() {
            not_ported(
                "DCM2_find_path of radius_implies_pp_distance with the stack of analyse_diamond",
                0x37_1fa0,
            );
        }
        2 - i32::from(self.implied_non_zero_radius(c))
    }

    /// The call `implied_pp_min_dist_core(S, E, M1, M2, null)` of `DCM2_zero_diamonds::order_stacks` (0x377810, at
    /// 0x377c39) for one zero diamond. Its result decides only the order of the diamonds, thus only its callbacks
    /// count: `circle_allow_zero_radius` of [`Self::implied_non_zero_radius`] in the two radius tests. O(b⁴).
    ///
    /// The port runs the core only if a radius test can ask the callback: the first radial node of (S, E) is a circle
    /// (the type 2 or 12), or there is none and the first radial node of (E, S) is a circle. Then the core goes up to
    /// its second radius test (the sixth test of `implied_pp_distance`). The tests after it (the SYMMETRY and midpoint
    /// tests, and the patterns) can ask the callback only through their own radius tests, which the port does not run.
    ///
    /// # Panics
    ///
    /// For the panics of the tests of the core.
    pub(super) fn order_stacks_core(&self, [s, e, m1, m2]: [Id<GNode>; 4]) {
        let circle = |c: Id<GNode>| matches!(self.geometry(c).kind.0, 2 | 12);
        let first = self.radius_implied_node(s, e);
        let callback = match first {
            Some(c) => circle(c),
            None => self.radius_implied_node(e, s).is_some_and(circle),
        };
        if !callback {
            return;
        }
        let mut checker = self.new_checker(s);
        let c = &mut checker;
        if self.core_head(c, s, e) == 0 {
            let _ = self.implied_pp_distance_head(c, [s, e], [Some(m1), Some(m2)], None);
        }
    }

    /// The call `implied_pp_min_dist_core(S, E, M1, M2, null)` of `DCM2_zero_diamonds::order_stacks` (0x377810, at
    /// 0x377c39) for two diamonds or more, with the one checker of `order_stacks`: `true` for the result 1. O(b⁴).
    ///
    /// # Panics
    ///
    /// For the panics of the tests of the core.
    pub(super) fn order_stacks_core_result(&self, c: &mut Checker, nodes: [Id<GNode>; 4]) -> bool {
        self.implied_pp_min_dist_core(c, nodes, None) == 1
    }

    /// `DCM2_pp_distanced_checker::zero_diamond_misc_case_11(a1, a2)` (0x372720). O(b²).
    ///
    /// Without the DISTANCE count of the global data, the result is `false`. Else each line L of the COINCIDENT
    /// stack of `a1` (the cache +1112) from the top, and each DISTANCE of L (the cache +1120) from the top to a line,
    /// with a class number (`DCM2_d_node::class_number`, the equal distance object +288) go to the tests of
    /// `is_distanced`. With no such DISTANCE, the result is `false`.
    ///
    /// # Panics
    ///
    /// For a DISTANCE with a class number: `is_distanced` and the tests that follow.
    fn zero_diamond_misc_case_11(&self, c: &Checker, a1: Id<GNode>, a2: Id<GNode>) -> bool {
        let _ = a2;
        if !c.any_distances {
            return false;
        }
        for h in self.checker_stack(a1, Filter::Coincident) {
            let line = self.other_node(h);
            if self.geometry(line).kind != GeometryKind::LINE {
                continue;
            }
            for k in self.checker_stack(line, Filter::Distance) {
                let d = self.bonds[k].d_node;
                if self.d_nodes[d].equal.is_some() && self.geometry(self.other_node(k)).kind == GeometryKind::LINE {
                    not_ported(
                        "the equal distance classes (is_distanced) of zero_diamond_misc_case_11",
                        0x37_2720,
                    );
                }
            }
        }
        false
    }

    /// `DCM2_pp_distanced_checker::effectively_distanced_via_coi_lines(a1, a2, stack)` (0x374980). O(b²).
    ///
    /// With `stack`, the result is [`Self::effectively_distanced_via_coi_lines_inner`]. Else the key is the smaller
    /// and the larger concentric class (+152) of the two ends if each end is a point, a circle, or the type 12, and
    /// (0, 0) if not. The lookup compares only the two classes. A key in the cache (+1080) gives its result, and else
    /// the result of the inner function goes into the cache.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::effectively_distanced`].
    fn effectively_distanced_via_coi_lines(
        &self,
        c: &mut Checker,
        a1: Id<GNode>,
        a2: Id<GNode>,
        stack: Option<&mut Vec<Id<Bond>>>,
    ) -> i32 {
        if stack.is_some() {
            return self.effectively_distanced_via_coi_lines_inner(c, a1, a2, stack);
        }
        let radial = |g: Id<GNode>| matches!(self.geometry(g).kind.0, 0 | 2 | 12);
        let key = if radial(a1) && radial(a2) {
            let (k1, k2) = (self.g_nodes[a1].classes[1], self.g_nodes[a2].classes[1]);
            (k1.min(k2), k1.max(k2))
        } else {
            (0, 0)
        };
        if let Some(&r) = c.coi_lines.get(&key) {
            return r;
        }
        let r = self.effectively_distanced_via_coi_lines_inner(c, a1, a2, None);
        c.coi_lines.insert(key, r);
        r
    }

    /// `DCM2_pp_distanced_checker::effectively_distanced_via_coi_lines_inner(a1, a2, stack)` (0x373e10). O(b²).
    ///
    /// The bonds of the COINCIDENT stack of `a1` (from the top) to a line go into `DCM2_zd_parallels` (0x373b30) by
    /// the parallel class (+148) of the line, also the class 0. Then each bond K of the COINCIDENT stack of `a2`
    /// (from the top) to a line M, and each bond H of the same parallel class (the last addition first) to a line L
    /// that is not M: `effectively_distanced(L, M)` ([`Self::effectively_distanced`]) gives 1 (the type of M), and K
    /// and then H go onto `stack`. Else the result is 0.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::effectively_distanced`].
    fn effectively_distanced_via_coi_lines_inner(
        &self,
        c: &mut Checker,
        a1: Id<GNode>,
        a2: Id<GNode>,
        stack: Option<&mut Vec<Id<Bond>>>,
    ) -> i32 {
        let line = |h: Id<Bond>| self.geometry(self.other_node(h)).kind == GeometryKind::LINE;
        let mut parallels: HashMap<i32, Vec<Id<Bond>>> = HashMap::new();
        for h in self
            .checker_stack(a1, Filter::Coincident)
            .into_iter()
            .filter(|&h| line(h))
        {
            let class = self.g_nodes[self.other_node(h)].classes[0];
            parallels.entry(class).or_default().push(h);
        }
        for k in self
            .checker_stack(a2, Filter::Coincident)
            .into_iter()
            .filter(|&k| line(k))
        {
            let m = self.other_node(k);
            let Some(bonds) = parallels.get(&self.g_nodes[m].classes[0]) else {
                continue;
            };
            let found = bonds.iter().rev().copied().find(|&h| {
                let l = self.other_node(h);
                l != m && self.effectively_distanced(c, l, m)
            });
            if let Some(h) = found {
                if let Some(stack) = stack {
                    stack.push(k);
                    stack.push(h);
                }
                return 1;
            }
        }
        0
    }

    /// `DCM2_pp_distanced_checker::effectively_distanced(a1, a2)` (0x373700). O(b) in the pattern bonds of `a1`.
    ///
    /// 1. Two nodes of one identity class (+144, more than 0) give `false`.
    /// 2. `DCM2_g_node::distanced(a1, a2)` (0x48d2f0: the distance class +160 of `a1` is not 0, and `a2` has it)
    ///    gives `true`.
    /// 3. With the fixed sets F1 and F2 of the two nodes (the checker cache): `DCM2_geometries_parallel(F1, F2, L, A)`
    ///    and not `DCM2_geometry::identical(F1, F2, L, A, false)` give `true`.
    /// 4. With the count of the PATTERNED constraints (global data +80): the pattern bonds of `a1` (the type 42, the
    ///    cache +1152) with a star partner in the identity class of `a2`. The port stops there.
    /// 5. Else `false`.
    ///
    /// # Panics
    ///
    /// For the pattern bond of step 4: slots 290 and 137 of its d node and slot 370 (task G.7).
    fn effectively_distanced(&self, c: &mut Checker, a1: Id<GNode>, a2: Id<GNode>) -> bool {
        let class = self.g_nodes[a1].identity_class;
        if class > 0 && self.g_nodes[a2].identity_class == class {
            return false;
        }
        let distance_class = self.g_nodes[a1].classes[3];
        if distance_class != 0 && self.g_nodes[a2].classes[3] == distance_class {
            return true;
        }
        if let Some(f1) = self.checker_fixed_set(c, a1)
            && let Some(f2) = self.checker_fixed_set(c, a2)
        {
            let view = self.bond_globals().view;
            let r = self.globals.resolutions;
            let (g1, g2) = (self.bond_geometry(f1), self.bond_geometry(f2));
            if rig::geometries_parallel(&g1, &g2, r.angular, &view)
                && !rig::identical(&g1, &g2, r.linear, r.angular, &view)
            {
                return true;
            }
        }
        if self.partitions[self.partition_of(a1)].global_data.patterned > 0 {
            let mut bonds = Vec::new();
            self.store_active_bonds_of_kind(a1, PATTERN_BOND, None, &mut bonds);
            let other = self.g_nodes[a2].identity_class;
            let partnered = bonds.iter().rev().any(|&h| {
                let partner = self
                    .star_of_d(self.bonds[h].d_node)
                    .and_then(|star| self.star_partner_of(star, self.bonds[h].g_node));
                partner.is_some_and(|p| {
                    let c = self.g_nodes[p].identity_class;
                    c > 0 && c == other
                })
            });
            if partnered {
                not_ported(
                    "the pattern node of a pattern bond (the type 42) of DCM2_pp_distanced_checker::effectively_distanced",
                    0x37_3700,
                );
            }
        }
        false
    }

    /// `stack_pattern_nodes(g, stack)` (0x375660): the pattern node (slot 290, [`Self::bond_pattern_node`]) of each
    /// active bond of the type 42 of `g` (`store_all_active(42)`, from the top), each node one time, in the sequence
    /// of the pushes. O(b).
    fn stack_pattern_nodes(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let mut nodes = Vec::new();
        for h in self.active_stack(g, PATTERN_BOND) {
            let p = self
                .bond_pattern_node(h)
                .expect("a bond of the type 42 has a pattern node");
            if !nodes.contains(&p) {
                nodes.push(p);
            }
        }
        nodes
    }

    /// `pattern_implies_pp_distance(a1, a2)` (0x375af0, static): `true` if a pattern node of the two points gives a
    /// path of patterned points from `a1` to `a2` with equal multipliers. O(t·b⁵) for t tree nodes with b bonds.
    ///
    /// 1. P1 and P2 are `stack_pattern_nodes` ([`Self::stack_pattern_nodes`]) of `a1` and `a2`. An empty list gives
    ///    `false`. The nodes of P1 get a flag.
    /// 2. Each node P of P2 (from the top of the stack) with the flag gets its tree `DCM2_pattern_tree(P, true,
    ///    true, false, only_points)` ([`Self::pattern_tree_with`]). Each point N of the tree, in the sequence of its
    ///    list, with m1 = `mult(N, a1)`, gets [`Self::pattern_path_from`]. A path gives `true`.
    fn pattern_implies_pp_distance(&self, a1: Id<GNode>, a2: Id<GNode>) -> bool {
        let first = self.stack_pattern_nodes(a1);
        if first.is_empty() {
            return false;
        }
        let second = self.stack_pattern_nodes(a2);
        for &p in second.iter().rev() {
            if !first.contains(&p) {
                continue;
            }
            let tree = self.pattern_tree_with(p, Some(only_points));
            for node in &tree.nodes {
                let n = node.g;
                if self.geometry(n).kind != GeometryKind::POINT {
                    continue;
                }
                let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
                let Some(m1) = tree.mult(class(n), class(a1)) else {
                    continue;
                };
                if self.pattern_path_from(&tree, n, a2, m1) {
                    return true;
                }
            }
        }
        false
    }

    /// The paths of `pattern_implies_pp_distance` (0x375af0) from the point `n` of the tree `tree` to the points X with
    /// `equal_multipliers(P, m1, mult(X, a2))` (slot 367, [`Self::equal_multipliers`]). Each walk reads the stacks
    /// of `store_all_active` from the top. A distance d is "definitely not zero" with
    /// [`Self::diamond_test_definitely_non_zero_distance`]. O(b⁵).
    ///
    /// 1. A DISTANCE d of `n` to a point X.
    /// 2. Each COINCIDENT of `n` to a line L:
    ///    - A DISTANCE d of L to a line K, and a COINCIDENT of K to a point X.
    ///    - A COINCIDENT of L to a point Q (not in the identity class of `n`), a COINCIDENT of Q to a line M (not in
    ///      the class of L) perpendicular to L, a COINCIDENT of M to a point R (not in the class of Q) with
    ///      `definitely_non_zero_distance_bond_between(Q, R)`, a COINCIDENT of R to a line K (not in the class of M)
    ///      parallel to L, and a COINCIDENT of K to a point X (not in the class of R).
    ///
    /// A class test is "the class is more than 0 and the same". `parallel` and `perpendicular` compare the parallel
    /// classes (+148).
    fn pattern_path_from(&self, tree: &PatternTree, n: Id<GNode>, a2: Id<GNode>, m1: i32) -> bool {
        let p = tree.pattern;
        let kind = |g: Id<GNode>| self.geometry(g).kind;
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let same = |a: Id<GNode>, b: Id<GNode>| class(a) > 0 && class(a) == class(b);
        let ends = |g: Id<GNode>, k: ConstraintKind| -> Vec<(Id<Bond>, Id<GNode>)> {
            (self.active_stack(g, k).into_iter())
                .map(|h| (h, self.other_node(h)))
                .collect()
        };
        let reaches = |x: Id<GNode>| {
            tree.mult(class(x), class(a2))
                .is_some_and(|m2| self.equal_multipliers(p, m1, m2))
        };
        let non_zero = |h: Id<Bond>| self.diamond_test_definitely_non_zero_distance(self.bonds[h].d_node);
        let (distance, coincident) = (ConstraintKind::DISTANCE, ConstraintKind::COINCIDENT);
        if (ends(n, distance).into_iter()).any(|(h, x)| non_zero(h) && kind(x) == GeometryKind::POINT && reaches(x)) {
            return true;
        }
        for (_, l) in ends(n, coincident) {
            if kind(l) != GeometryKind::LINE {
                continue;
            }
            for (h, k) in ends(l, distance) {
                if !non_zero(h) || kind(k) != GeometryKind::LINE {
                    continue;
                }
                if (ends(k, coincident).into_iter()).any(|(_, x)| kind(x) == GeometryKind::POINT && reaches(x)) {
                    return true;
                }
            }
            for (_, q) in ends(l, coincident) {
                if kind(q) != GeometryKind::POINT || same(q, n) {
                    continue;
                }
                for (_, m) in ends(q, coincident) {
                    if kind(m) != GeometryKind::LINE || same(m, l) || !self.g_perpendicular(m, l) {
                        continue;
                    }
                    for (_, r) in ends(m, coincident) {
                        if kind(r) != GeometryKind::POINT
                            || same(r, q)
                            || self.definitely_non_zero_distance_bond_between(q, r).is_none()
                        {
                            continue;
                        }
                        for (_, k) in ends(r, coincident) {
                            if kind(k) != GeometryKind::LINE || same(k, m) || !self.g_parallel(k, l) {
                                continue;
                            }
                            let found = (ends(k, coincident).into_iter())
                                .any(|(_, x)| kind(x) == GeometryKind::POINT && !same(x, r) && reaches(x));
                            if found {
                                return true;
                            }
                        }
                    }
                }
            }
        }
        false
    }
}
