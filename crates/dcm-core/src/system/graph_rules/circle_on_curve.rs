//! `DCM2_prune_implied_circle_on_curve` (0x9f1920) with the circle path of its static
//! `prune_implied_circle_on_curve` (0x9f1720) and `implied_circle_on_line_1` (0x9e6900). The rule runs at the
//! decompiled line 1232 of `prune_overconstrained` (with the system dimension list) and through
//! `DCM2_prune_overconstrained_circle_and_ellipse_cases` (0xa41d80, line 1676, with no list).
//!
//! `implied_circle_on_line_1` finds a circle C that is tangent to a line L at a point P, and a line M through P that
//! is perpendicular to L and goes through the centre of C. One COINCIDENT of the figure is redundant. The function
//! puts it on a stack, and only the call with no list prunes it.
//!
//! Measured with `gdb` in `x2_comsol_model1` (the tenth and the eleventh `re_evaluate`): in the call of the line 1232,
//! `implied_circle_on_line_1` pushes the COINCIDENT of P and M, and `collect_constraint_loops(0)` is `true`. The
//! call through 0xa41d80 does the same, and then gives the COINCIDENT of P and M `prune(14)`. The result stays
//! `false`. Then `DCM2_prune_repeated_constraint` (0x8e72d0) and `DCM2_prune_repeated_equal_distance` (0x8e62a0)
//! run on that d node, with no change.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::branch;
use crate::construct::bond::BondData;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::model::status::NodeStatus;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::type_classes::{GComp, TcItem, TypeClass};
use crate::system::zero_tangent_triangle::touch_point;
use crate::system::{Partition, System};

/// The bit 1 (the value 2) of d +296: a d node between fixed geometries.
const D_BETWEEN_FIXED: u32 = 2;
/// The internal type 42: a star d node of a pattern star.
const PATTERN_STAR_D: i32 = 42;
/// The type bits of a set (0x4000380): the types 7, 8, 9, and 10.
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// `true` for the circle types 2 and 12.
const fn is_circle(kind: GeometryKind) -> bool {
    matches!(kind.0, 2 | 12)
}

/// `DCM2_st_circle_on_curve_case_2(a1, a2)` (0xa87d80): `true` if the two bonds touch the circle that moves at
/// opposite sides. The two bonds are two TANGENT bonds of one circle (the geometry that moves) to two lines. O(1).
///
/// 1. h1 and h2 are the touch points of `a1` and of `a2` ([`touch_point`]: the help point, or the near point of
///    `DCM2_gm_near_point`), in this sequence.
/// 2. c is the centre of the geometry that moves of `a1` (slot 53 with `true`).
/// 3. The result is `normalise(h1 − c) · normalise(h2 − c) ≤ −A` (`comisd` with `setnb`, thus a NaN gives `false`),
///    with A the angular resolution (the globals seed +16 → +96).
///
/// # Panics
///
/// For the panics of [`touch_point`].
pub(crate) fn st_circle_on_curve_case_2(a1: &BondData, a2: &BondData) -> bool {
    let h1 = touch_point(a1);
    let h2 = touch_point(a2);
    let c = a1.moving().value(a1.view());
    let n2 = (h2 - c).normalised();
    let n1 = (h1 - c).normalised();
    n1.dot(n2) <= -a1.globals.angular
}

/// The two stacks of `DCM2_prune_implied_circle_on_curve` (0x9f1920), in the order of the pushes.
#[derive(Debug, Default)]
struct OnCurveStacks {
    /// The stack v59 (the third argument of 0x9f1720): the d nodes to prune
    prune: Vec<Id<DNode>>,
    /// The stack v62 (the fourth argument): the d nodes for `DCM2_prune_repeated_constraint`
    repeated: Vec<Id<DNode>>,
}

/// The four bonds of one figure of `implied_circle_on_line_1` (0x9e6900).
#[derive(Clone, Copy, Debug)]
struct CircleOnLine {
    /// v91: the COINCIDENT bond of the circle C to the point P
    circle_point: Id<Bond>,
    /// v89: the COINCIDENT bond of P to a node in the identity class of the line L
    point_line: Id<Bond>,
    /// v87: the COINCIDENT bond of P to the line M
    point_m: Id<Bond>,
    /// v85: the COINCIDENT bond of M to a node concentric with C
    m_centre: Id<Bond>,
}

impl<F: Application> System<F> {
    /// The part of `DCM2_prune_overconstrained_circle_and_ellipse_cases(unknown_list, global data)` (0xa41d80) that
    /// changes the graph in the recorded scenarios. The result is the result of the rule. O(n · b⁴) for n nodes and
    /// b bonds of a node.
    ///
    /// 1. With a circle count (global data +12) of 0 and an ellipse count (+16) of 0, the result is `false`.
    /// 2. `prune_circle_case_0`, `_1`, and `_2` (with the counts +12, +44, and +80), then
    ///    `DCM2_prune_circle_case2a::process` (0xa41e18), and a walk that sets and clears the flags of the circles.
    /// 3. `DCM2_prune_implied_circle_on_curve(unknown_list, null)` (0xa41f55, [`Self::prune_implied_circle_on_curve`]).
    /// 4. With an EQUAL_RADIUS count (+56) or an EQUAL_DISTANCE count (+60) more than 0, the line walk with
    ///    `prune_circle_case_9` (the module `circle_case_9`, [`Self::circle_case_9_walk`]). The caller reads the
    ///    counts after `prune_circle_case_8` of each circle, which runs first with an EQUAL_RADIUS count more than 0.
    /// 5. The other cases of the circles (`prune_circle_cases`, `prune_circle_case_6` to `_29`,
    ///    `DCM2_prune_circle_case29::process`, and `DCM2_imply_prune_circle_tan_from_rigid_dist`), with the inline
    ///    case of `LABEL_106` in the walk of the circles (the module `circle_star_tangents`,
    ///    [`Self::circle_walk_cases`]). The circle stack of the walks comes before the step 3.
    /// 6. With an ellipse count more than 0, the ellipse cases (the module `ellipse_cases`,
    ///    [`Self::prune_ellipse_cases`]).
    ///
    /// Not ported: the cases of the steps 2 and 5 other than the inline case of `LABEL_106`, the walk of the TANGENT
    /// bonds of the circles before step 4 (decompiled lines 547 to 705), and `prune_circle_case_8`. The weight table
    /// of the module `prune_rules` gives no hit of the graph functions in them in the recorded scenarios, thus they
    /// stay skipped (the rule body policy of task B.5). Measured with `gdb` in the COMSOL model 14899:
    /// `prune_circle_case_8` runs and does not prune.
    ///
    /// # Panics
    ///
    /// For the panics of the ellipse cases.
    pub(crate) fn prune_overconstrained_circle_cases(&mut self, p: Id<Partition>) -> bool {
        let data = self.partitions[p].global_data;
        if data.circles == 0 && data.ellipses == 0 {
            return false;
        }
        let circles = self.circle_case_stack(p);
        let mut result = self.prune_implied_circle_on_curve(p, false);
        let counts = self.partitions[p].global_data;
        if counts.equal_radii > 0 || counts.equal_distances > 0 {
            result |= self.circle_case_9_walk(p);
        }
        result |= self.circle_walk_cases(p, &circles);
        if data.ellipses > 0 {
            return self.prune_ellipse_cases(p, result);
        }
        result
    }

    /// `DCM2_prune_implied_circle_on_curve(unknown_list, D)` (0x9f1920) with D the system dimension list
    /// (`with_list`) or null. O(n · b⁴) for n nodes and b bonds of a node.
    ///
    /// 1. The walk of `unknown_list` from the head, with `set_flag_on_identicals` ([`Self::flag_active_identicals`]):
    ///    each node with no flag gets 0x9f1720 ([`Self::implied_circle_on_curve_of`]). The result is the OR of the
    ///    results.
    /// 2. With no D: the stack of the prunes, from the top. Each d node with an active first bond gets slot 58
    ///    (`prune`, the status 14), then `DCM2_prune_repeated_constraint(d, stack, true)` (0x8e72d0) and
    ///    `DCM2_prune_repeated_equal_distance(d, stack)` (0x8e62a0) with the second stack
    ///    ([`Self::prune_repeated_constraint_of_stack`] with the self symmetry byte `true`, and
    ///    [`Self::prune_repeated_equal_distance_of_used`]). The first function returns at once for an EQUAL_DISTANCE
    ///    (the type 13), and calls `prune_symmetric` (0x8e6530) and `prune_all_pinned` (0x84e980) for the two ends of
    ///    `d`. The second calls `prune_equal_distance` (0x8e5dc0) for the two ends.
    /// 3. With D: the walk of the circles of lines 162 to 397 (the decompiled text), which can make a COINCIDENT in
    ///    D.
    ///
    /// Not ported: the step 3. It gives no hit of the graph functions in the recorded scenarios (the weight table of
    /// the module `prune_rules`), thus it stays skipped (the rule body policy of task B.5).
    ///
    /// # Panics
    ///
    /// For a node with the set type bits (0x4000380: the types 7, 8, 9, and 10) and no member list of an application
    /// set, in a partition with a circle (global data +12): the walk of its children (slot 26) is not ported (task
    /// B.5). The ported path acts only on a circle. The members of an application set get the walk.
    pub(crate) fn prune_implied_circle_on_curve(&mut self, p: Id<Partition>, with_list: bool) -> bool {
        let q = &self.partitions[p];
        let list = with_list.then_some(q.system_dimensions);
        let circles = q.global_data.circles > 0;
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, q.unknown);
        let mut stacks = OnCurveStacks::default();
        let mut flagged = HashSet::new();
        let mut result = false;
        for g in nodes {
            if flagged.contains(&g) {
                continue;
            }
            result |= self.implied_circle_on_curve_of(p, g, list, &mut stacks);
            self.flag_active_identicals(g, &mut flagged);
            // The test of the original is the type bits 0x4000380 (+28): the types 7, 8, 9 (the bit 26), and 10 (the
            // bit 9). A relative transform (the type 26) has none of these bits. Each member of the list of slot 26
            // (`glist`), from the head, gets 0x9f1720 with no flag test.
            if self.geometry(g).type_bit & SET_TYPE_BITS != 0 {
                if self.g_nodes[g].app_set.is_some() {
                    for m in self.set_members(g) {
                        result |= self.implied_circle_on_curve_of(p, m, list, &mut stacks);
                    }
                } else {
                    assert!(
                        !circles,
                        "the walk of the children of a set with no member list in DCM2_prune_implied_circle_on_curve \
                         (0x9f1920) comes with task B.5"
                    );
                }
            }
        }
        if list.is_none() {
            while let Some(d) = stacks.prune.pop() {
                if self.bonds[self.d_nodes[d].bonds[0]].passive {
                    continue;
                }
                self.prune_without_t_nodes(d, NodeStatus::Pruned);
                let repeated = stacks.repeated.clone();
                self.prune_repeated_constraint_of_stack(d, &repeated, true);
                self.prune_repeated_equal_distance_of_used(d, &repeated);
            }
        }
        if let Some(list) = list {
            result |= self.circle_on_curve_coincidents(p, list);
        }
        result
    }

    /// The second walk of `DCM2_prune_implied_circle_on_curve(unknown_list, list)` (0x9f1920) with a list: the
    /// COINCIDENT of a point Q and a line N that is perpendicular to a tangent line L of a circle, through a point P on
    /// L. The result is `true` after a make. O(n·t²·c²·b) in the circles, their TANGENT and COINCIDENT bonds, and the
    /// COINCIDENT bonds of P.
    ///
    /// The walk of the unknown list from its head takes each circle (the types 2 and 12) with no flag. The circle and
    /// its identicals get a new flag (`set_flag_on_identicals`). T is the stack of `store_all_active(TANGENT)` of the
    /// circle and K the stack of `store_all_active(COINCIDENT)`, both read from the top. With one T bond or more and
    /// two K bonds or more:
    ///
    /// 1. For each bond of T to a line L, and each bond of K to a point P that is `coincident_to` L:
    /// 2. For each bond of T to a line M parallel to L (`DCM2_g_node::parallel`) and not in the identity class of L:
    ///    each bond of K to a point Q that is not in the identity class of P and that is `coincident_to` M. For each
    ///    active COINCIDENT bond of P (`store_all_active(6)`, from the top) to a line N perpendicular to L
    ///    (`DCM2_g_node::perpendicular`) with Q not `coincident_to` N: `make_constraint(Q, COINCIDENT, N, list, null,
    ///    null, NOT_SPECIFIED, false, true)` (0x5f12d0, [`Self::make_triangle_constraint`]).
    /// 3. A last line M of step 2 that is not parallel (or in the class of L) ends the walk of the points P of this L
    ///    (the `break` of 0x9f1df8, read in the decompiled text). The walk goes on with the next L.
    ///
    /// The stacks T and K do not change with the makes. The flags of the circles go at the end.
    ///
    /// Measured with `gdb` in the `matrix` session of the seed 3142 (task C.1oc): the walk makes the COINCIDENT of
    /// two internal points of NORMAL supports and the lines 17 and 20. Then `DCM2_prune_circle_normals_2` makes the
    /// IDENTICAL of the lines 17 and 20.
    ///
    /// # Panics
    ///
    /// As [`Self::make_triangle_constraint`].
    fn circle_on_curve_coincidents(&mut self, p: Id<Partition>, list: Id<NodeList<DNode>>) -> bool {
        let unknown = self.partitions[p].unknown;
        let Some(mut g) = self.g_lists[unknown].head() else {
            return false;
        };
        let mut flagged = HashSet::new();
        let mut result = false;
        loop {
            if is_circle(self.geometry(g).kind) && !flagged.contains(&g) {
                self.flag_active_identicals(g, &mut flagged);
                result |= self.circle_on_curve_coincidents_of(g, list);
            }
            let head = self.g_lists[unknown].head();
            match self.g_nodes[g].links.next() {
                Some(next) if Some(next) != head => g = next,
                _ => return result,
            }
        }
    }

    /// The steps 1 thru 3 of [`Self::circle_on_curve_coincidents`] for the circle `c`. The result is `true` after a
    /// make. O(t²·c²·b).
    fn circle_on_curve_coincidents_of(&mut self, c: Id<GNode>, list: Id<NodeList<DNode>>) -> bool {
        let tangents = self.active_stack(c, ConstraintKind::TANGENT);
        if tangents.is_empty() {
            return false;
        }
        let coincidents = self.active_stack(c, ConstraintKind::COINCIDENT);
        if coincidents.len() <= 1 {
            return false;
        }
        let kind = |s: &Self, g: Id<GNode>| s.geometry(g).kind;
        let class = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        let same = |s: &Self, a: Id<GNode>, b: Id<GNode>| class(s, a) > 0 && class(s, a) == class(s, b);
        let mut made = false;
        for &ht in &tangents {
            let l = self.other_node(ht);
            if kind(self, l) != GeometryKind::LINE {
                continue;
            }
            for &hp in &coincidents {
                let point = self.other_node(hp);
                if kind(self, point) != GeometryKind::POINT || !self.coincident_to(point, l) {
                    continue;
                }
                let mut last_parallel = false;
                for &hm in &tangents {
                    let m = self.other_node(hm);
                    last_parallel = kind(self, m) == GeometryKind::LINE && self.g_parallel(l, m) && !same(self, l, m);
                    if !last_parallel {
                        continue;
                    }
                    for &hq in &coincidents {
                        let q = self.other_node(hq);
                        if kind(self, q) != GeometryKind::POINT || same(self, q, point) || !self.coincident_to(q, m) {
                            continue;
                        }
                        for hn in self.active_stack(point, ConstraintKind::COINCIDENT) {
                            let n = self.other_node(hn);
                            if kind(self, n) == GeometryKind::LINE
                                && self.perpendicular(n, l)
                                && !self.coincident_to(q, n)
                            {
                                self.make_triangle_constraint(q, n, ConstraintKind::COINCIDENT, list);
                                made = true;
                            }
                        }
                    }
                }
                if !last_parallel {
                    break;
                }
            }
        }
        made
    }

    /// The static `prune_implied_circle_on_curve(g, D, stack, stack)` (0x9f1720) of `g`. O(b⁴) in the bonds of the
    /// nodes of the walks.
    ///
    /// For a circle, the function calls eight functions in this sequence, and the result is the OR of their results
    /// (read in the disassembly: each path calls all eight functions): `implied_circle_on_curve` (0x9e7830),
    /// `imply_tan_circles_from_conc_and_rigid_radii` (0x9e5e30), and `implied_circle_on_line_1` to `_6` (0x9e6900,
    /// 0x9db440, 0x9f0fd0, 0x9dbb10, 0x9dfc40, and 0x9de920). An ellipse gets `implied_circle_on_curve`, and a line
    /// gets `implied_circle_on_curve_2` or `tc_implied_circle_on_curve_2`.
    ///
    /// A line gets `tc_implied_circle_on_curve_2` ([`Self::tc_implied_circle_on_curve_2`]) of its line class (slot
    /// 334 with 1025) if the manager globals byte +16 is set, option 1038100 is on, or option 10510 is more than 0
    /// ([`Self::use_type_classes`]). Else it gets `implied_circle_on_curve_2` ([`Self::implied_circle_on_curve_2`]).
    ///
    /// Not ported: the functions of a circle other than `implied_circle_on_line_1` ([`Self::implied_circle_on_line_1`]),
    /// and `implied_circle_on_curve` of an ellipse. They give no hit of the graph functions in the recorded scenarios,
    /// thus they stay skipped (the rule body policy of task B.5).
    fn implied_circle_on_curve_of(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        list: Option<Id<NodeList<DNode>>>,
        stacks: &mut OnCurveStacks,
    ) -> bool {
        let kind = self.geometry(g).kind;
        if is_circle(kind) {
            return self.implied_circle_on_line_1(p, g, list, stacks);
        }
        if kind != GeometryKind::LINE {
            return false;
        }
        if self.use_type_classes() {
            let tt = self.active_tt(p);
            // With the type classes in use, the make of the classes gives each line a line class. A system that did not
            // make its classes (the unit tests of the rules) has no class, and the rule has nothing to read.
            let Some(class) = self.type_classes.type_class(g, GComp::LINE, tt) else {
                return false;
            };
            self.tc_implied_circle_on_curve_2(p, class, list)
        } else {
            self.implied_circle_on_curve_2(g, list)
        }
    }

    /// The circle at the other end of the bond item `t` of a class, if the item is active (+52 is 0), its d node is
    /// a TANGENT, and the g node of the partner item (+80 → +64 → +8 → +24) is a circle (the types 2 and 12), for
    /// the walks of [`Self::tc_implied_circle_on_curve_2`]. O(1).
    fn tangent_item_circle(&self, t: Id<TcItem>) -> Option<Id<GNode>> {
        let g = self.tangent_item_partner(t)?;
        is_circle(self.geometry(g).kind).then_some(g)
    }

    /// The g node of the partner item of the bond item `t`, if the item is active and its d node is a TANGENT. O(1).
    fn tangent_item_partner(&self, t: Id<TcItem>) -> Option<Id<GNode>> {
        let item = &self.type_classes.items[t];
        if item.passive || self.d_nodes[self.bonds[item.bond].d_node].kind != ConstraintKind::TANGENT {
            return None;
        }
        let partner = item
            .partner
            .expect("a bond item of a type class has a partner item (+80)");
        Some(self.bonds[self.type_classes.items[partner].bond].g_node)
    }

    /// The bond (+64) of the partner item (+80) of the bond item `t`. O(1).
    fn partner_item_bond(&self, t: Id<TcItem>) -> Id<Bond> {
        let partner = self.type_classes.items[t]
            .partner
            .expect("a bond item of a type class has a partner item (+80)");
        self.type_classes.items[partner].bond
    }

    /// `DCM2_st_circle_on_curve_case_2` ([`st_circle_on_curve_case_2`]) of the bond data of `h1` and of `h2`
    /// (`DCM2_collect_bond_data`, 0x61e030: slot 326 with no value), `h1` first. O(1).
    pub(super) fn circle_on_curve_case_2(&self, h1: Id<Bond>, h2: Id<Bond>) -> bool {
        let b1 = self.load_into_bond(h1, false).0;
        let b2 = self.load_into_bond(h2, false).0;
        st_circle_on_curve_case_2(&b1, &b2)
    }

    /// `tc_implied_circle_on_curve_2(L, D)` (0x9dbda0, static) of the line class `l`. The result is `true` if the
    /// rule made a PARALLEL (with D) or if a prune of the rule gave `true` (with no D). O(b⁴) in the bond items of the
    /// classes of the walks.
    ///
    /// The figure: two circles C4 and C9 are tangent to the lines of `l`, C9 is also tangent to a parallel line N at
    /// the opposite side, and the centres of C4 and C9 have a common line V. Two more circles C15 and C49 are tangent
    /// to the lines of `l`, C49 is tangent to a parallel line at the opposite side, and the centres of C15 and C49
    /// have a common line W parallel to V. The walks read the bond items of the classes from the head, and "active"
    /// is +52 of the item:
    ///
    /// 1. Each active TANGENT item of `l` to a circle C4, with its circle class A (514) and its centre class P (512).
    /// 2. Each active TANGENT item after it to a circle C9 whose circle class B and centre class Q are not A and P.
    /// 3. Each active TANGENT item of B to a line N whose direction class is the direction class of `l`, with an
    ///    active TANGENT item of the class of C4 to the line class of N (`constrained(TANGENT, N, true)`). The bond
    ///    data of the bond of C9 to `l` and of the item must give [`st_circle_on_curve_case_2`]. The first such item
    ///    gives step 4, and the walk goes to the next item of step 2 after it.
    /// 4. Slot 48 of P (`one_mutual_coincident(Q, 1025)`) must give the common line class V. Then each pair of
    ///    consecutive items (i, i + 1) after the item of step 1: i is an active TANGENT item to a circle C15 whose
    ///    circle class is not A or B, and i + 1 an active TANGENT item to a circle C49 whose circle class is not A,
    ///    B, or the class of C15, with a centre class that is not the centre class of C15.
    /// 5. Each active TANGENT item of the class of C49 to a line M whose class is not `l` or the class of N, with
    ///    the direction class of `l` and an active TANGENT item of the class of C15 to the class of M. The bond data
    ///    of the bond of C49 to `l` and of the item must give [`st_circle_on_curve_case_2`]. Slot 48 of the centre
    ///    class of C15 with the centre class of C49 must give a line class W with the direction class of V. The first
    ///    such item ends the walk of step 5:
    ///    - With D: if the direction class of V is not the direction class of `l` and slot 36 of the two direction
    ///      classes (`can_be_merged`) is `true`, `make_constraint(first member of V, first member of `l`, PARALLEL,
    ///      D, null, true, null, true, NOT_SPECIFIED, 3, false)` (0x5f0ff0) and the loop
    ///      "implied_circle_on_curve_2(imply)".
    ///    - With no D: slot 58 (`prune`, the status 14) of the d node of the item.
    ///
    /// # Panics
    ///
    /// With D and `collect_constraint_loops(0)`, for a make: the loop "implied_circle_on_curve_2(imply)" has no port.
    /// For the errors of `can_be_merged`.
    fn tc_implied_circle_on_curve_2(
        &mut self,
        p: Id<Partition>,
        l: Id<TypeClass>,
        list: Option<Id<NodeList<DNode>>>,
    ) -> bool {
        let tt = self.type_classes.class(l).tt;
        let class_of = |s: &Self, g: Id<GNode>, comp: GComp| s.type_classes.type_class(g, comp, tt);
        let items_of =
            |s: &Self, c: Option<Id<TypeClass>>| c.map_or_else(Vec::new, |c| s.type_classes.class(c).items.clone());
        let items = items_of(self, Some(l));
        let direction_l = self.direction_class_of(l);
        let mut result = false;
        for (i3, &v3) in items.iter().enumerate() {
            let Some(c4) = self.tangent_item_circle(v3) else {
                continue;
            };
            let (a, pos4) = (class_of(self, c4, GComp::CIRCLE), class_of(self, c4, GComp::POSITION));
            for &v7 in &items[i3 + 1..] {
                let Some(c9) = self.tangent_item_circle(v7) else {
                    continue;
                };
                let b = class_of(self, c9, GComp::CIRCLE);
                if a == b {
                    continue;
                }
                let pos9 = class_of(self, c9, GComp::POSITION);
                if pos4 == pos9 {
                    continue;
                }
                let own4 = self.node_type_class(c4);
                let mut found = None;
                for v11 in items_of(self, b) {
                    let Some(n) = self.tangent_item_partner(v11) else {
                        continue;
                    };
                    if self.geometry(n).kind != GeometryKind::LINE {
                        continue;
                    }
                    let Some(class_n) = class_of(self, n, GComp::LINE) else {
                        continue;
                    };
                    if self.direction_class_of(class_n) != direction_l
                        || own4
                            .is_none_or(|own| self.constrained_active(own, ConstraintKind::TANGENT, class_n).is_none())
                    {
                        continue;
                    }
                    if self.circle_on_curve_case_2(self.partner_item_bond(v7), self.type_classes.items[v11].bond) {
                        found = Some(class_n);
                        break;
                    }
                }
                let Some(class_n) = found else {
                    continue;
                };
                let (Some(pos4), Some(pos9)) = (pos4, pos9) else {
                    continue;
                };
                let Some(v) = self.one_mutual_line(pos4, pos9) else {
                    continue;
                };
                let classes = [a, b];
                result |= self.tc_circle_on_curve_pairs(p, l, class_n, v, classes, &items[i3 + 1..], list);
            }
        }
        result
    }

    /// Slot 48 of the pos class `a` (`DCM2_pos_type_class::one_mutual_coincident(b, 1025, &c, null, null)`,
    /// 0xb309b0): the line class c of the top entry of slot 47 with the active items only
    /// ([`Self::mutual_coincident_classes`]). O(b) in the items of the two classes.
    fn one_mutual_line(&self, a: Id<TypeClass>, b: Id<TypeClass>) -> Option<Id<TypeClass>> {
        self.mutual_coincident_classes(a, b, GComp::LINE, true)
            .first()
            .map(|entry| entry.class)
    }

    /// The step 4 and the step 5 of [`Self::tc_implied_circle_on_curve_2`] for the line class `l`, the class of N
    /// `class_n`, the common line class V of the centres of C4 and C9 `v`, the circle classes A and B `classes`, and
    /// the items after the item of step 1 `after`. The result is `true` for a make or a prune that gave `true`.
    #[allow(clippy::too_many_arguments)]
    fn tc_circle_on_curve_pairs(
        &mut self,
        p: Id<Partition>,
        l: Id<TypeClass>,
        class_n: Id<TypeClass>,
        v: Id<TypeClass>,
        classes: [Option<Id<TypeClass>>; 2],
        after: &[Id<TcItem>],
        list: Option<Id<NodeList<DNode>>>,
    ) -> bool {
        let tt = self.type_classes.class(l).tt;
        let class_of = |s: &Self, g: Id<GNode>, comp: GComp| s.type_classes.type_class(g, comp, tt);
        let direction_l = self.direction_class_of(l);
        let [a, b] = classes;
        let mut result = false;
        for (i, &v14) in after.iter().enumerate() {
            let Some(c15) = self.tangent_item_circle(v14) else {
                continue;
            };
            let class15 = class_of(self, c15, GComp::CIRCLE);
            if class15 == a || class15 == b {
                continue;
            }
            let pos15 = class15.and_then(|c| self.sub_class_of(c, GComp::POSITION));
            let Some(&v37) = after.get(i + 1) else {
                break;
            };
            let Some(c49) = self.tangent_item_circle(v37) else {
                continue;
            };
            let class49 = class_of(self, c49, GComp::CIRCLE);
            let pos49 = class49.and_then(|c| self.sub_class_of(c, GComp::POSITION));
            if class49 == b || class49 == a || class49 == class15 || pos49 == pos15 {
                continue;
            }
            let Some(own49) = self.node_type_class(c49) else {
                continue;
            };
            let own15 = self.node_type_class(c15);
            for v44 in self.type_classes.class(own49).items.clone() {
                let Some(m) = self.tangent_item_partner(v44) else {
                    continue;
                };
                let Some(class_m) = self.node_type_class(m) else {
                    continue;
                };
                if class_m == l || class_m == class_n || self.geometry(m).kind != GeometryKind::LINE {
                    continue;
                }
                if self.direction_class_of(class_m) != direction_l
                    || own15.is_none_or(|own| self.constrained_active(own, ConstraintKind::TANGENT, class_m).is_none())
                {
                    continue;
                }
                let bond44 = self.type_classes.items[v44].bond;
                if !self.circle_on_curve_case_2(self.partner_item_bond(v37), bond44) {
                    continue;
                }
                let w = match (pos15, pos49) {
                    (Some(x), Some(y)) => self.one_mutual_line(x, y),
                    _ => None,
                };
                let Some(w) = w else {
                    break;
                };
                let direction_v = self.direction_class_of(v);
                if direction_v != self.direction_class_of(w) {
                    break;
                }
                if let Some(list) = list {
                    if direction_v == direction_l {
                        break;
                    }
                    let (Some(dv), Some(dl)) = (direction_v, direction_l) else {
                        break;
                    };
                    let merged = self
                        .can_be_merged(dv, dl)
                        .unwrap_or_else(|e| panic!("can_be_merged in tc_implied_circle_on_curve_2 (0x9dbda0): {e}"));
                    if merged {
                        let first = |s: &Self, c: Id<TypeClass>| {
                            *s.type_classes
                                .class(c)
                                .members
                                .first()
                                .expect("a class has a first member (+80 → +56)")
                        };
                        let (g1, g2) = (first(self, v), first(self, l));
                        assert!(
                            !self.collect_constraint_loops(p, 0),
                            "the loop \"implied_circle_on_curve_2(imply)\" of tc_implied_circle_on_curve_2 (0x9dbda0) \
                             comes with task B.5"
                        );
                        let made = self.make_unpruned_constraint(g1, g2, ConstraintKind::PARALLEL, list);
                        self.update_type_classes_of_new_d(p, made);
                        self.prune_new_identity(g1, g2, made);
                        result = true;
                    }
                } else {
                    let d = self.bonds[bond44].d_node;
                    result |= self.prune_without_t_nodes(d, NodeStatus::Pruned);
                }
                break;
            }
        }
        result
    }

    /// `implied_circle_on_curve_2(L, D)` (0x9dc5f0, static) of the line `line`, with no type classes. The result is
    /// `true` if the rule made a PARALLEL (with D) or if a prune of the rule gave `true` (with no D). O(b⁴) in the
    /// bonds of the nodes of the walks.
    ///
    /// The stack S of the active TANGENT bonds of L (`store_all_active(7)`) must have more than three bonds. Each walk
    /// reads its stack from the top. Then:
    ///
    /// 1. Each bond i of S to a circle C6 with a concentric point P6 (`concentric_point(false)`).
    /// 2. Each bond j after i to a circle C40 that is not concentric with C6, with a concentric point P40, and a line
    ///    V through P6 and P40 (`line_through_points(true)`). With D, V must not be parallel to L.
    /// 3. Each active TANGENT bond k of C6 to a line N whose identity class is not the class of L (0 or less, or
    ///    different), with N parallel to L and tangent to C40 (`tangent_to`). The bond data of the pair of i and of
    ///    k must give [`st_circle_on_curve_case_2`].
    /// 4. Then each bond x of S from j to a circle C31 that is not concentric with C6 or C40, with a concentric point
    ///    P31, and each bond y of S after x to a circle C30 that is not concentric with C6, C40, or C31, with a
    ///    concentric point P30 and a line W through P31 and P30 that is parallel to V.
    /// 5. Each active TANGENT bond z of C31 to a line M (identity class 0 or less, or not the class of L or of N),
    ///    parallel to L, with an active TANGENT bond t of M to C30 (`tangent_to(M, C30, &t)`). The bond data of the
    ///    pair of x and of z must give [`st_circle_on_curve_case_2`]. Then with D: if
    ///    `allowed_implication(L, V)`, `make_constraint(L, PARALLEL, V, D, null, null, NOT_SPECIFIED, false, true)`
    ///    (0x6003f0). With no D: slot 58 (`prune`, the status 14) of the d node of t.
    fn implied_circle_on_curve_2(&mut self, line: Id<GNode>, list: Option<Id<NodeList<DNode>>>) -> bool {
        let stack = self.active_stack(line, ConstraintKind::TANGENT);
        let n = stack.len();
        if n <= 3 {
            return false;
        }
        let circle_at = |s: &Self, h: Id<Bond>| {
            let g = s.other_node(h);
            is_circle(s.geometry(g).kind).then_some(g)
        };
        let class_line = self.g_nodes[line].identity_class;
        let mut result = false;
        for i in 0..n {
            let h5 = stack[i];
            let Some(c6) = circle_at(self, h5) else {
                continue;
            };
            let Some(p6) = self.concentric_point(c6, false) else {
                continue;
            };
            for j in i + 1..n {
                let Some(c40) = circle_at(self, stack[j]) else {
                    continue;
                };
                if self.concentric(c40, c6) {
                    continue;
                }
                let Some(p40) = self.concentric_point(c40, false) else {
                    continue;
                };
                let Some(v) = self.line_through_points(p6, p40) else {
                    continue;
                };
                if list.is_some() && self.g_parallel(v, line) {
                    continue;
                }
                for k in self.active_stack(c6, ConstraintKind::TANGENT) {
                    let n_line = self.other_node(k);
                    if self.geometry(n_line).kind != GeometryKind::LINE {
                        continue;
                    }
                    let class_n = self.g_nodes[n_line].identity_class;
                    if class_n > 0 && class_n == class_line {
                        continue;
                    }
                    if !self.g_parallel(n_line, line) || !self.tangent_to(n_line, c40) {
                        continue;
                    }
                    let pair5 = self.bond_pair(h5);
                    if !self.circle_on_curve_case_2(pair5, k) {
                        continue;
                    }
                    let figure = [c6, c40, v, n_line];
                    result |= self.circle_on_curve_2_far_pairs(line, figure, &stack, i + 1, list);
                }
            }
        }
        result
    }

    /// The steps 4 and 5 of [`Self::implied_circle_on_curve_2`] for L `line`, the nodes C6, C40, V, and N `figure`,
    /// the stack S `stack`, and the index of the bond after i `from`. The result is `true` for a make or a prune that
    /// gave `true`.
    fn circle_on_curve_2_far_pairs(
        &mut self,
        line: Id<GNode>,
        figure: [Id<GNode>; 4],
        stack: &[Id<Bond>],
        from: usize,
        list: Option<Id<NodeList<DNode>>>,
    ) -> bool {
        let [c6, c40, v, n_line] = figure;
        let circle_at = |s: &Self, h: Id<Bond>| {
            let g = s.other_node(h);
            is_circle(s.geometry(g).kind).then_some(g)
        };
        let (class_line, class_n) = (self.g_nodes[line].identity_class, self.g_nodes[n_line].identity_class);
        let mut result = false;
        for x in from..stack.len() {
            let h27 = stack[x];
            let Some(c31) = circle_at(self, h27) else {
                continue;
            };
            if self.concentric(c31, c6) || self.concentric(c31, c40) {
                continue;
            }
            let Some(p31) = self.concentric_point(c31, false) else {
                continue;
            };
            for &hy in &stack[x + 1..] {
                let Some(c30) = circle_at(self, hy) else {
                    continue;
                };
                if self.concentric(c30, c6) || self.concentric(c30, c40) || self.concentric(c30, c31) {
                    continue;
                }
                let Some(p30) = self.concentric_point(c30, false) else {
                    continue;
                };
                let Some(w) = self.line_through_points(p31, p30) else {
                    continue;
                };
                if !self.g_parallel(w, v) {
                    continue;
                }
                for z in self.active_stack(c31, ConstraintKind::TANGENT) {
                    let m = self.other_node(z);
                    if self.geometry(m).kind != GeometryKind::LINE {
                        continue;
                    }
                    let class_m = self.g_nodes[m].identity_class;
                    if (class_m > 0 && (class_m == class_line || class_m == class_n)) || !self.g_parallel(m, line) {
                        continue;
                    }
                    let Some(t) = self.tangent_bond_to(m, c30) else {
                        continue;
                    };
                    if !self.circle_on_curve_case_2(self.bond_pair(h27), z) {
                        continue;
                    }
                    if let Some(list) = list {
                        if !self.allowed_implication(line, v) {
                            continue;
                        }
                        self.make_aligned_constraint(line, v, ConstraintKind::PARALLEL, list, 0);
                        result = true;
                    } else if self.prune_without_t_nodes(self.bonds[t].d_node, NodeStatus::Pruned) {
                        result = true;
                    }
                }
            }
        }
        result
    }

    /// `implied_circle_on_line_1(C, D, prune stack, repeated stack)` (0x9e6900, static) of the circle `c`. The
    /// result is `false` in each path of the port. O(b⁴) in the bonds of the nodes of the walks.
    ///
    /// The stacks of `store_all_bonds` and `store_all_active` are read from the top (the last push first).
    ///
    /// 1. Each TANGENT bond of C (`store_all_bonds(7)`, also a passive bond) to a line L.
    /// 2. Each active COINCIDENT bond of C to a point P that is not concentric with C (+152).
    /// 3. Each active COINCIDENT bond of P to a node in the identity class of L (P is on L).
    /// 4. Then each active COINCIDENT bond of P to a line M that is perpendicular to L (+148). The first active
    ///    COINCIDENT of M to a node that is concentric with C gives the pushes of [`Self::push_circle_on_line`], and
    ///    the walk goes to the next bond of the step 3. With no such COINCIDENT and with D, the original can make a
    ///    COINCIDENT (`LABEL_49`, [`Self::circle_on_line_make`]).
    fn implied_circle_on_line_1(
        &mut self,
        p: Id<Partition>,
        c: Id<GNode>,
        list: Option<Id<NodeList<DNode>>>,
        stacks: &mut OnCurveStacks,
    ) -> bool {
        let mut tangents = Vec::new();
        self.store_all_bonds_of_kind(c, ConstraintKind::TANGENT, None, &mut tangents);
        let class_of = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        for &tangent in tangents.iter().rev() {
            let line = self.other_node(tangent);
            if self.geometry(line).kind != GeometryKind::LINE {
                continue;
            }
            for circle_point in self.active_stack(c, ConstraintKind::COINCIDENT) {
                let point = self.other_node(circle_point);
                if self.geometry(point).kind != GeometryKind::POINT || self.concentric(point, c) {
                    continue;
                }
                let bonds = self.active_stack(point, ConstraintKind::COINCIDENT);
                for &point_line in &bonds {
                    let class = class_of(self, self.other_node(point_line));
                    if class <= 0 || class != class_of(self, line) {
                        continue;
                    }
                    for &point_m in &bonds {
                        let m = self.other_node(point_m);
                        if self.geometry(m).kind != GeometryKind::LINE || !self.perpendicular(m, line) {
                            continue;
                        }
                        let m_centre = self
                            .active_stack(m, ConstraintKind::COINCIDENT)
                            .into_iter()
                            .find(|&h| self.concentric(self.other_node(h), c));
                        let Some(m_centre) = m_centre else {
                            let Some(list) = list else {
                                continue;
                            };
                            let bonds = [tangent, circle_point, point_line, point_m];
                            if self.circle_on_line_make(p, c, [line, point, m], bonds, list) {
                                return true;
                            }
                            continue;
                        };
                        let figure = CircleOnLine {
                            circle_point,
                            point_line,
                            point_m,
                            m_centre,
                        };
                        self.push_circle_on_line(point, line, figure, stacks);
                        if self.collect_constraint_loops(p, 0) {
                            let members = self.circle_on_line_loop(tangent, figure);
                            self.partitions[p].plan.circle_on_line_loops.push(members);
                        }
                        break;
                    }
                }
            }
        }
        false
    }

    /// The path `LABEL_49` of `implied_circle_on_line_1` (0x9e6900, decompiled lines 493 to 564) with D, for the
    /// circle `c`, the tangent line L, the point P, and the line M through P perpendicular to L with no COINCIDENT
    /// to a node concentric with C. The result is `true` if the function makes the COINCIDENT, and then the rule
    /// returns `true`. O(b) in the bonds of the nodes.
    ///
    /// 1. `DCM2_g_node::a_concentric_point(C, D, false, null)` (0x5ffdc0, [`Self::a_concentric_point`]): the
    ///    concentric point Q of C (`concentric_point(false)`), or a new point with its CONCENTRIC at the head of D. The
    ///    new point stays in the graph also if the tests that follow give no make.
    /// 2. If Q is concentric to C and `allowed_implication(Q, M)` is `true`: with no `ig_normal_line` at M +336 (slot
    ///    4 of the object, only for the line T of a NORMAL) and with C not tangent to M (`tangent_to`), the make occurs
    ///    if C, L, or P is not fixed (+140), or if the distance of Q from M (`DCM2_gm_distance_to_point`) is less than
    ///    L.
    /// 3. The make: `make_constraint(Q, M, COINCIDENT, D, null, true, null, true, NOT_SPECIFIED, 3, false)`
    ///    (0x5f0ff0). The seventh argument `true` is the second argument of `DCM2_d_node::initialise` (0x414740),
    ///    thus the initialise calls slot 210 (`update_type_classes(true, true)`,
    ///    [`Self::update_type_classes_of_new_d`]) before `prune_identity_class`. The new item of the centre goes into
    ///    the position class of C, and `strip_zero_circle_line_point_triangle` (0xa3d260) reads it.
    /// 4. With `collect_constraint_loops(0)`, a `DCM2_constraint_loop` ("implied_circle_on_line_1"):
    ///    `add_implied_circle_on_line_1_loop` (0x9d8b70) adds the d nodes of the bonds C–L (the tangent), C–P, P–L, and
    ///    P–M, then seven paths, and `add_implied` adds the new COINCIDENT. With the bond h of M of the new COINCIDENT
    ///    (the pair of its first bond), the paths are (Q, C, the position), (L, M, the direction), (C, C, the circle),
    ///    (P, P, the position), (P, P, the position), (L, the node of P–L, the line offset), and (M, M, the line
    ///    offset).
    ///
    /// Measured with `gdb` in the wide session of the seed 19711: after the construction of a NORMAL, the line of the
    /// NORMAL goes through the foot point P and is perpendicular to the tangent T, and the rule makes a COINCIDENT of
    /// the centre and the line of the NORMAL.
    fn circle_on_line_make(
        &mut self,
        p: Id<Partition>,
        c: Id<GNode>,
        nodes: [Id<GNode>; 3],
        bonds: [Id<Bond>; 4],
        list: Id<NodeList<DNode>>,
    ) -> bool {
        let [line, point, m] = nodes;
        let centre = self.a_concentric_point(c, list);
        if !self.concentric(centre, c) || !self.allowed_implication(centre, m) {
            return false;
        }
        let normal_line = self.g_nodes[m].normal_ig.is_some_and(|ig| ig.line);
        if normal_line || self.tangent_to(c, m) {
            return false;
        }
        let fixed = |s: &Self, g: Id<GNode>| s.g_nodes[g].fixed.0 == 0;
        let make = !fixed(self, c) || !fixed(self, line) || !fixed(self, point) || {
            let view = self.bond_globals().view;
            let q = self.bond_geometry(centre).value(&view);
            let distance = crate::measure::geometries::gm_distance_to_point(q, &self.bond_geometry(m), &view);
            self.globals.resolutions.linear > distance
        };
        if !make {
            return false;
        }
        let implied = self.make_unpruned_constraint(centre, m, ConstraintKind::COINCIDENT, list);
        self.update_type_classes_of_new_d(p, implied);
        self.prune_new_identity(centre, m, implied);
        if self.collect_constraint_loops(p, 0) {
            use crate::system::graph_rules::CircleLoopStep::{Add, Path};
            let [tangent, circle_point, point_line, point_m] = bonds;
            let d = |h: Id<Bond>| self.bonds[h].d_node;
            let steps = vec![
                Add(d(tangent)),
                Add(d(circle_point)),
                Add(d(point_line)),
                Add(d(point_m)),
                Path(centre, c, GComp::POSITION),
                Path(line, m, GComp::DIRECTION),
                Path(c, c, GComp::CIRCLE),
                Path(point, point, GComp::POSITION),
                Path(point, point, GComp::POSITION),
                Path(line, self.other_node(point_line), GComp::LINE_OFFSET),
                Path(m, m, GComp::LINE_OFFSET),
            ];
            let steps = self.add_path_steps(steps);
            let record = crate::system::graph_rules::IdenticalCircleLoop { steps, implied };
            self.partitions[p].plan.circle_on_line_make_loops.push(record);
        }
        true
    }

    /// The pushes of `implied_circle_on_line_1` (0x9e6900, decompiled lines 253 to 476) for one figure. O(b) in the
    /// bonds of P and of L.
    ///
    /// The flag f(x) is bit 1 of d +296 (a d node between fixed geometries) of the d node of the bond x. With f of
    /// the bond C–P clear, the original first reads these, in this sequence:
    ///
    /// - If P is coincident to L (`coincident_to`), the DISTANCE reads of
    ///   [`Self::large_radius_of_distances`]. A `true` result selects the first variant of the table.
    /// - Each active star d node of a pattern (the type 42) of L gives `patterned_by` (0x9de1f0). The port does not
    ///   have this read.
    ///
    /// Then the four variants, with the pushes to the repeated stack in sequence and the push to the prune stack:
    ///
    /// | Condition | Repeated stack | Prune stack |
    /// |---|---|---|
    /// | f(C–P) clear and a large radius or f(P–L) set, or f(P–M) and f(M–centre) set | P–L, P–M, M–centre | C–P |
    /// | f(P–M) set | C–P, P–L, P–M | M–centre |
    /// | else | C–P, P–L, M–centre | P–M |
    ///
    /// # Panics
    ///
    /// For a type 42 of the second read: task B.5.
    fn push_circle_on_line(&self, point: Id<GNode>, line: Id<GNode>, figure: CircleOnLine, stacks: &mut OnCurveStacks) {
        let d = |h: Id<Bond>| self.bonds[h].d_node;
        let fixed = |h: Id<Bond>| self.d_nodes[d(h)].flags & D_BETWEEN_FIXED != 0;
        let CircleOnLine {
            circle_point,
            point_line,
            point_m,
            m_centre,
        } = figure;
        let first = !fixed(circle_point) && {
            let circle = self.bonds[circle_point].g_node;
            let m = self.other_node(point_m);
            (self.coincident_to(point, line) && self.large_radius_of_distances(point, line, circle, m)) || {
                let pattern = self
                    .active_bonds(line)
                    .into_iter()
                    .any(|h| self.d_nodes[d(h)].kind.0 == PATTERN_STAR_D);
                assert!(
                    !pattern,
                    "patterned_by (0x9de1f0) in implied_circle_on_line_1 (0x9e6900) comes with task B.5"
                );
                fixed(point_line)
            }
        };
        let (repeated, prune) = if first || (fixed(point_m) && fixed(m_centre)) {
            ([point_line, point_m, m_centre], circle_point)
        } else if fixed(point_m) {
            ([circle_point, point_line, point_m], m_centre)
        } else {
            ([circle_point, point_line, m_centre], point_m)
        };
        stacks.repeated.extend(repeated.map(d));
        stacks.prune.push(d(prune));
    }

    /// The DISTANCE reads of `implied_circle_on_line_1` (0x9e6900, decompiled lines 268 to 345) for the point P on the
    /// line L, the circle C, and the line M: `true` if a call of [`Self::large_radius_on_line`] gives `true`. O(b²) in
    /// the bonds of P and of its partners.
    ///
    /// 1. Each active DISTANCE bond of P (`store_all_active(0)`) to a point Q that is coincident to L, with
    ///    v = |`solved_value`| of its d node (slot 95): [`Self::large_radius_on_line`] of (Q, C, M, P, v).
    /// 2. With a `false` result, each active DISTANCE bond of Q to a point R that is not in the identity class of P
    ///    (+144: 0 or less, or a different class), and that is coincident to L: w = |`solved_value`| of its d node.
    ///    With the values of P, Q, and R (geometry slot 50, `value(true)`), if (Q − P) % (Q − R) is 0 or less (`jbe`,
    ///    thus also a NaN), the distance of R is w + v, else |v − w|. Then [`Self::large_radius_on_line`] of (R, C,
    ///    M, P, that distance).
    ///
    /// Measured with `gdb` in cad 1124, 12227, 27597, and comsol 36238 (task C.1ik): each call gives `false`.
    fn large_radius_of_distances(&self, point: Id<GNode>, line: Id<GNode>, circle: Id<GNode>, m: Id<GNode>) -> bool {
        let on_line_point = |s: &Self, x: Id<GNode>| s.geometry(x).kind == GeometryKind::POINT;
        let class_of = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        for h in self.active_stack(point, ConstraintKind::DISTANCE) {
            let q = self.other_node(h);
            if !on_line_point(self, q) || !self.coincident_to(q, line) {
                continue;
            }
            let v = self.solved_value(self.bonds[h].d_node).abs();
            if self.large_radius_on_line(q, circle, m, point, v) {
                return true;
            }
            for k in self.active_stack(q, ConstraintKind::DISTANCE) {
                let r = self.other_node(k);
                if !on_line_point(self, r) {
                    continue;
                }
                let class = class_of(self, r);
                if (class > 0 && class == class_of(self, point)) || !self.coincident_to(r, line) {
                    continue;
                }
                let w = self.solved_value(self.bonds[k].d_node).abs();
                let view = self.bond_globals().view;
                let value = |g: Id<GNode>| self.bond_geometry(g).value(&view);
                let (pp, pq, pr) = (value(point), value(q), value(r));
                let distance = if branch::jbe((pq - pp).dot(pq - pr), 0.0) {
                    w + v
                } else {
                    (v - w).abs()
                };
                if self.large_radius_on_line(r, circle, m, point, distance) {
                    return true;
                }
            }
        }
        false
    }

    /// `large_radius_in_implied_circle_on_line_1_int(Q, C, M, P, &v)` (0x9ddeb0, static). O(b³) in the bonds of the
    /// nodes of the walks.
    ///
    /// 1. Each active COINCIDENT bond of Q (`store_all_active(6)`) to a line A that goes through a point concentric
    ///    with C (`coi_to_circle_centre(A, C)`, 0x9d7ac0: an active COINCIDENT of A to a point with `concentric`).
    /// 2. Each active AXIS_SYMMETRY bond of A (the type 41): of the two original nodes of its star d node (slots 282
    ///    and 283, `star_orig_gact` and `star_orig_goth`), the node G that is not in the identity class (+144, more
    ///    than 0) of P. If the class of the first node is the class of P, G is the second node, else if the class of
    ///    the second node is the class of P, G is the first node. Else the walk goes to the next bond.
    /// 3. Each active COINCIDENT bond of G to a line B with `coi_to_circle_centre(B, C)`. With the linear resolution L
    ///    and the angular resolution A (manager globals +88 and +96), t = L / (10 · A). If B is perpendicular to M
    ///    (`perpendicular`), the result is v > t. Else if B has an angle bond to M (`angle_bond_to`, 0x5e7bf0: the
    ///    first active bond of B with `angle(false)`, slot 204, whose other node is M), the result is
    ///    tan(|a| · 0.5) · v > t, with a the `solved_value` (slot 95) of that d node. Each comparison is `comisd`
    ///    with `seta`, thus a NaN gives `false`. The first such B gives the result.
    /// 4. With no such B, the result is `false`.
    ///
    /// # Panics
    ///
    /// For an AXIS_SYMMETRY d node with no star (the original reads a null node).
    fn large_radius_on_line(&self, q: Id<GNode>, c: Id<GNode>, m: Id<GNode>, p: Id<GNode>, v: f64) -> bool {
        let line = |s: &Self, g: Id<GNode>| s.geometry(g).kind == GeometryKind::LINE;
        let on_centre = |s: &Self, a: Id<GNode>| {
            s.active_stack(a, ConstraintKind::COINCIDENT).into_iter().any(|h| {
                let x = s.other_node(h);
                s.geometry(x).kind == GeometryKind::POINT && s.concentric(x, c)
            })
        };
        let class_p = self.g_nodes[p].identity_class;
        let in_class_p = |s: &Self, g: Id<GNode>| {
            let class = s.g_nodes[g].identity_class;
            class > 0 && class == class_p
        };
        for h in self.active_stack(q, ConstraintKind::COINCIDENT) {
            let a = self.other_node(h);
            if !line(self, a) || !on_centre(self, a) {
                continue;
            }
            for k in self.active_stack(a, ConstraintKind::AXIS_SYMMETRY) {
                let star = self
                    .star_of_d(self.bonds[k].d_node)
                    .expect("an AXIS_SYMMETRY d node has a star (slots 282 and 283)");
                let (gact, goth) = (self.gact_node(star), self.goth_node(star));
                let g = if in_class_p(self, gact) {
                    goth
                } else if in_class_p(self, goth) {
                    gact
                } else {
                    continue;
                };
                for j in self.active_stack(g, ConstraintKind::COINCIDENT) {
                    let b = self.other_node(j);
                    if !line(self, b) || !on_centre(self, b) {
                        continue;
                    }
                    let resolutions = &self.globals.resolutions;
                    let t = resolutions.linear / (10.0 * resolutions.angular);
                    if self.perpendicular(b, m) {
                        return v > t;
                    }
                    let angle = self
                        .active_bonds(b)
                        .into_iter()
                        .find(|&x| self.d_angle(self.bonds[x].d_node) && self.other_node(x) == m);
                    if let Some(x) = angle {
                        let a = self.solved_value(self.bonds[x].d_node);
                        return d3u::maths::tan(a.abs() * 0.5) * v > t;
                    }
                }
            }
        }
        false
    }

    /// The members of the loop "implied_circle_on_line_1" of a figure with the TANGENT bond `tangent` of the circle C:
    /// `add_implied_circle_on_line_1_loop(loop, tangent, C–P, P–L, P–M, M–centre)` (0x9d8b70), then `add` of the d
    /// node of M–centre (0x9e6900, decompiled line 482). O(n + b) for the walks of the paths.
    ///
    /// The function adds the d nodes of the TANGENT, C–P, P–L, and P–M, then the paths (from, to, component): (the
    /// centre, C, 512), (L, M, 1), (C, C, 514), (P, P, 512) of P–L and P–M, (P, P, 512) of C–P and P–L, (L, the other
    /// node of P–L, 1024), and (M, M, 1024) of P–M and M–centre.
    fn circle_on_line_loop(&self, tangent: Id<Bond>, figure: CircleOnLine) -> Vec<Id<DNode>> {
        let CircleOnLine {
            circle_point,
            point_line,
            point_m,
            m_centre,
        } = figure;
        let d = |h: Id<Bond>| self.bonds[h].d_node;
        let node = |h: Id<Bond>| self.bonds[h].g_node;
        let mut members: Vec<Id<DNode>> = [tangent, circle_point, point_line, point_m].map(d).to_vec();
        let paths = [
            (self.other_node(m_centre), node(tangent), GComp::POSITION),
            (self.other_node(tangent), self.other_node(point_m), GComp::DIRECTION),
            (node(tangent), node(circle_point), GComp::CIRCLE),
            (node(point_line), node(point_m), GComp::POSITION),
            (self.other_node(circle_point), node(point_line), GComp::POSITION),
            (
                self.other_node(tangent),
                self.other_node(point_line),
                GComp::LINE_OFFSET,
            ),
            (self.other_node(point_m), node(m_centre), GComp::LINE_OFFSET),
        ];
        for (from, to, comp) in paths {
            members.extend(self.equivalence_path(from, to, comp));
        }
        members.push(d(m_centre));
        members
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::status::NodeStatus;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// The figure of `x2_comsol_model1`: the circle 1 (centre 5) is tangent (TANGENT 20) to the line 2 at the point
    /// 3, and the line 4 is perpendicular to the line 2 and goes through the point 3 (COINCIDENT 23) and the centre
    /// 5. The classes are the classes of `prune_equivalent`. Return the system, the COINCIDENT 23, and the nodes.
    fn figure() -> (System<TestApp>, Id<DNode>, [Id<GNode>; 5]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 1.0], 1.0));
        app.shapes.insert(2, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.shapes.insert(3, Shape::Point([0.0, 0.0]));
        app.shapes.insert(4, Shape::Line([0.0, 0.0], [0.0, 1.0]));
        app.shapes.insert(5, Shape::Point([0.0, 1.0]));
        for (id, kind) in [
            (20, DType::Tangent),
            (21, DType::Coincident),
            (22, DType::Coincident),
            (23, DType::Coincident),
            (24, DType::Coincident),
            (25, DType::Concentric),
        ] {
            app.dimensions.insert(id, (kind, 0.0));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3, 4, 5].map(|id| s.add_g(AppPtr::from_addr(id)).expect("a geometry"));
        let [circle, line, point, m, centre] = g;
        s.add_d(AppPtr::from_addr(20), circle, line).expect("a tangent");
        let mut point_m = None;
        for (id, a, b) in [
            (21, point, circle),
            (22, point, line),
            (23, point, m),
            (24, centre, m),
            (25, centre, circle),
        ] {
            let d = s.add_d(AppPtr::from_addr(id), a, b).expect("a constraint");
            if id == 23 {
                point_m = Some(d);
            }
        }
        for (x, identity, parallel, concentric) in [
            (circle, 10, 0, 6),
            (line, 9, 9, 0),
            (point, 3, 0, 3),
            (m, 7, -9, 0),
            (centre, 5, 0, 6),
        ] {
            s.g_nodes[x].identity_class = identity;
            s.g_nodes[x].classes[0] = parallel;
            s.g_nodes[x].classes[1] = concentric;
        }
        (s, point_m.expect("the COINCIDENT 23"), g)
    }

    /// The circle 1 (centre (0, 0), radius 1) with a TANGENT to the line 2 (y = 1) and a TANGENT to the line 3 (y =
    /// `y3`). Return the system and the bonds of the circle of the two TANGENT d nodes.
    fn two_tangents(
        y3: f64,
    ) -> (
        System<TestApp>,
        [crate::model::arena::Id<crate::system::nodes::Bond>; 2],
    ) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        app.shapes.insert(2, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        app.shapes.insert(3, Shape::Line([0.0, y3], [1.0, 0.0]));
        app.dimensions.insert(20, (DType::Tangent, 0.0));
        app.dimensions.insert(21, (DType::Tangent, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let [circle, l2, l3] = [1, 2, 3].map(|id| s.add_g(AppPtr::from_addr(id)).expect("a geometry"));
        let d2 = s.add_d(AppPtr::from_addr(20), circle, l2).expect("a tangent");
        let d3 = s.add_d(AppPtr::from_addr(21), circle, l3).expect("a tangent");
        let bonds = [d2, d3].map(|d| s.d_nodes[d].bonds[0]);
        (s, bonds)
    }

    #[test]
    fn two_tangents_at_opposite_sides_of_the_circle_are_the_case_2() {
        let (s, [h2, h3]) = two_tangents(-1.0);
        assert!(s.circle_on_curve_case_2(h2, h3));
        assert!(s.circle_on_curve_case_2(h3, h2));
    }

    #[test]
    fn two_tangents_at_the_same_side_of_the_circle_are_not_the_case_2() {
        let (s, [h2, h3]) = two_tangents(1.0);
        assert!(!s.circle_on_curve_case_2(h2, h3));
    }

    #[test]
    fn a_line_with_fewer_than_four_tangents_gives_no_implied_circle_on_curve_2() {
        let (mut s, [h2, _]) = two_tangents(-1.0);
        let line = s.other_node(h2);
        assert!(!s.implied_circle_on_curve_2(line, None));
    }

    #[test]
    fn the_call_with_no_list_prunes_the_coincident_of_the_tangent_point_and_the_perpendicular_line() {
        let (mut s, point_m, _) = figure();
        let p = s.main;
        assert!(!s.prune_implied_circle_on_curve(p, false));
        assert_eq!(s.d_status(point_m), NodeStatus::Pruned as i32);
        assert!(s.d_nodes[point_m].bonds.iter().all(|&h| s.bonds[h].passive));
    }

    #[test]
    fn a_distance_to_a_point_on_the_tangent_line_with_no_symmetry_axis_is_not_a_large_radius() {
        let (mut s, point_m, [_, line, point, _, _]) = figure();
        s.app.shapes.insert(6, Shape::Point([2.0, 0.0]));
        s.app.dimensions.insert(26, (DType::Coincident, 0.0));
        s.app.dimensions.insert(27, (DType::Distance, 2.0));
        let q = s.add_g(AppPtr::from_addr(6)).expect("a point");
        s.add_d(AppPtr::from_addr(26), q, line).expect("a coincident");
        s.add_d(AppPtr::from_addr(27), point, q).expect("a distance");
        let p = s.main;
        assert!(!s.prune_implied_circle_on_curve(p, false));
        assert_eq!(s.d_status(point_m), NodeStatus::Pruned as i32);
    }

    #[test]
    fn the_call_with_the_list_does_not_prune() {
        let (mut s, point_m, _) = figure();
        let p = s.main;
        assert!(!s.prune_implied_circle_on_curve(p, true));
        assert!(s.d_nodes[point_m].bonds.iter().all(|&h| !s.bonds[h].passive));
    }

    #[test]
    fn a_line_that_is_not_perpendicular_gives_no_prune() {
        let (mut s, point_m, [_, _, _, m, _]) = figure();
        s.g_nodes[m].classes[0] = 7;
        let p = s.main;
        assert!(!s.prune_implied_circle_on_curve(p, false));
        assert!(s.d_nodes[point_m].bonds.iter().all(|&h| !s.bonds[h].passive));
    }

    #[test]
    fn a_coincident_of_the_line_m_between_fixed_geometries_moves_the_prune_to_the_centre() {
        let (mut s, point_m, [_, _, _, m, centre]) = figure();
        let p = s.main;
        let m_centre = crate::model::list::nodes_of(&s.d_nodes, &s.d_lists, s.partitions[p].dimensions)
            .into_iter()
            .find(|&d| {
                let ends = s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node);
                ends.contains(&m) && ends.contains(&centre)
            })
            .expect("the COINCIDENT 24");
        s.d_nodes[point_m].flags |= 2;
        assert!(!s.prune_implied_circle_on_curve(p, false));
        assert_eq!(s.d_status(m_centre), NodeStatus::Pruned as i32);
        assert!(s.d_nodes[point_m].bonds.iter().all(|&h| !s.bonds[h].passive));
    }

    #[test]
    fn the_circle_cases_need_a_circle_or_an_ellipse() {
        let (mut s, point_m, _) = figure();
        let p = s.main;
        s.partitions[p].global_data.circles = 0;
        s.partitions[p].global_data.ellipses = 0;
        assert!(!s.prune_overconstrained_circle_cases(p));
        assert!(s.d_nodes[point_m].bonds.iter().all(|&h| !s.bonds[h].passive));
        s.partitions[p].global_data.circles = 1;
        assert!(!s.prune_overconstrained_circle_cases(p));
        assert_eq!(s.d_status(point_m), NodeStatus::Pruned as i32);
    }
}
