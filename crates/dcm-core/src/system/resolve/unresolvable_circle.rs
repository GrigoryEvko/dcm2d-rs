//! The test of a circle with three supports in `resolve_level` (task K.5, parts n and y): `DCM2_unresolvable_circle`
//! (0xb65ac0), with `cp_pl_l_unresolvable` (0xb64860), `cp_pp_l_unresolvable` (0xb64b60), `cp_ll_l_unresolvable`
//! (0xb64340), `DCM2_variable_circle_set_g_g_g_root` (0x9474c0), and `DCM2_g_node::add_support_relationships`
//! (0x904cf0).
//!
//! Measured with `gdb` in `x2_comsol_model1` (step 762): the full scenario calls 0xb65ac0 and 0x9474c0 one time
//! each. The circle of the arc has a COINCIDENT of its centre point to the line 18, the TANGENT to the line 7, and a
//! COINCIDENT to the point 12. The code is 615468, `cp_pl_l_unresolvable` gives `false`, the root is 14, and the
//! result is `false`.
//!
//! Measured with `gdb` in `x2_comsol_circles` (step 1371, task L.3, part d): from the global abort count 4295, the
//! calls at 4295, 4305, 4998, 5017, and 5836 have the code 615441. The circle has a COINCIDENT of its centre point to
//! a line, a TANGENT to a circle, and a TANGENT to a line. `cp_pl_l_unresolvable` (0xb662b3) gives `false`, the root
//! is 2 (9 at 4305 and 5017), and the result is `false`. The calls before 4295 (at 2928, 3581, and 3592) have the
//! code 615468.

use dcm_frustum::app::Application;

use super::{is_circle, not_in_slice};
use crate::construct::bond::BondData;
#[cfg(doc)]
use crate::construct::dispatch::ZeroRadius;
use crate::construct::dispatch::{GeometrySolver, SolverGeometry, SupportRelationship};
use crate::construct::midstar::lines_intersect;
use crate::measure::roots::LineRoot;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::System;
use crate::system::nodes::{Bond, FixedState, GNode};
use crate::system::type_classes::{GComp, TypeClass};

/// The d node type `MIDSTAR_END` (47).
const MIDSTAR_END: i32 = 47;
/// The d node type `MIDSTAR_CEN` (48).
const MIDSTAR_CEN: i32 = 48;
/// The d node type 75, which `DCM2_unresolvable_circle` tests after the midpoint stars.
const TYPE_75: i32 = 75;
/// The d node type `EQUAL_RADIUS` (12).
const EQUAL_RADIUS: i32 = 12;
/// The d node type `PARAMETER_VALUE` (46) of the third bond of `DCM2_variable_circle_set_g_g_g_root`.
const PARAMETER_VALUE: i32 = 46;
/// The alias of the curves (3): an ellipse, a parametric, a spline, or a conic.
const CURVE: i32 = 3;
/// The parts of the code of `DCM2_unresolvable_circle` for each bond to the centre of the circle
/// (`would_be_to_circle_centre`): 614656 (`stru_96100`), 1229312, and 2458624.
const TO_CENTRE: [i32; 3] = [614_656, 1_229_312, 2_458_624];

impl<F: Application> System<F> {
    /// `DCM2_unresolvable_circle(g, h1, h2, h3)` (0xb65ac0) of the circle `g` with the three bonds `h` of the stack
    /// of `resolve_level`. O(b) in the bonds of the partners, plus the root.
    ///
    /// 1. The d node types 47 and 48 (the midpoint stars) go to other paths. The type 75 of the bond 2 or 3 gives
    ///    `true`, and of the bond 1 `false`.
    /// 2. A partner that is an alias parametric (`an_alias_parametric`) goes to the path of `LABEL_10`
    ///    ([`Self::unresolvable_circle_parametric`]).
    /// 3. The code is `784·a1 + 28·a2 + a3`, with a the alias of the partner of each bond (geometry slot 3). Each
    ///    bond with `would_be_to_circle_centre` adds its part of [`TO_CENTRE`].
    /// 4. A d node of the type 12 (`EQUAL_RADIUS`) gives `false`.
    /// 5. The switch of the code ([`Self::unresolvable_circle_code`]). For example, the code 615468 gives `true` if
    ///    [`Self::cp_pl_l_unresolvable`] of the bonds 3, 2, and 1 is `true`. Else `true` if
    ///    [`Self::variable_circle_set_g_g_g_root`] with the test flag gives −1. The code 615441 (0xb662a6) is the
    ///    same with the bonds 2, 3, and 1 for `cp_pl_l_unresolvable`.
    ///
    /// # Panics
    ///
    /// For the midpoint stars (task B.4), and as [`Self::unresolvable_circle_parametric`] and
    /// [`Self::unresolvable_circle_code`].
    pub(super) fn unresolvable_circle(&mut self, g: Id<GNode>, h: [Id<Bond>; 3]) -> bool {
        let t = h.map(|x| self.d_nodes[self.bonds[x].d_node].kind.0);
        if t.iter().any(|&k| k == MIDSTAR_END || k == MIDSTAR_CEN) {
            not_in_slice("the midpoint stars of DCM2_unresolvable_circle", 0xb6_5ac0, "B.4");
        }
        if t[1] == TYPE_75 || t[2] == TYPE_75 {
            return true;
        }
        if t[0] == TYPE_75 {
            return false;
        }
        let o = h.map(|x| self.other_node(x));
        if o.iter().any(|&x| self.an_alias_parametric(x)) {
            return self.unresolvable_circle_parametric(g, h, o);
        }
        let alias = |x: Id<GNode>| self.geometry(x).kind.class_alias().0;
        let mut code = alias(o[0])
            .wrapping_mul(784)
            .wrapping_add(alias(o[1]).wrapping_mul(28))
            .wrapping_add(alias(o[2]));
        for (x, part) in h.into_iter().zip(TO_CENTRE) {
            if self.would_be_to_circle_centre(x, g) {
                code = code.wrapping_add(part);
            }
        }
        if t.contains(&EQUAL_RADIUS) {
            return false;
        }
        self.unresolvable_circle_code(g, h, code, t, o)
    }

    /// `LABEL_10` of `DCM2_unresolvable_circle` (0xb65ac0, at 0xb65bdd): a partner `o` of the bonds `h` of the circle
    /// `g` is an alias parametric. O(b) in the bonds of the partners and their dependees, plus the walk and the rank
    /// test of a local subdiagram.
    ///
    /// 1. With a1, a2, and a3 the aliases of the partners (geometry slot 3): the result is `false` unless (a2 and a3
    ///    are not 0, or a1 is not 0) and a2 or a3 is not 0, or a bond is to the centre of the circle
    ///    (`would_be_to_circle_centre`, the bonds 1, 2, and 3 in this sequence).
    /// 2. A partner that is an alias parametric and that can change (`DCM2_g_node_util::dont_change`, 0x607600,
    ///    [`Self::dont_change`] is `false`) gives `true`. The partners go from 1 to 3.
    /// 3. Else a local subdiagram of `g` with the set bond type 0 (`DCM2_local_subdiagram(system, g, 0, false,
    ///    false)`, 0x6839b0) and its `mark_resolved(null, false)` (0x683c90). The result is `true` if that state is not
    ///    1.
    ///
    /// # Panics
    ///
    /// For the panics of the walk and the rank test of the local subdiagram.
    fn unresolvable_circle_parametric(&mut self, g: Id<GNode>, h: [Id<Bond>; 3], o: [Id<GNode>; 3]) -> bool {
        let alias = |x: Id<GNode>| self.geometry(x).kind.class_alias().0;
        let [a1, a2, a3] = o.map(alias);
        let aliases = ((a3 != 0 && a2 != 0) || a1 != 0) && (a2 | a3) != 0;
        if !aliases && !h.iter().any(|&x| self.would_be_to_circle_centre(x, g)) {
            return false;
        }
        if o.iter().any(|&x| self.an_alias_parametric(x) && !self.dont_change(x)) {
            return true;
        }
        self.note_subdiagram();
        let mut s = crate::system::local_subdiagram::new_local_subdiagram_of_kind(g, 0).with_simplex(self.simplex());
        // The original gives a null estimate. The state does not read the estimate.
        let mut estimate = 0.0;
        self.local_mark_resolved(&mut s, &mut estimate, false) != 1
    }

    /// `DCM2_g_node_util::dont_change(g)` (0x607600): `true` if the node cannot change in the resolve. O(b) in the
    /// bonds of `g` and of its dependees.
    ///
    /// 1. Slot 94 (`unmovable(null)`, [`Self::unmovable`]) gives `true`: `true`.
    /// 2. `DCM2_g_node::resolving_bias(null)` (0x5f60d0) gives 2: `true`.
    /// 3. Else `stack_all_dependees(stack, false)` (0x5f6590) of `g`: the result is `true` if the stack has a node and
    ///    each node of it is fixed (+140 = 0) or has the resolving bias 2. An empty stack gives `false`.
    pub(crate) fn dont_change(&self, g: Id<GNode>) -> bool {
        if self.unmovable(g) || self.resolving_bias_kind(g) == 2 {
            return true;
        }
        let mut stack = Vec::new();
        self.stack_all_unmarked_dependees(g, &mut stack, false);
        !stack.is_empty()
            && stack
                .iter()
                .all(|&x| self.g_nodes[x].fixed == FixedState::FIXED || self.resolving_bias_kind(x) == 2)
    }

    /// The switch of `DCM2_unresolvable_circle` (0xb65ac0, the decompiled lines 236 to 453) for the code `code`, the
    /// d node types `t`, and the partners `o` of the bonds `h` of the circle `g`. O(b) in the bonds of the partners,
    /// plus the root.
    ///
    /// R is `DCM2_variable_circle_set_g_g_g_root(g, h1, h2, h3, null, true, null) == −1`
    /// ([`Self::variable_circle_set_g_g_g_root`]), and C(a, b) is `DCM2_g_node::concentric(a, b)`. With t1 to t3 the
    /// types of the three d nodes and o1 to o3 the partners:
    ///
    /// - 0: `true` if C(o1, o2), C(o1, o3), or C(o2, o3). Else R. The codes 1, 28, and 784 test only C(o1, o2),
    ///   C(o1, o3), and C(o2, o3).
    /// - A code with two bonds that are not to the centre and a bond to the centre: R if the two types agree with the
    ///   table of the code (for example 614656: t2 = t3 = 6), else `true`.
    /// - A code with a point, a line, and a line: [`Self::cp_pl_l_unresolvable`], [`Self::cp_pp_l_unresolvable`], or
    ///   [`Self::cp_ll_l_unresolvable`] of the bonds in the sequence of the code. `true` if it is `true`, else R.
    /// - Each other code: R.
    ///
    /// # Panics
    ///
    /// As [`Self::cp_pp_l_unresolvable`], [`Self::cp_ll_l_unresolvable`], and
    /// [`Self::variable_circle_set_g_g_g_root`].
    fn unresolvable_circle_code(
        &mut self,
        g: Id<GNode>,
        h: [Id<Bond>; 3],
        code: i32,
        t: [i32; 3],
        o: [Id<GNode>; 3],
    ) -> bool {
        let [h1, h2, h3] = h;
        let [t1, t2, t3] = t;
        // `true` without the root, or `false` for the root.
        let early = match code {
            0 => self.concentric(o[0], o[1]) || self.concentric(o[0], o[2]) || self.concentric(o[1], o[2]),
            1 => self.concentric(o[0], o[1]),
            28 => self.concentric(o[0], o[2]),
            784 => self.concentric(o[1], o[2]),
            614_656 => !(t3 == 6 && t2 == 6),
            614_657 => !(t2 == 6 && t3 == 7),
            614_684 => !(t3 == 6 && t2 == 7),
            615_440 => self.cp_pp_l_unresolvable([h2, h3, h1]),
            615_441 => self.cp_pl_l_unresolvable([h2, h3, h1]),
            615_468 => self.cp_pl_l_unresolvable([h3, h2, h1]),
            615_469 => self.cp_ll_l_unresolvable(g, [h2, h3, h1]),
            1_229_312 => !(t1 == 6 && t3 == 6),
            1_229_313 => !(t1 == 6 && t3 == 7),
            1_229_340 => self.cp_pp_l_unresolvable([h1, h3, h2]),
            1_229_341 => self.cp_pl_l_unresolvable([h1, h3, h2]),
            1_230_096 => !(t1 == 7 && t3 == 6),
            1_230_124 => self.cp_pl_l_unresolvable([h3, h1, h2]),
            1_230_125 => self.cp_ll_l_unresolvable(g, [h1, h3, h2]),
            2_458_624 => !(t2 == 6 && t1 == 6),
            2_458_625 => self.cp_pp_l_unresolvable([h1, h2, h3]),
            2_458_652 => !(t1 == 6 && t2 == 7),
            2_458_653 => self.cp_pl_l_unresolvable([h1, h2, h3]),
            2_459_408 => !(t2 == 6 && t1 == 7),
            2_459_409 => self.cp_pl_l_unresolvable([h2, h1, h3]),
            2_459_437 => self.cp_ll_l_unresolvable(g, [h1, h2, h3]),
            _ => false,
        };
        early || self.variable_circle_set_g_g_g_root(g, h, true) == -1
    }

    /// `cp_pl_l_unresolvable(a1, a2, a3)` (0xb64860, a `constprop` clone with no g node) of the bonds of a point
    /// `a1`, a tangent line `a2`, and a line through the centre `a3`. O(b) in the bonds of the partner of `a1` and
    /// of its identical nodes.
    ///
    /// 1. `false` unless `a1` has the type 6 or 7, `a2` the type 7, and `a3` the type 6.
    /// 2. `false` unless the two lines are `perpendicular`.
    /// 3. A point partner p of `a1` (0xb64952): `true` if p has a COINCIDENT to a node in the identity class (+144,
    ///    more than 0) of the tangent line, and a COINCIDENT to a node in the class of the line through the centre.
    ///    A bond whose partner has the class of the two lines counts for the tangent line only.
    /// 4. A circle partner (0xb648c0): `true` if it has a TANGENT to a node in the class of the tangent line.
    /// 5. Each other partner gives `false`.
    ///
    /// The stacks come from `store_all_bonds` (0x5ecc80, [`Self::store_all_bonds_of_kind`]). The original reads them
    /// from the top and stops at the first bond that completes the test. The walks write nothing, thus the result
    /// does not depend on the sequence.
    pub(super) fn cp_pl_l_unresolvable(&self, a: [Id<Bond>; 3]) -> bool {
        let kind = |x: Id<Bond>| self.d_nodes[self.bonds[x].d_node].kind.0;
        if !matches!(kind(a[0]), 6 | 7) || kind(a[1]) != 7 || kind(a[2]) != 6 {
            return false;
        }
        let (p, tangent, centre) = (self.other_node(a[0]), self.other_node(a[1]), self.other_node(a[2]));
        if !self.perpendicular(tangent, centre) {
            return false;
        }
        let class = |x: Id<GNode>| self.g_nodes[x].identity_class;
        let (tangent_class, centre_class) = (class(tangent), class(centre));
        let k = self.geometry(p).kind;
        let mut stack = Vec::new();
        if k == GeometryKind::POINT {
            self.store_all_bonds_of_kind(p, ConstraintKind::COINCIDENT, None, &mut stack);
            let (mut on_tangent, mut on_centre) = (false, false);
            for &x in stack.iter().rev() {
                let c = class(self.other_node(x));
                if c > 0 && c == tangent_class {
                    on_tangent = true;
                } else if c > 0 && c == centre_class {
                    on_centre = true;
                }
                if on_tangent && on_centre {
                    return true;
                }
            }
            return false;
        }
        if !is_circle(k) {
            return false;
        }
        self.store_all_bonds_of_kind(p, ConstraintKind::TANGENT, None, &mut stack);
        stack.iter().any(|&x| {
            let c = class(self.other_node(x));
            c > 0 && c == tangent_class
        })
    }

    /// `cp_pp_l_unresolvable(a1, a2, a3)` (0xb64b60, a `constprop` clone with no g node) of the bonds `a` of a
    /// circle: two bonds `a1` and `a2` of the type 6 or 7, and the bond `a3` of the type 6 to a line through the
    /// centre. O(b²) in the TANGENT bonds of two circle partners, else O(b) in the bonds of the partners.
    ///
    /// 1. `false` unless `a3` has the type 6.
    /// 2. Two COINCIDENT bonds of the points p and q (0xb64ef8): `true` if `DCM2_g_node::symmetric(p, q, l, null)`
    ///    ([`Self::g_symmetric`]) about the line l of `a3`. Else `true` if `line_through_points(p, q, null, null,
    ///    true)` ([`Self::line_through_points`]) gives a line that is `perpendicular` to l.
    /// 3. One COINCIDENT and one TANGENT bond: refer to [`Self::cp_pp_l_point_and_tangent`].
    /// 4. Two TANGENT bonds: refer to [`Self::cp_pp_l_two_tangents`].
    /// 5. Each other pair of types gives `false`.
    ///
    /// # Panics
    ///
    /// As [`Self::g_symmetric`].
    pub(super) fn cp_pp_l_unresolvable(&self, a: [Id<Bond>; 3]) -> bool {
        let kind = |x: Id<Bond>| self.d_nodes[self.bonds[x].d_node].kind.0;
        if kind(a[2]) != 6 {
            return false;
        }
        let [o1, o2, line] = a.map(|x| self.other_node(x));
        match (kind(a[0]), kind(a[1])) {
            (6, 6) => {
                if self.g_symmetric(o1, o2, line) {
                    return true;
                }
                self.line_through_points(o1, o2)
                    .is_some_and(|through| self.perpendicular(line, through))
            }
            (6, 7) => self.cp_pp_l_point_and_tangent(o1, o2, line),
            (7, 6) => self.cp_pp_l_point_and_tangent(o2, o1, line),
            (7, 7) => self.cp_pp_l_two_tangents(o1, o2, line),
            _ => false,
        }
    }

    /// The path of `cp_pp_l_unresolvable` (`LABEL_12`, 0xb64c46) with the partner `point` of the COINCIDENT bond,
    /// the partner `tangent` of the TANGENT bond, and the partner `line` of the third bond. O(b) in the bonds of
    /// `point` and of its identical nodes, plus the chain of `concentric_point`.
    ///
    /// The stack S has the COINCIDENT bonds of `point` (`store_all_bonds(6)`, [`Self::store_all_bonds_of_kind`]).
    ///
    /// 1. `true` if a bond of S goes to a node in the identity class (+144, more than 0) of `tangent`.
    /// 2. With c the `concentric_point(tangent, false)` ([`Self::concentric_point`]): `false` if c is null, or if c
    ///    is not in the class (more than 0) of `point`.
    /// 3. `true` if a bond of S goes to a node in the class of `line`. Else `false`.
    fn cp_pp_l_point_and_tangent(&self, point: Id<GNode>, tangent: Id<GNode>, line: Id<GNode>) -> bool {
        let class = |x: Id<GNode>| self.g_nodes[x].identity_class;
        let mut stack = Vec::new();
        self.store_all_bonds_of_kind(point, ConstraintKind::COINCIDENT, None, &mut stack);
        let to_class = |target: i32| {
            stack.iter().any(|&x| {
                let c = class(self.other_node(x));
                c > 0 && c == target
            })
        };
        if to_class(class(tangent)) {
            return true;
        }
        let Some(centre) = self.concentric_point(tangent, false) else {
            return false;
        };
        let c = class(centre);
        if c <= 0 || c != class(point) {
            return false;
        }
        to_class(class(line))
    }

    /// The path of `cp_pp_l_unresolvable` with two TANGENT bonds (0xb64d78) to the partners `c1` and `c2`, with the
    /// partner `line` of the third bond. O(b²) in the TANGENT bonds of `c1` and `c2`.
    ///
    /// 1. `true` if `c1` or `c2` is not a circle (the types 2 and 12). The second test returns the byte of the first.
    /// 2. S1 and S2 are the TANGENT bonds of `c1` and `c2` (`store_all_bonds(7)`, [`Self::store_all_bonds_of_kind`]).
    ///    `false` unless each stack has more than two bonds (`cmp` of the dword with `jle`).
    /// 3. `false` unless a bond of S1 goes to a node in the identity class (+144, more than 0) of `c2`.
    /// 4. For each bond h1 of S1 to a node l1 and each bond h2 of S2 to a node l2, with l1 and l2 in the class of
    ///    `line`: `true` if `(DCM2_dm_line_line_root(l1, l2) − 1) & 1` (the lines are anti-aligned) is the result of
    ///    `root(1) of h1 == root(1) of h2` (`DCM2_dimension_data::root(1)`, 0x3842f0, of slot 40 of each d node).
    /// 5. Else `false`.
    ///
    /// The loops write nothing, thus the sequence of the stacks does not change the result.
    fn cp_pp_l_two_tangents(&self, c1: Id<GNode>, c2: Id<GNode>, line: Id<GNode>) -> bool {
        if !is_circle(self.geometry(c1).kind) || !is_circle(self.geometry(c2).kind) {
            return true;
        }
        let class = |x: Id<GNode>| self.g_nodes[x].identity_class;
        let (mut s1, mut s2) = (Vec::new(), Vec::new());
        self.store_all_bonds_of_kind(c1, ConstraintKind::TANGENT, None, &mut s1);
        self.store_all_bonds_of_kind(c2, ConstraintKind::TANGENT, None, &mut s2);
        if s1.len() <= 2 || s2.len() <= 2 {
            return false;
        }
        let in_class = |x: Id<Bond>, target: i32| {
            let c = class(self.other_node(x));
            c > 0 && c == target
        };
        if !s1.iter().any(|&x| in_class(x, class(c2))) {
            return false;
        }
        let line_class = class(line);
        let view = self.bond_globals().view;
        let angular = self.globals.resolutions.angular;
        let root = |x: Id<Bond>| self.d_nodes[self.bonds[x].d_node].data.root(1);
        s1.iter().filter(|&&x| in_class(x, line_class)).any(|&h1| {
            let l1 = self.bond_geometry(self.other_node(h1));
            s2.iter().filter(|&&x| in_class(x, line_class)).any(|&h2| {
                let l2 = self.bond_geometry(self.other_node(h2));
                let lines = LineRoot::measure(l1.direction(&view), l2.direction(&view), angular);
                (lines.bits()[0] == 1) == (root(h1) == root(h2))
            })
        })
    }

    /// `cp_ll_l_unresolvable(g, a1, a2, a3)` (0xb64340) of the circle `g` with two TANGENT bonds `a1` and `a2` to the
    /// lines l1 and l2, and a COINCIDENT bond `a3` to the line l3 through the centre. O(b³) in the COINCIDENT and
    /// TANGENT bonds of the three lines.
    ///
    /// 1. `false` unless the types are 7, 7, and 6.
    /// 2. If the three lines are fixed (+140 is 0): with p the intersection of l3 and l1, and q the intersection of
    ///    l1 and l2 (`DCM2_lines_intersect`, 0x5caa30, [`crate::construct::midstar::lines_intersect`]), `false` if
    ///    one of the two pairs is parallel. `true` if L > |p − q| (the manager globals +88 of `g`).
    /// 3. The stacks S1 and S2 have the COINCIDENT and TANGENT bonds of l1 and of l2 (`store_all_bonds(6, 7)`,
    ///    0x5ecf80), and S3 the COINCIDENT bonds of l3 (`store_all_bonds(6)`).
    /// 4. For each bond h1 of S1 to a node n with an identity class (+144) more than 0 that is not the class of `g`,
    ///    each bond h2 of S2 to a node in the class of n, and each bond h3 of S3 to a node m that is `concentric` to
    ///    n:
    ///    - A circle n: `true` if h1 and h2 have the type 7, h3 the type 6, and `would_be_to_circle_centre(pair of
    ///      h3, n)`.
    ///    - A point n: `true` if m is in the class of n and the three bonds have the type 6.
    /// 5. Else `false`.
    ///
    /// The loops write nothing, thus the sequence of the stacks does not change the result.
    ///
    /// # Panics
    ///
    /// As [`Self::would_be_to_circle_centre`].
    pub(super) fn cp_ll_l_unresolvable(&self, g: Id<GNode>, a: [Id<Bond>; 3]) -> bool {
        let kind = |x: Id<Bond>| self.d_nodes[self.bonds[x].d_node].kind.0;
        if kind(a[0]) != 7 || kind(a[1]) != 7 || kind(a[2]) != 6 {
            return false;
        }
        let [l1, l2, l3] = a.map(|x| self.other_node(x));
        let fixed = |x: Id<GNode>| self.g_nodes[x].fixed == FixedState::FIXED;
        if fixed(l3) && fixed(l1) && fixed(l2) {
            let view = self.bond_globals().view;
            let [g1, g2, g3] = [l1, l2, l3].map(|x| self.bond_geometry(x));
            let Some(p) = lines_intersect(&g3, &g1, &view) else {
                return false;
            };
            let Some(q) = lines_intersect(&g1, &g2, &view) else {
                return false;
            };
            if self.globals.resolutions.linear > (p - q).length() {
                return true;
            }
        }
        let (s1, s2) = (
            self.coincident_and_tangent_bonds(l1),
            self.coincident_and_tangent_bonds(l2),
        );
        let mut s3 = Vec::new();
        self.store_all_bonds_of_kind(l3, ConstraintKind::COINCIDENT, None, &mut s3);
        let class = |x: Id<GNode>| self.g_nodes[x].identity_class;
        let own = class(g);
        s1.iter().any(|&h1| {
            let n = self.other_node(h1);
            let c = class(n);
            if c <= 0 || c == own {
                return false;
            }
            s2.iter().filter(|&&h2| class(self.other_node(h2)) == c).any(|&h2| {
                s3.iter().any(|&h3| {
                    let m = self.other_node(h3);
                    if !self.concentric(n, m) {
                        return false;
                    }
                    let k = self.geometry(n).kind;
                    if is_circle(k) {
                        let pair = self.bonds[h3].pair.expect("a bond of a d node has a pair (+64)");
                        kind(h1) == 7 && kind(h2) == 7 && kind(h3) == 6 && self.would_be_to_circle_centre(pair, n)
                    } else {
                        let cm = class(m);
                        k == GeometryKind::POINT && cm > 0 && cm == c && kind(h1) == 6 && kind(h2) == 6 && kind(h3) == 6
                    }
                })
            })
        })
    }

    /// `DCM2_g_node::store_all_bonds(COINCIDENT, TANGENT, stack, null)` (0x5ecf80) of `g`: the COINCIDENT bonds, then
    /// the TANGENT bonds of [`Self::store_all_bonds_of_kind`]. O(b) in the bonds of `g` and of its identical nodes.
    ///
    /// The original pushes the two types in one walk, thus its sequence is different. The callers make only tests
    /// that write nothing, and the set of the bonds is the same. The constrained-to-fixed module has its own copy of
    /// the walk in the sequence of the original (`ctf_store_all_bonds`).
    fn coincident_and_tangent_bonds(&self, g: Id<GNode>) -> Vec<Id<Bond>> {
        let mut stack = Vec::new();
        self.store_all_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut stack);
        self.store_all_bonds_of_kind(g, ConstraintKind::TANGENT, None, &mut stack);
        stack
    }

    /// The root of a variable circle `g` with the three bonds `h`: `DCM2_variable_circle_set_g_g_g_root(g, h1, h2,
    /// h3, null, test, null)` (0x9474c0). O(b) in the bonds of the partners, plus the root function.
    ///
    /// 1. A third d node of the type 46 (`PARAMETER_VALUE`) goes to `var_circ_with_param_root`.
    /// 2. A solver of three bonds (the constructor `(3, null)`, 0x58a880) with the geometry of `g`
    ///    ([`GeometrySolver::set_geometry`]). Each bond comes from the loader with the node `g` and no value
    ///    ([`Self::load_into_bond_with_node`]). The star set is null, thus the copies of the geometries are not used.
    /// 3. With the aliases a of the partners: a curve (3) goes to the tests of `dont_change`, unless no alias is 3,
    ///    or the aliases are (3, 0, 0) or (0, 3, 0).
    /// 4. `add_support_relationships` ([`Self::add_support_relationships`]) for the bonds (1, 2), (1, 3), and (2, 3).
    ///    The entries go to [`GeometrySolver::support_relationships`]. An error of a pair makes that list the error:
    ///    the port then does not know the list, and the root functions of the port do not read it.
    /// 5. The root of the solver ([`GeometrySolver::root`]). The copies of the dimension data go back to the d nodes.
    ///    The root runs first on a copy with [`ZeroRadius::Ask`]. If it needs the answer of `allow_zero_radius`
    ///    (`DCM2_r_cp_pp_l`), [`Self::allow_zero_radius`] asks the frustum for the node of the bond that the root
    ///    names (the geometry that moves in that bond), and the root runs again
    ///    ([`Self::run_asking_zero_radius`]).
    ///
    /// # Panics
    ///
    /// For the type 46 and for the curves (task B.3), and as the functions of the steps.
    pub(crate) fn variable_circle_set_g_g_g_root(&mut self, g: Id<GNode>, h: [Id<Bond>; 3], test: bool) -> i32 {
        self.variable_circle_set_g_g_g_root_keep(g, h, test, None)
    }

    /// [`Self::variable_circle_set_g_g_g_root`] with the flag `ok` of the caller (the last argument): the solver
    /// starts with the value of the flag (+1648), and the flag gets the value of the solver after the root.
    ///
    /// # Panics
    ///
    /// As [`Self::variable_circle_set_g_g_g_root`].
    pub(crate) fn variable_circle_set_g_g_g_root_keep(
        &mut self,
        g: Id<GNode>,
        h: [Id<Bond>; 3],
        test: bool,
        ok: Option<&mut bool>,
    ) -> i32 {
        if self.d_nodes[self.bonds[h[2]].d_node].kind.0 == PARAMETER_VALUE {
            not_in_slice(
                "var_circ_with_param_root of DCM2_variable_circle_set_g_g_g_root",
                0x94_7818,
                "B.3",
            );
        }
        let bonds: Vec<BondData<'_>> = h
            .iter()
            .map(|&x| self.load_into_bond_with_node(x, g, false).0)
            .collect();
        let mut solver = GeometrySolver::new(bonds);
        solver.apply = true;
        solver.translate_only = true;
        solver.set_geometry(SolverGeometry::Other(Box::new(self.bond_geometry(g))));
        let alias = [0, 1, 2].map(|i| solver.bonds[i].gm_alias_f().0);
        let plain = !alias.contains(&CURVE) || alias == [CURVE, 0, 0] || alias == [0, CURVE, 0];
        if !plain {
            not_in_slice(
                &format!(
                    "the curve partners (the aliases {alias:?}, the test flag {test}) of \
                     DCM2_variable_circle_set_g_g_g_root"
                ),
                0x94_7798,
                "B.3",
            );
        }
        for (i, j) in [(0, 1), (0, 2), (1, 2)] {
            match self.add_support_relationships(h[i], h[j]) {
                Ok(Some((kind, value))) => {
                    if let Ok(list) = &mut solver.support_relationships {
                        for (bond, other) in [(i, j), (j, i)] {
                            list.push(SupportRelationship {
                                bond,
                                other,
                                kind,
                                value,
                            });
                        }
                    }
                }
                Ok(None) => {}
                Err(reason) => {
                    if solver.support_relationships.is_ok() {
                        solver.support_relationships = Err(reason);
                    }
                }
            }
        }
        // The root asks the frustum (`allow_zero_radius` of the circle) only in one path: a first run on a copy
        // tells if it needs the answer.
        solver.flag = ok.as_deref().copied();
        let root = self.run_asking_zero_radius(&mut solver, |i| self.bonds[h[i]].g_node, GeometrySolver::root);
        if let (Some(ok), Some(value)) = (ok, solver.flag) {
            *ok = value;
        }
        let data = [0, 1, 2].map(|i| solver.bonds[i].dimension);
        for (x, d) in h.into_iter().zip(data) {
            self.store_bond_roots(x, d);
        }
        root
    }

    /// The relationship of two bonds of a node: `DCM2_g_node::add_support_relationships(h1, h2, b1, b2)` (0x904cf0).
    /// The result is the type and the value of the two entries that the original adds (`b1` gets `b2`, then `b2`
    /// gets `b1`), or `None`. O(b) in the bonds of the partners.
    ///
    /// 1. `None` unless each d node has the type 6 or 7, or is a rigid (v node +232, bit 0) DISTANCE.
    /// 2. With p1 and p2 the partners: COINCIDENT if `all_coincident_to(p1, p2)`, or if the identity class of p1
    ///    (+144) is more than 0 and is the class of p2.
    /// 3. Else TANGENT if [`Self::all_tangent_to`] of p1 and p2.
    /// 4. Else, with the two direction classes ([`Self::direction_class`]): `None` if one is null, PARALLEL for one
    ///    class, and else ANGLE with the value of the d node (slot 95, [`Self::solved_value`]) of the bond of
    ///    `DCM2_type_class::constrained(c1, c2, ANGLE, false, false, true)`, or `None` with no bond.
    ///
    /// Measured with `gdb` in `x2_comsol_model1` (step 762): the bonds (1, 3) give COINCIDENT, and the other two pairs
    /// give no entry.
    ///
    /// # Errors
    ///
    /// If step 4 reads the type classes of a make that stopped ([`Self::direction_class`]), and for the stop of
    /// `DCM2_type_class::constrained` (`offset_constrained`, task B.5).
    pub(crate) fn add_support_relationships(
        &self,
        h1: Id<Bond>,
        h2: Id<Bond>,
    ) -> Result<Option<(ConstraintKind, Option<f64>)>, String> {
        let fits = |x: Id<Bond>| {
            let d = &self.d_nodes[self.bonds[x].d_node];
            matches!(d.kind.0, 6 | 7) || (d.rigid && d.kind == ConstraintKind::DISTANCE)
        };
        if !fits(h1) || !fits(h2) {
            return Ok(None);
        }
        let (p1, p2) = (self.other_node(h1), self.other_node(h2));
        let class = self.g_nodes[p1].identity_class;
        if self.all_coincident_to(p1, p2) || (class > 0 && class == self.g_nodes[p2].identity_class) {
            return Ok(Some((ConstraintKind::COINCIDENT, None)));
        }
        if self.all_tangent_to(p1, p2) {
            return Ok(Some((ConstraintKind::TANGENT, None)));
        }
        let Some(c1) = self.direction_class(p1)? else {
            return Ok(None);
        };
        let Some(c2) = self.direction_class(p2)? else {
            return Ok(None);
        };
        if c1 == c2 {
            return Ok(Some((ConstraintKind::PARALLEL, None)));
        }
        let found = self.constrained_by(c1, c2, ConstraintKind::ANGLE.0)?;
        Ok(found.map(|x| (ConstraintKind::ANGLE, Some(self.solved_value(self.bonds[x].d_node)))))
    }

    /// `DCM2_g_node::all_tangent_to(a1, null, null)` (0x5f2710) on `g`: `true` if one TANGENT bond of `g` goes to a
    /// node in the identity class (+144) of `a1`, with a class more than 0. O(b) in the bonds of `g` and of its
    /// identical nodes.
    ///
    /// The original puts the TANGENT bonds on a stack with `store_all_bonds(7, stack, null)` (0x5ecc80,
    /// [`Self::store_all_bonds_of_kind`]). With the null arguments, it reads the stack from the bottom, and the first
    /// bond in the class gives `true`, because its d node (h +56) is not null.
    #[must_use]
    pub(crate) fn all_tangent_to(&self, g: Id<GNode>, a1: Id<GNode>) -> bool {
        let mut stack = Vec::new();
        self.store_all_bonds_of_kind(g, ConstraintKind::TANGENT, None, &mut stack);
        let class = self.g_nodes[a1].identity_class;
        stack.iter().any(|&x| {
            let c = self.g_nodes[self.other_node(x)].identity_class;
            c > 0 && c == class
        })
    }

    /// `DCM2_g_node::direction_class()` (0xb37320): the direction class of `g` in the active types table of its
    /// partition, or `None`. O(1).
    ///
    /// # Errors
    ///
    /// If the make of the types tables of the partition of `g` stopped (`TypesTables::unported`): the result is not
    /// known.
    pub(crate) fn direction_class(&self, g: Id<GNode>) -> Result<Option<Id<TypeClass>>, String> {
        let p = self.partition_of(g);
        let tt = self.active_tt(p);
        if let Some(reason) = self.type_classes.tables.get(&(p, tt)).and_then(|t| t.unported.as_ref()) {
            return Err(format!(
                "DCM2_g_node::direction_class (0xb37320) reads the type classes, but the make of the classes stopped \
                 at {reason}"
            ));
        }
        Ok(self.type_classes.type_class_unchecked(g, GComp::DIRECTION, tt))
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::kinds::ConstraintKind;
    use crate::system::System;
    use crate::system::nodes::{Bond, FixedState, GNode};
    use crate::system::test_app::{Shape, TestApp};
    use crate::system::type_classes::TypesTables;

    /// The arc of `x2_comsol_model1` (step 762): the circle 1, its centre point 2 with a CONCENTRIC, the line 3
    /// through the centre (a COINCIDENT of the centre), the tangent line 4, and the point 5 on the circle and on the
    /// line 3. The result is the system, the nodes, and the three bonds of the stack (the bond of the centre point to
    /// the line 3, the bond of the circle to the line 4, and the bond of the circle to the point 5).
    fn arc() -> (System<TestApp>, [Id<GNode>; 5], [Id<Bond>; 3]) {
        arc_with([
            Shape::Circle([1.8, 1.05], 0.6),
            Shape::Point([1.8, 1.05]),
            Shape::Line([1.8, 1.05], [0.17, 0.98]),
            Shape::Line([2.0, 0.0], [0.39, 0.92]),
            Shape::Point([1.9, 1.64]),
        ])
    }

    /// The nodes and the constraints of [`arc`] with the five shapes `shapes` (the circle 1 to the point 5).
    fn arc_with(shapes: [Shape; 5]) -> (System<TestApp>, [Id<GNode>; 5], [Id<Bond>; 3]) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (a, shape) in (1..).zip(shapes) {
            s.app.shapes.insert(a, shape);
        }
        let n = [1, 2, 3, 4, 5].map(|a| s.add_g(AppPtr::from_addr(a)).expect("add_g gives a node"));
        let add = |s: &mut System<TestApp>, a: usize, kind: DType, x: Id<GNode>, y: Id<GNode>| {
            s.app.dimensions.insert(a, (kind, 0.0));
            let d = s.add_d(AppPtr::from_addr(a), x, y).expect("add_d gives a node");
            s.d_nodes[d].rows = 1;
            s.d_nodes[d].bonds[0]
        };
        let _ = add(&mut s, 10, DType::Concentric, n[0], n[1]);
        let centre = add(&mut s, 11, DType::Coincident, n[1], n[2]);
        let tangent = add(&mut s, 12, DType::Tangent, n[0], n[3]);
        let point = add(&mut s, 13, DType::Coincident, n[0], n[4]);
        let _ = add(&mut s, 14, DType::Coincident, n[4], n[2]);
        (s, n, [centre, tangent, point])
    }

    /// The arc with the line 3 of the centre on the x axis, the tangent line 4 through the origin at 45 degrees, and
    /// the point 5 at `p`. A circle with its centre (t, 0) on the line 3 and tangent to the line 4 has the radius
    /// |t|·sin 45°. Through (x, y) the condition is t²/2 − 2x·t + x² + y² = 0, with the discriminant 2x² − 2y². Thus
    /// a circle exists only if |y| ≤ |x|. The circle and its centre point have one identity class, as in
    /// `x2_comsol_model1`: thus only the bond of the centre is to the centre (+129). The roots of the three d nodes are
    /// 0, with the signs (0, 0, 1): thus the two signed distances of `DCM2_r_cp_pl_l` are 0 and do not move the circle.
    fn crossing(p: [f64; 2]) -> (System<TestApp>, [Id<GNode>; 5], [Id<Bond>; 3]) {
        let half = std::f64::consts::FRAC_1_SQRT_2;
        let (mut s, n, h) = arc_with([
            Shape::Circle([1.0, 0.0], half),
            Shape::Point([1.0, 0.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Line([0.0, 0.0], [half, half]),
            Shape::Point(p),
        ]);
        s.g_nodes[n[0]].identity_class = 3;
        s.g_nodes[n[1]].identity_class = 3;
        for x in h {
            let d = s.bonds[x].d_node;
            s.d_nodes[d].circle_roots = [0; 2];
        }
        (s, n, h)
    }

    #[test]
    fn the_switch_gives_true_before_the_root_or_the_result_of_the_root() {
        // The root of `crossing([0.5, 0.2])` is not −1, thus R is false.
        let (mut s, n, h) = crossing([0.5, 0.2]);
        let o = h.map(|x| s.other_node(x));
        let code = |s: &mut System<TestApp>, code, t| s.unresolvable_circle_code(n[0], h, code, t, o);
        // The code 614656 needs t2 = t3 = 6 for the root.
        assert!(!code(&mut s, 614_656, [6, 6, 6]));
        assert!(code(&mut s, 614_656, [6, 7, 6]));
        assert!(code(&mut s, 2_458_624, [7, 6, 6]));
        // The codes 0 and 1 give `true` for concentric partners, else R.
        assert!(!code(&mut s, 0, [6, 7, 6]));
        assert!(!code(&mut s, 1, [6, 7, 6]));
        for x in [o[0], o[1]] {
            s.g_nodes[x].classes[1] = 5;
        }
        assert!(code(&mut s, 0, [6, 7, 6]));
        assert!(code(&mut s, 1, [6, 7, 6]));
        assert!(!code(&mut s, 784, [6, 7, 6]));
        // A code that the switch does not have gives R.
        assert!(!code(&mut s, 3, [6, 7, 6]));
    }

    #[test]
    fn the_code_615468_gives_true_only_without_a_circle() {
        // The code 615468: the centre to the line 3 (614656 + 784), the tangent line 4 (28), and the point 5 (0).
        // The lines are not perpendicular, thus `cp_pl_l_unresolvable` is false and the root decides.
        let (mut s, n, h) = crossing([0.5, 0.2]);
        assert!(s.would_be_to_circle_centre(h[0], n[0]));
        assert!(!s.would_be_to_circle_centre(h[1], n[0]) && !s.would_be_to_circle_centre(h[2], n[0]));
        assert!(!s.cp_pl_l_unresolvable([h[2], h[1], h[0]]));
        assert!(s.variable_circle_set_g_g_g_root(n[0], h, true) >= 0);
        assert!(!s.unresolvable_circle(n[0], h));
        // The point (0.5, 0.5) on the tangent line: e = 0, the discriminant is 0.125 − 0.125, thus one double root and
        // two equal centres. The root is 4 + 1 + 1 (the second centre is not farther than the first). (f1 − c) · u3 =
        // −0.5 and (m2 − f2) × u2 = √½ do not add 8 or 16.
        let (mut s, n, h) = crossing([0.5, 0.5]);
        assert_eq!(s.variable_circle_set_g_g_g_root(n[0], h, true), 6);
        assert!(!s.unresolvable_circle(n[0], h));
        // The point (0.2, 1): |y| > |x|, thus no circle, the root −1, and an unresolvable circle.
        let (mut s, n, h) = crossing([0.2, 1.0]);
        assert_eq!(s.variable_circle_set_g_g_g_root(n[0], h, true), -1);
        assert!(s.unresolvable_circle(n[0], h));
        // An EQUAL_RADIUS d node gives `false` before the code.
        let (mut s, n, h) = crossing([0.2, 1.0]);
        let d = s.bonds[h[2]].d_node;
        s.d_nodes[d].kind = ConstraintKind(12);
        assert!(!s.unresolvable_circle(n[0], h));
    }

    #[test]
    fn the_code_615441_reads_the_partner_of_the_alias_0_second() {
        // The bonds of the centre (the line 3), of the point 5, and of the tangent line 4: 614656 + 784 + 0 + 1.
        let (mut s, n, h) = crossing([0.2, 1.0]);
        let order = [h[0], h[2], h[1]];
        assert!(s.would_be_to_circle_centre(order[0], n[0]));
        assert!(!s.cp_pl_l_unresolvable([order[1], order[2], order[0]]));
        assert_eq!(s.variable_circle_set_g_g_g_root(n[0], order, true), -1);
        assert!(s.unresolvable_circle(n[0], order));
        // Through the point (0.5, 0.2), a circle exists, thus the root is not −1 and the result is `false`.
        let (mut s, n, h) = crossing([0.5, 0.2]);
        let order = [h[0], h[2], h[1]];
        assert!(s.variable_circle_set_g_g_g_root(n[0], order, true) >= 0);
        assert!(!s.unresolvable_circle(n[0], order));
    }

    #[test]
    fn the_direction_class_of_a_make_that_stopped_is_an_error() {
        let (mut s, n, _) = arc();
        assert_eq!(s.direction_class(n[2]), Ok(None));
        let p = s.partition_of(n[2]);
        let tt = s.active_tt(p);
        let tables = TypesTables {
            unported: Some("a case of the make (0x1, task X.1)".to_owned()),
            ..TypesTables::default()
        };
        s.type_classes.tables.insert((p, tt), tables);
        let reason = s.direction_class(n[2]).expect_err("the make stopped");
        assert!(
            reason.contains("direction_class (0xb37320)") && reason.contains("a case of the make (0x1, task X.1)"),
            "{reason}"
        );
    }

    #[test]
    fn the_lines_that_are_not_perpendicular_give_false() {
        let (mut s, n, h) = arc();
        assert!(!s.cp_pl_l_unresolvable([h[2], h[1], h[0]]));
        // The type of the first bond must be 6 or 7.
        assert!(!s.cp_pl_l_unresolvable([h[1], h[2], h[0]]));
        s.g_nodes[n[3]].classes[0] = 3;
        s.g_nodes[n[2]].classes[0] = -3;
        // The point 5 has COINCIDENT bonds to the circle and to the line 3, with no identity class.
        assert!(!s.cp_pl_l_unresolvable([h[2], h[1], h[0]]));
        // The line 3 in a class gives one of the two partners. A COINCIDENT of the point 5 to the tangent line 4 in
        // its class gives the other.
        s.g_nodes[n[2]].identity_class = 4;
        assert!(!s.cp_pl_l_unresolvable([h[2], h[1], h[0]]));
        s.g_nodes[n[3]].identity_class = 5;
        s.app.dimensions.insert(20, (DType::Coincident, 0.0));
        let d = s.add_d(AppPtr::from_addr(20), n[4], n[3]).expect("add_d gives a node");
        s.d_nodes[d].rows = 1;
        assert!(s.cp_pl_l_unresolvable([h[2], h[1], h[0]]));
        // The two lines in one class count only for the tangent line.
        s.g_nodes[n[2]].identity_class = 5;
        assert!(!s.cp_pl_l_unresolvable([h[2], h[1], h[0]]));
    }

    /// A system with the shapes `shapes` (the application pointers 1 to n) and the constraints `dims`: the type and
    /// the indices of the two nodes. The result is the nodes and the first bond of each d node (the bond of the
    /// first node). The apply-transforms state is 1, the state of a new partition of the original.
    fn build(shapes: &[Shape], dims: &[(DType, usize, usize)]) -> (System<TestApp>, Vec<Id<GNode>>, Vec<Id<Bond>>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.globals.apply_state = crate::model::view::ApplyState(1);
        for (a, &shape) in (1..).zip(shapes) {
            s.app.shapes.insert(a, shape);
        }
        let n: Vec<Id<GNode>> = (1..=shapes.len())
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("add_g gives a node"))
            .collect();
        let mut h = Vec::new();
        for (a, &(kind, x, y)) in (100..).zip(dims) {
            s.app.dimensions.insert(a, (kind, 0.0));
            let d = s.add_d(AppPtr::from_addr(a), n[x], n[y]).expect("add_d gives a node");
            s.d_nodes[d].rows = 1;
            h.push(s.d_nodes[d].bonds[0]);
        }
        (s, n, h)
    }

    #[test]
    fn a_circle_partner_of_cp_pl_l_needs_a_tangent_to_the_class_of_the_tangent_line() {
        // The circle 0 with a TANGENT to the circle 1 and a TANGENT to the line 2. Its centre point 4 is on the line 3.
        let shapes = [
            Shape::Circle([0.0, 0.0], 1.0),
            Shape::Circle([2.0, 0.0], 1.0),
            Shape::Line([0.0, 1.0], [1.0, 0.0]),
            Shape::Line([0.0, 0.0], [0.0, 1.0]),
            Shape::Point([0.0, 0.0]),
        ];
        let dims = [
            (DType::Tangent, 0, 1),
            (DType::Tangent, 0, 2),
            (DType::Coincident, 4, 3),
            (DType::Concentric, 0, 4),
        ];
        let (mut s, n, h) = build(&shapes, &dims);
        s.g_nodes[n[2]].classes[0] = 3;
        s.g_nodes[n[3]].classes[0] = -3;
        s.g_nodes[n[2]].identity_class = 5;
        let a = [h[0], h[1], h[2]];
        assert!(!s.cp_pl_l_unresolvable(a));
        s.app.dimensions.insert(20, (DType::Tangent, 0.0));
        let d = s.add_d(AppPtr::from_addr(20), n[1], n[2]).expect("add_d gives a node");
        s.d_nodes[d].rows = 1;
        assert!(s.cp_pl_l_unresolvable(a));
        // A line partner of the first bond gives `false`.
        assert!(!s.cp_pl_l_unresolvable([h[2], h[1], h[2]]));
    }

    #[test]
    fn two_points_of_cp_pp_l_on_a_line_perpendicular_to_the_line_of_the_centre() {
        // The circle 0 through the points 1 and 2, with its centre point 5 on the line 3. The points 1 and 2 are on
        // the line 4.
        let shapes = [
            Shape::Circle([0.0, 0.0], 1.0),
            Shape::Point([1.0, 0.0]),
            Shape::Point([-1.0, 0.0]),
            Shape::Line([0.0, 0.0], [0.0, 1.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Point([0.0, 0.0]),
        ];
        let dims = [
            (DType::Coincident, 0, 1),
            (DType::Coincident, 0, 2),
            (DType::Coincident, 5, 3),
            (DType::Coincident, 1, 4),
            (DType::Coincident, 2, 4),
            (DType::Concentric, 0, 5),
        ];
        let (mut s, n, h) = build(&shapes, &dims);
        let a = [h[0], h[1], h[2]];
        assert!(!s.cp_pp_l_unresolvable(a), "no identity class of the line 4");
        s.g_nodes[n[4]].identity_class = 9;
        assert_eq!(s.line_through_points(n[1], n[2]), Some(n[4]));
        assert!(!s.cp_pp_l_unresolvable(a), "the lines are not perpendicular");
        s.g_nodes[n[3]].classes[0] = 2;
        s.g_nodes[n[4]].classes[0] = -2;
        assert!(s.cp_pp_l_unresolvable(a));
        // The third bond must have the type 6, and a pair of types that is not in the table gives `false`.
        s.d_nodes[s.bonds[h[2]].d_node].kind = ConstraintKind::TANGENT;
        assert!(!s.cp_pp_l_unresolvable(a));
        s.d_nodes[s.bonds[h[2]].d_node].kind = ConstraintKind::COINCIDENT;
        s.d_nodes[s.bonds[h[1]].d_node].kind = ConstraintKind::DISTANCE;
        assert!(!s.cp_pp_l_unresolvable(a));
    }

    #[test]
    fn a_point_and_a_tangent_of_cp_pp_l_read_the_coincident_bonds_of_the_point() {
        // The circle 0 through the point 1 and tangent to the circle 2, with its centre point 5 on the line 3. The
        // point 4 is the centre of the circle 2.
        let shapes = [
            Shape::Circle([0.0, 0.0], 1.0),
            Shape::Point([1.0, 0.0]),
            Shape::Circle([3.0, 0.0], 2.0),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Point([3.0, 0.0]),
            Shape::Point([0.0, 0.0]),
        ];
        let dims = [
            (DType::Coincident, 0, 1),
            (DType::Tangent, 0, 2),
            (DType::Coincident, 5, 3),
            (DType::Concentric, 2, 4),
            (DType::Concentric, 0, 5),
        ];
        let (mut s, n, h) = build(&shapes, &dims);
        let d = s.bonds[h[3]].d_node;
        s.d_nodes[d].properties |= 2;
        assert_eq!(s.concentric_point(n[2], false), Some(n[4]));
        assert!(!s.cp_pp_l_unresolvable([h[0], h[1], h[2]]));
        // The centre 4 in the class of the point 1, and a COINCIDENT of the point 1 to the line 3 in its class.
        s.g_nodes[n[1]].identity_class = 6;
        s.g_nodes[n[4]].identity_class = 6;
        s.g_nodes[n[3]].identity_class = 7;
        assert!(!s.cp_pp_l_unresolvable([h[0], h[1], h[2]]));
        s.app.dimensions.insert(20, (DType::Coincident, 0.0));
        let line = s.add_d(AppPtr::from_addr(20), n[1], n[3]).expect("add_d gives a node");
        s.d_nodes[line].rows = 1;
        assert!(s.cp_pp_l_unresolvable([h[0], h[1], h[2]]));
        // The sequence (7, 6) gives the same result.
        assert!(s.cp_pp_l_unresolvable([h[1], h[0], h[2]]));
        // A COINCIDENT of the point 1 to a node in the class of the tangent partner gives `true` first.
        s.g_nodes[n[4]].identity_class = 8;
        assert!(!s.cp_pp_l_unresolvable([h[0], h[1], h[2]]));
        s.g_nodes[n[2]].identity_class = 7;
        assert!(s.cp_pp_l_unresolvable([h[0], h[1], h[2]]));
    }

    #[test]
    fn two_tangents_of_cp_pp_l_compare_the_line_root_with_the_two_roots() {
        // The circle 0 tangent to the circles 1 and 2, with its centre point 6 on the line 3. The circles 1 and 2 are
        // tangent to each other, and to the lines 4 and 5 in the class of the line 3.
        let shapes = [
            Shape::Circle([0.0, 0.0], 1.0),
            Shape::Circle([2.0, 0.0], 1.0),
            Shape::Circle([-2.0, 0.0], 1.0),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Line([0.0, 1.0], [1.0, 0.0]),
            Shape::Line([0.0, 1.0], [-1.0, 0.0]),
            Shape::Point([0.0, 0.0]),
        ];
        let dims = [
            (DType::Tangent, 0, 1),
            (DType::Tangent, 0, 2),
            (DType::Coincident, 6, 3),
            (DType::Tangent, 1, 2),
            (DType::Tangent, 1, 4),
            (DType::Tangent, 2, 5),
            (DType::Concentric, 0, 6),
        ];
        let (mut s, n, h) = build(&shapes, &dims);
        let a = [h[0], h[1], h[2]];
        for x in [3, 4, 5] {
            s.g_nodes[n[x]].identity_class = 12;
        }
        assert!(
            !s.cp_pp_l_unresolvable(a),
            "the circle 1 is not tangent to the class of the circle 2"
        );
        s.g_nodes[n[2]].identity_class = 11;
        // The lines 4 and 5 are anti-aligned. `add_d` measures the roots 1 and 2 of the two TANGENT d nodes (the
        // centres are on different sides of the directions), thus the result is `false`.
        let (d4, d5) = (s.bonds[h[4]].d_node, s.bonds[h[5]].d_node);
        assert_eq!((s.d_nodes[d4].data.root(1), s.d_nodes[d5].data.root(1)), (1, 2));
        assert!(!s.cp_pp_l_unresolvable(a));
        // The same roots give `true`.
        s.d_nodes[d5].data.roots[1] = 1;
        assert!(s.cp_pp_l_unresolvable(a));
    }

    #[test]
    fn a_tangent_partner_that_is_not_a_circle_gives_true_for_cp_pp_l() {
        // The circle 0 tangent to the line 1 and to the circle 2, with its centre point 4 on the line 3.
        let shapes = [
            Shape::Circle([0.0, 0.0], 1.0),
            Shape::Line([0.0, 1.0], [1.0, 0.0]),
            Shape::Circle([2.0, 0.0], 1.0),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Point([0.0, 0.0]),
        ];
        let (s, _, h) = build(&shapes, &CENTRE_ON_LINE_3);
        assert!(s.cp_pp_l_unresolvable([h[0], h[1], h[2]]));
        assert!(s.cp_pp_l_unresolvable([h[1], h[0], h[2]]));
    }

    #[test]
    fn two_circles_with_two_tangents_each_give_false() {
        let shapes = [
            Shape::Circle([0.0, 0.0], 1.0),
            Shape::Circle([2.0, 0.0], 1.0),
            Shape::Circle([-2.0, 0.0], 1.0),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Point([0.0, 0.0]),
        ];
        let mut dims = CENTRE_ON_LINE_3.to_vec();
        dims.push((DType::Tangent, 1, 2));
        let (mut s, n, h) = build(&shapes, &dims);
        s.g_nodes[n[2]].identity_class = 11;
        assert!(!s.cp_pp_l_unresolvable([h[0], h[1], h[2]]));
    }

    #[test]
    fn three_fixed_lines_through_one_point_give_true_for_cp_ll_l() {
        // The circle 0 tangent to the lines 1 and 2, with its centre point 4 on the line 3. The three lines go through
        // the origin.
        let shapes = [
            Shape::Circle([2.0, 1.0], 1.0),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Line([0.0, 0.0], [0.6, 0.8]),
            Shape::Line([0.0, 0.0], [0.894_427_190_999_915_9, 0.447_213_595_499_957_9]),
            Shape::Point([2.0, 1.0]),
        ];
        let dims = CENTRE_ON_LINE_3;
        let (mut s, n, h) = build(&shapes, &dims);
        let a = [h[0], h[1], h[2]];
        for x in [1, 2, 3] {
            s.g_nodes[n[x]].fixed = FixedState::FIXED;
        }
        assert!(s.cp_ll_l_unresolvable(n[0], a));
        // The types must be 7, 7, and 6.
        assert!(!s.cp_ll_l_unresolvable(n[0], [h[0], h[2], h[1]]));
        // A free line goes to the walks, which find no node.
        s.g_nodes[n[3]].fixed = FixedState::FREE;
        assert!(!s.cp_ll_l_unresolvable(n[0], a));
        // Two parallel fixed lines give `false`.
        let shapes = [
            Shape::Circle([0.0, 0.0], 1.0),
            Shape::Line([0.0, 1.0], [1.0, 0.0]),
            Shape::Line([0.0, -1.0], [1.0, 0.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Point([0.0, 0.0]),
        ];
        let (mut s, n, h) = build(&shapes, &dims);
        for x in [1, 2, 3] {
            s.g_nodes[n[x]].fixed = FixedState::FIXED;
        }
        assert!(!s.cp_ll_l_unresolvable(n[0], [h[0], h[1], h[2]]));
    }

    #[test]
    fn a_second_circle_with_the_same_supports_gives_true_for_cp_ll_l() {
        // The circle 0 tangent to the lines 1 and 2, with its centre point 4 on the line 3. The circle 5 is tangent to
        // the two lines, and its centre point 6 is on the line 3.
        let shapes = [
            Shape::Circle([2.0, 1.0], 1.0),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Line([0.0, 0.0], [0.6, 0.8]),
            Shape::Line([0.0, 0.0], [0.894_427_190_999_915_9, 0.447_213_595_499_957_9]),
            Shape::Point([2.0, 1.0]),
            Shape::Circle([4.0, 2.0], 2.0),
            Shape::Point([4.0, 2.0]),
        ];
        let mut dims = CENTRE_ON_LINE_3.to_vec();
        dims.extend([
            (DType::Tangent, 1, 5),
            (DType::Tangent, 2, 5),
            (DType::Coincident, 3, 6),
        ]);
        let (mut s, n, h) = build(&shapes, &dims);
        let a = [h[0], h[1], h[2]];
        assert!(!s.cp_ll_l_unresolvable(n[0], a), "no identity class of the circle 5");
        s.g_nodes[n[5]].identity_class = 13;
        assert!(
            !s.cp_ll_l_unresolvable(n[0], a),
            "the circle 5 and the point 6 are not concentric"
        );
        s.g_nodes[n[5]].classes[1] = 21;
        s.g_nodes[n[6]].classes[1] = 21;
        assert!(s.cp_ll_l_unresolvable(n[0], a));
        // The circle 5 in the class of the circle 0 is not a second circle.
        s.g_nodes[n[0]].identity_class = 13;
        assert!(!s.cp_ll_l_unresolvable(n[0], a));
    }

    /// The first three d nodes of the tests of `cp_pp_l_unresolvable` and `cp_ll_l_unresolvable`: the circle 0 with
    /// two bonds to the nodes 1 and 2, and its centre point 4 (a CONCENTRIC) on the line 3.
    const CENTRE_ON_LINE_3: [(DType, usize, usize); 4] = [
        (DType::Tangent, 0, 1),
        (DType::Tangent, 0, 2),
        (DType::Coincident, 4, 3),
        (DType::Concentric, 0, 4),
    ];

    #[test]
    fn a_coincident_partner_gives_a_coincident_relationship() {
        // `all_coincident_to` finds the COINCIDENT of the line 3 to the point 5 only with an identity class.
        let (mut s, n, h) = arc();
        assert!(!s.all_coincident_to(n[2], n[4]));
        s.g_nodes[n[4]].identity_class = 7;
        assert_eq!(
            s.add_support_relationships(h[0], h[2]),
            Ok(Some((ConstraintKind::COINCIDENT, None)))
        );
        // The identity class of the two partners also gives COINCIDENT.
        s.g_nodes[n[2]].identity_class = 4;
        s.g_nodes[n[3]].identity_class = 4;
        assert_eq!(
            s.add_support_relationships(h[0], h[1]),
            Ok(Some((ConstraintKind::COINCIDENT, None)))
        );
    }

    #[test]
    fn a_tangent_partner_gives_a_tangent_relationship() {
        let (mut s, n, h) = arc();
        assert!(!s.all_tangent_to(n[0], n[3]), "no identity class");
        s.g_nodes[n[3]].identity_class = 2;
        assert!(s.all_tangent_to(n[0], n[3]));
        // The point 5 has no TANGENT.
        assert!(!s.all_tangent_to(n[4], n[3]));
        // The bonds of a TANGENT and of a COINCIDENT of the circle: with the point 5 in the identity class of the
        // circle, the line 4 has a TANGENT to that class.
        s.g_nodes[n[4]].identity_class = 9;
        s.g_nodes[n[0]].identity_class = 9;
        assert_eq!(
            s.add_support_relationships(h[1], h[2]),
            Ok(Some((ConstraintKind::TANGENT, None)))
        );
    }

    #[test]
    fn a_distance_that_is_not_rigid_gives_no_relationship() {
        let (mut s, n, h) = arc();
        s.app.dimensions.insert(20, (DType::Distance, 1.0));
        let d = s.add_d(AppPtr::from_addr(20), n[0], n[1]).expect("add_d gives a node");
        let x = s.d_nodes[d].bonds[0];
        assert_eq!(s.add_support_relationships(x, h[1]), Ok(None));
        s.d_nodes[d].rigid = true;
        s.g_nodes[n[1]].identity_class = 5;
        s.g_nodes[n[3]].identity_class = 5;
        assert_eq!(
            s.add_support_relationships(x, h[1]),
            Ok(Some((ConstraintKind::COINCIDENT, None)))
        );
    }
}
