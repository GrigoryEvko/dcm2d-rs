//! The circle loop of `DCM2_strip_zero_diamonds` (0x37d230, decompiled lines 302 to 780): the rules after the search
//! of `DCM2_zero_diamonds::find_all_diamonds` (0x37cfa0).
//!
//! The loop walks `unknown_list` from the head. Each circle (the type 2 or 12) that does not have the flag of the loop
//! gets two rules, and then `set_flag_on_identicals` (0x5efc50) puts the flag on the circle and on its identicals:
//!
//! 1. The rule of the COINCIDENT points ([`System::zero_diamond_circle_points`]): three points of the circle C that
//!    are also on a different circle X make C and X one circle.
//! 2. The rule of the TANGENT circles ([`System::zero_diamond_tangent_circles`]): a circle W that is tangent to C and
//!    goes through two points of C (`DCM2_zero_circle_diam_1_data::make_decision`, 0x36a800).
//!
//! The function adds the count of the acts of the two rules to the count of the search. A sum more than 0 starts the
//! rules of `prune_overconstrained` again.
//!
//! Measured with `gdb` in the COMSOL model of the seed 27066 (size 30): in the solve after `DCM_add_d(app#54)`, the
//! search finds one diamond. Then the rule of the points makes an IDENTICAL of the circles app#2 and app#26 (abort
//! 1668), through the points app#9, app#11, and app#15 (the second test of the rule). In that model the rule calls
//! `DCM2_arm::between_fixed` 20 times and each `DCM2_st_zero_diamond` 2 times, and `allowed_merge` and
//! `make_decision` do not occur. In the nine `x2_comsol` scenarios, the loop gets to no `DCM2_arm::between_fixed`.

use std::collections::HashSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use crate::construct::bond::BondData;
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::NodeList;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::temp_move_transforms::TempMoveTransforms;
use crate::system::zero_tangent_triangle::touch_point;
use crate::system::{Partition, System};

/// The bit 1 of the d node flag word +296: a d node between two fixed geometries
const D_BETWEEN_FIXED: u32 = 2;

/// Panic for a path of the circle loop that the measured models do not take.
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) of the circle loop of DCM2_strip_zero_diamonds comes with task G.7")
}

/// A `DCM2_arm` (constructor 0x36a160) of the bond `h`: the node of `h` (+0), the node at the other end (+8), and the
/// bond (+16). The bond data (+32) is `DCM2_collect_bond_data` of `h` ([`System::arm_bond_data`]).
#[derive(Clone, Copy, Debug)]
struct Arm {
    /// The node of the bond (+0)
    near: Id<GNode>,
    /// The node at the other end of the bond (+8)
    far: Id<GNode>,
    /// The bond (+16)
    bond: Id<Bond>,
}

/// The act of one pair of arms of the rule of the COINCIDENT points.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DiamondAct {
    /// The IDENTICAL of the two points of the first test (decompiled line 471). The walk goes on with the next bond a
    /// (`LABEL_66`, then `LABEL_20`).
    Points,
    /// The COINCIDENT of the two circles of the second test (decompiled line 536). The walk goes on with the next bond
    /// b (`LABEL_50`).
    Circles,
}

/// The state of the circle loop that the rules read.
#[derive(Clone, Copy, Debug)]
struct Loop<'a> {
    /// The nodes with the flag of the loop (`set_flag_on_identicals`, 0x5efc50)
    flagged: &'a HashSet<Id<GNode>>,
    /// The d node list of the new d nodes: `system_dimension_list` (+144) of the partition
    list: Id<NodeList<DNode>>,
}

/// The middle of the two points: `(a + b) * 0.5`, as `D3U_vec2::operator+` and `operator*` give it. O(1).
fn mid(a: Vec2, b: Vec2) -> Vec2 {
    (a + b) * 0.5
}

/// `DCM2_st_zero_diamond(a1, a2, a3, a4)` (0xa839e0): `true` if the two pairs of bonds (`a1` with `a3`, and `a2` with
/// `a4`) cross the line of their circle centres at the same side. O(1).
///
/// 1. m1 is the middle of the touch points of `a3` and `a1`, and m2 the middle of the touch points of `a4` and `a2`
///    ([`touch_point`], in this sequence). c1 is the middle of the values (slot 53) of the geometries that move of
///    `a1` and `a2`, and c2 the middle of the values of `a3` and `a4`.
/// 2. The result is `false` if the linear resolution L is more than e = |c1 − c2|, or if |m1 − m2| is more than e
///    (`comisd` with `jbe`, thus a NaN continues).
/// 3. The result is `((m2 − c1) × (c2 − c1)) · ((m1 − c1) × (c2 − c1)) > 0`.
fn st_zero_diamond(a1: &BondData, a2: &BondData, a3: &BondData, a4: &BondData) -> bool {
    let linear = a1.globals.linear;
    let m1 = mid(touch_point(a1), touch_point(a3));
    let m2 = mid(touch_point(a2), touch_point(a4));
    let c1 = mid(a1.moving().value(a1.view()), a2.moving().value(a2.view()));
    let c2 = mid(a3.moving().value(a3.view()), a4.moving().value(a4.view()));
    let e = (c1 - c2).length();
    if linear > e || (m1 - m2).length() > e {
        return false;
    }
    let first = (m1 - c1).cross(c2 - c1);
    (m2 - c1).cross(c2 - c1) * first > 0.0
}

/// `DCM2_st_zero_diamond(a1, ..., a6)` (0xa83e60): `true` if the three circles of `a1`, `a3`, and `a5` and the three
/// circles of `a2`, `a4`, and `a6` through the same three points can be one circle. O(1).
///
/// d1, d2, and d3 are the means of the distances of the partners (`gm_value_f`) of the pairs (`a1`, `a3`) with (`a2`,
/// `a4`), (`a3`, `a5`) with (`a4`, `a6`), and (`a1`, `a5`) with (`a2`, `a6`). With L the linear resolution, s is d1 if
/// L ≥ d1 − d2 (`cmpge` and `blendv`, thus a NaN selects d2), else d2. Then the result s is s if L ≥ s − d3, else d3.
/// e is a third of the sum of the distances of the centres (slot 53) of the pairs (`a1`, `a2`), (`a3`, `a4`), and
/// (`a5`, `a6`), and r is a third of r1 − r2 + r3 − r4 + r5 − r6 (slot 54). The result is s − (e + r) > −L.
fn st_zero_diamond_6(bonds: [&BondData; 6]) -> bool {
    let [a1, a2, a3, a4, a5, a6] = bonds;
    let linear = a1.globals.linear;
    let distance = |x: &BondData, y: &BondData| (x.gm_value_f() - y.gm_value_f()).length();
    let d1 = (distance(a1, a3) + distance(a2, a4)) * 0.5;
    let d2 = (distance(a3, a5) + distance(a4, a6)) * 0.5;
    let d3 = (distance(a1, a5) + distance(a2, a6)) * 0.5;
    let s = if linear >= d1 - d2 { d1 } else { d2 };
    let s = if linear >= s - d3 { s } else { d3 };
    let centre = |x: &BondData| x.moving().value(x.view());
    let e = (centre(a1) - centre(a2)).length() + (centre(a3) - centre(a4)).length();
    let e3 = (centre(a5) - centre(a6)).length();
    let radii = a1.radius() - a2.radius() + a3.radius() - a4.radius() + a5.radius();
    s - ((e + e3) / 3.0 + (radii - a6.radius()) / 3.0) > -linear
}

impl<F: Application> System<F> {
    /// The circle loop of `DCM2_strip_zero_diamonds` (0x37d230) on the nodes `nodes` of `unknown_list` of `p`: the
    /// count of the acts of the two rules. O(n·b⁴) for n circles with b COINCIDENT bonds, plus the acts.
    ///
    /// # Panics
    ///
    /// For the paths of the two rules that no measured model takes.
    pub(crate) fn zero_diamond_circles(&mut self, p: Id<Partition>, nodes: &[Id<GNode>]) -> i32 {
        let list = self.partitions[p].system_dimensions;
        let mut flagged = HashSet::new();
        let mut count = 0;
        for &v in nodes {
            if flagged.contains(&v) || !matches!(self.geometry(v).kind.0, 2 | 12) {
                continue;
            }
            let state = Loop {
                flagged: &flagged,
                list,
            };
            count += self.zero_diamond_circle_points(p, v, state);
            count += self.zero_diamond_tangent_circles(v, state);
            self.flag_active_identicals(v, &mut flagged);
        }
        count
    }

    /// `store_all_active(kind)` of `g` from the top of the stack: the index 0 is the top, as the original reads the
    /// stack. O(b).
    fn zero_diamond_stack(&self, g: Id<GNode>, kind: ConstraintKind) -> Vec<Id<Bond>> {
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(g, kind, None, &mut stack);
        stack.reverse();
        stack
    }

    /// The `DCM2_arm` of the bond `h` (0x36a160). O(1).
    fn arm(&self, h: Id<Bond>) -> Arm {
        Arm {
            near: self.bonds[h].g_node,
            far: self.other_node(h),
            bond: h,
        }
    }

    /// The `DCM2_arm` of the pair of the bond `h`: the arm from the node at the other end of `h`. O(1).
    fn pair_arm(&self, h: Id<Bond>) -> Arm {
        self.arm(self.bonds[h].pair.expect("a bond of a d node has a pair"))
    }

    /// The bond data of an arm (+32): `DCM2_collect_bond_data` (0x61e030), slot 326 with no value. O(1).
    fn arm_bond_data(&self, arm: Arm) -> BondData<'_> {
        self.load_into_bond(arm.bond, false).0
    }

    /// `DCM2_arm::between_fixed()` (0x36a1c0): `true` if the two nodes of the arm are fixed (+140 is 0). Else slot
    /// 262 of the d node of the bond (`internal_to_set`, [`Self::internal_to_set`]). O(1).
    fn arm_between_fixed(&self, arm: Arm) -> bool {
        if self.g_nodes[arm.near].fixed.0 != 0 || self.g_nodes[arm.far].fixed.0 != 0 {
            self.internal_to_set(self.bonds[arm.bond].d_node)
        } else {
            true
        }
    }

    /// `true` if the node is not fixed (+140 is not 0). O(1).
    fn not_fixed(&self, g: Id<GNode>) -> bool {
        self.g_nodes[g].fixed.0 != 0
    }

    /// The rule of the COINCIDENT points for the circle C (`v`, decompiled lines 322 to 622 of 0x37d230). The result is
    /// the count of the acts. O(b⁴) for b COINCIDENT bonds of the nodes.
    ///
    /// S is `store_all_active(COINCIDENT)` of C. For each bond a of S that is not passive (+52), with the arm (C1, P1)
    /// of a, and each later bond b of S that is not passive, with the arm (C2, P2) of b and P2 not in the identity
    /// class (+144, more than 0) of P1: [`Self::zero_diamond_circle_pair`]. An act of the first test of that pair
    /// stops the walk of the bonds b after a, and an act of the second test continues with the next b.
    ///
    /// # Panics
    ///
    /// As [`Self::zero_diamond_circle_pair`].
    fn zero_diamond_circle_points(&mut self, p: Id<Partition>, v: Id<GNode>, state: Loop) -> i32 {
        let stack = self.zero_diamond_stack(v, ConstraintKind::COINCIDENT);
        let mut count = 0;
        for (i, &a) in stack.iter().enumerate() {
            if self.bonds[a].passive {
                continue;
            }
            let arm_a = self.arm(a);
            for j in i + 1..stack.len() {
                let b = stack[j];
                if self.bonds[b].passive {
                    continue;
                }
                let arm_b = self.arm(b);
                let class = self.g_nodes[arm_b.far].identity_class;
                if class > 0 && class == self.g_nodes[arm_a.far].identity_class {
                    continue;
                }
                match self.zero_diamond_circle_pair(p, &stack, j, [arm_a, arm_b], state) {
                    Some(DiamondAct::Points) => {
                        count += 1;
                        break;
                    }
                    Some(DiamondAct::Circles) => count += 1,
                    None => {}
                }
            }
        }
        count
    }

    /// The tests and the act of the pair of the arms (C1, P1) and (C2, P2) of the bonds `stack[..j]` and `stack[j]`
    /// (decompiled lines 384 to 600). The result is the act, or `None`. O(b³) for b COINCIDENT bonds.
    ///
    /// For each bond of `store_all_active(COINCIDENT)` of P1, the arm (X, P1') of its pair: X is a circle without the
    /// flag of the loop and not in the identity class of C1, the arm is not between fixed nodes
    /// ([`Self::arm_between_fixed`]), and `allowed_implication(C1, X)`. For each bond of the stack of P2, the arm (Y,
    /// P2') of its pair: Y has the identity class of X, and the arm is not between fixed nodes. For each bond k after
    /// `j` in `stack` (also a passive one) with the arm (C3, P3), and P3 not in the class of P1 or P2: for each bond of
    /// the stack of P3, the arm (Z, P3') of its pair, Z in the class of X and the arm not between fixed nodes:
    ///
    /// 1. The first test: [`st_zero_diamond`] of the bond data of a, b, X, and Y, C1 or P1 not fixed, slot 262 of the
    ///    d node of a false, the arms of b, X, and Y not between fixed nodes, `allowed_implication(P1, P2)`, and no
    ///    `causes_tc_contradiction(P1, P2, IDENTICAL)`. Then `DCM2_g_node_util::allowed_merge(P1, P2, C1, X)`
    ///    (0x60b9d0, [`Self::allowed_merge`]) decides the act: `make_constraint(P1, IDENTICAL, P2,
    ///    system_dimension_list, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0, [`Self::make_identical`]) and
    ///    slot 58 (`prune(14)`) of the d nodes of Y and of b ([`DiamondAct::Points`]).
    /// 2. The second test: [`st_zero_diamond_6`] of the bond data of a, X, b, Y, k, and Z, X or P1' not fixed, slot
    ///    262 of the d node of X false, Y or P2' not fixed, slot 262 of the d node of Y false, and the arm of Z not
    ///    between fixed nodes. Then C1 and X are not two members of one set (`my_set`), `allowed_implication(C1, X)`,
    ///    no `causes_tc_contradiction(C1, X, COINCIDENT)`, and one of the two has no fixed set (`fixed_set`). The act:
    ///    `make_constraint(C1, X, COINCIDENT, system_dimension_list, null, true, null, true, NOT_SPECIFIED, 3, false)`
    ///    (0x5f0ff0) and slot 58 (`prune(14)`) of the d nodes of X, Y, and Z ([`DiamondAct::Circles`]).
    ///
    /// # Panics
    ///
    /// As [`Self::causes_identical_contradiction`] and the acts.
    fn zero_diamond_circle_pair(
        &mut self,
        p: Id<Partition>,
        stack: &[Id<Bond>],
        j: usize,
        [arm_a, arm_b]: [Arm; 2],
        state: Loop,
    ) -> Option<DiamondAct> {
        let class = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        let (c1, p1, p2) = (arm_a.near, arm_a.far, arm_b.far);
        for e in self.zero_diamond_stack(p1, ConstraintKind::COINCIDENT) {
            let arm_x = self.pair_arm(e);
            let x = arm_x.near;
            let x_class = class(self, x);
            if !matches!(self.geometry(x).kind.0, 2 | 12)
                || state.flagged.contains(&x)
                || (x_class > 0 && x_class == class(self, c1))
                || self.arm_between_fixed(arm_x)
                || !self.allowed_implication(c1, x)
            {
                continue;
            }
            for f in self.zero_diamond_stack(p2, ConstraintKind::COINCIDENT) {
                let arm_y = self.pair_arm(f);
                let y_class = class(self, arm_y.near);
                if !(y_class > 0 && y_class == x_class && !self.arm_between_fixed(arm_y)) {
                    continue;
                }
                for &k in &stack[j + 1..] {
                    let arm_k = self.arm(k);
                    let k_class = class(self, arm_k.far);
                    if k_class > 0 && (k_class == class(self, p1) || k_class == class(self, p2)) {
                        continue;
                    }
                    for g in self.zero_diamond_stack(arm_k.far, ConstraintKind::COINCIDENT) {
                        let arm_z = self.pair_arm(g);
                        let z_class = class(self, arm_z.near);
                        if !(z_class > 0 && z_class == x_class && !self.arm_between_fixed(arm_z)) {
                            continue;
                        }
                        let shape = {
                            let [a, b, x_data, y_data] =
                                [arm_a, arm_b, arm_x, arm_y].map(|arm| self.arm_bond_data(arm));
                            st_zero_diamond(&a, &b, &x_data, &y_data)
                        };
                        let d_a = self.bonds[arm_a.bond].d_node;
                        if shape
                            && (self.not_fixed(c1) || self.not_fixed(p1))
                            && !self.internal_to_set(d_a)
                            && !self.arm_between_fixed(arm_b)
                            && !self.arm_between_fixed(arm_x)
                            && !self.arm_between_fixed(arm_y)
                            && self.allowed_implication(p1, p2)
                        {
                            let tt = self.active_tt(p);
                            if !self.causes_identical_contradiction(p1, p2, tt)
                                && self.allowed_merge(p1, p2, c1, arm_x.near)
                            {
                                self.make_identical(p, p1, p2, state.list);
                                for arm in [arm_y, arm_b] {
                                    self.prune_concentric_coincident(self.bonds[arm.bond].d_node);
                                }
                                return Some(DiamondAct::Points);
                            }
                        }
                        if self.zero_diamond_second_test(p, [arm_a, arm_x, arm_b, arm_y, arm_k, arm_z]) {
                            let pruned = [arm_x, arm_y, arm_z].map(|arm| self.bonds[arm.bond].d_node);
                            self.make_identical_circles_of_diamond(p, c1, x, state.list);
                            for d in pruned {
                                self.prune_concentric_coincident(d);
                            }
                            return Some(DiamondAct::Circles);
                        }
                    }
                }
            }
        }
        None
    }

    /// The second test of [`Self::zero_diamond_circle_pair`] for the arms a, X, b, Y, k, and Z, in this sequence
    /// (decompiled lines 493 to 532). The result is `true` if the act follows. O(1), plus the tests.
    ///
    /// # Panics
    ///
    /// As [`Self::causes_identical_contradiction`].
    fn zero_diamond_second_test(&mut self, p: Id<Partition>, arms: [Arm; 6]) -> bool {
        let [arm_a, arm_x, _, arm_y, _, arm_z] = arms;
        let data = arms.map(|arm| self.arm_bond_data(arm));
        let shape = st_zero_diamond_6([&data[0], &data[1], &data[2], &data[3], &data[4], &data[5]]);
        let d_of = |s: &Self, arm: Arm| s.bonds[arm.bond].d_node;
        if !shape
            || !(self.not_fixed(arm_x.near) || self.not_fixed(arm_x.far))
            || self.internal_to_set(d_of(self, arm_x))
            || !(self.not_fixed(arm_y.near) || self.not_fixed(arm_y.far))
            || self.internal_to_set(d_of(self, arm_y))
            || self.arm_between_fixed(arm_z)
        {
            return false;
        }
        let (c1, x) = (arm_a.near, arm_x.near);
        let set = self.my_set(c1);
        if set == self.my_set(x) && set.is_some() {
            return false;
        }
        if !self.allowed_implication(c1, x) {
            return false;
        }
        let tt = self.active_tt(p);
        if self.causes_identical_contradiction(c1, x, tt) {
            return false;
        }
        self.fixed_set_node(c1, None).is_none() || self.fixed_set_node(x, None).is_none()
    }

    /// The act of the second test: `make_constraint(C1, X, COINCIDENT, list, null, true, null, true, NOT_SPECIFIED,
    /// 3, false)` (0x5f0ff0, decompiled line 536). The d node constructor, slot 39 (`just_constructed`), slot 51
    /// (`initialise`) with slot 210 (`update_type_classes`), and then `prune_identity_class` for the new identity.
    /// The direct call has no class step and no slot 253 of `make_constraint(IDENTICAL)` (0x5f12d0). O(n) in the
    /// identity class.
    ///
    /// # Panics
    ///
    /// As [`Self::update_type_classes_of_new_d`] and [`Self::prune_identity_class_of_new`].
    fn make_identical_circles_of_diamond(
        &mut self,
        p: Id<Partition>,
        c1: Id<GNode>,
        x: Id<GNode>,
        list: Id<NodeList<DNode>>,
    ) {
        let d = self.make_unpruned_constraint(c1, x, ConstraintKind::COINCIDENT, list);
        self.update_type_classes_of_new_d(p, d);
        if self.d_nodes[d].flags & 1 != 0 {
            let class = self.g_nodes[x].identity_class;
            self.prune_identity_class_of_new(c1, class, d);
        }
    }

    /// The rule of the TANGENT circles for the circle C (`v`, decompiled lines 640 to 770). The result is the count
    /// of the acts. O(t·b²) for t TANGENT bonds and b COINCIDENT bonds.
    ///
    /// For each bond t of `store_all_active(TANGENT)` of C, from the top, to a circle W (the type 2 or 12) not in the
    /// identity class of C and without the flag of the loop: the walk of the stack U of `store_all_active(COINCIDENT)`
    /// of C. For each bond u to a point Q whose d node is not between fixed nodes (bit 1 of +296) and with
    /// `coincident_to(Q, W, &d1)` and d1 not between fixed nodes, each later bond u2 of U to a point R not in the class
    /// of Q, with its d node and its `coincident_to(R, W, &d2)` not between fixed nodes, gets the decision
    /// ([`Self::zero_circle_diam_decision`]) in a `DCM2_temp_move_transforms` with the byte +1088 of (C, W, Q, R). A
    /// decision `true` counts, and stops the walk of u2. The walk of U stops after u if C and W have one identity
    /// class.
    ///
    /// # Panics
    ///
    /// As [`Self::zero_circle_diam_decision`].
    fn zero_diamond_tangent_circles(&mut self, v: Id<GNode>, state: Loop) -> i32 {
        let between_fixed = |s: &Self, d: Id<DNode>| s.d_nodes[d].flags & D_BETWEEN_FIXED != 0;
        let class = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        let mut count = 0;
        for t in self.zero_diamond_stack(v, ConstraintKind::TANGENT) {
            let w = self.other_node(t);
            let w_class = class(self, w);
            if !matches!(self.geometry(w).kind.0, 2 | 12)
                || (w_class > 0 && w_class == class(self, v))
                || state.flagged.contains(&w)
            {
                continue;
            }
            let tangent = self.bonds[t].d_node;
            let points = self.zero_diamond_stack(v, ConstraintKind::COINCIDENT);
            for (i, &u) in points.iter().enumerate() {
                let q = self.other_node(u);
                let d_u = self.bonds[u].d_node;
                let found = (self.geometry(q).kind.0 == 0 && !between_fixed(self, d_u))
                    .then(|| self.coincident_d_node(q, w))
                    .flatten()
                    .filter(|&d1| !between_fixed(self, d1));
                let Some(d1) = found else {
                    continue;
                };
                for &u2 in &points[i + 1..] {
                    let r = self.other_node(u2);
                    let r_class = class(self, r);
                    if self.geometry(r).kind.0 != 0 || (r_class > 0 && r_class == class(self, q)) {
                        continue;
                    }
                    let d_u2 = self.bonds[u2].d_node;
                    if between_fixed(self, d_u2) {
                        continue;
                    }
                    let Some(d2) = self.coincident_d_node(r, w).filter(|&d2| !between_fixed(self, d2)) else {
                        continue;
                    };
                    let mut moves = TempMoveTransforms::reapplying();
                    self.temp_move_apply_to(&mut moves, [Some(v), Some(w), Some(q), Some(r)]);
                    let decision = CircleDiameter {
                        points: [q, r],
                        circles: [v, w],
                        point_bonds: [d_u, d_u2],
                        circle_bonds: [d1, d2],
                        tangent,
                        list: state.list,
                    };
                    let made = self.zero_circle_diam_decision(&decision);
                    self.temp_move_release(moves);
                    if made {
                        count += 1;
                        break;
                    }
                }
                let v_class = class(self, v);
                if v_class > 0 && v_class == class(self, w) {
                    break;
                }
            }
        }
        count
    }

    /// `DCM2_zero_circle_diam_1_data::make_decision()` (0x36a800) of `data`. The result is `true` after an act.
    /// O(1), plus the tests.
    ///
    /// 1. With `allowed_implication(Q, R)`, `DCM2_g_node_util::allowed_merge(Q, R, C, W)` (0x60b9d0) decides the
    ///    IDENTICAL of the two points: a named stop.
    /// 2. Else the result is `false` if the TANGENT d node is between fixed nodes (bit 1 of +296) or if
    ///    `allowed_implication(C, W)` is `false`.
    /// 3. If C and W are not two members of one set (`my_set`) and one of the two has no fixed set (`fixed_set`),
    ///    `DCM2_g_node_util::allowed_circles_merge(C, W)` (0x605b40) decides the IDENTICAL of the two circles: a named
    ///    stop. Else the result is `false`.
    ///
    /// # Panics
    ///
    /// For `allowed_merge` and `allowed_circles_merge`.
    fn zero_circle_diam_decision(&self, data: &CircleDiameter) -> bool {
        let [q, r] = data.points;
        let [c, w] = data.circles;
        if self.allowed_implication(q, r) {
            not_ported(
                "DCM2_g_node_util::allowed_merge of DCM2_zero_circle_diam_1_data::make_decision (0x36a800)",
                0x60_b9d0,
            );
        }
        if self.d_nodes[data.tangent].flags & D_BETWEEN_FIXED != 0 || !self.allowed_implication(c, w) {
            return false;
        }
        let set = self.my_set(c);
        if (set != self.my_set(w) || set.is_none())
            && (self.fixed_set_node(c, None).is_none() || self.fixed_set_node(w, None).is_none())
        {
            not_ported(
                "DCM2_g_node_util::allowed_circles_merge of DCM2_zero_circle_diam_1_data::make_decision (0x36a800)",
                0x60_5b40,
            );
        }
        let _ = (data.point_bonds, data.circle_bonds, data.list);
        false
    }
}

/// `DCM2_zero_circle_diam_1_data` (the array v124 of 0x37d230): the input of `make_decision` (0x36a800).
#[derive(Debug)]
struct CircleDiameter {
    /// The points Q and R (+0, +8)
    points: [Id<GNode>; 2],
    /// The circle C and the tangent circle W (+16, +24)
    circles: [Id<GNode>; 2],
    /// The COINCIDENT d nodes of C to Q and to R (+32, +40)
    point_bonds: [Id<DNode>; 2],
    /// The COINCIDENT d nodes of Q and R to W (+48, +56)
    circle_bonds: [Id<DNode>; 2],
    /// The TANGENT d node of C and W (+64)
    tangent: Id<DNode>,
    /// The d node list of the new d nodes (+72): `system_dimension_list`
    list: Id<NodeList<DNode>>,
}
