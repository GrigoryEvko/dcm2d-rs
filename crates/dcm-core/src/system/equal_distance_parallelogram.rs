//! `distances_block_paralellogram(a1, ..., a8)` (0x8c7a10), the static test of `imply_ed_constraints_case_1`
//! (0x8cac90): a DISTANCE between the sides of a parallelogram of four points blocks the implied PARALLEL.
//!
//! The callees are the statics `stack_coi_lines_and_original_point` (0x8c4290), `one_distance` (0x8c29c0 and its
//! clone 0x8c28e0), `geoms_distanced` (0x8be2c0), and `lines_distanced` (0x8be3b0).

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::System;
use super::nodes::GNode;
use super::type_classes::{GComp, TypeClass};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

/// The d node type 16 (`PATTERNED`) of the bond loop of `one_distance`
const PATTERNED: i32 = 16;

/// The flag of `DCM2_auto_reset_flag` (0x3309e0) that `set_flag_tc_identical` (0x5efec0) writes: on the type class
/// of a node, or on the node and its identicals if the node has no class.
#[derive(Default)]
struct TcFlag {
    /// The type classes with the flag
    classes: HashSet<Id<TypeClass>>,
    /// The nodes with the flag
    nodes: HashSet<Id<GNode>>,
}

impl<F: Application> System<F> {
    /// `distances_block_paralellogram(a1, a2, a3, a4, a5, a6, a7, a8)` (0x8c7a10) of the points `points` (a1 thru
    /// a4) and the lines `lines` (a5 thru a8). O(s²·b) in the sizes s of the four stacks and the bonds b of their
    /// nodes.
    ///
    /// 1. The four lines get the flag of `DCM2_auto_reset_flag(a1)` (`set_flag_tc_identical`,
    ///    [`Self::set_flag_tc_identical`]).
    /// 2. S1 thru S4 are the stacks of `stack_coi_lines_and_original_point` of a1 thru a4
    ///    ([`Self::stack_coi_lines_and_original_point`]).
    /// 3. For each X of S4, from the top: for each Y of S3 with `one_distance(Y, X)` (the clone 0x8c28e0, which does
    ///    not read its third argument), L is Y if Y is a line, else X if X is a line, else null. Then a pair (P, Q)
    ///    of S1 and S2 with `one_distance(P, Q, L)` gives `true`. Then the same for each Y of S2, with the pairs of
    ///    S1 and S3.
    /// 4. Else the result is `false`.
    ///
    /// # Panics
    ///
    /// For the reads of the type classes of a make that stopped (`TypeClasses::type_class`).
    pub(crate) fn distances_block_paralellogram(&self, points: [Id<GNode>; 4], lines: [Id<GNode>; 4]) -> bool {
        let mut flag = TcFlag::default();
        for g in lines {
            self.set_flag_tc_identical(g, &mut flag);
        }
        let [s1, s2, s3, s4] = points.map(|a| self.stack_coi_lines_and_original_point(a, &flag));
        let line = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::LINE;
        let side = |y: Id<GNode>, x: Id<GNode>| {
            if line(y) {
                Some(y)
            } else if line(x) {
                Some(x)
            } else {
                None
            }
        };
        let pairs = |a: &[Id<GNode>], b: &[Id<GNode>], l: Option<Id<GNode>>| {
            a.iter().any(|&p| b.iter().any(|&q| self.one_distance(p, q, l)))
        };
        for &x in &s4 {
            for &y in &s3 {
                if self.one_distance(y, x, None) && pairs(&s1, &s2, side(y, x)) {
                    return true;
                }
            }
            for &y in &s2 {
                if self.one_distance(y, x, None) && pairs(&s1, &s3, side(y, x)) {
                    return true;
                }
            }
        }
        false
    }

    /// `DCM2_g_node::set_flag_tc_identical(flag)` (0x5efec0): the type class of `g` (`DCM2_g_node::type_class`,
    /// 0xb39120: the class of the component of its geometry type in the active types table) gets the flag. A node with
    /// no class and no flag gets the flag on itself and on its identicals (`set_flag_on_identicals`, 0x5efc50). O(n +
    /// b) in the identicals.
    fn set_flag_tc_identical(&self, g: Id<GNode>, flag: &mut TcFlag) {
        if let Some(class) = self.own_type_class(g) {
            flag.classes.insert(class);
        } else if !flag.nodes.contains(&g) {
            self.flag_active_identicals(g, &mut flag.nodes);
        }
    }

    /// `DCM2_g_node::is_tc_flagged(flag)` (0x5efff0): the flag of the type class of `g`, or of `g` if it has no class.
    /// O(1).
    fn is_tc_flagged(&self, g: Id<GNode>, flag: &TcFlag) -> bool {
        match self.own_type_class(g) {
            Some(class) => flag.classes.contains(&class),
            None => flag.nodes.contains(&g),
        }
    }

    /// `DCM2_g_node::type_class()` (0xb39120): the class of `g` for the component of its geometry type
    /// (`DCM2_g_node::g_comp`, 0x27b2a0) in the active types table of its partition. O(1).
    pub(in crate::system) fn own_type_class(&self, g: Id<GNode>) -> Option<Id<TypeClass>> {
        self.node_class(g, GComp::of_kind(self.geometry(g).kind))
    }

    /// The static `stack_coi_lines_and_original_point(a1, stack, flag)` (0x8c4290): the stack (the item 0 is the
    /// top) of the lines of the COINCIDENT bonds of `a1` that do not have the flag ([`Self::is_tc_flagged`]), then
    /// `a1` on the top. O(b) in the bonds of the identicals.
    ///
    /// The walk reads the stack of `store_all_active(COINCIDENT)` from the top, and pushes each line.
    fn stack_coi_lines_and_original_point(&self, a1: Id<GNode>, flag: &TcFlag) -> Vec<Id<GNode>> {
        let mut pushes: Vec<Id<GNode>> = self
            .active_stack(a1, ConstraintKind::COINCIDENT)
            .into_iter()
            .map(|h| self.other_node(h))
            .filter(|&g| self.geometry(g).kind == GeometryKind::LINE && !self.is_tc_flagged(g, flag))
            .collect();
        pushes.push(a1);
        pushes.reverse();
        pushes
    }

    /// The static `one_distance(a1, a2, a3)` (0x8c29c0). With `a3` null, this is also the clone 0x8c28e0. O(b) in the
    /// bonds of `a1` and of the identicals.
    ///
    /// 1. With `a3`: a line `a1` that is not parallel to `a3` (the parallel class) gives `false`. A point `a2` gives
    ///    `geoms_distanced(a1, a2)`. Else `a2` must be parallel to `a3`.
    /// 2. A point `a1` or `a2` gives `geoms_distanced(a1, a2)` ([`Self::geoms_distanced`]).
    /// 3. `lines_distanced(a1, a2)` ([`Self::lines_distanced`]) gives `true`.
    /// 4. Each bond of `a1`, active or passive, from the head: for a d node of the type 16 (`PATTERNED`), the other
    ///    node N of its first bond gives `true` if the identity class (+144, more than 0) of N is the class of `a2`,
    ///    or if `DCM2_g_node::coincident_to(N, a2)` (0x5f2150). Else the result is `false`.
    fn one_distance(&self, a1: Id<GNode>, a2: Id<GNode>, a3: Option<Id<GNode>>) -> bool {
        let point = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::POINT;
        if let Some(l) = a3 {
            if !point(a1) && !self.same_parallel_class(a1, l) {
                return false;
            }
            if point(a2) {
                return self.geoms_distanced(a1, a2);
            }
            if !self.same_parallel_class(a2, l) {
                return false;
            }
        }
        if point(a1) || point(a2) {
            return self.geoms_distanced(a1, a2);
        }
        if self.lines_distanced(a1, a2) {
            return true;
        }
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[a1].bonds)
            .into_iter()
            .any(|h| {
                let d = self.bonds[h].d_node;
                if self.d_nodes[d].kind.0 != PATTERNED {
                    return false;
                }
                let [first, second] = self.d_nodes[d].bonds.map(|x| self.bonds[x].g_node);
                let n = if second == a1 { first } else { second };
                let class = self.g_nodes[n].identity_class;
                (class > 0 && class == self.g_nodes[a2].identity_class) || self.coincident_to(n, a2)
            })
    }

    /// The static `geoms_distanced(a1, a2)` (0x8be2c0): `true` if an active DISTANCE bond of `a1`
    /// (`store_all_active`) that is not an internal equal dimension goes to a point or a line whose identity class
    /// (+144, more than 0) is the class of `a2`. O(b) in the bonds of the identicals.
    fn geoms_distanced(&self, a1: Id<GNode>, a2: Id<GNode>) -> bool {
        let class = self.g_nodes[a2].identity_class;
        self.active_stack(a1, ConstraintKind::DISTANCE).into_iter().any(|h| {
            if self.an_internal_equal_dimension(self.bonds[h].d_node) {
                return false;
            }
            let other = self.other_node(h);
            let c = self.g_nodes[other].identity_class;
            matches!(self.geometry(other).kind.0, 0 | 1) && c > 0 && c == class
        })
    }

    /// The static `lines_distanced(a1, a2)` (0x8be3b0): `geoms_distanced(a1, a2)`, or an active DISTANCE bond of
    /// `a1` (not an internal equal dimension) to a point that is `coincident_to` `a2`, or such a bond of `a2` to a
    /// point that is `coincident_to` `a1`. O(b) in the bonds of the identicals.
    fn lines_distanced(&self, a1: Id<GNode>, a2: Id<GNode>) -> bool {
        if self.geoms_distanced(a1, a2) {
            return true;
        }
        let through_point = |a: Id<GNode>, b: Id<GNode>| {
            self.active_stack(a, ConstraintKind::DISTANCE).into_iter().any(|h| {
                if self.an_internal_equal_dimension(self.bonds[h].d_node) {
                    return false;
                }
                let other = self.other_node(h);
                self.geometry(other).kind == GeometryKind::POINT && self.coincident_to(other, b)
            })
        };
        through_point(a1, a2) || through_point(a2, a1)
    }
}
