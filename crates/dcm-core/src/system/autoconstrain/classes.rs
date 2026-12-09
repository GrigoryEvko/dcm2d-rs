//! The equivalence classes of the auto-constrain with a large tolerance:
//! `DCM2_autocon_equivalence_classes_large_tolerance` (0x292120) and the `DCM2_ALT_*` objects (0x28b1c0 thru
//! 0x2951f0).
//!
//! The function finds the classes of the type T (IDENTICAL, PARALLEL, CONCENTRIC, or EQUAL_RADIUS) among the
//! candidate nodes, and gives the pairs of each class to `check_and_add_constraint`.
//!
//! 1. Flag A marks the nodes of the first list (the stack +3072), and flag B the nodes of "autodim_list" that are
//!    appropriate for T. The stack S gets these nodes, then each appropriate node of the unknown list (with the
//!    appropriate members of a set first).
//! 2. A `DCM2_ALT_equiv_class_g_node` for each node of S, from the top: the index (+40) from 1, and flag A (+44).
//! 3. Each pair (a, b) with a before b: a pair that the model already constrains goes onto the stack P1. A pair of
//!    candidates (flag B, and flag A on one of the two with a first list) that the tests accept goes onto P2.
//! 4. The pairs of P1 merge their classes (`merge_if_constrained` with the tolerance rule).
//! 5. P2 gets its order (`order_equiv_class_g_node_pair_stack`), and its pairs merge their classes when the rule of
//!    the tolerance and the under-defined nodes permits it.
//! 6. Each valid class of T with members gets its member order, the classes get their order, and each class gives
//!    its pairs to `check_and_add_constraint` (`check_and_add_from` with a first list, else `check_and_add_normal`).
//!
//! A stack of the original pushes at its top. The port keeps each stack in a `Vec` from the bottom, thus the walk
//! "from the top" is the reverse order of the `Vec`.

use std::collections::BTreeSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_frustum::automatic::Automatic;

use super::super::System;
use super::super::nodes::GNode;
use super::frame::{AutoconRun, NOT_GEOMETRY_BITS};
use super::{S_UNDERDEFINED, not_ported};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, nodes_of};

/// The largest stack that the insertion sort of `d3_stl::sort` takes: 0x118 bytes, 35 pointers. A longer stack goes
/// through the introsort with a random pivot.
const INSERTION_LIMIT: usize = 35;

/// A stack of pairs of class nodes (`DCM2_ALT_equiv_class_g_node_pair`), from the bottom: the indices of the two nodes.
type Pairs = Vec<(usize, usize)>;

/// A `DCM2_ALT_equiv_class_g_node` (0x30 bytes).
#[derive(Clone, Debug)]
struct ClassNode {
    /// The g node (+0)
    g: Id<GNode>,
    /// The classes of the four types (+8 PARALLEL, +16 IDENTICAL, +24 CONCENTRIC, +32 EQUAL_RADIUS): an index into
    /// the classes
    classes: [Option<usize>; 4],
    /// The index (+40): the position on the stack S from the top, from 1
    index: i32,
    /// Flag A (+44): the node is on the stack of the first list
    first: bool,
}

/// A `DCM2_ALT_equiv_class` (0x430 bytes): the identical (vtable 0xd8c540), parallel (0xd8c508), concentric
/// (0xd8c578), or equal radius (0xd8c5b0) class.
#[derive(Clone, Debug)]
struct AltClass {
    /// The type (slot 2, `type()`)
    kind: i32,
    /// The valid byte (+8). The constructor writes 1.
    valid: bool,
    /// The members (the stack +1024), from the bottom: indices into the class nodes
    members: Vec<usize>,
}

/// The two rules of the merges (`DCM2_ALT_merge_rule_tol`, vtable 0xd8c610, and `DCM2_ALT_merge_rule_tol_and_UD`,
/// vtable 0xd8c5e8).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Rule {
    /// `pair_allowed` (0x28bfc0): `DCM2_autocon_correct_configuration(T, G1, G2, L, A, true)`
    Tolerance,
    /// `pair_allowed` (0x28c550): one of the two nodes is under-defined (the internal status 13), the two numbers
    /// (+48) are not the same number other than 0, and the tolerance rule
    UnderDefined,
}

/// The slot of the class of a type in [`ClassNode::classes`] (`get_class`, 0x28e700).
const fn class_slot(t: i32) -> Option<usize> {
    match t {
        4 => Some(0),
        8 => Some(1),
        2 => Some(2),
        12 => Some(3),
        _ => None,
    }
}

/// The state of one call of the function.
struct Alt {
    /// The class nodes, in the order of the array of the original (from the top of S)
    nodes: Vec<ClassNode>,
    /// The classes
    classes: Vec<AltClass>,
    /// The stack of the classes (v309), from the bottom
    stack: Vec<usize>,
    /// The linear and the angular tolerance
    tolerances: [f64; 2],
}

impl Alt {
    /// The class of a node for a type. O(1).
    fn class_of(&self, n: usize, t: i32) -> Option<usize> {
        class_slot(t).and_then(|s| self.nodes[n].classes[s])
    }

    /// Slot 1 of a class (`push`, 0x28dd80 and the other three): the node gets the class, and goes onto the top of
    /// the members. O(1).
    fn push(&mut self, c: usize, n: usize) {
        let slot = class_slot(self.classes[c].kind).expect("a class of the four types");
        self.nodes[n].classes[slot] = Some(c);
        self.classes[c].members.push(n);
    }

    /// The members of a class from the top: the walk `**(+1048)[i]` of the original. O(m).
    fn members_from_top(&self, c: usize) -> Vec<usize> {
        self.classes[c].members.iter().rev().copied().collect()
    }

    /// `DCM2_ALT_equiv_class_g_node_pair::merge(stack, T)` (0x28e750). O(m) in the members.
    ///
    /// - Two different classes: the members of the class of b go from its top onto the class of a, and an invalid
    ///   class of b makes the class of a invalid.
    /// - One class: the other node goes onto it.
    /// - No class: a new class of T goes onto the stack of the classes, then a and b go onto it.
    fn merge(&mut self, (a, b): (usize, usize), t: i32) {
        match (self.class_of(a, t), self.class_of(b, t)) {
            (Some(x), Some(y)) => {
                if x != y {
                    while let Some(m) = self.classes[y].members.pop() {
                        self.push(x, m);
                    }
                    if !self.classes[y].valid {
                        self.classes[x].valid = false;
                    }
                }
            }
            (Some(x), None) => self.push(x, b),
            (None, Some(y)) => self.push(y, a),
            (None, None) => {
                assert!(
                    class_slot(t).is_some(),
                    "a merge of the type {t} has no class (0x28e750)"
                );
                let c = self.classes.len();
                self.classes.push(AltClass {
                    kind: t,
                    valid: true,
                    members: Vec::new(),
                });
                self.stack.push(c);
                self.push(c, a);
                self.push(c, b);
            }
        }
    }

    /// Invalidate the class of T of the node `a` after a merge that the rule did not permit. O(1).
    fn invalidate(&mut self, a: usize, t: i32) {
        if let Some(c) = self.class_of(a, t) {
            self.classes[c].valid = false;
        }
    }
}

impl<F: Application + Automatic> System<F> {
    /// `DCM2_autocon_equivalence_classes_large_tolerance(list, T, L, A, mask, first)` (0x292120). Refer to the module
    /// documentation. O(n²) pairs, plus a check of each candidate pair.
    pub(super) fn autocon_classes_large_tolerance(
        &mut self,
        run: &mut AutoconRun,
        list: Id<NodeList<GNode>>,
        t: i32,
        tolerances: [f64; 2],
        mask: i32,
    ) {
        if self.g_lists[list].head().is_none() {
            return;
        }
        let first: Option<BTreeSet<Id<GNode>>> = run.first.as_ref().map(|s| s.iter().copied().collect());
        let mut stack = Vec::new();
        let mut candidates = BTreeSet::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if self.appropriate_for_class(g, t, mask) {
                stack.push(g);
                candidates.insert(g);
            }
        }
        let unknown = self.partitions[run.p].unknown;
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if let Some(data) = self.g_nodes[g].app_set.as_deref() {
                for m in nodes_of(&self.g_nodes, &self.g_lists, data.members) {
                    if self.appropriate_for_class(m, t, mask) {
                        stack.push(m);
                    }
                }
            }
            if self.appropriate_for_class(g, t, mask) {
                stack.push(g);
            }
        }
        let nodes: Vec<ClassNode> = stack
            .iter()
            .rev()
            .enumerate()
            .map(|(i, &g)| ClassNode {
                g,
                classes: [None; 4],
                index: i32::try_from(i + 1).unwrap_or(i32::MAX),
                first: first.as_ref().is_some_and(|f| f.contains(&g)),
            })
            .collect();
        let mut alt = Alt {
            nodes,
            classes: Vec::new(),
            stack: Vec::new(),
            tolerances,
        };
        let dimension = if t == 8 { 6 } else { t };
        let (constrained, mut candidates_pairs) =
            self.autocon_class_pairs(&alt, t, dimension, &candidates, first.as_ref());
        for &pair in constrained.iter().rev() {
            let kinds: &[i32] = if t == 8 { &[8, 4, 2, 12] } else { &[t] };
            for &k in kinds {
                self.merge_if_constrained(&mut alt, pair, k, Rule::Tolerance);
            }
        }
        if !candidates_pairs.is_empty() {
            self.order_pairs(&alt, &mut candidates_pairs, t);
        }
        for &pair in candidates_pairs.iter().rev() {
            self.merge_candidate_pair(&mut alt, pair, t);
        }
        let mut classes: Vec<usize> = Vec::new();
        for &c in alt.stack.iter().rev() {
            let class = &alt.classes[c];
            if class.kind != t || class.members.is_empty() || !class.valid {
                continue;
            }
            let mut members = class.members.clone();
            members.sort_by_key(|&n| (alt.nodes[n].first, alt.nodes[n].index));
            alt.classes[c].members = members;
            classes.push(c);
        }
        // The class stack v344 gets the classes in the walk order: the vector is the stack from its bottom.
        let top_key = |c: usize| {
            let top = *alt.classes[c].members.last().expect("a class with members");
            (alt.nodes[top].first, alt.nodes[top].index)
        };
        classes.sort_by_key(|&c| top_key(c));
        for &c in classes.iter().rev() {
            let members: Vec<Id<GNode>> = alt.members_from_top(c).into_iter().map(|n| alt.nodes[n].g).collect();
            let kind = alt.classes[c].kind;
            match &first {
                Some(flagged) => self.check_and_add_from(run, kind, &members, &candidates, flagged),
                None => self.check_and_add_normal(run, kind, &members, &candidates),
            }
        }
    }

    /// `DCM2_auto_equivalence_class::output_segments(T, L, A)` (0x290600): the output of one class of
    /// `output_equivalence_classes` in segments. `members` is the sorted class. O(n²) pairs, plus O(m²) tests for
    /// each merge.
    ///
    /// 1. The apply state 0 of the g2 globals of the first member (the state of the start comes back at the end).
    /// 2. A `DCM2_ALT_equiv_class_g_node` for each member i: the index (+40) n − i, and no flag A.
    /// 3. Each pair (i, j) with i before j that `DCM2_autocon_correct_configuration(T, Gi, Gj, L, A, true)` accepts
    ///    goes onto the pair stack.
    /// 4. All pairs accepted: slot 0 of the class (`DCM2_auto_equivalence_class::output`, 0x298fc0) gives the whole
    ///    class to `DCM2_autocon_output_equiv_class`.
    /// 5. Else the pair stack gets its order (`order_equiv_class_g_node_pair_stack`), and each pair from the top merges
    ///    its classes of T when the tolerance rule permits it (the rule of `merge_allowed`, inline). Each class with
    ///    members, from the top of the class stack, gets its member order. The classes get their order by their top
    ///    members, and each class gives its members from the top to `DCM2_ALT_equiv_class::output` (0x28e420).
    ///
    /// The two sorts of `d3_stl::sort` have the key (flag A, index), and each node is in one class of T. Thus no two
    /// keys are the same, and the result does not depend on the sort.
    pub(super) fn output_segments(
        &mut self,
        p: Id<super::super::Partition>,
        t: i32,
        members: &[Id<GNode>],
        tolerances: [f64; 2],
    ) {
        let n = members.len();
        if n == 0 {
            return;
        }
        self.use_g2(p);
        let saved = self.globals.apply_state;
        self.set_apply_transforms(p, crate::model::view::ApplyState(0));
        let nodes: Vec<ClassNode> = members
            .iter()
            .enumerate()
            .map(|(i, &g)| ClassNode {
                g,
                classes: [None; 4],
                index: i32::try_from(n - i).unwrap_or(i32::MAX),
                first: false,
            })
            .collect();
        let mut alt = Alt {
            nodes,
            classes: Vec::new(),
            stack: Vec::new(),
            tolerances,
        };
        let mut pairs: Pairs = Vec::new();
        let mut all = true;
        for i in 0..n {
            for j in i + 1..n {
                if self.autocon_correct_configuration(t, members[i], members[j], tolerances) {
                    pairs.push((i, j));
                } else {
                    all = false;
                }
            }
        }
        if all {
            self.autocon_output_class(t, members);
        } else {
            if !pairs.is_empty() {
                self.order_pairs(&alt, &mut pairs, t);
            }
            for &pair in pairs.iter().rev() {
                if self.merge_allowed(&alt, pair, Rule::Tolerance, t) {
                    alt.merge(pair, t);
                }
            }
            let mut classes: Vec<usize> = Vec::new();
            for &c in alt.stack.iter().rev() {
                if alt.classes[c].members.is_empty() {
                    continue;
                }
                let mut sorted = alt.classes[c].members.clone();
                sorted.sort_by_key(|&m| (alt.nodes[m].first, alt.nodes[m].index));
                alt.classes[c].members = sorted;
                classes.push(c);
            }
            let top_key = |c: usize| {
                let top = *alt.classes[c].members.last().expect("a class with members");
                (alt.nodes[top].first, alt.nodes[top].index)
            };
            classes.sort_by_key(|&c| top_key(c));
            for &c in classes.iter().rev() {
                let class: Vec<Id<GNode>> = alt.members_from_top(c).into_iter().map(|m| alt.nodes[m].g).collect();
                self.autocon_output_class(alt.classes[c].kind, &class);
            }
        }
        self.set_apply_transforms(p, saved);
    }

    /// The pair walk of 0x292120 (the decompiled lines 268 thru 357): the stack P1 of the pairs that the model
    /// constrains, and the stack P2 of the candidate pairs, each from the bottom. O(n²) pairs.
    ///
    /// A candidate pair (a, b): flag B on the two (no first list), or flag A on one and flag B on the other. Then the
    /// same type for IDENTICAL, not two points for CONCENTRIC, the two appropriate with the mask 63, one of the two
    /// under-defined, not the same number (+48) other than 0, `DCM2_autocon_correct_configuration(T, Ga, Gb, L, A,
    /// true)`, and `check_constraint(D, a, b)` with the dimension D of the type (COINCIDENT for IDENTICAL).
    fn autocon_class_pairs(
        &mut self,
        alt: &Alt,
        t: i32,
        dimension: i32,
        candidates: &BTreeSet<Id<GNode>>,
        first: Option<&BTreeSet<Id<GNode>>>,
    ) -> (Pairs, Pairs) {
        let mut constrained = Vec::new();
        let mut pairs = Vec::new();
        let n = alt.nodes.len();
        for i in 0..n {
            for j in i + 1..n {
                let (a, b) = (alt.nodes[i].g, alt.nodes[j].g);
                let tied = if t == 8 {
                    [8, 4, 2, 12]
                        .into_iter()
                        .any(|k| self.autocon_equiv_constrained(k, a, b))
                } else {
                    self.autocon_equiv_constrained(t, a, b)
                };
                if tied {
                    constrained.push((i, j));
                }
                let flagged = match first {
                    Some(f) => {
                        (f.contains(&a) && candidates.contains(&b)) || (f.contains(&b) && candidates.contains(&a))
                    }
                    None => candidates.contains(&a) && candidates.contains(&b),
                };
                if flagged && self.autocon_class_candidate(t, dimension, a, b, alt.tolerances) {
                    pairs.push((i, j));
                }
            }
        }
        (constrained, pairs)
    }

    /// The tests of a candidate pair in the pair walk of 0x292120 (LABEL_25). O(1) plus the check.
    fn autocon_class_candidate(
        &mut self,
        t: i32,
        dimension: i32,
        a: Id<GNode>,
        b: Id<GNode>,
        tolerances: [f64; 2],
    ) -> bool {
        let (ka, kb) = (self.geometry(a).kind.0, self.geometry(b).kind.0);
        if (t == 8 && ka != kb) || (ka | kb == 0 && t == 2) {
            return false;
        }
        if !self.appropriate_for_class(a, t, 63) || !self.appropriate_for_class(b, t, 63) {
            return false;
        }
        if self.s_status(a) != S_UNDERDEFINED && self.s_status(b) != S_UNDERDEFINED {
            return false;
        }
        let number = self.g_nodes[a].number;
        if self.g_nodes[b].number == number && number != 0 {
            return false;
        }
        if !self.autocon_correct_configuration(t, a, b, tolerances) {
            return false;
        }
        let p = self.partition_of(a);
        self.check_constraint(p, dimension, a, b)
    }

    /// `appropriate_geometry_for_equivalence_constraint(g, T, mask)` (0x28da20). O(1).
    ///
    /// - IDENTICAL: a spline needs a rigid spline (task C.1fl). Else the types 0 thru 4 and 12.
    /// - PARALLEL: a geometry in the directed mask (`in_directed_geometry_bitmask`, 0x5c93e0).
    /// - CONCENTRIC: the types 0, 2, 3, and 12.
    /// - EQUAL_RADIUS: the types 2 and 12.
    pub(super) fn appropriate_for_class(&self, g: Id<GNode>, t: i32, mask: i32) -> bool {
        let geometry = self.geometry(g);
        let kind = geometry.kind;
        match t {
            8 => {
                // Slot 58 of the node data (+120) gives the spline data of a spline, and its slot 24
                // (`DCM2_spline_g_node_data::rigid`) tests the rigidity (+36) for 0.
                if let Some(spline) = geometry.spline.as_deref() {
                    return spline.rigidity == 0;
                }
                matches!(kind.0, 0..=4 | 12)
            }
            4 => geometry.type_bit & NOT_GEOMETRY_BITS == 0 && in_directed_mask(kind, mask),
            2 => matches!(kind.0, 0 | 2 | 3 | 12),
            12 => matches!(kind.0, 2 | 12),
            _ => false,
        }
    }

    /// `DCM2_autocon_equiv_constrained(T, a, b)` (0x2970c0): the model already gives the two nodes the relation.
    /// IDENTICAL: the same identity class more than 0. EQUAL_RADIUS: `DCM2_g_node::equal_radius(b, false)` (0x48d110):
    /// two circles (or two of one type) with the same radius class other than 0. PARALLEL and CONCENTRIC: the same
    /// class other than 0 (0x48d0b0, 0x48d0f0). O(1).
    pub(super) fn autocon_equiv_constrained(&self, t: i32, a: Id<GNode>, b: Id<GNode>) -> bool {
        let (na, nb) = (&self.g_nodes[a], &self.g_nodes[b]);
        match t {
            8 => na.identity_class > 0 && nb.identity_class == na.identity_class,
            12 => {
                let (ka, kb) = (self.geometry(a).kind.0, self.geometry(b).kind.0);
                let circle = |k: i32| k == 2 || k == 12;
                let types = if circle(ka) { circle(kb) || ka == kb } else { ka == kb };
                types && na.classes[2] != 0 && na.classes[2] == nb.classes[2]
            }
            4 => na.classes[0] != 0 && na.classes[0] == nb.classes[0],
            2 => na.classes[1] != 0 && na.classes[1] == nb.classes[1],
            _ => false,
        }
    }

    /// `DCM2_autocon_correct_configuration(T, G1, G2, L, A, true)` (0x297070): `DCM2_geometry::identical` (0x5c35e0),
    /// `DCM2_equal_radii` (0x5c0600), `DCM2_geometries_parallel` (0x5c00e0), or `DCM2_geometries_concentric`
    /// (0x5c0580). O(1).
    pub(super) fn autocon_correct_configuration(
        &self,
        t: i32,
        a: Id<GNode>,
        b: Id<GNode>,
        tolerances: [f64; 2],
    ) -> bool {
        let [linear, angular] = tolerances;
        let view = self.bond_globals().view;
        let (ga, gb) = (self.bond_geometry(a), self.bond_geometry(b));
        match t {
            8 => crate::construct::identical::identical(&ga, &gb, linear, angular, true, &view),
            12 => crate::construct::identical::equal_radii(&ga, &gb, linear, &view),
            4 => super::super::failure::rig::geometries_parallel(&ga, &gb, angular, &view),
            2 => super::super::failure::rig::geometries_concentric(&ga, &gb, linear, &view),
            _ => false,
        }
    }

    /// The rule test of two nodes ([`Rule`]). O(1).
    fn pair_allowed(&self, alt: &Alt, rule: Rule, a: usize, b: usize, t: i32) -> bool {
        let (ga, gb) = (alt.nodes[a].g, alt.nodes[b].g);
        if rule == Rule::UnderDefined {
            if self.s_status(ga) != S_UNDERDEFINED && self.s_status(gb) != S_UNDERDEFINED {
                return false;
            }
            let number = self.g_nodes[ga].number;
            if self.g_nodes[gb].number == number && number != 0 {
                return false;
            }
        }
        self.autocon_correct_configuration(t, ga, gb, alt.tolerances)
    }

    /// `DCM2_ALT_equiv_class_g_node_pair::merge_allowed(rule, T)` (0x28eb40). O(m²) in the members.
    ///
    /// - The class of a is invalid: `false`.
    /// - A class X of a and no class of b: the rule permits each member of X (from the top) with b, with the type of X.
    /// - Two classes X and Y: Y must be valid. The same class gives `true`. Else the rule permits each member n of Y
    ///   with each member m of X (the walk of X outside), with the type of Y.
    /// - No class of a and a class Y of b: Y must be valid, and the rule permits each member of Y with a.
    /// - No class: the rule permits a with b.
    fn merge_allowed(&self, alt: &Alt, (a, b): (usize, usize), rule: Rule, t: i32) -> bool {
        match (alt.class_of(a, t), alt.class_of(b, t)) {
            (Some(x), _) if !alt.classes[x].valid => false,
            (Some(x), None) => {
                let kind = alt.classes[x].kind;
                alt.members_from_top(x)
                    .into_iter()
                    .all(|m| self.pair_allowed(alt, rule, m, b, kind))
            }
            (Some(x), Some(y)) => {
                if !alt.classes[y].valid {
                    return false;
                }
                if x == y {
                    return true;
                }
                let kind = alt.classes[y].kind;
                let ys = alt.members_from_top(y);
                alt.members_from_top(x)
                    .into_iter()
                    .all(|m| ys.iter().all(|&n| self.pair_allowed(alt, rule, n, m, kind)))
            }
            (None, Some(y)) => {
                if !alt.classes[y].valid {
                    return false;
                }
                let kind = alt.classes[y].kind;
                alt.members_from_top(y)
                    .into_iter()
                    .all(|n| self.pair_allowed(alt, rule, n, a, kind))
            }
            (None, None) => self.pair_allowed(alt, rule, a, b, t),
        }
    }

    /// `DCM2_ALT_equiv_class_g_node_pair::merge_if_constrained(T, rule, stack)` (0x28edf0): a pair that the model
    /// constrains with T merges its classes of T. If the rule did not permit the merge, the class of a becomes invalid.
    /// O(m²).
    fn merge_if_constrained(&self, alt: &mut Alt, pair: (usize, usize), t: i32, rule: Rule) {
        let (a, b) = (alt.nodes[pair.0].g, alt.nodes[pair.1].g);
        if !self.autocon_equiv_constrained(t, a, b) {
            return;
        }
        let allowed = self.merge_allowed(alt, pair, rule, t);
        alt.merge(pair, t);
        if !allowed {
            alt.invalidate(pair.0, t);
        }
    }

    /// One pair of P2 (the decompiled lines 726 thru 1180): the merge when the rule of the tolerance and the
    /// under-defined nodes permits it. O(m²).
    ///
    /// For IDENTICAL, the rule must permit the IDENTICAL classes, the PARALLEL classes for a geometry of a in the
    /// directed mask 63, the CONCENTRIC classes for a point, a circle, an ellipse, or the type 12, and the
    /// EQUAL_RADIUS classes for a circle or the type 12. Then the pair merges its classes of the four types.
    fn merge_candidate_pair(&self, alt: &mut Alt, pair: (usize, usize), t: i32) {
        let rule = Rule::UnderDefined;
        if t != 8 {
            if matches!(t, 2 | 4 | 12) {
                if self.merge_allowed(alt, pair, rule, t) {
                    alt.merge(pair, t);
                }
            } else {
                not_ported("a pair of the large tolerance classes of an other type", 0x29_2120);
            }
            return;
        }
        if !self.merge_allowed(alt, pair, rule, 8) {
            return;
        }
        let a = alt.nodes[pair.0].g;
        let geometry = self.geometry(a);
        let kind = geometry.kind;
        if geometry.type_bit & NOT_GEOMETRY_BITS == 0
            && in_directed_mask(kind, 63)
            && !self.merge_allowed(alt, pair, rule, 4)
        {
            return;
        }
        if matches!(kind.0, 0 | 2 | 3 | 12) && !self.merge_allowed(alt, pair, rule, 2) {
            return;
        }
        if matches!(kind.0, 2 | 12) && !self.merge_allowed(alt, pair, rule, 12) {
            return;
        }
        for k in [8, 4, 2, 12] {
            alt.merge(pair, k);
        }
    }

    /// `order_equiv_class_g_node_pair_stack(stack, T)` (0x28f000): the insertion sort of `d3_stl::sort` on the reverse
    /// iterators of the stack, thus on the pairs from the bottom, with the order function of the type. O(n²).
    ///
    /// # Panics
    ///
    /// For more than 35 pairs (the introsort with a random pivot), and for the panics of the order functions.
    fn order_pairs(&self, alt: &Alt, pairs: &mut [(usize, usize)], t: i32) {
        if !matches!(t, 2 | 4 | 8 | 12) {
            return;
        }
        if pairs.len() > INSERTION_LIMIT {
            not_ported(
                "the introsort of more than 35 candidate pairs (d3_stl::sort)",
                0x28_f000,
            );
        }
        let less = |x: (usize, usize), y: (usize, usize)| -> bool {
            match t {
                4 => self.parallel_order(alt, x, y),
                2 => x != y && self.points_order(alt, x, y),
                12 => self.equal_radius_order(alt, x, y),
                _ => self.identical_order(alt, x, y),
            }
        };
        for i in 1..pairs.len() {
            let x = pairs[i];
            let mut j = i;
            while j > 0 && less(x, pairs[j - 1]) {
                pairs[j] = pairs[j - 1];
                j -= 1;
            }
            pairs[j] = x;
        }
    }

    /// The four g nodes of two pairs. O(1).
    fn pair_nodes(alt: &Alt, x: (usize, usize), y: (usize, usize)) -> [Id<GNode>; 4] {
        [alt.nodes[x.0].g, alt.nodes[x.1].g, alt.nodes[y.0].g, alt.nodes[y.1].g]
    }

    /// The comparisons of the order functions: `true` for x before y if `vx − r > vy`, `false` if `vy > vx + r`, else
    /// `None` (the next test). O(1).
    fn order_step(vx: f64, vy: f64, r: f64) -> Option<bool> {
        if vx - r > vy {
            Some(true)
        } else if vy > vx + r {
            Some(false)
        } else {
            None
        }
    }

    /// `parallel_order_fn(x, y)` (0x28c2d0). O(1).
    ///
    /// 1. |d1 × d2| of the directions (slot 172) of each pair, with the angular resolution.
    /// 2. The x and then the y of `normalised(d1 + d2)` of each pair, with the linear resolution.
    /// 3. `creation_number_order_fn`.
    fn parallel_order(&self, alt: &Alt, x: (usize, usize), y: (usize, usize)) -> bool {
        if x == y {
            return false;
        }
        let [a, b, c, d] = Self::pair_nodes(alt, x, y);
        let view = self.bond_globals().view;
        let direction = |g: Id<GNode>| self.bond_geometry(g).direction(&view);
        let (da, db, dc, dd) = (direction(a), direction(b), direction(c), direction(d));
        let (ex, ey) = (da.cross(db).abs(), dc.cross(dd).abs());
        let resolutions = self.globals.resolutions;
        if let Some(r) = Self::order_step(ex, ey, resolutions.angular) {
            return r;
        }
        let (mx, my) = ((da + db).normalised(), (dc + dd).normalised());
        let r = resolutions.linear;
        if let Some(r) = Self::order_step(mx.x, my.x, r).or_else(|| Self::order_step(mx.y, my.y, r)) {
            return r;
        }
        self.creation_number_order([a, b, c, d])
    }

    /// `identical_points_order_fn(a, b, c, d)` (0x28ce50): the distance |Pa − Pb| of the positions (slot 169) of each
    /// pair, then the x and the y of the middle point, with the linear resolution, then `creation_number_order_fn`.
    /// O(1).
    fn points_order(&self, alt: &Alt, x: (usize, usize), y: (usize, usize)) -> bool {
        let [a, b, c, d] = Self::pair_nodes(alt, x, y);
        let view = self.bond_globals().view;
        let value = |g: Id<GNode>| self.bond_geometry(g).value(&view);
        let (pa, pb, pc, pd) = (value(a), value(b), value(c), value(d));
        let r = self.globals.resolutions.linear;
        if let Some(o) = Self::order_step((pa - pb).length(), (pc - pd).length(), r) {
            return o;
        }
        let half = |p: Vec2, q: Vec2| {
            let s = p + q;
            Vec2::new(s.x / 2.0, s.y / 2.0)
        };
        let (mx, my) = (half(pa, pb), half(pc, pd));
        if let Some(o) = Self::order_step(mx.x, my.x, r).or_else(|| Self::order_step(mx.y, my.y, r)) {
            return o;
        }
        self.creation_number_order([a, b, c, d])
    }

    /// `equal_radius_order_fn(x, y)` (0x28bff0). O(1).
    ///
    /// 1. The type number of each pair: the smaller type plus 28 times the larger type. The smaller number of y gives
    ///    `true`.
    /// 2. |r1 − r2| of the radii (slot 54), then the x and the y of the middle of the centres (slot 53), with the
    ///    linear resolution.
    /// 3. `creation_number_order_fn`.
    fn equal_radius_order(&self, alt: &Alt, x: (usize, usize), y: (usize, usize)) -> bool {
        if x == y {
            return false;
        }
        let [a, b, c, d] = Self::pair_nodes(alt, x, y);
        let (tx, ty) = (self.type_number(a, b), self.type_number(c, d));
        if tx != ty {
            return ty < tx;
        }
        let view = self.bond_globals().view;
        let radius = |g: Id<GNode>| self.bond_geometry(g).radius(&view);
        let centre = |g: Id<GNode>| self.bond_geometry(g).value(&view);
        let r = self.globals.resolutions.linear;
        let (ex, ey) = ((radius(a) - radius(b)).abs(), (radius(c) - radius(d)).abs());
        if let Some(o) = Self::order_step(ex, ey, r) {
            return o;
        }
        let half = |p: Vec2, q: Vec2| {
            let s = p + q;
            Vec2::new(s.x / 2.0, s.y / 2.0)
        };
        let (mx, my) = (half(centre(a), centre(b)), half(centre(c), centre(d)));
        if let Some(o) = Self::order_step(mx.x, my.x, r).or_else(|| Self::order_step(mx.y, my.y, r)) {
            return o;
        }
        self.creation_number_order([a, b, c, d])
    }

    /// `identical_order_fn(x, y)` (0x28d260). O(1).
    ///
    /// 1. The type numbers as in [`Self::equal_radius_order`].
    /// 2. By the type of the first geometry of x: points as [`Self::points_order`], lines with the mean distance and
    ///    the mean position of `lines_4_points`, circles with |c1 − c2| + |r1 − r2| and the middle point.
    ///
    /// # Panics
    ///
    /// For ellipses and splines (task C.1fl).
    fn identical_order(&self, alt: &Alt, x: (usize, usize), y: (usize, usize)) -> bool {
        if x == y {
            return false;
        }
        let [a, b, c, d] = Self::pair_nodes(alt, x, y);
        let (tx, ty) = (self.type_number(a, b), self.type_number(c, d));
        if tx != ty {
            return ty < tx;
        }
        let view = self.bond_globals().view;
        let r = self.globals.resolutions.linear;
        match self.geometry(a).kind.0 {
            0 => self.points_order(alt, x, y),
            1 => {
                let ratio = self.globals.resolutions.linear / self.globals.resolutions.angular;
                let (ex, ey) = (
                    self.mean_line_distance(a, b, ratio),
                    self.mean_line_distance(c, d, ratio),
                );
                if let Some(o) = Self::order_step(ex, ey, r) {
                    return o;
                }
                let (mx, my) = (
                    self.mean_line_position(a, b, ratio),
                    self.mean_line_position(c, d, ratio),
                );
                Self::order_step(mx.x, my.x, r)
                    .or_else(|| Self::order_step(mx.y, my.y, r))
                    .unwrap_or_else(|| self.creation_number_order([a, b, c, d]))
            }
            2 => {
                let geometry = |g: Id<GNode>| self.bond_geometry(g);
                let measure = |p: Id<GNode>, q: Id<GNode>| {
                    let (gp, gq) = (geometry(p), geometry(q));
                    let distance = (gp.value(&view) - gq.value(&view)).length();
                    (gp.radius(&view) - gq.radius(&view)).abs() + distance
                };
                if let Some(o) = Self::order_step(measure(a, b), measure(c, d), r) {
                    return o;
                }
                let half = |p: Id<GNode>, q: Id<GNode>| {
                    let s = geometry(p).value(&view) + geometry(q).value(&view);
                    Vec2::new(s.x / 2.0, s.y / 2.0)
                };
                let (mx, my) = (half(a, b), half(c, d));
                Self::order_step(mx.x, my.x, r)
                    .or_else(|| Self::order_step(mx.y, my.y, r))
                    .unwrap_or_else(|| self.creation_number_order([a, b, c, d]))
            }
            3 | 5 => not_ported("identical_order_fn of an ellipse or a spline", 0x28_d260),
            _ => false,
        }
    }

    /// `DCM2_ALT_equiv_class_g_node_pair::type_number()` (0x28edb0): the smaller type plus 28 times the larger type.
    /// O(1).
    fn type_number(&self, a: Id<GNode>, b: Id<GNode>) -> i32 {
        let (ka, kb) = (self.geometry(a).kind.0, self.geometry(b).kind.0);
        let (large, small) = if ka < kb { (kb, ka) } else { (ka, kb) };
        small + 28 * large
    }

    /// `creation_number_order_fn(a, b, c, d)` (0x28c1a0): the sums of the creation numbers (slot 22): the smaller
    /// sum of the first pair gives `true`. For the same sum, the smaller difference |a − b| gives `true`. O(1).
    fn creation_number_order(&self, [a, b, c, d]: [Id<GNode>; 4]) -> bool {
        let n = |g: Id<GNode>| self.g_creation_number(g);
        let (x, y) = (n(a).wrapping_add(n(b)), n(c).wrapping_add(n(d)));
        if x < y {
            return true;
        }
        if x > y {
            return false;
        }
        n(a).wrapping_sub(n(b)).wrapping_abs() < n(c).wrapping_sub(n(d)).wrapping_abs()
    }

    /// `lines_4_points(L1, L2, ...)` (0x28c5f0): the base point (slot 51) of each line minus and plus its direction
    /// (slot 52 with `true, true`) times `ratio`. O(1).
    fn lines_4_points(&self, a: Id<GNode>, b: Id<GNode>, ratio: f64) -> [Vec2; 4] {
        let view = self.bond_globals().view;
        let (ga, gb) = (self.bond_geometry(a), self.bond_geometry(b));
        let (pa, pb) = (ga.line_base_point(&view), gb.line_base_point(&view));
        let (da, db) = (
            ga.line_direction(&view, true, true),
            gb.line_direction(&view, true, true),
        );
        let scale = |v: Vec2| Vec2::new(v.x * ratio, v.y * ratio);
        [pa - scale(da), pa + scale(da), pb - scale(db), pb + scale(db)]
    }

    /// `mean_line_distance(globals, L1, L2)` (0x28d180): the mean distance of the two points of each line to the
    /// other line (`DCM2_gm_distance_to_point`). O(1).
    fn mean_line_distance(&self, a: Id<GNode>, b: Id<GNode>, ratio: f64) -> f64 {
        let view = self.bond_globals().view;
        let [p1, p2, p3, p4] = self.lines_4_points(a, b, ratio);
        let (ga, gb) = (self.bond_geometry(a), self.bond_geometry(b));
        let distance = |p: Vec2, g: &crate::construct::geometry::BondGeometry<'_>| {
            crate::measure::geometries::gm_distance_to_point(p, g, &view)
        };
        let sum = distance(p1, &gb) + distance(p2, &gb);
        let sum = distance(p3, &ga) + sum;
        (distance(p4, &ga) + sum) * 0.25
    }

    /// `mean_line_position(globals, L1, L2)` (0x28d080): the mean of the four points of `lines_4_points`. O(1).
    fn mean_line_position(&self, a: Id<GNode>, b: Id<GNode>, ratio: f64) -> Vec2 {
        let [p1, p2, p3, p4] = self.lines_4_points(a, b, ratio);
        let s = p1 + p2 + p3 + p4;
        Vec2::new(s.x / 4.0, s.y / 4.0)
    }

    /// `DCM2_ALT_equiv_class::check_and_add_normal(flag B)` (0x28bdc0), and the form of the concentric class
    /// (0x28be90). The members come from the top. O(m) checks.
    ///
    /// - The base form: the first member with flag B is the base, and each later member with flag B gets a candidate
    ///   with the base (COINCIDENT for IDENTICAL).
    /// - CONCENTRIC: the base is the first member with flag B that is a circle, an ellipse, or the type 12. Each other
    ///   member with flag B gets a CONCENTRIC with the base: (member, base) for a member before the base, else (base,
    ///   member).
    fn check_and_add_normal(
        &mut self,
        run: &mut AutoconRun,
        kind: i32,
        members: &[Id<GNode>],
        candidates: &BTreeSet<Id<GNode>>,
    ) {
        if kind == 2 {
            let Some(base_index) = members
                .iter()
                .position(|&g| candidates.contains(&g) && matches!(self.geometry(g).kind.0, 2 | 3 | 12))
            else {
                return;
            };
            let base = members[base_index];
            for (i, &m) in members.iter().enumerate() {
                if candidates.contains(&m) && m != base {
                    if base_index >= i {
                        self.check_and_add_constraint(run, 2, m, base);
                    } else {
                        self.check_and_add_constraint(run, 2, base, m);
                    }
                }
            }
            return;
        }
        let dimension = if kind == 8 { 6 } else { kind };
        let mut base = None;
        for &m in members {
            if candidates.contains(&m) {
                match base {
                    Some(b) => self.check_and_add_constraint(run, dimension, b, m),
                    None => base = Some(m),
                }
            }
        }
    }

    /// `DCM2_ALT_equiv_class::check_and_add_from(flag B, flag A)` (0x28e1c0): each member with flag A, from the top
    /// until the first member with no flag A, gets a candidate with each later member that has flag B. IDENTICAL gives
    /// COINCIDENT, and CONCENTRIC needs one geometry that is not a point. O(m²) checks.
    fn check_and_add_from(
        &mut self,
        run: &mut AutoconRun,
        kind: i32,
        members: &[Id<GNode>],
        candidates: &BTreeSet<Id<GNode>>,
        first: &BTreeSet<Id<GNode>>,
    ) {
        let dimension = if kind == 8 { 6 } else { kind };
        for (i, &m) in members.iter().enumerate() {
            if !first.contains(&m) {
                return;
            }
            for &n in &members[i + 1..] {
                if !candidates.contains(&n) {
                    continue;
                }
                if kind == 2 && self.geometry(m).kind.0 == 0 && self.geometry(n).kind.0 == 0 {
                    continue;
                }
                self.check_and_add_constraint(run, dimension, m, n);
            }
        }
    }
}

/// `DCM2_geometry::in_directed_geometry_bitmask(mask)` (0x5c93e0): a line (bit 1), an ellipse (bit 2), the types 4
/// (bit 16), 5 (bit 8), 6 (bit 4), and 16 (bit 32). O(1).
pub(super) const fn in_directed_mask(kind: GeometryKind, mask: i32) -> bool {
    let bit = match kind.0 {
        1 => 1,
        3 => 2,
        4 => 16,
        5 => 8,
        6 => 4,
        16 => 32,
        _ => return false,
    };
    mask & bit == bit
}
