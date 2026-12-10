//! `DCM2_imply_alignments_from_symmetry_q_classes(unknown_list)` (0x8f3470, decompiled line 1035 of
//! `prune_overconstrained`): the alignments that the SYMMETRIC constraints with a specified alignment imply through
//! the classes of quarter turns ("q classes") of the lines around the axis of a symmetry star.
//!
//! The q class of a g node is its int +48 (`DCM2_global_data::reserve_ints`, [`GNode::number`]): a multiple of 4 (the
//! class) plus the quarter turn in the class. With a line axis, the count of the turns of the original is 4 (slot 93
//! of the axis is not read). The circular pattern variant of the static functions
//! (`DCM2_imply_alignments_from_circular_pattern_q_classes`, 0x8f48b0) has no port: the functions panic for an axis
//! that is not a line.
//!
//! The static functions: `q_class_collect_cluster` (0x8f28a0), `get_new_q_class` (0x8ef4d0),
//! `is_between_fixed_or_in_set` (0x8ee720), `constrain_between_fixed` (0x8f1f00), `constrain_pairs` (0x8f0eb0),
//! `q_class_unbreakables` (0x8f3250) with `q_class_unbreakable_propagate` (0x8f2d00), `q_class_breakables` (0x8eff30)
//! with `q_class_invade_propagate` (0x8eefa0), `set_breakable_alignments_from_q_classes` (0x8efca0),
//! `unresolvable_loops` (0x8ee440), `is_type1` (0x8ee350), `unsatisfiedness` (0x8ee580), and the
//! `local_q_class_change_*` functions (0x8ee900 and 0x8ef360; 0x8ef250 of a pattern panics).
//!
//! Measured with `callgrind` on the 793 `matrix` scenarios of the seeds 0 thru 799 (task C.1lw): the call of
//! `q_class_collect_cluster` at 0x8f3a98 runs in 106 scenarios, `add_constraint` (0x8efd51) in 86, and
//! `set_not_resolvable` (0x8ee4b5) in 17.
//!
//! A `DCM2_auto_reset_flag` is a [`FlagStack`]: `examine(i)` (0x330b20) reads the item i from the top, thus a push
//! during a walk of `examine` moves each item one place down.

use std::collections::HashSet;
use std::hash::Hash;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use crate::construct::three_ended::reflect_dir;
use crate::model::arena::Id;
use crate::model::dimension::flags::{ALIGNMENT_LOCKED, ALIGNMENT_SPECIFIED, MEASURED_SIDE};
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::{Partition, System};

/// The count of the quarter turns of a class with a line axis
const TURNS: i32 = 4;
/// The type 41: the axis d node of a symmetry star (`DCM2_hn_is_ax_sym`, 0x8f4f70)
const AXIS_SYMMETRY: ConstraintKind = ConstraintKind(41);
/// The type 79 (`CONIC_CONSTRAINT | 1` in the decompiled code): the temporary d node of `constrain_pairs`
const PAIR: ConstraintKind = ConstraintKind(79);
/// The type bits of a set geometry with a member list (0x4000380)
const SET_TYPE_BITS: u32 = 0x400_0380;

/// A `DCM2_auto_reset_flag`: the flagged nodes in the sequence of their pushes (the top is the last item).
#[derive(Debug)]
struct FlagStack<T> {
    /// The stack of the flagged nodes
    items: Vec<Id<T>>,
    /// The flag of each node
    set: HashSet<Id<T>>,
}

impl<T> FlagStack<T>
where
    Id<T>: Copy + Eq + Hash,
{
    /// An empty flag.
    fn new() -> Self {
        Self {
            items: Vec::new(),
            set: HashSet::new(),
        }
    }

    /// The flag and `notify_flagged_node` (0x330710) of `x`. O(1).
    fn push(&mut self, x: Id<T>) {
        if self.set.insert(x) {
            self.items.push(x);
        }
    }

    /// `true` if `x` has the flag. O(1).
    fn contains(&self, x: Id<T>) -> bool {
        self.set.contains(&x)
    }

    /// `examine(i)` (0x330b20): the item i from the top, or `None`. O(1).
    fn examine(&self, i: usize) -> Option<Id<T>> {
        self.items.len().checked_sub(i + 1).map(|k| self.items[k])
    }

    /// The count of the flagged nodes (+1064). O(1).
    fn len(&self) -> usize {
        self.items.len()
    }
}

/// The `DCM2_q_class_args` of one cluster.
#[derive(Clone, Copy, Debug)]
struct QArgs {
    /// The byte +0: the axis has a fixed direction (`fixed_direction`)
    fixed: bool,
    /// The vector +8: the fixed direction of the axis, or its direction (slot 172) in an angle preserving set
    direction: Vec2,
    /// The g node +32: the axis
    axis: Id<GNode>,
    /// The set +40: the angle preserving set of the axis (`container_angle_preserving_set`)
    set: Option<Id<GNode>>,
}

/// The state of an axis line L across its axis bonds in 0x8f3470 (the locals `v104`, `v121`, `v100`, and `v103`).
#[derive(Clone, Copy, Debug, Default)]
struct AxisState {
    /// `v103`: the fixed state of the axis is known
    done: bool,
    /// `v104`: the result of `fixed_direction`
    fixed: bool,
    /// `v121`: the direction of the args
    direction: Vec2,
    /// `v100`: the angle preserving set of L
    set: Option<Id<GNode>>,
}

/// `(a % n + n) % n` for the positive count n. O(1).
const fn modulo(a: i32, n: i32) -> i32 {
    let r = a % n;
    if r < 0 { r + n } else { r }
}

impl<F: Application> System<F> {
    /// `DCM2_imply_alignments_from_symmetry_q_classes(unknown_list)` (0x8f3470) of the partition `p`. The result is
    /// `true` if the rule made a d node or gave a specified alignment to a d node. O(l·b·c²) for l lines, b axis
    /// bonds, and the clusters.
    ///
    /// The function returns `false` if the unknown list is empty, or if the pp counter (global data +172) plus the
    /// symmetry counter (+180) is 0. Else the lines of the unknown list and the lines of the member lists of its sets
    /// (the type bits 0x4000380) go onto a stack in the sequence of the list, and the function reads them from the
    /// bottom. Each line L with no flag F0 gets F0 with its identicals (`set_flag_on_identicals`). With a new flag F1
    /// of g nodes, each bond of `store_all_bonds_h_node_query(L, DCM2_hn_is_ax_sym)` (the type 41), from the top, gets
    /// [`Self::q_class_cluster`].
    ///
    /// # Panics
    ///
    /// As [`Self::q_class_cluster`].
    pub(crate) fn imply_alignments_from_symmetry_q_classes(&mut self, p: Id<Partition>) -> bool {
        let unknown = self.partitions[p].unknown;
        let counts = self.partitions[p].global_data.alignments;
        if self.g_lists[unknown].head().is_none() || counts.pp.wrapping_add(counts.symmetry) == 0 {
            return false;
        }
        let mut lines = Vec::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if self.geometry(g).kind == GeometryKind::LINE {
                lines.push(g);
            }
            if self.geometry(g).type_bit & SET_TYPE_BITS != 0
                && let Some(set) = self.g_nodes[g].app_set.as_ref()
            {
                let members = set.members;
                for m in nodes_of(&self.g_nodes, &self.g_lists, members) {
                    if self.geometry(m).kind == GeometryKind::LINE {
                        lines.push(m);
                    }
                }
            }
        }
        let mut flagged = Vec::new();
        let mut result = false;
        for l in lines {
            if flagged.contains(&l) {
                continue;
            }
            self.flag_identicals_in_order(l, &mut flagged);
            let query = |s: &Self, h: Id<Bond>| s.d_nodes[s.bonds[h].d_node].kind == AXIS_SYMMETRY;
            let mut bonds = Vec::new();
            self.store_all_bonds_query(l, &query, None, &mut bonds);
            let mut walked: FlagStack<GNode> = FlagStack::new();
            let mut state = AxisState::default();
            for h in bonds.into_iter().rev() {
                result |= self.q_class_cluster(p, l, h, &mut walked, &mut state);
            }
        }
        result
    }

    /// One axis bond `h` (the type 41) of the line L in [`Self::imply_alignments_from_symmetry_q_classes`]: the
    /// cluster of the SYMMETRIC d node S of its star (+560) with the ends A (the first bond) and O. The result is
    /// `true` if a step made a d node or gave a specified alignment. O(c²) in the cluster.
    ///
    /// 1. The bond is skipped if A is not a line or an ellipse (the type without bit 1 is 1), if A has the flag F1
    ///    (`walked`), or if S has no specified alignment (dimension flag 0x40).
    /// 2. P is `true` if A or O is parallel or perpendicular to L. If P is `false` and the axis state is not known:
    ///    the axis state gets `fixed_direction(L)` and its direction, and the angle preserving set of L
    ///    (`container_angle_preserving_set`). Without a fixed direction in a set, the direction is slot 172 of L.
    /// 3. With a new flag F2 of d nodes and the args of the axis: `q_class_collect_cluster(A, F2, F1, &failed, args,
    ///    &perpendicular)` ([`Self::q_class_collect_cluster`]).
    /// 4. With `perpendicular`: the loop of the PERPENDICULAR constraints ([`Self::q_class_perpendiculars`]). Else,
    ///    with no P and with a fixed direction or a set: `constrain_between_fixed` ([`Self::constrain_between_fixed`]),
    ///    which can make temporary d nodes.
    /// 5. The q classes ([`Self::q_class_classes`]), then the erase (slot 21) of the temporary d nodes from the top.
    fn q_class_cluster(
        &mut self,
        p: Id<Partition>,
        l: Id<GNode>,
        h: Id<Bond>,
        walked: &mut FlagStack<GNode>,
        state: &mut AxisState,
    ) -> bool {
        let star = self
            .star_of_d(self.bonds[h].d_node)
            .expect("a type 41 d node is a star d node of a symmetry star");
        let s = self.g_nodes[star]
            .star
            .as_ref()
            .expect("a star g node has its data")
            .origin;
        let [a, o] = self.q_ends(s);
        if self.geometry(a).kind.0 & !2 != 1
            || walked.contains(a)
            || self.d_nodes[s].data.flags & ALIGNMENT_SPECIFIED == 0
        {
            return false;
        }
        let aligned =
            self.g_parallel(a, l) || self.perpendicular(a, l) || self.g_parallel(o, l) || self.perpendicular(o, l);
        if !aligned && !state.done {
            let fixed = self.fixed_direction(l);
            state.fixed = fixed.is_some();
            if let Some(direction) = fixed {
                state.direction = direction;
            }
            state.set = self.container_angle_preserving_set(l);
            if state.set.is_some() && !state.fixed {
                let view = self.bond_globals().view;
                state.direction = self.bond_geometry(l).direction(&view);
            }
            state.done = true;
        }
        let args = QArgs {
            fixed: state.fixed,
            direction: state.direction,
            axis: l,
            set: state.set,
        };
        let mut cluster: FlagStack<DNode> = FlagStack::new();
        let (mut failed, mut perpendicular) = (false, false);
        self.q_class_collect_cluster(a, &mut cluster, walked, &mut failed, args, &mut perpendicular);
        let mut temporary = Vec::new();
        let mut result = false;
        if perpendicular {
            result |= self.q_class_perpendiculars(p, &mut cluster);
        } else if !aligned && (state.set.is_some() || state.fixed) {
            self.constrain_between_fixed(&mut cluster, &mut temporary, args);
        }
        result |= self.q_class_classes(p, &mut cluster, args, failed, perpendicular);
        for d in temporary.into_iter().rev() {
            self.erase_between_fixed(d);
        }
        result
    }

    /// `DCM2_g_node::container_angle_preserving_set()` (0x5f3ce0) of `g`: its set (`my_set`, slot 7 of +8) if the set
    /// has the type 7 or 10, else `None`. O(1).
    fn container_angle_preserving_set(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        self.my_set(g)
            .filter(|&set| matches!(self.geometry(set).kind.0, 7 | 10))
    }

    /// The two ends of the d node `d` (the g nodes of its first bond and of its pair). O(1).
    fn q_ends(&self, d: Id<DNode>) -> [Id<GNode>; 2] {
        self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node)
    }

    /// The SYMMETRIC d node of `d` (slot 226, `symmetric_d_node`): `d` for the type 9, else `None`. O(1).
    fn q_symmetric(&self, d: Id<DNode>) -> Option<Id<DNode>> {
        (self.d_nodes[d].kind == ConstraintKind::SYMMETRIC).then_some(d)
    }

    /// The axis (slot 287, +312) of the SYMMETRIC d node `s`. O(1).
    ///
    /// # Panics
    ///
    /// For a SYMMETRIC d node with no axis.
    fn q_axis(&self, s: Id<DNode>) -> Id<GNode> {
        self.symmetry_axis(s).expect("a SYMMETRIC d node has its axis (+312)")
    }

    /// The panic for an axis that is not a line: the circular pattern variant of the static functions.
    fn assert_line_axis(&self, args: QArgs) {
        assert!(
            self.geometry(args.axis).kind == GeometryKind::LINE,
            "the q classes of a circular pattern (DCM2_imply_alignments_from_circular_pattern_q_classes, 0x8f48b0) \
             come with task B.4"
        );
    }

    /// `q_class_collect_cluster(g, F2, F1, &failed, args, &perpendicular)` (0x8f28a0). O(c·b) in the cluster.
    ///
    /// `g` gets the flag F1 (`walked`). Then for each bond of `g` (the full count +20 of its list, from the head)
    /// whose d node D has no flag F2 (`cluster`):
    ///
    /// 1. If D is between fixed geometries or in the set of the args ([`Self::is_between_fixed_or_in_set`]), with the
    ///    directions u and w of its ends (slot 172): a PARALLEL with A < |u × w|, a PERPENDICULAR with A < |u · w|, or
    ///    a SYMMETRIC with A < |r × w| (r = `DCM2_gm_reflect_dir_in_vector(u, args direction)`) is skipped. A is the
    ///    angular resolution.
    /// 2. With a line axis: a PARALLEL, a PERPENDICULAR, or the type 79 goes on, else a SYMMETRIC whose axis has the
    ///    identity class of the axis of the args (+144, more than 0) goes on. Else a SYMMETRIC with its two ends
    ///    perpendicular sets `perpendicular`, and D is skipped.
    /// 3. A SYMMETRIC D that goes on with its two ends perpendicular sets `perpendicular` too. D gets the flag F2, a
    ///    failure of `get_new_q_class` ([`Self::get_new_q_class`]) of the bond sets `failed`, and the other end of the
    ///    bond with no flag F1 gets the same walk.
    fn q_class_collect_cluster(
        &self,
        g: Id<GNode>,
        cluster: &mut FlagStack<DNode>,
        walked: &mut FlagStack<GNode>,
        failed: &mut bool,
        args: QArgs,
        perpendicular: &mut bool,
    ) {
        self.assert_line_axis(args);
        walked.push(g);
        let view = self.bond_globals().view;
        let angular = self.globals.resolutions.angular;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if cluster.contains(d) {
                continue;
            }
            let [e1, e2] = self.q_ends(d);
            if self.is_between_fixed_or_in_set(d, args) {
                let u = self.bond_geometry(e1).direction(&view);
                let w = self.bond_geometry(e2).direction(&view);
                let skip = match self.d_nodes[d].kind.0 {
                    4 => u.cross(w).abs() > angular,
                    5 => u.dot(w).abs() > angular,
                    9 => reflect_dir(u, args.direction).cross(w).abs() > angular,
                    _ => false,
                };
                if skip {
                    continue;
                }
            }
            let s = self.q_symmetric(d);
            let goes_on = matches!(self.d_nodes[d].kind.0, 4 | 5 | 79)
                || s.is_some_and(|s| {
                    let c = self.g_nodes[self.q_axis(s)].identity_class;
                    c > 0 && c == self.g_nodes[args.axis].identity_class
                });
            if s.is_some() && self.perpendicular(e1, e2) {
                *perpendicular = true;
            }
            if !goes_on {
                continue;
            }
            let other = self.other_node(h);
            cluster.push(d);
            if self.get_new_q_class(h, args).is_none() {
                *failed = true;
            }
            if !walked.contains(other) {
                self.q_class_collect_cluster(other, cluster, walked, failed, args, perpendicular);
            }
        }
    }

    /// `is_between_fixed_or_in_set(d, axis, fixed, set)` (0x8ee720) with the args of the cluster and a line axis.
    /// O(1).
    ///
    /// With the fixed states of the ends (+140 is 0 for a fixed node): F is `true` for two fixed ends, and B is F with
    /// the fixed byte of the args. S is `true` for two ends in one angle preserving set. A PARALLEL or a PERPENDICULAR
    /// gives `true` for S or F. A SYMMETRIC whose axis has the identity class of the axis of the args (+144, more than
    /// 0) gives `true` for S with the set of the args, or for B. Else the result is `true` for the type 79 only (a line
    /// axis is not a pattern node).
    fn is_between_fixed_or_in_set(&self, d: Id<DNode>, args: QArgs) -> bool {
        let [g1, g2] = self.q_ends(d);
        let fixed = |g: Id<GNode>| self.g_nodes[g].fixed.0 == 0;
        let both = fixed(g1) && fixed(g2);
        let set = self.container_angle_preserving_set(g1);
        let same_set = set.is_some() && set == self.container_angle_preserving_set(g2);
        let kind = self.d_nodes[d].kind.0;
        if matches!(kind, 4 | 5) && (same_set || both) {
            return true;
        }
        if let Some(s) = self.q_symmetric(d) {
            let c = self.g_nodes[self.q_axis(s)].identity_class;
            if c > 0
                && c == self.g_nodes[args.axis].identity_class
                && ((same_set && set == args.set) || (args.fixed && both))
            {
                return true;
            }
        }
        kind == PAIR.0
    }

    /// `get_new_q_class(h, &q, args)` (0x8ef4d0) of the bond `h` of the d node D on the g node G, with the other end
    /// H: the q class that D gives to H, or `None` (the result 0). With a line axis the count of the turns is 4. O(1).
    ///
    /// With q the q class of G (+48) and t = q mod 4, the turn r (mod 4) is:
    ///
    /// 1. D between fixed geometries or in the set of the args ([`Self::is_between_fixed_or_in_set`]), with the
    ///    directions u of G and w of H (slot 172): a PARALLEL gives t, or t + 2 if u · w ≤ 0. A PERPENDICULAR gives
    ///    t + 1 if u × w > 0, else t + 3. The types 9 and 79 use r′ = `DCM2_gm_reflect_dir_in_vector(u, args
    ///    direction)` and A (the angular resolution): with A ≤ |w × r′|, only the type 79 with |w · r′| < A goes on,
    ///    and gives t + 1 or t + 3 by the sign of r′ × w and the parity of t. Else w · r′ gives t or t + 2 by its sign
    ///    and the parity of t. Each other type gives `None`.
    /// 2. Else a PARALLEL or a PERPENDICULAR: with the pp classes (+164) of G and H in one global part (not 0), t plus
    ///    the rotation of the two classes (`DCM2_pp_al_rotation_from_classes`), else `None`.
    /// 3. Else a SYMMETRIC: its axis must have the identity class of the axis of the args (+144, more than 0), and it
    ///    must have a specified alignment, else `None`. Then t plus
    ///    `local_q_class_change_for_positive_alignment_symmetry` ([`Self::local_q_change_symmetry`]), plus 2 if slot
    ///    184 of D (`is_positive_pp_aligned`) is `false`.
    /// 4. Else a PATTERNED d node gives `None` (its pattern node is not the line axis), and each other d node gives t.
    ///
    /// The result is q − t + r.
    fn get_new_q_class(&self, h: Id<Bond>, args: QArgs) -> Option<i32> {
        self.assert_line_axis(args);
        let d = self.bonds[h].d_node;
        let g = self.bonds[h].g_node;
        let other = self.other_node(h);
        let q = self.g_nodes[g].number;
        let t = q % TURNS;
        let kind = self.d_nodes[d].kind.0;
        let r = if self.is_between_fixed_or_in_set(d, args) {
            let view = self.bond_globals().view;
            let u = self.bond_geometry(g).direction(&view);
            let w = self.bond_geometry(other).direction(&view);
            let angular = self.globals.resolutions.angular;
            match kind {
                4 => {
                    if u.dot(w) <= 0.0 {
                        (t + 2) % TURNS
                    } else {
                        t
                    }
                }
                5 => {
                    if u.cross(w) > 0.0 {
                        (t + 1) % TURNS
                    } else {
                        (t + 3) % TURNS
                    }
                }
                _ => {
                    let reflected = reflect_dir(u, args.direction);
                    if kind != PAIR.0 && kind != 9 {
                        return None;
                    }
                    let odd = t & !2 != 0;
                    if angular <= w.cross(reflected).abs() {
                        if kind != PAIR.0 || angular <= w.dot(reflected).abs() {
                            return None;
                        }
                        let sign = reflected.cross(w);
                        let three = if odd { sign > 0.0 } else { sign <= 0.0 };
                        if three { (t + 3) % TURNS } else { (t + 1) % TURNS }
                    } else {
                        let positive = w.dot(reflected) > 0.0;
                        if positive == odd { (t + 2) % TURNS } else { t }
                    }
                }
            }
        } else if matches!(kind, 4 | 5) {
            let (c1, c2) = (self.g_nodes[g].pp_class, self.g_nodes[other].pp_class);
            if c1 & !3 == 0 || c1 & !3 != c2 & !3 {
                return None;
            }
            (t + modulo((c2 & 3) - (c1 & 3), 4) * TURNS / 4) % TURNS
        } else if let Some(s) = self.q_symmetric(d) {
            let c = self.g_nodes[self.q_axis(s)].identity_class;
            if c <= 0
                || c != self.g_nodes[args.axis].identity_class
                || self.d_nodes[s].data.flags & ALIGNMENT_SPECIFIED == 0
            {
                return None;
            }
            let change = self.local_q_change_symmetry(h);
            if self.is_positive_pp_aligned(s) {
                (change + t) % TURNS
            } else {
                (change + t + 2) % TURNS
            }
        } else if self.patterned_d(d).is_some() {
            return None;
        } else {
            t
        };
        Some(modulo(r, TURNS) + q - t)
    }

    /// `local_q_class_change_for_positive_alignment_symmetry(h)` (0x8ee900) of the bond `h` of a SYMMETRIC d node S:
    /// 0 if an end of S is parallel to the axis of S, 2 if an end is perpendicular to it, else 2 for an odd turn of the
    /// q class of the g node of `h` and 0 for an even turn. 0 for a d node that is not a SYMMETRIC. O(1).
    fn local_q_change_symmetry(&self, h: Id<Bond>) -> i32 {
        let Some(s) = self.q_symmetric(self.bonds[h].d_node) else {
            return 0;
        };
        let axis = self.q_axis(s);
        let [e1, e2] = self.q_ends(s);
        if self.g_parallel(e1, axis) || self.g_parallel(e2, axis) {
            return 0;
        }
        if self.perpendicular(e1, axis) || self.perpendicular(e2, axis) {
            return 2;
        }
        let q = self.g_nodes[self.bonds[h].g_node].number;
        if q & 3 != 0 && q & (i32::MIN | 3) != 2 { 2 } else { 0 }
    }

    /// `local_q_class_change_from_d_node_physical_alignment(h, n)` (0x8ef360) of the bond `h` of the d node D, with
    /// the count of the turns n. O(1).
    ///
    /// The sign s: bit 0 of the circle root (+244) for a PARALLEL, bit 1 of the root − 1 inverted for a PERPENDICULAR,
    /// else bit 0 of the root 1 of the dimension data (+104). The change: a PARALLEL gives 0 with s, else n / 2. A
    /// PERPENDICULAR gives n / 4 or 3n / 4 by s and by `h` (the first bond of D or not). A SYMMETRIC gives
    /// [`Self::local_q_change_symmetry`] plus 2 without s. Each other d node gives 0, or n / 2 without s. The result
    /// is the change mod n.
    ///
    /// # Panics
    ///
    /// For a PATTERNED d node (`local_q_class_change_for_positive_alignment_pattern`, the circular pattern variant).
    fn local_q_change_physical(&self, h: Id<Bond>, n: i32) -> i32 {
        let d = self.bonds[h].d_node;
        let node = &self.d_nodes[d];
        let kind = node.kind.0;
        let s = match kind {
            4 => node.circle_roots[1] & 1 != 0,
            5 => (((node.circle_roots[1] - 1) >> 1) ^ 1) & 1 != 0,
            _ => node.data.roots[1] & 1 != 0,
        };
        let change = match kind {
            5 => {
                let first = node.bonds[0] == h;
                if first == s { n / 4 } else { 3 * n / 4 }
            }
            4 => {
                if s {
                    return 0;
                }
                n / 2
            }
            9 => self.local_q_change_symmetry(h) + if s { 0 } else { 2 },
            _ => {
                assert!(
                    self.patterned_d(d).is_none(),
                    "local_q_class_change_for_positive_alignment_pattern (0x8ef250) comes with task B.4"
                );
                if s { 0 } else { n / 2 }
            }
        };
        modulo(change, n)
    }

    /// The PERPENDICULAR loop of `DCM2_imply_alignments_from_symmetry_q_classes` (0x8f3470, `LABEL_93`) on the
    /// cluster F2. The result is `true` if the loop made a d node. O(c·b) in the cluster.
    ///
    /// For each d node S of F2 from the top (`examine`): a SYMMETRIC with the dimension flags 0x40 and 0x80 whose
    /// ends A and O are perpendicular. If the pp classes (+164) of A and O are not in one global part (or the class of
    /// A has the global part 0): with the directions of A, O, and the axis of S (slot 172), r =
    /// `DCM2_gm_reflect_dir_in_vector(dir A, dir axis)`. If `r · dir O > A` (A the angular resolution) is not slot 184
    /// of S: `make_constraint(A, O, PERPENDICULAR, system_dimension_list, null, true, null, true, NOT_SPECIFIED, 3,
    /// false)` (0x5f0ff0), the dimension flags 0xC0, and 0x10 if `dir A × dir O ≤ A` (the directions read again, O
    /// first), else 0x10 clear. Then `DCM2_pp_alignment_handler::add_constraint` ([`Self::pp_add_constraint`]), and
    /// the new d node gets the flag F2 (a push onto the top of F2).
    fn q_class_perpendiculars(&mut self, p: Id<Partition>, cluster: &mut FlagStack<DNode>) -> bool {
        let mut made = false;
        let mut i = 0;
        while let Some(s) = cluster.examine(i) {
            i += 1;
            let flags = self.d_nodes[s].data.flags;
            if self.d_nodes[s].kind != ConstraintKind::SYMMETRIC
                || flags & ALIGNMENT_SPECIFIED == 0
                || flags & ALIGNMENT_LOCKED == 0
            {
                continue;
            }
            let [a, o] = self.q_ends(s);
            if !self.perpendicular(a, o) {
                continue;
            }
            let (c1, c2) = (self.g_nodes[a].pp_class, self.g_nodes[o].pp_class);
            if c1 & !3 != 0 && c1 & !3 == c2 & !3 {
                continue;
            }
            let view = self.bond_globals().view;
            let da = self.bond_geometry(a).direction(&view);
            let dout = self.bond_geometry(o).direction(&view);
            let dx = self.bond_geometry(self.q_axis(s)).direction(&view);
            let angular = self.globals.resolutions.angular;
            let positive = reflect_dir(da, dx).dot(dout) > angular;
            if positive == self.is_positive_pp_aligned(s) {
                continue;
            }
            let list = self.partitions[self.partition_of(a)].system_dimensions;
            let new = self.make_constraint(a, o, ConstraintKind::PERPENDICULAR, list);
            self.update_type_classes_of_new_d(p, new);
            self.d_nodes[new].data.flags |= ALIGNMENT_SPECIFIED | ALIGNMENT_LOCKED;
            let d1 = self.bond_geometry(o).direction(&view);
            let d0 = self.bond_geometry(a).direction(&view);
            if d0.cross(d1) <= angular {
                self.d_nodes[new].data.flags |= MEASURED_SIDE;
            } else {
                self.d_nodes[new].data.flags &= !MEASURED_SIDE;
            }
            self.with_pp_handler(p, |s, handler| {
                let _ = s.pp_add_constraint(new, handler);
            });
            cluster.push(new);
            made = true;
        }
        made
    }

    /// `constrain_between_fixed(F2, stack, args)` (0x8f1f00) with a line axis. O(c) in the cluster, plus
    /// [`Self::constrain_pairs`].
    ///
    /// For each d node of F2 from the top, with the ends G1 and G2: with the fixed byte of the args, a fixed G1 (+140
    /// is 0) gets the flag Fa, then a fixed G2. An end whose angle preserving set is the set of the args gets the flag
    /// Fb (G1 first). Then `constrain_pairs` of Fa if it has more than one node, and of Fb if it has more than one node.
    /// The steps of a pattern axis do not occur for a line axis.
    fn constrain_between_fixed(&mut self, cluster: &mut FlagStack<DNode>, temporary: &mut Vec<Id<DNode>>, args: QArgs) {
        let mut fa: FlagStack<GNode> = FlagStack::new();
        let mut fb: FlagStack<GNode> = FlagStack::new();
        let fixed = |s: &Self, g: Id<GNode>| s.g_nodes[g].fixed.0 == 0;
        let mut i = 0;
        while let Some(d) = cluster.examine(i) {
            i += 1;
            let [g1, g2] = self.q_ends(d);
            if args.fixed {
                if fixed(self, g1) {
                    fa.push(g1);
                }
                if fixed(self, g2) {
                    fa.push(g2);
                }
            }
            for g in [g1, g2] {
                let set = self.container_angle_preserving_set(g);
                if set.is_some() && set == args.set {
                    fb.push(g);
                }
            }
        }
        if fa.len() > 1 {
            let _ = self.constrain_pairs(&fa, args, cluster, temporary);
        }
        if fb.len() > 1 {
            let _ = self.constrain_pairs(&fb, args, cluster, temporary);
        }
    }

    /// `constrain_pairs(F, args, F2, stack)` (0x8f0eb0) with a line axis. The result is `true` after a make. O(n) in
    /// the nodes of F.
    ///
    /// With the top node X of F, its direction u (slot 172), and r = `DCM2_gm_reflect_dir_in_vector(u, args
    /// direction)`: each next node Y of F from the top, with its direction w, is skipped if A < |w × r| and A <
    /// |w · r| (A the angular resolution). Else `make_constraint(X, Y, 79, system_dimension_list, null, true, null,
    /// true, NOT_SPECIFIED, 3, false)` (0x5f0ff0): the new d node gets the flag F2 and goes onto the stack of the
    /// temporary d nodes, and the function returns `true`.
    fn constrain_pairs(
        &mut self,
        f: &FlagStack<GNode>,
        args: QArgs,
        cluster: &mut FlagStack<DNode>,
        temporary: &mut Vec<Id<DNode>>,
    ) -> bool {
        let Some(x) = f.examine(0) else {
            return false;
        };
        let view = self.bond_globals().view;
        let angular = self.globals.resolutions.angular;
        let u = self.bond_geometry(x).direction(&view);
        let r = reflect_dir(u, args.direction);
        let mut i = 1;
        while let Some(y) = f.examine(i) {
            i += 1;
            let w = self.bond_geometry(y).direction(&view);
            if w.cross(r).abs() > angular && w.dot(r).abs() > angular {
                continue;
            }
            let p = self.partition_of(x);
            let list = self.partitions[p].system_dimensions;
            let new = self.make_constraint(x, y, PAIR, list);
            self.update_type_classes_of_new_d(p, new);
            cluster.push(new);
            temporary.push(new);
            return true;
        }
        false
    }

    /// The q classes of one cluster (`LABEL_55` of 0x8f3470). The result is `true` if a step gave a specified alignment
    /// or made a d node. O(c²) in the cluster.
    ///
    /// With a recorder of the ints (`DCM2_int_set_recorder`), a flag F3 of the unresolvable d nodes, and the counter
    /// 4: `q_class_unbreakables` ([`Self::q_class_unbreakables`]). With its result `true`:
    ///
    /// - With no failed cluster, only `unresolvable_loops`.
    /// - Else `q_class_breakables` ([`Self::q_class_breakables`]). With `perpendicular`, the SYMMETRIC d nodes of the
    ///   cluster get the steps of [`Self::q_class_symmetries`]: a d node that `is_type1` flags ends the steps with no
    ///   `set_breakable_alignments_from_q_classes` and no `unresolvable_loops`. Else
    ///   `set_breakable_alignments_from_q_classes` ([`Self::set_breakable_alignments`]) and `unresolvable_loops`
    ///   ([`Self::unresolvable_loops`]).
    ///
    /// At the end, each recorded node gets the int 0 (`reset_all`).
    fn q_class_classes(
        &mut self,
        p: Id<Partition>,
        cluster: &mut FlagStack<DNode>,
        args: QArgs,
        failed: bool,
        perpendicular: bool,
    ) -> bool {
        let mut recorder = Vec::new();
        let mut unresolvable: FlagStack<DNode> = FlagStack::new();
        let mut counter = TURNS;
        let mut result = false;
        let unbreakable = self.q_class_unbreakables(
            cluster,
            &mut recorder,
            &mut counter,
            &mut unresolvable,
            args,
            perpendicular,
        );
        if unbreakable {
            let mut breakable = true;
            if failed {
                self.q_class_breakables(cluster, &mut recorder, &mut counter, (args.axis, perpendicular));
                if perpendicular {
                    let (ok, made) = self.q_class_symmetries(cluster, &mut unresolvable);
                    result |= made;
                    breakable = ok;
                }
                if breakable {
                    result |= self.set_breakable_alignments(p, cluster, args, perpendicular);
                }
            }
            if breakable {
                self.unresolvable_loops(&unresolvable);
            }
        }
        for g in recorder {
            self.g_nodes[g].number = 0;
        }
        result
    }

    /// `DCM2_node::set_int_with_recorder(q, recorder)` (0x7305e0): the int +48 of `g` gets `q`, and `g` goes onto the
    /// recorder. O(1).
    fn set_q_class(&mut self, g: Id<GNode>, q: i32, recorder: &mut Vec<Id<GNode>>) {
        self.g_nodes[g].number = q;
        recorder.push(g);
    }

    /// `q_class_unbreakables(F2, recorder, &counter, F3, args, perpendicular)` (0x8f3250). The result is
    /// `perpendicular` if no d node starts a class, else `true`. O(c²) in the cluster.
    ///
    /// For each d node D of F2 from the top whose first end G has the q class 0, and (with `perpendicular`) that is a
    /// PARALLEL or a PERPENDICULAR: if `get_new_q_class` of its first bond gives a class,
    /// `q_class_unbreakable_propagate(G, counter + 1 if G is perpendicular to the axis, else counter)`
    /// ([`Self::q_class_unbreakable_propagate`]) with a new stack, and the counter gets 4 more.
    fn q_class_unbreakables(
        &mut self,
        cluster: &FlagStack<DNode>,
        recorder: &mut Vec<Id<GNode>>,
        counter: &mut i32,
        unresolvable: &mut FlagStack<DNode>,
        args: QArgs,
        perpendicular: bool,
    ) -> bool {
        let mut result = perpendicular;
        let mut i = 0;
        while let Some(d) = cluster.examine(i) {
            i += 1;
            let h = self.d_nodes[d].bonds[0];
            let g = self.bonds[h].g_node;
            if self.g_nodes[g].number != 0 || (perpendicular && !matches!(self.d_nodes[d].kind.0, 4 | 5)) {
                continue;
            }
            if self.get_new_q_class(h, args).is_none() {
                continue;
            }
            let start = *counter + i32::from(self.perpendicular(g, args.axis));
            let mut stack = Vec::new();
            let walk = Walk {
                cluster,
                args,
                perpendicular,
            };
            self.q_class_unbreakable_propagate(g, start, None, (recorder, &mut stack, unresolvable), walk);
            *counter += TURNS;
            result = true;
        }
        result
    }

    /// `q_class_unbreakable_propagate(g, q, recorder, from, stack, F3, F2, args, perpendicular)` (0x8f2d00). O(c²) in
    /// the cluster.
    ///
    /// `g` gets the q class `q`. Then each bond of `g` (the full count, from the head) whose d node D is not `from`,
    /// has the flag F2, and (with `perpendicular`) is a PARALLEL or a PERPENDICULAR: with the class q′ of
    /// `get_new_q_class` of the bond, and the other end H:
    ///
    /// - H with the class 0: D goes onto the stack, H gets the same walk with q′ and `from` = D, and D comes off the
    ///   stack.
    /// - H with a class that is not q′, and D with no flag F3: the d nodes of the stack from its top down to the first
    ///   d node with H at an end go onto a local stack. If one has H at an end, D gets the flag F3, and each d node of
    ///   the local stack, from its top, gets F3.
    fn q_class_unbreakable_propagate(
        &mut self,
        g: Id<GNode>,
        q: i32,
        from: Option<Id<DNode>>,
        (recorder, stack, unresolvable): (&mut Vec<Id<GNode>>, &mut Vec<Id<DNode>>, &mut FlagStack<DNode>),
        walk: Walk<'_>,
    ) {
        self.set_q_class(g, q, recorder);
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if Some(d) == from
                || !walk.cluster.contains(d)
                || (walk.perpendicular && !matches!(self.d_nodes[d].kind.0, 4 | 5))
            {
                continue;
            }
            let Some(new) = self.get_new_q_class(h, walk.args) else {
                continue;
            };
            let other = self.other_node(h);
            let old = self.g_nodes[other].number;
            if old == 0 {
                stack.push(d);
                self.q_class_unbreakable_propagate(other, new, Some(d), (recorder, stack, unresolvable), walk);
                stack.pop();
                continue;
            }
            if new == old || unresolvable.contains(d) {
                continue;
            }
            let mut local = Vec::new();
            let mut found = false;
            for &e in stack.iter().rev() {
                local.push(e);
                if self.q_ends(e).contains(&other) {
                    found = true;
                    break;
                }
            }
            if !found {
                continue;
            }
            unresolvable.push(d);
            for &e in local.iter().rev() {
                unresolvable.push(e);
            }
        }
    }

    /// `unsatisfiedness(d)` (0x8ee580, static): the result is always 0.0, because the function writes 0 into `xmm0`
    /// after its products (0x8ee617). The reads of the directions (slot 172) of the two ends, and of the axis of a
    /// SYMMETRIC, still occur, and the port does them for their callbacks. O(1).
    ///
    /// # Panics
    ///
    /// For a PATTERNED d node (the reads of its pattern node, task B.4).
    fn q_unsatisfiedness(&self, d: Id<DNode>) -> f64 {
        let view = self.bond_globals().view;
        let [g1, g2] = self.q_ends(d);
        let _ = self.bond_geometry(g1).direction(&view);
        let _ = self.bond_geometry(g2).direction(&view);
        match self.d_nodes[d].kind.0 {
            16 => panic!("unsatisfiedness (0x8ee580) of a PATTERNED d node comes with task B.4"),
            9 => {
                let _ = self.bond_geometry(self.q_axis(d)).direction(&view);
            }
            _ => {}
        }
        0.0
    }

    /// The order of `q_class_breakables` (0x8eff30): `true` if `x` comes before `y`. The larger
    /// [`Self::q_unsatisfiedness`] comes first (the values are always equal), then the smaller creation number. The
    /// original reads the value of `x` first. O(1).
    fn q_before(&self, x: Id<DNode>, y: Id<DNode>) -> bool {
        let ux = self.q_unsatisfiedness(x);
        let uy = self.q_unsatisfiedness(y);
        if uy > ux {
            return true;
        }
        if ux > uy {
            return false;
        }
        self.d_nodes[x].creation_number < self.d_nodes[y].creation_number
    }

    /// `q_class_breakables(F2, recorder, &counter, axis, perpendicular)` (0x8eff30). O(c²) in the cluster.
    ///
    /// The d nodes of F2 from the top whose two ends are in different classes, or in the class 0, go onto a stack.
    /// The insertion sort orders the stack from its top with [`Self::q_before`] (35 d nodes or less). Then each d node
    /// from the top (with `perpendicular`, only a PARALLEL or a PERPENDICULAR), with the ends G1 (the first bond) and
    /// G2, the classes c1 and c2, the turns t1 and t2, and the change k of
    /// `local_q_class_change_from_d_node_physical_alignment` ([`Self::local_q_change_physical`]):
    ///
    /// - c1 and c2 are 0: G1 gets the counter, G2 the counter plus k of the first bond, and the counter gets 4 more.
    /// - c2 is 0: G2 gets c1 + (t1 + k) mod 4.
    /// - c1 is 0: G1 gets c2 + (t2 + k of the second bond) mod 4.
    /// - Else, for different classes, `q_class_invade_propagate(G2, c1, (t1 + k − t2) mod 4)`
    ///   ([`Self::q_class_invade_propagate`]).
    ///
    /// # Panics
    ///
    /// For more than 35 d nodes: the quick sort with the seed 1234 (task B.4).
    fn q_class_breakables(
        &mut self,
        cluster: &FlagStack<DNode>,
        recorder: &mut Vec<Id<GNode>>,
        counter: &mut i32,
        (axis, perpendicular): (Id<GNode>, bool),
    ) {
        let class = |s: &Self, g: Id<GNode>| {
            let q = s.g_nodes[g].number;
            q - q % TURNS
        };
        // The stack from its top: the first item is the top.
        let mut stack = Vec::new();
        let mut i = 0;
        while let Some(d) = cluster.examine(i) {
            i += 1;
            let [g1, g2] = self.q_ends(d);
            let (c1, c2) = (class(self, g1), class(self, g2));
            if c2 != c1 || c1 == 0 {
                stack.push(d);
            }
        }
        stack.reverse();
        assert!(
            stack.len() <= 35,
            "the quick sort of q_class_breakables (0x8eff30) for more than 35 d nodes comes with task B.4"
        );
        for k in 1..stack.len() {
            let x = stack[k];
            let mut j = k;
            while j > 0 && self.q_before(x, stack[j - 1]) {
                stack[j] = stack[j - 1];
                j -= 1;
            }
            stack[j] = x;
        }
        for d in stack {
            if perpendicular && !matches!(self.d_nodes[d].kind.0, 4 | 5) {
                continue;
            }
            let [h1, h2] = self.d_nodes[d].bonds;
            let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            let (q1, q2) = (self.g_nodes[g1].number, self.g_nodes[g2].number);
            let (t1, t2) = (q1 % TURNS, q2 % TURNS);
            let (c1, c2) = (q1 - t1, q2 - t2);
            if c1 == 0 && c2 == 0 {
                let k = self.local_q_change_physical(h1, TURNS);
                self.set_q_class(g1, *counter, recorder);
                self.set_q_class(g2, *counter + k, recorder);
                *counter += TURNS;
            } else if c2 == 0 {
                let k = modulo(t1 + self.local_q_change_physical(h1, TURNS), TURNS);
                self.set_q_class(g2, k + c1, recorder);
            } else if c1 == 0 {
                let k = modulo(t2 + self.local_q_change_physical(h2, TURNS), TURNS);
                self.set_q_class(g1, c2 + k, recorder);
            } else if c1 != c2 {
                let k = modulo(t1 + self.local_q_change_physical(h1, TURNS) - t2, TURNS);
                self.q_class_invade_propagate(g2, (c1, k), recorder, (cluster, axis), perpendicular);
            }
        }
    }

    /// `q_class_invade_propagate(g, class, k, recorder, F2, axis, perpendicular)` (0x8eefa0) with a line axis. O(c·b)
    /// in the class.
    ///
    /// With the old class c of `g`, `g` gets `class` + (t + k) mod 4. Then each bond of `g` (the full count, from the
    /// head) whose d node has the flag F2 (with `perpendicular`, a PARALLEL or a PERPENDICULAR) and whose other end H
    /// has the class c gets the same walk. For a SYMMETRIC or the type 79 whose ends are not parallel and not
    /// perpendicular to the axis, an odd k becomes 4 − k for H and for the next bonds.
    fn q_class_invade_propagate(
        &mut self,
        g: Id<GNode>,
        (class, mut k): (i32, i32),
        recorder: &mut Vec<Id<GNode>>,
        (cluster, axis): (&FlagStack<DNode>, Id<GNode>),
        perpendicular: bool,
    ) {
        let q = self.g_nodes[g].number;
        let old = q - q % TURNS;
        self.set_q_class(g, (q % TURNS + k) % TURNS + class, recorder);
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if !cluster.contains(d) || (perpendicular && !matches!(self.d_nodes[d].kind.0, 4 | 5)) {
                continue;
            }
            let other = self.other_node(h);
            let qo = self.g_nodes[other].number;
            if qo - qo % TURNS != old {
                continue;
            }
            if matches!(self.d_nodes[d].kind.0, 9 | 79) {
                let [e1, e2] = self.q_ends(d);
                let parallel = self.g_parallel(e1, axis) || self.g_parallel(e2, axis);
                let perp = self.perpendicular(e1, axis) || self.perpendicular(e2, axis);
                if !perp && !parallel && k & !2 == 1 {
                    k = 4 - k;
                }
            }
            self.q_class_invade_propagate(other, (class, k), recorder, (cluster, axis), perpendicular);
        }
    }

    /// `set_breakable_alignments_from_q_classes(F2, args, perpendicular)` (0x8efca0) with a line axis. The result is
    /// `true` if a d node got a new specified alignment or a pp add. O(c) in the cluster, plus the pp adds.
    ///
    /// For each d node D of F2 from the top (with `perpendicular`, only a PARALLEL or a PERPENDICULAR) whose first bond
    /// gives no class (`get_new_q_class`): with the turns t1 and t2 of its two ends, r = (t2 − t1) mod 4. D gets the
    /// dimension flags 0xC0, and with no flag 0x40 before, the pp counter (global data +172) increases by 1. Then:
    ///
    /// - A SYMMETRIC: the flag 0x10 if r is `local_q_class_change_for_positive_alignment_symmetry`, else 0x10 clear.
    ///   The result gets the new flag 0x40.
    /// - A PARALLEL: 0x10 for r = 0. A PERPENDICULAR: 0x10 for r = 1. Then `DCM2_pp_alignment_handler::add_constraint`
    ///   ([`Self::pp_add_constraint`]) gives the result.
    /// - Each other type: 0x10 for r = 0 (`local_q_class_change_for_positive_alignment_pattern` gives 0 for a d node
    ///   that is not a PATTERNED d node). The result gets the new flag 0x40.
    fn set_breakable_alignments(
        &mut self,
        p: Id<Partition>,
        cluster: &FlagStack<DNode>,
        args: QArgs,
        perpendicular: bool,
    ) -> bool {
        let mut result = false;
        let mut i = 0;
        while let Some(d) = cluster.examine(i) {
            i += 1;
            let kind = self.d_nodes[d].kind.0;
            if perpendicular && !matches!(kind, 4 | 5) {
                continue;
            }
            let h = self.d_nodes[d].bonds[0];
            let [g1, g2] = self.q_ends(d);
            let (q1, q2) = (self.g_nodes[g1].number, self.g_nodes[g2].number);
            if self.get_new_q_class(h, args).is_some() {
                continue;
            }
            let r = modulo(q2 % TURNS - q1 % TURNS, TURNS);
            let new = self.d_nodes[d].data.flags & ALIGNMENT_SPECIFIED == 0;
            self.d_nodes[d].data.flags |= ALIGNMENT_SPECIFIED | ALIGNMENT_LOCKED;
            if new {
                let q = self.partition_of(g1);
                self.partitions[q].global_data.alignments.pp += 1;
            }
            let side = match kind {
                9 => {
                    result |= new;
                    r == self.local_q_change_symmetry(h)
                }
                4 => r == 0,
                5 => r == TURNS / 4,
                _ => {
                    assert!(
                        self.patterned_d(d).is_none(),
                        "local_q_class_change_for_positive_alignment_pattern (0x8ef250) comes with task B.4"
                    );
                    result |= new;
                    r == 0
                }
            };
            if side {
                self.d_nodes[d].data.flags |= MEASURED_SIDE;
            } else {
                self.d_nodes[d].data.flags &= !MEASURED_SIDE;
            }
            if matches!(kind, 4 | 5) {
                result |= self.with_pp_handler(p, |s, handler| s.pp_add_constraint(d, handler));
            }
        }
        result
    }

    /// The steps of `DCM2_imply_alignments_from_symmetry_q_classes` (0x8f3470) for the SYMMETRIC d nodes of the
    /// cluster F2 with `perpendicular`, after `q_class_breakables`. The first result is `false` if `is_type1`
    /// ([`Self::is_type1`]) flagged a d node: then the original skips `set_breakable_alignments_from_q_classes` and
    /// `unresolvable_loops`. The second result is `true` if a SYMMETRIC with no specified alignment set the reference.
    /// O(c).
    ///
    /// The SYMMETRIC d nodes of F2 from the top go onto two stacks: A with the dimension flag 0x40, B without it.
    ///
    /// 1. For each d node of A from the top, with T = `is_type1` and P = slot 184: the first gives the reference
    ///    R = !(T ⊕ P). Each next one with T ⊕ P = R gets the flag F3.
    /// 2. For each d node of B from the top, with the positive root P′ (bit 0 of the root 1 of the dimension data) and
    ///    T: a flag of `is_type1` ends the loop. Else the flags 0xC0, the pp counter (global data +172) increases by 1,
    ///    and the flag 0x10 for T = R (with A not empty, or after the first of B), or for P′ with R = !(T ⊕ P′) for
    ///    the first of B with A empty. A loop to its end gives the second result `true` if the first of B set R.
    fn q_class_symmetries(&mut self, cluster: &FlagStack<DNode>, unresolvable: &mut FlagStack<DNode>) -> (bool, bool) {
        let mut specified = Vec::new();
        let mut other = Vec::new();
        let mut i = 0;
        while let Some(d) = cluster.examine(i) {
            i += 1;
            if self.d_nodes[d].kind != ConstraintKind::SYMMETRIC {
                continue;
            }
            if self.d_nodes[d].data.flags & ALIGNMENT_SPECIFIED != 0 {
                specified.push(d);
            } else {
                other.push(d);
            }
        }
        let mut flagged = false;
        let mut reference = false;
        let mut have_reference = false;
        for (k, &d) in specified.iter().rev().enumerate() {
            let t = self.is_type1(d, &mut flagged);
            let positive = self.is_positive_pp_aligned(d);
            if k == 0 {
                reference = !(t ^ positive);
            } else if reference == (t ^ positive) {
                unresolvable.push(d);
            }
            have_reference = true;
        }
        let mut made = false;
        let mut ended = true;
        for &d in other.iter().rev() {
            let root = self.d_nodes[d].data.roots[1] & 1 != 0;
            let t = self.is_type1(d, &mut flagged);
            if flagged {
                ended = false;
                break;
            }
            self.d_nodes[d].data.flags |= ALIGNMENT_SPECIFIED | ALIGNMENT_LOCKED;
            let q = self.partition_of(self.q_ends(d)[0]);
            self.partitions[q].global_data.alignments.pp += 1;
            let side = if have_reference {
                t == reference
            } else {
                reference = !(t ^ root);
                made = true;
                root
            };
            have_reference = true;
            if side {
                self.d_nodes[d].data.flags |= MEASURED_SIDE;
            } else {
                self.d_nodes[d].data.flags &= !MEASURED_SIDE;
            }
        }
        (!flagged, ended && made)
    }

    /// `is_type1(d, &flag)` (0x8ee350): with the q classes q1 and q2 of the two ends, `false` with the flag set for
    /// two classes. Else the turns (t1, t2) give `true` for (0, 1), (1, 0), (2, 3), and (3, 2), `false` for (0, 3),
    /// (3, 0), (1, 2), and (2, 1), and `false` with the flag set for the other pairs. O(1).
    fn is_type1(&self, d: Id<DNode>, flag: &mut bool) -> bool {
        let [g1, g2] = self.q_ends(d);
        let (q1, q2) = (self.g_nodes[g1].number, self.g_nodes[g2].number);
        if q1 - q1 % 4 != q2 - q2 % 4 {
            *flag = true;
            return false;
        }
        match (q1 & 3, q2 & 3) {
            (0, 1) | (1, 0) | (2, 3) | (3, 2) => true,
            (0, 3) | (3, 0) | (1, 2) | (2, 1) => false,
            _ => {
                *flag = true;
                false
            }
        }
    }

    /// `unresolvable_loops(F3)` (0x8ee440): each d node of F3 from the top gets `set_symmetry_not_resolvable` for a
    /// SYMMETRIC ([`Self::set_symmetry_not_resolvable`]), else `set_not_resolvable` ([`Self::d_set_not_resolvable`]).
    /// O(n).
    ///
    /// # Panics
    ///
    /// For a PATTERNED d node (`set_patterned_not_resolvable`, task B.4).
    fn unresolvable_loops(&mut self, unresolvable: &FlagStack<DNode>) {
        let mut i = 0;
        while let Some(d) = unresolvable.examine(i) {
            i += 1;
            if self.q_symmetric(d).is_some() {
                self.set_symmetry_not_resolvable(d);
            } else {
                assert!(
                    self.patterned_d(d).is_none(),
                    "set_patterned_not_resolvable of unresolvable_loops (0x8ee440) comes with task B.4"
                );
                self.d_set_not_resolvable(d);
            }
        }
    }
}

/// The fixed arguments of the walk of `q_class_unbreakable_propagate` (0x8f2d00): F2, the args, and `perpendicular`.
#[derive(Clone, Copy)]
struct Walk<'a> {
    /// The flag F2 of the cluster
    cluster: &'a FlagStack<DNode>,
    /// The args of the cluster
    args: QArgs,
    /// With `perpendicular`, only the PARALLEL and the PERPENDICULAR d nodes go on
    perpendicular: bool,
}
