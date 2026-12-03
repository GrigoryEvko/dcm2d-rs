//! Walk 4 of `DCM2_process_equal_parameters` (0x46c5d0, the decompiled lines 767 thru 1339) and slot 371 of the
//! equal sizes (`mark_unresolvable`): `DCM2_equal_size::mark_unresolvable` (0x486c40) and
//! `DCM2_equal_para::mark_unresolvable` (0x46ab00).
//!
//! Walk 4 takes the `DCM2_equal_para` nodes of the unknown list from a heap. For each internal equal parameter value
//! (an internal PARAMETER_VALUE, 46) of an equal parameter, the curve of the d node gets the walk of its active
//! PARAMETER_VALUE bonds. Two internal equal parameter values of the same equal parameter class on one curve, whose
//! other ends are coincident through a COINCIDENT d node C (`implied_coincident`), make C redundant: C gets the prune.
//!
//! `gdb` measured the wide sessions of the seeds 529, 25, 1, 53, 75, and 237: each equal parameter of a NORMAL to an
//! ellipse has one heap entry with the key 4. Of its two pairs of PARAMETER_VALUE d nodes, one pair has an implied
//! COINCIDENT (between the line and the point of the NORMAL), which gets the prune. The other pair has none. Then
//! slot 371 of the equal parameter is `DCM2_equal_para::mark_unresolvable`, which calls
//! `DCM2_equal_size::mark_unresolvable`.

use std::collections::BTreeSet;

use dcm_frustum::app::Application;

use super::edit::status_slot;
use super::nodes::{Bond, DNode, FixedState, GNode};
use super::p_node::not_ported;
use super::{Partition, System};
use crate::model::arena::{Arena, Id};
use crate::model::heap::{Heap, HeapItem};
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::status::NodeStatus;

/// The bit 0x20 of the d node flag word +296: the COINCIDENT of a fixed parameter
const FIXED_PARAMETER: u32 = 0x20;
/// The status `NOT_RESOLVABLE` that `DCM2_equal_para::mark_unresolvable` writes (slot 29)
const NOT_RESOLVABLE: i32 = 2;

/// A `DCM2_g_heap_object` of walk 4: the equal parameter (+16), its key (+24), and the heap index (+8)
struct EqParaItem {
    /// The key: 2 times the active hes nodes, plus 1 if the curve of the first hes node is fixed
    key: i32,
    /// `DCM2_g_node::creation_number` (slot 22) of the equal parameter
    creation: i32,
    /// The equal parameter
    g: Id<GNode>,
    /// The 1-based heap index, or -1
    heap_index: i32,
}

impl HeapItem for EqParaItem {
    fn heap_index(&self) -> i32 {
        self.heap_index
    }

    fn set_heap_index(&mut self, index: i32) {
        self.heap_index = index;
    }
}

/// `eq_para_sort_fn(a, b)` (0x466890), the `greater` function of the heap: the keys (rounded, `(int)(k + 0.5)`)
/// compare first, then the creation numbers. Thus the root has the largest key. O(1).
fn eq_para_greater(a: &EqParaItem, b: &EqParaItem) -> bool {
    if a.key == b.key {
        a.creation < b.creation
    } else {
        a.key < b.key
    }
}

impl<F: Application> System<F> {
    /// `true` for an internal equal parameter value (`an_internal_equal_parameter_value`, 0x40caa0) whose p node
    /// (`equal_para_pnode`) has a bond (+112) whose d node is not an internal equal derivative. O(1).
    fn walk_4_value(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        if node.kind != ConstraintKind::PARAMETER_VALUE || node.equal.is_none() {
            return false;
        }
        let p = self
            .equal_para_pnode(d)
            .expect("an internal equal parameter value has its p node");
        !self.an_internal_equal_derivative(self.bonds[self.p_nodes.nodes[p].bond].d_node)
    }

    /// The size class (+544) of the equal size of the d node `d` (slot 77). O(1).
    fn size_class_of(&self, d: Id<DNode>) -> i32 {
        let size = self
            .equal_size_of_d(d)
            .expect("an internal equal parameter value has its equal size");
        self.equal_size(size).class
    }

    /// `DCM2_g_node::reset_flag_on_identicals(flag, from, false)` (0x5f0040): a node with the flag loses it. Then each
    /// active bond of the node from the head, other than `from`, whose d node has the identity bit (bit 0 of +296)
    /// gives the call to its other node if that node has the flag. O(n + b) in the identicals.
    fn reset_flag_on_identicals(&self, g: Id<GNode>, from: Option<Id<Bond>>, flag: &mut BTreeSet<Id<GNode>>) {
        if !flag.remove(&g) {
            return;
        }
        for h in self.active_bonds(g) {
            if Some(h) == from || self.d_nodes[self.bonds[h].d_node].flags & 1 == 0 {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            let other = self.bonds[pair].g_node;
            if flag.contains(&other) {
                self.reset_flag_on_identicals(other, Some(pair), flag);
            }
        }
    }

    /// Walk 4 of `DCM2_process_equal_parameters` (0x46c5d0, the decompiled lines 767 thru 1339) on the partition `p`.
    /// O(e·h·s²·b) for e equal parameters, h hes nodes, s PARAMETER_VALUE bonds of a curve, and b bonds.
    ///
    /// 1. Each node of `unknown_list` from the head, with no flag, that is a `DCM2_equal_para` (slot 272) gets the
    ///    flag on itself and its identicals, and goes onto a stack.
    /// 2. Each node of the stack, from the first push, loses the flag. With a hes node, it goes into a heap
    ///    (`eq_para_sort_fn`) with the key 2·a + f: a is the active count of its hes list (+528), and f is 1 if the
    ///    curve of the d node of the first hes node is fixed (+140 is 0).
    /// 3. Each equal parameter from the root of the heap: the curve (the g node of the first bond) of the d node of
    ///    each of its first (active count) hes nodes, if it has no flag, gets [`Self::walk_4_curve`], then the flag on
    ///    itself and its identicals.
    /// 4. If the stack of step 1 was not empty: each node of `unknown_list` from the head that is an equal size
    ///    (slot 267) gets slot 371 of its equal size ([`Self::mark_unresolvable_slot_371`]).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::walk_4_curve`] and of slot 371.
    pub(crate) fn equal_parameters_walk_4(&mut self, p: Id<Partition>) {
        let mut flag = BTreeSet::new();
        let mut stack = Vec::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if !flag.contains(&g) && self.is_equal_para(g) {
                self.lc_set_flag_on_identicals(g, None, &mut flag);
                stack.push(g);
            }
        }
        if stack.is_empty() {
            return;
        }
        let mut items = Arena::new();
        let mut heap = Heap::new();
        for &g in &stack {
            self.reset_flag_on_identicals(g, None, &mut flag);
            let es = self.equal_size(g);
            let Some(&head) = es.hes.first() else {
                continue;
            };
            let curve = self.bonds[self.d_nodes[head].bonds[0]].g_node;
            let active = i32::try_from(es.active).unwrap_or(i32::MAX);
            let key = 2 * active + i32::from(self.g_nodes[curve].fixed == FixedState::FIXED);
            let item = items.insert(EqParaItem {
                key,
                creation: self.g_creation_number(g),
                g,
                heap_index: -1,
            });
            heap.insert(&mut items, item, eq_para_greater);
        }
        while let Some(item) = heap.remove_root(&mut items, eq_para_greater) {
            let g = items[item].g;
            let mut i = 0;
            while i < self.equal_size(g).active {
                let d = self.equal_size(g).hes[i];
                let curve = self.bonds[self.d_nodes[d].bonds[0]].g_node;
                if !flag.contains(&curve) {
                    self.walk_4_curve(curve);
                    self.lc_set_flag_on_identicals(curve, None, &mut flag);
                }
                i += 1;
            }
        }
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if self.g_nodes[g].equal_size.is_some() {
                self.mark_unresolvable_slot_371(g);
            }
        }
    }

    /// The walk of the curve `curve` in step 3 of [`Self::equal_parameters_walk_4`]. O(s²·b) for s active
    /// PARAMETER_VALUE bonds.
    ///
    /// S is `store_all_active(46)` of `curve`, from the top. For each bond h of S whose d node is an internal equal
    /// parameter value ([`Self::walk_4_value`]) with the size class c, and with the other end P: each other bond k of
    /// S whose d node is such a value with the class c, and with the other end Q, gets `implied_coincident(P, Q)`.
    /// A COINCIDENT gives [`Self::walk_4_coincident`], else [`Self::walk_4_dependence`].
    fn walk_4_curve(&mut self, curve: Id<GNode>) {
        let stack = self.active_of_kind(curve, ConstraintKind::PARAMETER_VALUE);
        for &h in &stack {
            let d = self.bonds[h].d_node;
            if !self.walk_4_value(d) {
                continue;
            }
            let class = self.size_class_of(d);
            let point = self.other_node(h);
            for &k in &stack {
                let e = self.bonds[k].d_node;
                if e == d || !self.walk_4_value(e) || self.size_class_of(e) != class {
                    continue;
                }
                let other = self.other_node(k);
                match self.implied_coincident(point, other) {
                    Some(found) => self.walk_4_coincident(found.d, point, other, class),
                    None => self.walk_4_dependence(point, other),
                }
            }
        }
    }

    /// The path of an implied COINCIDENT `c` of the ends `p` (P) and `q` (Q) in [`Self::walk_4_curve`]. O(L·b²) for
    /// the prune. `class` is the size class of the first PARAMETER_VALUE.
    ///
    /// `c` gets [`Self::walk_4_prune`] if it has no bit 0x20 of +296. Else let A be Q if Q is a point or a line, or
    /// else P (and B the other one). If A and B are both curves, if the p node of B on `c` (`parameter_node`) is not
    /// fixed (+248 is not 0), if no end of `c` other than A has the identity class (+144, more than 0) of A, `c`
    /// gets the prune too.
    ///
    /// # Panics
    ///
    /// For an end of `c` with the class of A that is not A: `store_identical_to` (0x5f1cc0), the prune of the
    /// IDENTICAL, and `prune_identity_class` come with task B.3. Also for the panics of [`Self::walk_4_prune`].
    fn walk_4_coincident(&mut self, c: Id<DNode>, p: Id<GNode>, q: Id<GNode>, class: i32) {
        if self.d_nodes[c].flags & FIXED_PARAMETER == 0 {
            self.walk_4_prune(c, class);
            return;
        }
        let kind = |g: Id<GNode>| self.geometry(g).kind.0;
        let (a, b) = if kind(q) <= 1 {
            (q, p)
        } else if kind(p) <= 1 {
            (p, q)
        } else {
            self.walk_4_prune(c, class);
            return;
        };
        let fixed = self
            .g_parameter_node(b, c)
            .is_some_and(|x| self.p_nodes.nodes[x].fixed == FixedState::FIXED);
        let identity = self.g_nodes[a].identity_class;
        let same = |g: Id<GNode>| {
            let k = self.g_nodes[g].identity_class;
            k > 0 && k == identity
        };
        let [e1, e2] = self.d_nodes[c].bonds.map(|h| self.bonds[h].g_node);
        let target = if same(e1) {
            Some(e1)
        } else if same(e2) {
            Some(e2)
        } else {
            None
        };
        match target {
            Some(t) if fixed && t != a => not_ported(
                "DCM2_g_node::store_identical_to and prune_identity_class in walk 4 of \
                 DCM2_process_equal_parameters",
                0x46_e1ee,
            ),
            _ => self.walk_4_prune(c, class),
        }
    }

    /// LABEL_170 of walk 4: the prune of the COINCIDENT `c` of the size class `class`. O(L·b²).
    ///
    /// 1. Slot 58 (`prune(14)`), `DCM2_prune_repeated_constraint(c, null, null, 0, 0)`, and
    ///    `DCM2_prune_repeated_equal_distance(c, null, 0)`.
    /// 2. With more than one active PARAMETER_VALUE bond on each end of `c` (S1 of the first end, S2 of the second
    ///    end): each internal equal parameter value X of S1, from the top, gets the prune if its other end has the
    ///    identity class (+144, more than 0) of the second end of `c`. Else, if the size class c' of X is not
    ///    `class`, each internal equal parameter value of S2 with the class c' and a status other than 14 gets the
    ///    prune.
    ///
    /// # Panics
    ///
    /// For a COINCIDENT with a helper object (+288), and for each prune of step 2 (the prune of an internal equal
    /// parameter value, task B.3).
    fn walk_4_prune(&mut self, c: Id<DNode>, class: i32) {
        assert!(
            self.d_nodes[c].equal.is_none(),
            "DCM2_d_node::prune (0x4145f0) of a d node with a helper object (+288) in walk 4 of \
             DCM2_process_equal_parameters (0x46c5d0) comes with task B.4"
        );
        self.prune_without_t_nodes(c, NodeStatus::Pruned);
        let _ = self.prune_repeated_constraint_with(c, None, false, false);
        self.prune_repeated_equal_distance_with_hits(c, &[]);
        let [e1, e2] = self.d_nodes[c].bonds.map(|h| self.bonds[h].g_node);
        let first = self.active_of_kind(e1, ConstraintKind::PARAMETER_VALUE);
        if first.len() <= 1 {
            return;
        }
        let second = self.active_of_kind(e2, ConstraintKind::PARAMETER_VALUE);
        if second.len() <= 1 {
            return;
        }
        let internal = |s: &Self, d: Id<DNode>| {
            s.d_nodes[d].kind == ConstraintKind::PARAMETER_VALUE && s.d_nodes[d].equal.is_some()
        };
        let identity = self.g_nodes[e2].identity_class;
        let slot = status_slot(self.globals.apply_state.0);
        for &h in &first {
            let x = self.bonds[h].d_node;
            if !internal(self, x) {
                continue;
            }
            let k = self.g_nodes[self.other_node(h)].identity_class;
            let pruned = if k > 0 && k == identity {
                true
            } else {
                let cx = self.size_class_of(x);
                cx != class
                    && second.iter().any(|&m| {
                        let y = self.bonds[m].d_node;
                        internal(self, y)
                            && self.d_nodes[y].s_status[slot] != NodeStatus::Pruned as i32
                            && self.size_class_of(y) == cx
                    })
            };
            if pruned {
                not_ported(
                    "the prune of an internal equal parameter value after a COINCIDENT in walk 4 of \
                     DCM2_process_equal_parameters",
                    0x46_d90d,
                );
            }
        }
    }

    /// The path of no implied COINCIDENT between `p` (P) and `q` (Q) in [`Self::walk_4_curve`]. O(b).
    ///
    /// Let C be P if it is a parametric curve (the types 4 to 6), else Q (and R the other end). With no such C, or
    /// if R is not a point or a line, nothing occurs. Else each of the first (active count) bonds of C, from the
    /// head, with a DEPENDENCE (15) or a SIMPLE_DEPENDENCE (24) d node whose dependee has the identity class (+144,
    /// more than 0) of R, gives the move of the bonds to a `DCM2_clone_g_node` or `store_identical_to`.
    ///
    /// # Panics
    ///
    /// For such a dependence: the clone g node and `prune_identity_class` come with task B.3.
    fn walk_4_dependence(&self, p: Id<GNode>, q: Id<GNode>) {
        let parametric = |g: Id<GNode>| matches!(self.geometry(g).kind.0, 4..=6);
        let (curve, other) = if parametric(p) {
            (p, q)
        } else if parametric(q) {
            (q, p)
        } else {
            return;
        };
        if self.geometry(other).kind.0 > 1 {
            return;
        }
        let identity = self.g_nodes[other].identity_class;
        for h in self.active_bonds(curve) {
            let d = self.bonds[h].d_node;
            if !matches!(self.d_nodes[d].kind.0, 15 | 24) {
                continue;
            }
            let k = self
                .d_dependee(d)
                .map_or(0, |dependee| self.g_nodes[dependee].identity_class);
            if k > 0 && k == identity {
                not_ported(
                    "the DCM2_clone_g_node of a dependence in walk 4 of DCM2_process_equal_parameters",
                    0x46_e3d8,
                );
            }
        }
    }

    /// Slot 371 (`mark_unresolvable`) of the equal size `g`: `DCM2_equal_para::mark_unresolvable` (0x46ab00) for a
    /// `DCM2_equal_para`, else `DCM2_equal_size::mark_unresolvable` (0x486c40) for each other class (the vtables of
    /// the classes of [`super::equal_distance::EqualSizeKind`]). O(h·b).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::mark_unresolvable_equal_size`] and of `unresolvable_case_2`.
    pub(crate) fn mark_unresolvable_slot_371(&mut self, g: Id<GNode>) {
        if !self.is_equal_para(g) {
            self.mark_unresolvable_equal_size(g);
            return;
        }
        if self.n_fixed_pnode(g) <= 1 && !self.unresolvable_case_2(g) {
            self.mark_unresolvable_equal_size(g);
            return;
        }
        let es = self.equal_size(g);
        let active: Vec<Id<DNode>> = es.hes.iter().take(es.active).copied().collect();
        for d in active {
            self.set_d_status(d, NOT_RESOLVABLE);
            for h in self.d_nodes[d].bonds {
                let end = self.bonds[h].g_node;
                self.set_node_status(end, NOT_RESOLVABLE);
            }
        }
    }

    /// The first (active count) hes nodes of the equal size `g`, from the head. O(h).
    pub(crate) fn active_hes(&self, g: Id<GNode>) -> Vec<Id<DNode>> {
        let es = self.equal_size(g);
        es.hes.iter().take(es.active).copied().collect()
    }

    /// `DCM2_equal_para::unresolvable_case_2()` (0x469640). O(h·(n + b)) for the walks of `fixed_direction`.
    ///
    /// For each of the first (active count) hes nodes, from the head, with the d node D: if an end L of D is a line
    /// (the second end first), let E be the other end. If the d node of the bond (+112) of the p node of E on D
    /// (`parameter_node`) is a TANGENT (7), and L has a fixed direction v (`fixed_direction`): the first such v is
    /// kept, and a next v whose cross product with the kept v is more than A (the angular resolution, manager globals
    /// +96) in magnitude gives `true`. Else the result is `false`.
    ///
    /// # Panics
    ///
    /// For an end E with no p node on D (the original reads a null pointer).
    fn unresolvable_case_2(&self, g: Id<GNode>) -> bool {
        let angular = self.globals.resolutions.angular;
        let mut kept: Option<d3u::geom::Vec2> = None;
        for d in self.active_hes(g) {
            let [first, second] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
            let (line, other) = if self.geometry(second).kind == GeometryKind::LINE {
                (second, first)
            } else if self.geometry(first).kind == GeometryKind::LINE {
                (first, second)
            } else {
                continue;
            };
            let pn = self
                .g_parameter_node(other, d)
                .expect("DCM2_equal_para::unresolvable_case_2 (0x469640) reads the p node of the end");
            if self.d_nodes[self.bonds[self.p_nodes.nodes[pn].bond].d_node].kind != ConstraintKind::TANGENT {
                continue;
            }
            let Some(v) = self.fixed_direction(line) else {
                continue;
            };
            match kept {
                Some(k) if v.cross(k).abs() > angular => return true,
                Some(_) => {}
                None => kept = Some(v),
            }
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A heap item of the key `key` and the creation number `creation`, with the g node of a point.
    fn item(key: i32, creation: i32) -> EqParaItem {
        use crate::system::test_app::{Shape, TestApp};
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = s.add_g(dcm_types::AppPtr::from_addr(1)).expect("a point");
        EqParaItem {
            key,
            creation,
            g,
            heap_index: -1,
        }
    }

    #[test]
    fn the_heap_gives_the_largest_key_first_then_the_largest_creation_number() {
        let mut items = Arena::new();
        let mut heap = Heap::new();
        for (key, creation) in [(2, 5), (4, 1), (4, 3), (3, 9)] {
            let id = items.insert(item(key, creation));
            heap.insert(&mut items, id, eq_para_greater);
        }
        let mut order = Vec::new();
        while let Some(id) = heap.remove_root(&mut items, eq_para_greater) {
            order.push((items[id].key, items[id].creation));
        }
        assert_eq!(order, [(4, 3), (4, 1), (3, 9), (2, 5)]);
    }
}
