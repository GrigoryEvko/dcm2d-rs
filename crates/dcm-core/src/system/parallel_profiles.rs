//! `DCM2_prune_parallel_profiles` (0xa30f00): the search of the parallel profiles in the class lists of
//! `prune_overconstrained` (0x644410).
//!
//! `class_buckets` of [`super::prune`] puts the nodes of `unknown_list` into the 2c + 1 lists of the c classes. Then
//! this function gives a mark to each list of points and circles, sorts these lists by the position of their head, and
//! gives each node of each list with a mark to `possible_pp_node` (0xa21480). Only a node with two active TANGENT bonds
//! or more starts the search of a pair (`DCM2_parallel_profile::pp_pair`, 0xa30980).
//!
//! Measured with `gdb` in `x2_comsol_model1`: the two calls with a TANGENT (the steps 762 and 855) give a mark to the
//! four lists 2, 3, 4, and 6 (and 2, 4, 5, and 6), and the sort gives 2, 6, 4, 3 (and 2, 5, 4, 6). `possible_pp_node`
//! gives `false` for each node, thus `pp_pair` does not run, and the function does not change the graph.
//!
//! Measured with `gdb` in `x2_comsol_circles` (task L.3, part d): the calls at the global abort counts 4180, 4864,
//! 5699, 6472, 7254, 8029, 8901, and 9696 have a TANGENT. In each call, two circles of the lists with a mark have two
//! TANGENT bonds, and each one gets `pp_pair` with a point of its list (`possible_pp_node2` gives `true` for a point
//! with a COINCIDENT, and `false` for a circle with one TANGENT). The search goes from the circle along a TANGENT to a
//! line, and from the point along a COINCIDENT to a line in the same parallel class. Then
//! `pp_pair_check_identical` (0xa30290) gives each pair of identicals of the two lines to `pp_pair` again. In that
//! second level, no line of a TANGENT bond is equivalent to a partner of the second line. Thus each `pp_pair` gives 0,
//! each `pp_pair_check_identical` gives `false`, and `parallel_topologies` (0xa276a0), the found path, and the prune
//! path do not run. The search changes only the integers (+48) of the g nodes and of the d nodes, and it writes 0 into
//! each of them again.

use d3u::geom::Vec2;
use d3u::sort::heapsort;
use dcm_frustum::app::Application;

use super::nodes::{DNode, GNode};
use super::{Partition, System};
use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::{NodeList, nodes_of};

/// The geometry type of a point.
const POINT: i32 = 0;
/// The geometry type of a line.
const LINE: i32 = 1;
/// The geometry type of a circle.
const CIRCLE: i32 = 2;
/// The geometry type of a fixed-radius circle.
const FIXED_RADIUS_CIRCLE: i32 = 12;
/// Bit 1 of the d node flag word +296, which `pp_pair` (0xa30980) reads before the identity classes of the two ends of
/// a TANGENT.
const D_FLAG_2: u32 = 2;

/// The geometry types of the lists with a mark: the bits 0 (point), 2 (circle), and 12 (fixed-radius circle) of the
/// constant 4101.
const PROFILE_TYPES: u64 = 4101;

/// A record of a list with a mark (0x20 bytes, `operator new(0x20)` at 0xa31094): the index of the list (+0) and the
/// position of its head (+8 and +16). The original also writes the linear resolution into +24, which this function
/// does not read.
#[derive(Clone, Copy, Debug, PartialEq)]
struct ClassRecord {
    /// The index of the list (+0)
    list: usize,
    /// The position of the head of the list (+8 and +16): slot 169, `value(true)`
    key: Vec2,
}

/// The state of the search: the part of `DCM2_parallel_profile` (constructor 0xa301d0) that the port reads.
///
/// The original also has the stack of the pruned d nodes (+8, the stack of 0xa30f00) and the copy of the path (+1072).
/// Only the found path and the prune path of `pp_pair_check_identical` (0xa30290) write them, and the port stops
/// there with a named panic.
#[derive(Debug, Default)]
struct ParallelProfile {
    /// The marks of the class lists (+0, the byte array of 0xa30f00). `pp_pair` writes 0 into the mark of the
    /// concentric class (+152) of its first node, if that node is not a line.
    marks: Vec<bool>,
    /// The path (+16 thru +1064): the two d nodes of each level of the search. Each call of
    /// `pp_pair_check_identical` pushes two, and `pp_pair` removes them after the call.
    path: Vec<Id<DNode>>,
}

/// `ppp_class_sort_fn(a, b)` (0xa210c0): the compare function of the records, first on x, then on y. O(1).
///
/// With d = a − b, the result is −1 if 0 > d.x, else 1 if d.x > 0. Else it is −1 if 0 > d.y, else 1 if d.y > 0,
/// else 0. Each compare is `comisd` with `ja`, thus a NaN gives `false`: a NaN in x goes to the compare of y, and a
/// NaN in y gives 0.
#[must_use]
pub fn ppp_class_sort(a: Vec2, b: Vec2) -> i32 {
    let dx = a.x - b.x;
    if 0.0 > dx {
        return -1;
    }
    if dx > 0.0 {
        return 1;
    }
    let dy = a.y - b.y;
    if 0.0 > dy {
        return -1;
    }
    i32::from(dy > 0.0)
}

impl<F: Application> System<F> {
    /// `DCM2_prune_parallel_profiles(data, lists, n, tangents, L)` (0xa30f00) on the n = 2c + 1 lists of
    /// `class_buckets`. Return the indexes of the lists with a mark in the sequence of the search. O(n + k + m log m +
    /// k·b) for k nodes in the lists, m lists with a mark, and b bonds of a node.
    ///
    /// 1. If the count of the TANGENT constraints of the global data (+44) is 0, the function returns.
    /// 2. A list 1 to c gets a mark if it has two nodes or more, and its head is a point, a circle, or a fixed-radius
    ///    circle. With one list with a mark or less, the function returns.
    /// 3. Each list with a mark gets a record with the position of its head (slot 169, `value(true)`), in the sequence
    ///    of the lists. `D3U_heapsort` (0xb72720) with [`ppp_class_sort`] sorts the records.
    /// 4. `DCM2_global_data::reserve_ints` (0x5a6140) writes 1 into the byte +240 of the global data. The port has no
    ///    model of this byte, and no callback occurs.
    /// 5. For each record with a mark, the mark goes to 0. Then each node A of its list, from the head, gets
    ///    `possible_pp_node` (0xa21480). For A with `true`, each node B of the same list, from the head, gets the
    ///    pair tests (from 0xa312b0): B must not be in the identity class (+144, more than 0) of A, and
    ///    [`Self::possible_pp_node2`] of B must be `true`. Then [`Self::pp_pair`] gets the pair with the depth 1:
    ///    (A, B) if B is a point. Else the radii of A and B (slot 54, `circle_radius(true)`) and the positions i of A
    ///    and j of B in the list (from 1) give the sequence: (A, B) if `rA ≤ rB` (`comisd` with `setbe`, a NaN gives
    ///    `true`) is the same as i ≥ j, else (B, A). After the pair, the path gets no d node, and each node of the
    ///    lists 1 to n − 1 gets 0 in its integer (+48).
    /// 6. If n is more than 1, each node of the lists 1 to n − 1 gets 0 in its integer (+48). Then `release_ints`
    ///    (0x5a6150) writes 0 into the byte +240.
    /// 7. Slot 203 of each d node of the stack of the profile. Only `pp_pair_check_identical` (0xa30290) pushes a d
    ///    node there, in its prune path, which stops with a named panic. Thus the stack of the port is empty.
    ///
    /// # Panics
    ///
    /// At a path of the search that no recorded scenario gets to: refer to [`Self::pp_pair`] and
    /// [`Self::pp_pair_check_identical`] (task L.3).
    pub(crate) fn prune_parallel_profiles(&mut self, p: Id<Partition>, buckets: &[Id<NodeList<GNode>>]) -> Vec<usize> {
        if self.partitions[p].global_data.tangents == 0 {
            return Vec::new();
        }
        let classes = buckets.len() / 2;
        let mut profile = ParallelProfile {
            marks: vec![false; classes + 1],
            path: Vec::new(),
        };
        for (list, mark) in profile.marks.iter_mut().enumerate().skip(1) {
            *mark = self.profile_list(buckets[list]);
        }
        let marked: Vec<usize> = (1..=classes).filter(|&list| profile.marks[list]).collect();
        if marked.len() <= 1 {
            return Vec::new();
        }
        let view = self.bond_globals().view;
        let mut records: Vec<ClassRecord> = marked
            .into_iter()
            .map(|list| {
                let head = self.g_lists[buckets[list]]
                    .head()
                    .expect("a list with a mark has a head");
                ClassRecord {
                    list,
                    key: self.bond_geometry(head).value(&view),
                }
            })
            .collect();
        heapsort(&mut records, |a, b| ppp_class_sort(a.key, b.key));
        for record in &records {
            if !profile.marks[record.list] {
                continue;
            }
            profile.marks[record.list] = false;
            let nodes = nodes_of(&self.g_nodes, &self.g_lists, buckets[record.list]);
            for (i, &a) in (1_i32..).zip(&nodes) {
                if !self.possible_pp_node(a) {
                    continue;
                }
                for (j, &b) in (1_i32..).zip(&nodes) {
                    let class = self.g_nodes[a].identity_class;
                    if (class > 0 && class == self.g_nodes[b].identity_class) || !self.possible_pp_node2(b) {
                        continue;
                    }
                    if self.geometry(b).kind.0 == POINT {
                        self.pp_pair(&mut profile, a, b, 1, None);
                    } else {
                        let circle = |s: &Self, x| matches!(s.geometry(x).kind.0, CIRCLE | FIXED_RADIUS_CIRCLE);
                        assert!(
                            circle(self, a) && circle(self, b),
                            "slot 54 (circle_radius) of DCM2_prune_parallel_profiles (0xa312ef) for a node that is not \
                             a circle comes with task L.3"
                        );
                        let ra = self.bond_geometry(a).radius(&view);
                        let rb = self.bond_geometry(b).radius(&view);
                        if jbe(ra, rb) == (i >= j) {
                            self.pp_pair(&mut profile, a, b, 1, None);
                        } else {
                            self.pp_pair(&mut profile, b, a, 1, None);
                        }
                    }
                    profile.path.clear();
                    self.reset_profile_integers(buckets);
                }
            }
        }
        self.reset_profile_integers(buckets);
        records.into_iter().map(|record| record.list).collect()
    }

    /// The reset of the integers (+48) in `DCM2_prune_parallel_profiles` (0xa30f00, after each pair and at the end):
    /// each node of the lists 1 to n − 1 gets 0. O(k) for k nodes in the lists.
    fn reset_profile_integers(&mut self, buckets: &[Id<NodeList<GNode>>]) {
        for &bucket in buckets.iter().skip(1) {
            for g in nodes_of(&self.g_nodes, &self.g_lists, bucket) {
                self.g_nodes[g].number = 0;
            }
        }
    }

    /// The nodes of the circular list of `g`, from `g` round to its previous node: the walk `g = g +16` of
    /// `pp_pair_check_identical` (0xa30290). O(n) in the list.
    ///
    /// # Panics
    ///
    /// If `g` is in no list.
    fn ring_of(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let mut nodes = vec![g];
        let mut v = self.g_nodes[g]
            .links
            .next()
            .expect("a node of the search is in a class list");
        while v != g {
            nodes.push(v);
            v = self.g_nodes[v].links.next().expect("a node of a list has a next node");
        }
        nodes
    }

    /// `DCM2_parallel_profile::pp_pair(this, a1, a2, &d, &count, depth, top1, top2)` (0xa30980) without the two
    /// output arguments, which only the found path of [`Self::pp_pair_check_identical`] writes. `top` is (top1,
    /// top2), the first pair of the search, or `None` at the depth 1. Return the result of the original, which is 0
    /// on each path of the port. O(b1·b2) calls of `pp_pair_check_identical` for b1 and b2 bonds of `a1` and `a2`.
    ///
    /// 1. The integer (+48) of `a1` becomes `depth`. If the integer of `a2` is 0, it becomes −`depth`.
    /// 2. If `a1` is not a line, the mark of its concentric class (+152) becomes 0.
    /// 3. Each bond of `a1`, from the head of its bond list (the original reads the next bond before the tests): the
    ///    bond is active, its d node has the integer 0 and the type TANGENT, and the far node F is not in the identity
    ///    class of `a1` if the d node has bit 1 of +296. `possible_pp_node` (0xa21480) of F is `true`, and `a1` and F
    ///    are not two lines.
    /// 4. Then each bond of `a2`, from the head: the bond is active, its far node G is `equivalent` to F
    ///    (0x48cd40), and G is not in the identity class of F. The d node of the bond has the type 6 or 7 (6 only if
    ///    `a2` is a point), and [`Self::possible_pp_node2`] of G is `true`.
    /// 5. With `top`, `parallel_topologies` (0xa276a0) must also give `true`. Then the path gets the two d nodes, and
    ///    [`Self::pp_pair_check_identical`] gets (F, G). The path loses the two d nodes again.
    /// 6. If the sum of the integers of `a1` and `a2` is 0, the integer of `a2` becomes 0. The integer of `a1` becomes
    ///    0, and the result is 0.
    ///
    /// # Panics
    ///
    /// For a pair (F, G) with `top` (the call of `parallel_topologies`), for a concentric class that is not an index
    /// of the marks, and for each path of `pp_pair_check_identical` that gives `true`: task L.3.
    fn pp_pair(
        &mut self,
        profile: &mut ParallelProfile,
        a1: Id<GNode>,
        a2: Id<GNode>,
        depth: i32,
        top: Option<(Id<GNode>, Id<GNode>)>,
    ) -> i32 {
        self.g_nodes[a1].number = depth;
        if self.g_nodes[a2].number == 0 {
            self.g_nodes[a2].number = -depth;
        }
        let kind = self.geometry(a1).kind.0;
        if kind != LINE {
            let class = self.g_nodes[a1].classes[1];
            let mark = usize::try_from(class)
                .ok()
                .and_then(|c| profile.marks.get_mut(c))
                .unwrap_or_else(|| {
                    panic!(
                        "pp_pair (0xa30980) writes the mark of the concentric class {class}, which is not an index \
                         of the marks of DCM2_prune_parallel_profiles (0xa30f00) (task L.3)"
                    )
                });
            *mark = false;
        }
        let a1_class = self.g_nodes[a1].identity_class;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[a1].bonds) {
            let d = self.bonds[h].d_node;
            let node = &self.d_nodes[d];
            if self.bonds[h].passive || node.number != 0 || node.kind != ConstraintKind::TANGENT {
                continue;
            }
            let far = self.other_node(h);
            if node.flags & D_FLAG_2 != 0 && a1_class > 0 && self.g_nodes[far].identity_class == a1_class {
                continue;
            }
            if !self.possible_pp_node(far) || (kind == LINE && self.geometry(far).kind.0 == LINE) {
                continue;
            }
            let far_class = self.g_nodes[far].identity_class;
            for h2 in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[a2].bonds) {
                if self.bonds[h2].passive {
                    continue;
                }
                let d2 = self.bonds[h2].d_node;
                let partner = self.other_node(h2);
                if !self.equivalent(far, partner)
                    || (far_class > 0 && far_class == self.g_nodes[partner].identity_class)
                {
                    continue;
                }
                let t = self.d_nodes[d2].kind;
                let bond_type = if self.geometry(a2).kind.0 == POINT {
                    t == ConstraintKind::COINCIDENT
                } else {
                    t == ConstraintKind::COINCIDENT || t == ConstraintKind::TANGENT
                };
                if !bond_type || !self.possible_pp_node2(partner) {
                    continue;
                }
                assert!(
                    top.is_none(),
                    "parallel_topologies (0xa276a0) of DCM2_parallel_profile::pp_pair (0xa30980) at the depth {depth} \
                     comes with task L.3"
                );
                profile.path.extend([d, d2]);
                let found = self.pp_pair_check_identical(profile, [far, partner], [a1, a2], [d, d2], depth);
                profile.path.truncate(profile.path.len().saturating_sub(2));
                debug_assert!(
                    !found,
                    "each path of pp_pair_check_identical that gives true stops first"
                );
            }
        }
        if self.g_nodes[a2].number + self.g_nodes[a1].number == 0 {
            self.g_nodes[a2].number = 0;
        }
        self.g_nodes[a1].number = 0;
        0
    }

    /// `DCM2_parallel_profile::pp_pair_check_identical(this, b1, b2, a1, a2, d1, d2, h, &h, depth, &r, &count, &d)`
    /// (0xa30290) for the pair `b` = (b1, b2) of `pp_pair(a1, a2)` with its two d nodes `d`. Return `false` on each
    /// path of the port. O(n1·n2) calls of [`Self::pp_pair`] for n1 and n2 nodes in the lists of b1 and b2.
    ///
    /// Each node V1 of the list of b1 (from b1) in the identity class of b1 (more than 0), and in it each node V2 of
    /// the list of b2 (from b2) in the identity class of b2:
    ///
    /// - If the integer (+48) of V1 is more than 0 and the integer of V2 is less than 0, the path closes a loop. With
    ///   the integer −1 of V2 and a V2 that is not a point, the original reads the bonds of V1 and V2. Else, if
    ///   `depth` minus the integer of V1 is more than 2, the original keeps the d node of the profile and returns
    ///   `true`. Else the pair gives nothing.
    /// - Else, if the integer of b1 is 0: d1 and d2 get the integers 1 and 2, b1 gets `depth` + 1, and b2 gets
    ///   `!depth` if its integer is 0. Then [`Self::pp_pair`] gets (V1, V2) with the depth `depth` + 1 and the top
    ///   pair `a`. After it, b2 gets 0 again if it has `!depth`, and b1, d1, and d2 get 0. A result r that is not 0
    ///   with r ≤ `depth` goes to the prune path: the original selects a d node from the counts of the bonds, makes
    ///   it passive (slot 29 and `make_passive`, or slot 58 with the status 14), and calls
    ///   `DCM2_prune_repeated_constraint` (0x8e72d0) and `DCM2_prune_repeated_equal_distance` (0x8e62a0).
    ///
    /// # Panics
    ///
    /// For a loop with the integer −1 of a V2 that is not a point, for a loop that gives `true`, and for a result of
    /// `pp_pair` that goes to the prune path: task L.3.
    fn pp_pair_check_identical(
        &mut self,
        profile: &mut ParallelProfile,
        b: [Id<GNode>; 2],
        a: [Id<GNode>; 2],
        d: [Id<DNode>; 2],
        depth: i32,
    ) -> bool {
        let [b1, b2] = b;
        let class1 = self.g_nodes[b1].identity_class;
        let class2 = self.g_nodes[b2].identity_class;
        let second = self.ring_of(b2);
        for v1 in self.ring_of(b1) {
            let c1 = self.g_nodes[v1].identity_class;
            if c1 <= 0 || c1 != class1 {
                continue;
            }
            for &v2 in &second {
                let c2 = self.g_nodes[v2].identity_class;
                if c2 <= 0 || c2 != class2 {
                    continue;
                }
                let (n1, n2) = (self.g_nodes[v1].number, self.g_nodes[v2].number);
                if n1 > 0 && n2 < 0 {
                    assert!(
                        n2 != -1 || self.geometry(v2).kind.0 == POINT,
                        "the loop of DCM2_parallel_profile::pp_pair_check_identical (0xa30290, 0xa306d8) with a \
                         partner that is not a point comes with task L.3"
                    );
                    assert!(
                        depth - n1 <= 2,
                        "the loop of DCM2_parallel_profile::pp_pair_check_identical (0xa30290, 0xa30587) at the \
                         depth {depth} comes with task L.3"
                    );
                    continue;
                }
                if self.g_nodes[b1].number != 0 {
                    continue;
                }
                self.d_nodes[d[0]].number = 1;
                self.d_nodes[d[1]].number = 2;
                self.g_nodes[b1].number = depth + 1;
                if self.g_nodes[b2].number == 0 {
                    self.g_nodes[b2].number = !depth;
                }
                let r = self.pp_pair(profile, v1, v2, depth + 1, Some((a[0], a[1])));
                if self.g_nodes[b2].number == !depth {
                    self.g_nodes[b2].number = 0;
                }
                self.g_nodes[b1].number = 0;
                self.d_nodes[d[0]].number = 0;
                self.d_nodes[d[1]].number = 0;
                assert!(
                    r == 0 || depth < r,
                    "the prune path of DCM2_parallel_profile::pp_pair_check_identical (0xa30290, 0xa303f6) for the \
                     result {r} at the depth {depth} comes with task L.3"
                );
            }
        }
        false
    }

    /// `possible_pp_node2(g)` (0xa22000). O(n + b) in the identicals of `g`.
    ///
    /// - The types 3 to 6 give `false`.
    /// - A circle or a fixed-radius circle (2, 12) gives [`Self::possible_pp_node`]: more than one active TANGENT.
    /// - A point (0) gives `true` if it has an active COINCIDENT (`store_all_active(6, stack, null)`, 0x5ea880).
    /// - Each other type gives `true` if it has two active bonds or more of the types 6 and 7
    ///   (`DCM2_g_node::store_all_active(6, 7, stack, null)`, 0x5eaf30).
    pub(crate) fn possible_pp_node2(&self, g: Id<GNode>) -> bool {
        let kind = self.geometry(g).kind.0;
        if (3..=6).contains(&kind) {
            return false;
        }
        if kind == CIRCLE || kind == FIXED_RADIUS_CIRCLE {
            return self.possible_pp_node(g);
        }
        if kind == POINT {
            let mut bonds = Vec::new();
            self.store_active_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut bonds);
            return !bonds.is_empty();
        }
        self.count_active_bonds_of_two_kinds(g, [ConstraintKind::COINCIDENT, ConstraintKind::TANGENT], None) >= 2
    }

    /// The count of the bonds of `DCM2_g_node::store_all_active(k1, k2, stack, skip)` (0x5eaf30): each active bond of
    /// `g` (the first +16 bonds of its list) with a d node that is not `skip`. An identity bond (bit 0 of d +296)
    /// gives the count of its far node, without its d node. The original does not read the pair of an identity bond.
    /// Each other bond of the type k1 or k2 counts, if its far node is not in the identity class (+144, more than 0)
    /// of `g`. O(n + b) in the identicals.
    fn count_active_bonds_of_two_kinds(
        &self,
        g: Id<GNode>,
        kinds: [ConstraintKind; 2],
        skip: Option<Id<DNode>>,
    ) -> usize {
        let class = self.g_nodes[g].identity_class;
        let mut count = 0;
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(d) == skip {
                continue;
            }
            let other = self.other_node(h);
            if self.d_nodes[d].flags & 1 != 0 {
                count += self.count_active_bonds_of_two_kinds(other, kinds, Some(d));
            } else if kinds.contains(&self.d_nodes[d].kind)
                && (class <= 0 || self.g_nodes[other].identity_class != class)
            {
                count += 1;
            }
        }
        count
    }

    /// The mark of a list in `DCM2_prune_parallel_profiles` (0xa30f00, from 0xa31010): `true` if the list has two
    /// nodes or more, and the type of its head is 0, 2, or 12 (the unsigned test type ≤ 12, then the bit of the type
    /// in 4101). O(1).
    fn profile_list(&self, list: Id<NodeList<GNode>>) -> bool {
        let Some(head) = self.g_lists[list].head() else {
            return false;
        };
        let Ok(kind) = u32::try_from(self.geometry(head).kind.0) else {
            return false;
        };
        self.g_nodes[head].links.next() != Some(head) && kind <= 12 && PROFILE_TYPES & (1 << kind) != 0
    }

    /// `possible_pp_node(g)` (0xa21480): `false` for the types 3 to 6, else `true` if `g` has more than one active
    /// TANGENT bond (`DCM2_g_node::store_all_active(7, stack, null)`, 0x5ea880). O(n + b) in the identicals of `g`.
    pub(crate) fn possible_pp_node(&self, g: Id<GNode>) -> bool {
        if (3..=6).contains(&self.geometry(g).kind.0) {
            return false;
        }
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::TANGENT, None, &mut bonds);
        bonds.len() > 1
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::list::move_to_list;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// A system with the geometries `shapes` (application pointers 1, 2, …) and the count of the TANGENT constraints
    /// 1. Return the system and the g nodes.
    fn system(shapes: &[Shape]) -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut app = TestApp::default();
        for (a, &shape) in (1..).zip(shapes) {
            app.shapes.insert(a, shape);
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=shapes.len())
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let main = s.main;
        s.partitions[main].global_data.tangents = 1;
        (s, g)
    }

    /// The lists `0..count`, with the nodes of `members[i]` in the list i. Each node goes to the head of its list.
    fn lists(s: &mut System<TestApp>, count: usize, members: &[&[Id<GNode>]]) -> Vec<Id<NodeList<GNode>>> {
        let lists: Vec<_> = (0..count).map(|_| s.g_lists.insert(NodeList::new())).collect();
        for (&list, nodes) in lists.iter().zip(members) {
            for &g in *nodes {
                move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(list), None);
            }
        }
        lists
    }

    /// A vector of two doubles from their bits.
    fn bits(x: u64, y: u64) -> Vec2 {
        Vec2::new(f64::from_bits(x), f64::from_bits(y))
    }

    #[test]
    fn the_sort_gives_the_measured_sequences_of_x2_comsol_model1() {
        // The keys of gdb at 0xa310f7, in the sequence of the lists. The sort gives the sequence of 0xa31140.
        let first = [
            (2, bits(0, 0)),
            (3, bits(0x4003_3333_3333_3334, 0x3fee_6666_6666_6666)),
            (4, bits(0x4000_0000_0000_0000, 0)),
            (6, bits(0x3ffc_f222_ef72_ddfa, 0x3ff0_ddf5_2fda_7577)),
        ];
        let second = [
            (2, bits(0, 0)),
            (4, bits(0x4002_c948_6075_965c, 0x3fea_782f_945d_146b)),
            (5, bits(0x4000_0000_0000_0000, 0)),
            (6, bits(0x4007_35c9_cc1d_d98d, 0x3fe3_04ce_df0b_cbac)),
        ];
        for (keys, expected) in [(first, [2, 6, 4, 3]), (second, [2, 5, 4, 6])] {
            let mut records: Vec<ClassRecord> = keys.iter().map(|&(list, key)| ClassRecord { list, key }).collect();
            heapsort(&mut records, |a, b| ppp_class_sort(a.key, b.key));
            let lists: Vec<usize> = records.iter().map(|r| r.list).collect();
            assert_eq!(lists, expected);
        }
    }

    #[test]
    fn the_compare_reads_y_only_for_an_equal_x_and_a_nan_gives_zero() {
        assert_eq!(ppp_class_sort(Vec2::new(1.0, 5.0), Vec2::new(2.0, 0.0)), -1);
        assert_eq!(ppp_class_sort(Vec2::new(2.0, 0.0), Vec2::new(1.0, 5.0)), 1);
        assert_eq!(ppp_class_sort(Vec2::new(1.0, 0.0), Vec2::new(1.0, 5.0)), -1);
        assert_eq!(ppp_class_sort(Vec2::new(1.0, 5.0), Vec2::new(1.0, 0.0)), 1);
        assert_eq!(ppp_class_sort(Vec2::new(1.0, 5.0), Vec2::new(1.0, 5.0)), 0);
        assert_eq!(ppp_class_sort(Vec2::new(f64::NAN, 0.0), Vec2::new(1.0, 5.0)), -1);
        assert_eq!(ppp_class_sort(Vec2::new(1.0, f64::NAN), Vec2::new(1.0, 5.0)), 0);
    }

    #[test]
    fn two_lists_of_points_get_the_sequence_of_their_heads_and_the_integers_go_to_zero() {
        let points = [[3.0, 0.0], [2.0, 1.0], [0.0, 4.0], [0.0, 1.0], [5.0, 5.0], [6.0, 6.0]];
        let (mut s, g) = system(&points.map(Shape::Point));
        // The list 1 has the head (2, 1), and the list 2 has the head (0, 1). The list 3 is the list of a negative
        // class, and the list 0 is not a class list.
        let lists = lists(&mut s, 5, &[&[g[5]], &[g[0], g[1]], &[g[2], g[3]], &[g[4]]]);
        for &x in &g {
            s.g_nodes[x].number = 7;
        }
        let main = s.main;
        assert_eq!(s.prune_parallel_profiles(main, &lists), [2, 1]);
        assert!(g[..5].iter().all(|&x| s.g_nodes[x].number == 0));
        assert_eq!(s.g_nodes[g[5]].number, 7);
    }

    #[test]
    fn one_marked_list_or_no_tangent_gives_no_search() {
        let (mut s, g) = system(&[[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [3.0, 0.0]].map(Shape::Point));
        // The list 2 has one node only, thus only the list 1 has a mark.
        let one = lists(&mut s, 5, &[&[], &[g[0], g[1]], &[g[2]]]);
        s.g_nodes[g[0]].number = 7;
        let main = s.main;
        assert!(s.prune_parallel_profiles(main, &one).is_empty());
        // The function returns before the reset of the integers.
        assert_eq!(s.g_nodes[g[0]].number, 7);
        // Two lists with a mark, and no TANGENT in the partition.
        let two = lists(&mut s, 5, &[&[], &[g[0], g[1]], &[g[2], g[3]]]);
        s.partitions[main].global_data.tangents = 0;
        assert!(s.prune_parallel_profiles(main, &two).is_empty());
        assert_eq!(s.g_nodes[g[0]].number, 7);
    }

    /// Add the constraint `kind` (application pointer `a`) between `x` and `y`. Return the d node.
    fn constrain(s: &mut System<TestApp>, a: usize, kind: DType, x: Id<GNode>, y: Id<GNode>) -> Id<DNode> {
        s.app.dimensions.insert(a, (kind, 0.0));
        s.add_d(AppPtr::from_addr(a), x, y).expect("a constraint")
    }

    /// The shape of the measured search of `x2_comsol_circles` (abort 4180), with `deep` for a second level that gets
    /// to `parallel_topologies`. The nodes are: the circle C (0) with its point P (1) in the concentric class 1, the
    /// tangent lines L1 (2) and L2 (3) of C, the circle C2 (4) with a TANGENT to L1, the line M (5) in the parallel
    /// class of L1 with a COINCIDENT to P, and the point Q (6) with a COINCIDENT to M. With `deep`: the line L3 (7) is
    /// a second tangent of C2, the circle C3 (8) in the concentric class of C2 is a tangent of M, and the line L4 (9)
    /// is a second tangent of C3. Each node has its identity class. Return the system, the nodes, and the d nodes.
    fn profiles(deep: bool) -> (System<TestApp>, Vec<Id<GNode>>, Vec<Id<DNode>>) {
        let mut shapes = vec![
            Shape::Circle([0.0, 0.0], 1.0),
            Shape::Point([0.0, -1.0]),
            Shape::Line([0.0, 1.0], [1.0, 0.0]),
            Shape::Line([1.0, 0.0], [0.0, 1.0]),
            Shape::Circle([3.0, 2.0], 1.0),
            Shape::Line([0.0, -1.0], [1.0, 0.0]),
            Shape::Point([2.0, -1.0]),
        ];
        if deep {
            shapes.extend([
                Shape::Line([0.0, 3.0], [1.0, 0.0]),
                Shape::Circle([5.0, -2.0], 1.0),
                Shape::Line([6.0, 0.0], [0.0, 1.0]),
            ]);
        }
        let (mut s, g) = system(&shapes);
        let mut pairs = vec![
            (DType::Tangent, 0, 2),
            (DType::Tangent, 0, 3),
            (DType::Tangent, 4, 2),
            (DType::Coincident, 1, 5),
            (DType::Coincident, 6, 5),
        ];
        if deep {
            pairs.extend([(DType::Tangent, 4, 7), (DType::Tangent, 8, 5), (DType::Tangent, 8, 9)]);
        }
        let d = (20..)
            .zip(pairs)
            .map(|(a, (kind, x, y))| constrain(&mut s, a, kind, g[x], g[y]))
            .collect();
        for (&x, class) in g.iter().zip(1..) {
            s.g_nodes[x].identity_class = class;
        }
        for (i, concentric) in [(0, 1), (1, 1), (4, 2), (6, 3), (8, 2)] {
            if let Some(&x) = g.get(i) {
                s.g_nodes[x].classes[1] = concentric;
            }
        }
        for (i, parallel) in [(2, 5), (3, 6), (5, 5), (7, 7), (9, 8)] {
            if let Some(&x) = g.get(i) {
                s.g_nodes[x].classes[0] = parallel;
            }
        }
        (s, g, d)
    }

    #[test]
    fn possible_pp_node2_reads_the_bonds_of_each_type() {
        let (s, g, _) = profiles(false);
        // The point P has a COINCIDENT, and the circle C has two TANGENT bonds.
        assert!(s.possible_pp_node2(g[1]) && s.possible_pp_node2(g[0]));
        // The circle C2 has one TANGENT. The line M has two COINCIDENT bonds, and L2 has one TANGENT.
        assert!(!s.possible_pp_node2(g[4]));
        assert!(s.possible_pp_node2(g[5]) && !s.possible_pp_node2(g[3]));
        // L1 has two TANGENT bonds. A bond to a node of the same identity class does not count.
        assert!(s.possible_pp_node2(g[2]));
        let mut t = profiles(false).0;
        t.g_nodes[g[4]].identity_class = t.g_nodes[g[2]].identity_class;
        assert!(!t.possible_pp_node2(g[2]));
        // A point with no bond gives false.
        let (s, g) = system(&[Shape::Point([0.0, 0.0])]);
        assert!(!s.possible_pp_node2(g[0]));
    }

    #[test]
    fn the_measured_search_writes_the_mark_and_gives_the_integers_back() {
        let (mut s, g, d) = profiles(false);
        let mut profile = ParallelProfile {
            marks: vec![true; 4],
            path: Vec::new(),
        };
        // C goes along its TANGENT to L1, and P along its COINCIDENT to M, which is equivalent to L1. Then the
        // second level gets (L1, M), and L1 has no other tangent circle with two TANGENT bonds.
        assert!(s.equivalent(g[2], g[5]));
        assert_eq!(s.pp_pair(&mut profile, g[0], g[1], 1, None), 0);
        assert_eq!(profile.marks, [true, false, true, true]);
        assert!(profile.path.is_empty());
        assert!(g.iter().all(|&x| s.g_nodes[x].number == 0));
        assert!(d.iter().all(|&x| s.d_nodes[x].number == 0));
        // The full function on the lists [P, C] and [Q, C2]: the integers stay 0.
        let lists = lists(&mut s, 7, &[&[], &[g[1], g[0]], &[g[6], g[4]]]);
        let main = s.main;
        assert_eq!(s.prune_parallel_profiles(main, &lists), [1, 2]);
        assert!(g.iter().all(|&x| s.g_nodes[x].number == 0));
    }

    #[test]
    #[should_panic(
        expected = "parallel_topologies (0xa276a0) of DCM2_parallel_profile::pp_pair (0xa30980) at the depth 2"
    )]
    fn a_pair_of_the_second_level_stops_at_parallel_topologies() {
        let (mut s, g, _) = profiles(true);
        let mut profile = ParallelProfile {
            marks: vec![true; 4],
            path: Vec::new(),
        };
        // The second level (L1, M) finds C2 and C3 in one concentric class, and each one has two TANGENT bonds.
        s.pp_pair(&mut profile, g[0], g[1], 1, None);
    }
}
