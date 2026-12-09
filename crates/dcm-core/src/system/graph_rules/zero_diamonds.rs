//! The zero diamonds of `DCM2_strip_zero_diamonds` (0x37d230): the search of `DCM2_zero_diamonds::find_all_diamonds`
//! (0x37cfa0) and the measured path of its rules (task G.7, part z).
//!
//! A zero diamond is two triples with the same two ends: two lines (the middles), each with a COINCIDENT or a TANGENT
//! to the same two points or circles (the ends). `find_all_diamonds` has these steps after its count of the types:
//!
//! 1. `make_arrays` (0x369d80) with `find_triples` (0x369b50) and `create_triples` (0x369790): the triples of each line
//!    of `unknown_list`, in one array for the COINCIDENT triples and in one array for the TANGENT triples.
//! 2. `order_triples` (0x368d80): a `DCM2_heap` on `local_triple_compare` (0x366f00) sorts each array.
//! 3. `match_triples` (0x36b930): two triples with the same ends push the four bonds of a diamond onto the four stacks.
//! 4. `order_stacks` (0x377810): one abort test for each diamond. Then the abort test of `find_all_diamonds`, and
//!    `impose_coincidents_from_stacks` (0x37bbf0) if no abort occurs.
//!
//! The stacks of the original give the item 0 at the top. The port keeps each stack as a vector in the order of the
//! pushes, thus the original reads a vector from its end.
//!
//! Measured with `gdb` in `x2_comsol_circles`: only the solves at the aborts 8825 and 9620 have two TANGENT triples or
//! more. In the two solves, the TANGENT triples are the lines of the identity classes 3 and 24, each tangent to the
//! circles of the classes 28 and 29, and the 28 COINCIDENT triples give no diamond. Refer to each function for its
//! measured path.

use std::collections::HashSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use crate::branch::jbe;
use crate::construct::bond::BondData;
use crate::construct::geometry::BondGeometry;
use crate::measure::correct_points::PointTolerances;
use crate::measure::dimension_points::{HelpVector, get_dimension_points_with_tolerances, help_point_available};
use crate::model::arena::{Arena, Id};
use crate::model::dimension::DimensionData;
use crate::model::heap::{Heap, HeapItem};
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::{Partition, System};

/// Bit 0 of the d node flag word +296: an identity d node
const D_IDENTITY: u32 = 1;
/// The type bits of a set geometry (+28 of the geometry): the sets, the scalable sets, and the bi-scalable sets
const SET_BITS: u32 = 0x0400_0380;
/// The type bits (+28) with which `failed_dimension_points` (0x38fd90) moves the geometries to their start positions
const RADIUS_TYPE_BITS: u32 = 0x404;
/// The readout bit of the dimension data flags (byte +122, bit 0x40) of `DCM2_dm_best_dimension_points` (0x390540)
const DATA_READOUT: u32 = 0x40_0000;
/// The type bits (+28) of a node that `radius_implies_pp_distance` (0x371fa0) does not take as a radial node
const PARAMETRIC_TYPE_BITS: u32 = 0x000D_0070;

/// A triple of `DCM2_zero_diamonds` (`DCM2_g_triple`, 16 bytes): two bonds of one middle line. `g_start` (0x368c80) is
/// the node at the other end of `first`, `g_middle` (0x368cb0) is the node of `first`, and `g_end` (0x368c90) is the
/// node at the other end of `second`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Triple {
    /// The bond of the middle to the start (+0)
    pub first: Id<Bond>,
    /// The bond of the middle to the end (+8)
    pub second: Id<Bond>,
}

/// The labels of the walk of U in `match_triples` (0x36b930).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum MatchStep {
    /// `LABEL_18`: the next U
    Skip,
    /// `LABEL_26`: the flag of the bond of U, then the tests of the identical middles and ends
    Label26,
    /// `LABEL_35`: the parallel test of the two middles
    Label35,
    /// `LABEL_30`: the test of the sets, then the diamond
    Label30,
}

/// The state of one search: `DCM2_zero_diamonds` (constructor 0x374b40, destructor 0x374c70).
#[derive(Debug, Default)]
pub(crate) struct ZeroDiamonds {
    /// The COINCIDENT triples (the array +24 with the count +16)
    pub coincident: Vec<Triple>,
    /// The TANGENT triples (the array +40 with the count +32)
    pub tangent: Vec<Triple>,
    /// The capacities of the two arrays (+20 and +36): the sum of `c·(c − 1)/2` for the c bonds of each line
    capacity: [usize; 2],
    /// The four stacks of the diamonds (+2208, +3264, +4320, +5376), in the order of the pushes
    pub stacks: [Vec<Id<Bond>>; 4],
    /// The `DCM2_auto_reset_flag` +48: the nodes for which `fod_calc` gives `true`, with their identicals
    fod: HashSet<Id<GNode>>,
    /// The `DCM2_auto_reset_flag` +1128: the nodes that `fod_calc` has examined, with their identicals
    visited: HashSet<Id<GNode>>,
}

/// An item of the heap of `order_triples`: `DCM2_triple_heap_object` (40 bytes), with the three identity classes that
/// `local_triple_compare` reads.
#[derive(Debug)]
struct HeapTriple {
    /// The position of the triple in the array (the pointer +16 of the original)
    position: usize,
    /// The identity classes (+144) of the start, the end, and the middle
    key: [i32; 3],
    /// The heap index (+8)
    index: i32,
}

impl HeapItem for HeapTriple {
    fn heap_index(&self) -> i32 {
        self.index
    }

    fn set_heap_index(&mut self, index: i32) {
        self.index = index;
    }
}

/// `local_triple_compare(a, b)` (0x366f00), the comparison of the triple heap (`DCM2_triple_heap::a_greater_than_b`,
/// 0x362bc0): the identity classes of the starts, then of the ends, then of the middles, with `>`. O(1).
fn triple_greater(a: &HeapTriple, b: &HeapTriple) -> bool {
    a.key > b.key
}

/// Sort the keys with `DCM2_heap::insert` (0x617ed0) in the sequence of the keys, then `DCM2_heap::remove()` (0x618090)
/// until the heap is empty. The result is the sequence of the indices of the keys. O(n log n).
fn heap_order(keys: &[[i32; 3]]) -> Vec<usize> {
    let mut items = Arena::new();
    let mut heap = Heap::new();
    for (position, &key) in keys.iter().enumerate() {
        let id = items.insert(HeapTriple {
            position,
            key,
            index: -1,
        });
        heap.insert(&mut items, id, triple_greater);
    }
    let mut order = Vec::with_capacity(keys.len());
    while let Some(id) = heap.remove_root(&mut items, triple_greater) {
        order.push(items[id].position);
    }
    order
}

/// `DCM2_ray_2d::intersects(globals, other, &x, null)` (0x567160) of the ray (`q1`, `d1`) and the ray (`q2`, `d2`).
/// `None` if `|d1 × d2| <= A` (`comisd` with `ja` at 0x5671e4). Else `x = q1 + ((q2 − q1) × (d2 / k))·d1` with
/// `k = d1 × d2`. `×` is `D3U_vec2::operator*` (0xb5f1a0). O(1).
fn ray_intersects(q1: Vec2, d1: Vec2, q2: Vec2, d2: Vec2, angular: f64) -> Option<Vec2> {
    let k = d1.cross(d2);
    if jbe(k.abs(), angular) {
        return None;
    }
    let quotient = Vec2::new(d2.x / k, d2.y / k);
    let t = (q2 - q1).cross(quotient);
    Some(q1 + Vec2::new(t * d1.x, t * d1.y))
}

/// `intersection_between_points(globals, ray, p, q)` (0xa89580, static): `true` if the ray (`q1`, `d1`) crosses the
/// line through `p` and `q` between the two points. O(1).
///
/// The result is `false` if `L > |p − q|` (`comisd` with `jbe` at 0xa895c6). Else the second ray has the point `p` and
/// the direction `(p − q) / |p − q|` (`divpd`), and x is [`ray_intersects`] of the two rays. The result is
/// `(x − p) · (x − q) < 0` (`setnbe` at 0xa896d2).
fn intersection_between_points(q1: Vec2, d1: Vec2, p: Vec2, q: Vec2, linear: f64, angular: f64) -> bool {
    let length = (p - q).length();
    if !jbe(linear, length) {
        return false;
    }
    let difference = p - q;
    let direction = Vec2::new(difference.x / length, difference.y / length);
    let Some(x) = ray_intersects(q1, d1, p, direction, angular) else {
        return false;
    };
    let (to_q, to_p) = (x - q, x - p);
    !jbe(0.0, to_p.dot(to_q))
}

/// The ray of a geometry: `DCM2_ray_2d(g, true)` (0x567000) reads the point with slot 169 `value(true)` and the
/// direction with slot 172 `direction(true, true)`. O(1).
fn ray(g: &BondGeometry, b: &BondData) -> (Vec2, Vec2) {
    let view = b.globals.view;
    (g.value(&view), g.direction(&view))
}

/// The geometry of a bond data, or a panic with the name of the reader.
fn geometry<'b, 'a>(g: Option<&'b BondGeometry<'a>>, what: &str) -> &'b BondGeometry<'a> {
    g.unwrap_or_else(|| panic!("DCM2_st_zero_tangent_diamond_tan_c (0xa89760) reads a bond data with no {what}"))
}

/// The ray part of `DCM2_st_zero_tangent_diamond_tan_c` (0xa89760, decompiled lines 75 to 102): the rays of the
/// partners (+8) of `a1` (two times), `a2`, and `a3`, each with [`intersection_between_points`] of the two values. The
/// result is `2 − i1` if the four tests agree, else 0. O(1).
///
/// The original makes the ray of `a1` two times, and it does not make a ray of `a4`.
fn tan_c_rays(a1: &BondData, a2: &BondData, a3: &BondData, values: [Vec2; 4]) -> i32 {
    let [v23, v24, v25, v26] = values;
    let (linear, angular) = (a1.globals.linear, a1.globals.angular);
    let rays = [
        ray(geometry(a1.fixed.as_ref(), "partner"), a1),
        ray(geometry(a1.fixed.as_ref(), "partner"), a1),
        ray(geometry(a2.fixed.as_ref(), "partner"), a2),
        ray(geometry(a3.fixed.as_ref(), "partner"), a3),
    ];
    let points = [(v23, v24), (v23, v24), (v25, v26), (v25, v26)];
    let [i1, i2, i3, i4] = [0, 1, 2, 3]
        .map(|k| intersection_between_points(rays[k].0, rays[k].1, points[k].0, points[k].1, linear, angular));
    if i3 == i1 && i1 == i2 && i3 == i4 {
        2 - i32::from(i1)
    } else {
        0
    }
}

impl<F: Application> System<F> {
    /// `DCM2_zero_diamonds::find_all_diamonds(unknown_list, system_dimension_list, a3)` (0x37cfa0) after the count of
    /// the types (decompiled lines 81 to 113). `nodes` is `unknown_list` from its head. The result is the result of
    /// `impose_coincidents_from_stacks`, or 0 after an abort. O(n·b² + t log t) for n nodes with b bonds and t triples.
    ///
    /// The original deletes the two arrays of triples before `order_stacks`. `a3` goes to the impose as `a2`.
    ///
    /// # Panics
    ///
    /// For the panics of the steps.
    pub(crate) fn find_all_diamonds(&mut self, p: Id<Partition>, nodes: &[Id<GNode>], a3: bool) -> i32 {
        let mut zd = self.find_zero_diamonds(nodes);
        self.order_stacks(&mut zd);
        if self.user_abort(false) {
            return 0;
        }
        self.impose_coincidents_from_stacks(p, &mut zd, a3)
    }

    /// The search of [`Self::find_all_diamonds`]: `make_arrays` (0x369d80), the two calls of `order_triples` (0x368d80),
    /// and the two calls of `match_triples` (0x36b930), first for the COINCIDENT triples. O(n·b² + t log t).
    pub(crate) fn find_zero_diamonds(&self, nodes: &[Id<GNode>]) -> ZeroDiamonds {
        let mut zd = self.make_arrays(nodes);
        zd.coincident = self.order_triples(&zd.coincident);
        zd.tangent = self.order_triples(&zd.tangent);
        let coincident = zd.coincident.clone();
        let tangent = zd.tangent.clone();
        self.match_triples(&mut zd, &coincident);
        self.match_triples(&mut zd, &tangent);
        zd
    }

    /// `DCM2_zero_diamonds::make_arrays(unknown_list)` (0x369d80): two passes of `find_triples` over the nodes from the
    /// head, each with a new flag. The first pass counts the bonds of each line, and the second pass makes the triples.
    /// O(n·b²).
    ///
    /// A set (0x4000380 of the type bits) gives the two passes to the nodes of its member list (slot 26), from the
    /// head, in its place. In the count pass, the counts of its members add up before the capacity
    /// (`find_triples` adds to the two counts).
    ///
    /// # Panics
    ///
    /// For a relative transform node (the port keeps no member list for it): task B.4.
    fn make_arrays(&self, nodes: &[Id<GNode>]) -> ZeroDiamonds {
        let mut zd = ZeroDiamonds::default();
        let mut flagged = HashSet::new();
        let walk = |g: Id<GNode>| -> Vec<Id<GNode>> {
            if self.is_app_set(g) {
                return self.set_members(g);
            }
            assert!(
                self.geometry(g).type_bit & SET_BITS == 0,
                "the members of a relative transform node in DCM2_zero_diamonds::make_arrays (0x369d80) come with \
                 task B.4"
            );
            vec![g]
        };
        for &g in nodes {
            let (mut c, mut t) = (0, 0);
            for x in walk(g) {
                let (dc, dt) = self.find_triples(x, &mut flagged, None);
                c += dc;
                t += dt;
            }
            zd.capacity[0] += c * c.saturating_sub(1) / 2;
            zd.capacity[1] += t * t.saturating_sub(1) / 2;
        }
        flagged.clear();
        for &g in nodes {
            for x in walk(g) {
                self.find_triples(x, &mut flagged, Some(&mut zd));
            }
        }
        zd
    }

    /// `DCM2_zero_diamonds::find_triples(g, flag, a3, a4)` (0x369b50): for a line with no flag, flag the line and its
    /// identicals (`set_flag_on_identicals`, 0x5efc50). Then the stack of its active COINCIDENT bonds
    /// (`store_all_active(6)`, 0x5ea880), with the internal equal distances (`store_all_active_equal_dist`, 0x5ead50)
    /// if `use_type_classes`, and the stack of its active TANGENT bonds (`store_all_active(7)`). O(b²).
    ///
    /// Without `zd` (the count pass, `a3` not null), the result is the counts of the two stacks. With `zd`, the result
    /// is (0, 0), and `create_triples` adds the triples of each stack with a capacity that is not 0.
    fn find_triples(
        &self,
        g: Id<GNode>,
        flagged: &mut HashSet<Id<GNode>>,
        zd: Option<&mut ZeroDiamonds>,
    ) -> (usize, usize) {
        if flagged.contains(&g) || self.geometry(g).kind != GeometryKind::LINE {
            return (0, 0);
        }
        self.flag_active_identicals(g, flagged);
        let mut coincident = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut coincident);
        if self.use_type_classes() {
            self.store_all_active_equal_dist(g, None, &mut coincident);
        }
        let mut tangent = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::TANGENT, None, &mut tangent);
        let Some(zd) = zd else {
            return (coincident.len(), tangent.len());
        };
        coincident.reverse();
        tangent.reverse();
        if zd.capacity[0] != 0 {
            self.create_triples(&coincident, &mut zd.coincident, zd.capacity[0]);
        }
        if zd.capacity[1] != 0 {
            self.create_triples(&tangent, &mut zd.tangent, zd.capacity[1]);
        }
        (0, 0)
    }

    /// `DCM2_g_node::store_all_active_equal_dist(stack, d)` (0x5ead50): push the active bonds of `g` with an internal
    /// equal distance d node (`an_internal_equal_distance`), in the order of the list. The function continues on the
    /// other node of each identity bond with an active pair, without the d node of that bond. A bond to a node of the
    /// same identity class (+144, more than 0) is not pushed. O(n + b) in the identicals.
    pub(crate) fn store_all_active_equal_dist(
        &self,
        g: Id<GNode>,
        exclude: Option<Id<DNode>>,
        out: &mut Vec<Id<Bond>>,
    ) {
        let class = self.g_nodes[g].identity_class;
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(d) == exclude {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let other = self.bonds[pair].g_node;
            if self.d_nodes[d].flags & D_IDENTITY != 0 && !self.bonds[pair].passive {
                self.store_all_active_equal_dist(other, Some(d), out);
            } else if self.an_internal_equal_distance(d) && (class <= 0 || self.g_nodes[other].identity_class != class)
            {
                out.push(h);
            }
        }
    }

    /// `DCM2_zero_diamonds::create_triples(g, stack, triples, &count, capacity)` (0x369b20 and its part 0x369790):
    /// each pair of bonds of `stack` (in the read order of the stack) to two points, or to two circles (the types 0, 2,
    /// and 12, with the same type), of different identity classes. O(b²).
    ///
    /// The first bond of a triple is the bond to the node with the smaller identity class (+144). With two equal
    /// classes, the first bond is the bond that comes later in the stack. A full array (the count is the capacity)
    /// stops the pairs of the first bond.
    ///
    /// An internal equal distance takes part only with a point at the other end and a specified half space of its line
    /// end ([`Self::equal_distance_half_space`], `allowed_bond` 0x369710 for the second bond). With an internal equal
    /// distance at the first bond, the second bond must have the same class number (`DCM2_d_node::class_number`, the
    /// size class of the equal size), and the half spaces must agree: the same half space for one middle node, the
    /// same half space for two middles with the relative alignment ALIGN (2), and different half spaces for
    /// ANTI_ALIGN (3). Another relative alignment gives no triple.
    ///
    /// # Panics
    ///
    /// For an internal equal distance to a point (task G.7). With the tests of the original, 9 of the 435 `matrix`
    /// sessions that stop here gave a difference later (tasks C.1nj and C.1nm): 579, 855, 1403, 1763, 2865, 3284,
    /// 3600, 3903, and 4181. In 1403 the original and the port find no zero diamond (no call of `analyse_diamond`,
    /// 0x378ce0). The difference is the sequence of the over-defined g statuses: the records of the first subdiagram
    /// of `seek_numerical` (0x648f90, `DCM2_subdiagram::move_to_list` 0xaaa000) are in a different sequence. In the
    /// original the member walk goes from the point 5 to a star node and then to the line 9; the port goes from the
    /// point 5 to the point 10, and its records have one internal node fewer (22 and 23). Thus such a bond stays a
    /// named stop before its tests. Also for the errors of `DCM2_g_node::relative_alignment` (an alignment table case
    /// that the port does not have).
    fn create_triples(&self, stack: &[Id<Bond>], triples: &mut Vec<Triple>, capacity: usize) {
        let end = |h: Id<Bond>| {
            let other = self.other_node(h);
            (other, self.geometry(other).kind.0)
        };
        let allowed = |kind: i32| matches!(kind, 0 | 2 | 12);
        let equal_distance = |h: Id<Bond>| self.an_internal_equal_distance(self.bonds[h].d_node);
        // `allowed_bond` (0x369710), also the test of the first bond: an internal equal distance needs a point at the
        // other end and a specified half space of its line end.
        let allowed_bond = |h: Id<Bond>, kind: i32| {
            assert!(
                !equal_distance(h) || kind != 0,
                "an internal equal distance to a point in DCM2_zero_diamonds::create_triples (0x369790) comes with \
                 task G.7"
            );
            !equal_distance(h) || (kind == 0 && self.equal_distance_half_space(self.bonds[h].d_node) != 0)
        };
        for (i, &b1) in stack.iter().enumerate() {
            let (g1, t1) = end(b1);
            if !allowed(t1) || !allowed_bond(b1, t1) {
                continue;
            }
            let c1 = self.g_nodes[g1].identity_class;
            for &b2 in &stack[i + 1..] {
                let (g2, t2) = end(b2);
                if !allowed(t2) || !allowed_bond(b2, t2) {
                    continue;
                }
                let c2 = self.g_nodes[g2].identity_class;
                if (c1 > 0 && c1 == c2) || t1 != t2 {
                    continue;
                }
                if equal_distance(b1) && !self.equal_distance_triple(b1, b2) {
                    continue;
                }
                if triples.len() == capacity {
                    break;
                }
                let triple = if c1 < c2 {
                    Triple { first: b1, second: b2 }
                } else {
                    Triple { first: b2, second: b1 }
                };
                triples.push(triple);
            }
        }
    }

    /// The half space of the line end of the d node `d` in its dimension data (slot 40): +92 if the g node of the first
    /// bond (+120) is a line, else +96. The tests of internal equal distances in `create_triples` (0x369790) and
    /// `allowed_bond` (0x369710) read it. O(1).
    fn equal_distance_half_space(&self, d: Id<DNode>) -> i32 {
        let first = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        let half_spaces = self.d_nodes[d].data.half_spaces;
        if self.geometry(first).kind == GeometryKind::LINE {
            half_spaces[0]
        } else {
            half_spaces[1]
        }
    }

    /// The tests of `create_triples` (0x369790) for a first bond `b1` with an internal equal distance and a second
    /// bond `b2`: the same class number (`DCM2_d_node::class_number`), then the half spaces h1 and h2
    /// ([`Self::equal_distance_half_space`]). With one middle node (the g nodes of the two bonds), h1 must be h2. Else
    /// `DCM2_g_node::relative_alignment` of the two middles (0x3b9700): ALIGN (2) needs h1 = h2, ANTI_ALIGN (3) needs
    /// h1 ≠ h2, and another value gives `false`. O(1).
    ///
    /// # Panics
    ///
    /// For the errors of `DCM2_g_node::relative_alignment`.
    fn equal_distance_triple(&self, b1: Id<Bond>, b2: Id<Bond>) -> bool {
        let (d1, d2) = (self.bonds[b1].d_node, self.bonds[b2].d_node);
        if self.class_number(d1) != self.class_number(d2) {
            return false;
        }
        let (h1, h2) = (self.equal_distance_half_space(d1), self.equal_distance_half_space(d2));
        let (m1, m2) = (self.bonds[b1].g_node, self.bonds[b2].g_node);
        if m1 == m2 {
            return h1 == h2;
        }
        let p = self.partition_of(m1);
        let tt = self.active_tt(p);
        match self.relative_alignment(p, tt, m1, m2).unwrap_or_else(|e| panic!("{e}")) {
            2 => h1 == h2,
            3 => h1 != h2,
            _ => false,
        }
    }

    /// The identity classes (+144) of the start, the end, and the middle of a triple. O(1).
    fn triple_key(&self, t: Triple) -> [i32; 3] {
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        [
            class(self.other_node(t.first)),
            class(self.other_node(t.second)),
            class(self.bonds[t.first].g_node),
        ]
    }

    /// `DCM2_zero_diamonds::order_triples(a1, flags, &self)` (0x368d80): the triples in the order of the heap of
    /// `local_triple_compare` ([`heap_order`]). O(t log t).
    fn order_triples(&self, triples: &[Triple]) -> Vec<Triple> {
        let keys: Vec<[i32; 3]> = triples.iter().map(|&t| self.triple_key(t)).collect();
        heap_order(&keys).into_iter().map(|i| triples[i]).collect()
    }

    /// `DCM2_zero_diamonds::match_triples(a1)` (0x36b930) on the sorted `triples`: for each triple T, the triples U
    /// after it with the same start and end classes (+144, more than 0) give a diamond. The walk of U stops at the
    /// first U with a different start or end. The result is the count of the diamonds. O(t²).
    ///
    /// T is skipped if its start and end are identical (the same class, more than 0). U is skipped if its middle is
    /// identical to the middle of T, or if the start of T and its end are identical. A diamond pushes the four bonds of
    /// its cycle: the first bond of T (middle of T to the start), the pair of the first bond of U (start to the middle
    /// of U), the second bond of U (middle of U to the end), and the pair of the second bond of T (end to the middle of
    /// T).
    ///
    /// With an internal equal distance at the first bond of T or of U (the flag of the original, which keeps its
    /// value from one U to the next), the two middles must not be parallel (`DCM2_g_node::parallel`, the test of
    /// `LABEL_35`). Then the flag is 1 for the next U.
    ///
    /// # Panics
    ///
    /// For a middle in a set (`my_set`): task B.4.
    fn match_triples(&self, zd: &mut ZeroDiamonds, triples: &[Triple]) -> i32 {
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let pair = |h: Id<Bond>| self.bonds[h].pair.expect("a bond of a d node has a pair");
        let equal_distance = |h: Id<Bond>| self.an_internal_equal_distance(self.bonds[h].d_node);
        // `DCM2_g_node::parallel` (0x48d0b0): the parallel class (+148) is not 0 and is the same.
        let parallel = |a: Id<GNode>, b: Id<GNode>| {
            let c = self.g_nodes[a].classes[0];
            c != 0 && self.g_nodes[b].classes[0] == c
        };
        let mut count = 0;
        for (i, t) in triples.iter().enumerate() {
            let (s, e) = (self.other_node(t.first), self.other_node(t.second));
            if class(s) > 0 && class(e) == class(s) {
                continue;
            }
            let m = self.bonds[t.first].g_node;
            // The flag of an internal equal distance (r10 of the original): first of the bond of T, then of the bond of
            // the last U that gets to `LABEL_26`, and 1 after `LABEL_35`.
            let mut flag = equal_distance(t.first);
            for u in &triples[i + 1..] {
                let (cs, ce) = (class(s), class(e));
                if cs <= 0 || cs != class(self.other_node(u.first)) || ce <= 0 || ce != class(self.other_node(u.second))
                {
                    break;
                }
                let m2 = self.bonds[u.first].g_node;
                let cm = class(m);
                let mut step = if cm > 0 && cm == class(m2) {
                    MatchStep::Skip
                } else if !flag {
                    MatchStep::Label26
                } else if cs == ce {
                    MatchStep::Skip
                } else {
                    MatchStep::Label35
                };
                if step == MatchStep::Label26 {
                    flag = equal_distance(u.first);
                    step = if (cm > 0 && cm == class(m2)) || (cs > 0 && cs == ce) {
                        MatchStep::Skip
                    } else if flag {
                        MatchStep::Label35
                    } else {
                        MatchStep::Label30
                    };
                }
                if step == MatchStep::Label35 {
                    let same_direction = parallel(m, m2);
                    flag = true;
                    step = if same_direction {
                        MatchStep::Skip
                    } else {
                        MatchStep::Label30
                    };
                }
                if step == MatchStep::Skip {
                    continue;
                }
                assert!(
                    self.my_set(m).is_none(),
                    "a set of the middle in DCM2_zero_diamonds::match_triples (0x36b930) comes with task B.4"
                );
                zd.stacks[0].push(t.first);
                zd.stacks[1].push(pair(u.first));
                zd.stacks[2].push(u.second);
                zd.stacks[3].push(pair(t.second));
                count += 1;
            }
        }
        count
    }

    /// `DCM2_zero_diamonds::order_stacks()` (0x377810): pop each diamond from the four stacks, put it on a local stack
    /// by its tests, and do one abort test (option 10040, 0x377d6b) after each diamond. An abort returns at once. Then
    /// the local stacks go back onto the four stacks. O(k) for k diamonds, plus `fod_calc`.
    ///
    /// The tests of a diamond with the middles M1 and M2, the start S, and the end E (decompiled lines 256 to 298):
    ///
    /// 1. If M1 and M2, or S and E, are identical (the same class +144, more than 0): the local stack of `LABEL_17`.
    /// 2. `fod_calc` of M1 if M1 has no flag +1128 ([`Self::possibly_fixed_or_distanced`]).
    /// 3. If M1 has the flag +48 and M2 is `possibly_fixed_or_distanced`, the "good" local stacks.
    /// 4. Else, if S or E is `possibly_fixed_or_distanced`, `implied_pp_min_dist_core(S, E, M1, M2)` (0x377720) with the
    ///    result 1 gives the good local stacks.
    /// 5. Each other diamond goes on the local stacks of `LABEL_17`.
    ///
    /// The original puts the local stacks of `LABEL_17` back first, then the good stacks, each from its top. Thus the
    /// good diamonds come first, then the others, each in the sequence of the pops.
    ///
    /// Measured with `gdb` in `x2_comsol_circles` (one diamond in each solve): `fod_calc(M1)` is `true` (M1 has a
    /// fixed set), and M2 and S are not possibly fixed or distanced. E is not possibly fixed or distanced at the abort
    /// 8825. At the abort 9620, E has a DISTANCE to a point, thus `implied_pp_min_dist_core` runs and gives 0: its two
    /// fixed sets are null, `implied_pp_min_dist_test1` (0x371800) gives 0 (global data +40 is 1), and each test of
    /// `implied_pp_distance` (0x3768e0) gives 0 (`radius_implies_pp_distance`, `fixed_path_implies_pp_distance`,
    /// `zero_diamond_misc_case_11`, `effectively_distanced_via_coi_lines`, and `pattern_implies_pp_distance`, with
    /// global data +52 and +92 at 0). The diamond goes on the stacks of `LABEL_17`, then the abort test occurs.
    ///
    /// The core has one checker (`DCM2_pp_distanced_checker`) for all the diamonds, thus its fixed sets by identity
    /// class go from one diamond to the next. With one diamond, the order of the stacks does not change, thus only
    /// the callbacks of the core count: refer to [`Self::order_stacks_core`].
    ///
    /// # Panics
    ///
    /// For the panics of the core with two diamonds or more ([`Self::order_stacks_core_result`]).
    fn order_stacks(&mut self, zd: &mut ZeroDiamonds) {
        let total = zd.stacks[0].len();
        let mut later: [Vec<Id<Bond>>; 4] = Default::default();
        let mut good: [Vec<Id<Bond>>; 4] = Default::default();
        let mut last: [Option<Id<Bond>>; 4] = [None; 4];
        let mut checker = None;
        while let Some(a) = zd.stacks[0].pop() {
            last[0] = Some(a);
            for (stack, kept) in zd.stacks[1..].iter_mut().zip(&mut last[1..]) {
                if let Some(h) = stack.pop() {
                    *kept = Some(h);
                }
            }
            let item = last.map(|h| h.expect("order_stacks (0x377810) reads a stack with no push"));
            let local = if self.order_zero_diamond(zd, item, total, &mut checker) {
                &mut good
            } else {
                &mut later
            };
            for (stack, h) in local.iter_mut().zip(item) {
                stack.push(h);
            }
            if self.user_abort(false) {
                return;
            }
        }
        for (stack, (local, good)) in zd.stacks.iter_mut().zip(later.iter().zip(&good)) {
            stack.extend(local.iter().rev());
            stack.extend(good.iter().rev());
        }
    }

    /// The tests of one diamond in [`Self::order_stacks`]: `true` for the good local stacks. `item` is the four bonds
    /// of the diamond, `total` is the count of the diamonds, and `checker` is the checker of the core. O(b) for b bonds
    /// of the four nodes, plus the core.
    ///
    /// # Panics
    ///
    /// Refer to [`Self::order_stacks`].
    fn order_zero_diamond(
        &self,
        zd: &mut ZeroDiamonds,
        item: [Id<Bond>; 4],
        total: usize,
        checker: &mut Option<super::zero_diamond_checker::Checker>,
    ) -> bool {
        let [a, b, _, d] = item;
        let (m1, s) = (self.bonds[a].g_node, self.other_node(a));
        let (m2, e) = (self.other_node(b), self.bonds[d].g_node);
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        if (class(m1) > 0 && class(m1) == class(m2)) || (class(s) > 0 && class(s) == class(e)) {
            return false;
        }
        if self.possibly_fixed_or_distanced(zd, m1) && self.possibly_fixed_or_distanced(zd, m2) {
            return true;
        }
        if !self.possibly_fixed_or_distanced(zd, s) && !self.possibly_fixed_or_distanced(zd, e) {
            return false;
        }
        if total == 1 {
            // Measured with `gdb` in the generated model of the seed 79505 (the scenario `g1_radius_implied_distance`):
            // after 250 aborts, `order_stacks` calls `implied_pp_distance` (0x377c39 and 0x37690a), and
            // `implied_non_zero_radius` of the circle 1 asks `circle_allow_zero_radius` (0x55d2a0).
            self.order_stacks_core([s, e, m1, m2]);
            return false;
        }
        let c = checker.get_or_insert_with(|| self.new_checker(s));
        self.order_stacks_core_result(c, [s, e, m1, m2])
    }

    /// The node c of `DCM2_pp_distanced_checker::radius_implies_pp_distance(a1, a2, null)` (0x371fa0): the other node
    /// of the first radial bond of `a1` from the top of the stack ([`Self::radial_bonds`]) that is concentric to `a2`
    /// (`DCM2_g_node::concentric`, 0x48d0f0). `None` gives the result 0. O(b⁴) in the bonds of the identity walk.
    ///
    /// The checker keeps the stack of each identity class (+1168). The port makes the stack again for each test. The
    /// two can differ if two nodes of one class have tests in the same checker: [`Self::order_stacks`] with two
    /// diamonds or more has one checker for all the diamonds (an open item).
    pub(crate) fn radius_implied_node(&self, a1: Id<GNode>, a2: Id<GNode>) -> Option<Id<GNode>> {
        let mut stack = Vec::new();
        self.radial_bonds(a1, None, &mut stack);
        stack
            .into_iter()
            .rev()
            .map(|h| self.other_node(h))
            .find(|&c| self.concentric(a2, c))
    }

    /// The radial bonds of the stack of `radius_implies_pp_distance` (0x371fa0), in the push order: the walk of the
    /// active bonds of `g` in the sequence of the list. `from` is the identity d node of the walk to `g`. O(b⁴) in the
    /// bonds.
    ///
    /// The walk skips the d node `from`. It goes on through each other identity d node (bit 0 of d +296,
    /// `identity_dnode` at 0x5ead40) to the other node. It pushes each other bond of a COINCIDENT (+236 is 6) to a node
    /// of the type 2, 3, or 12 with no type bit of 0xD0070 (+28), if the identity class (+144) of `g` is not more than 0
    /// or is not the class of that node. The original has the first four levels of the walk in its own loop, and then
    /// calls the template `store_all_active<DCM2_pp_coi_to_radial>` (0x370130), which does the same walk.
    fn radial_bonds(&self, g: Id<GNode>, from: Option<Id<DNode>>, stack: &mut Vec<Id<Bond>>) {
        let class = self.g_nodes[g].identity_class;
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(d) == from {
                continue;
            }
            let other = self.other_node(h);
            if self.d_nodes[d].flags & D_IDENTITY != 0 {
                self.radial_bonds(other, Some(d), stack);
                continue;
            }
            let kind = self.geometry(other).kind;
            let radial = self.d_nodes[d].kind == ConstraintKind::COINCIDENT
                && kind.type_bit() & PARAMETRIC_TYPE_BITS == 0
                && matches!(kind.0, 2 | 3 | 12);
            if radial && (class <= 0 || class != self.g_nodes[other].identity_class) {
                stack.push(h);
            }
        }
    }

    /// `DCM2_zero_diamonds::possibly_fixed_or_distanced(g)` (0x369000): if `g` has no flag +1128, `fod_calc(g)` gives
    /// the flag +48 to `g` and its identicals with `true` (`set_flag_on_identicals`, 0x5efc50), and `g` and its
    /// identicals get the flag +1128. The result is the flag +48 of `g`. O(b).
    pub(super) fn possibly_fixed_or_distanced(&self, zd: &mut ZeroDiamonds, g: Id<GNode>) -> bool {
        if !zd.visited.contains(&g) {
            if self.fod_calc(g) {
                self.flag_active_identicals(g, &mut zd.fod);
            }
            self.flag_active_identicals(g, &mut zd.visited);
        }
        zd.fod.contains(&g)
    }

    /// `fod_calc(g)` (0x366210, static): `true` if `g` has a fixed set (`fixed_set`, 0x5e6aa0), or if an active
    /// COINCIDENT or DISTANCE bond of `g` (`store_all_active(6, 0)`, 0x5eaf30), from the top of the stack, is one of:
    ///
    /// - A DISTANCE that is not an internal equal distance
    /// - A COINCIDENT to a node of the type 2, 3, or 12
    /// - A COINCIDENT to a line with an active DISTANCE (`store_all_active(0)`, 0x5ea880) that is not an internal equal
    ///   distance.
    ///
    /// O(b²) in the bonds of `g` and of its lines.
    ///
    /// Measured with `gdb` in `x2_comsol_circles`: the line of class 3 has a fixed set, the line of class 24 and the
    /// circle of class 28 have only COINCIDENT bonds to points, and the circle of class 29 also has a DISTANCE to a point
    /// at the abort 9620.
    pub(crate) fn fod_calc(&self, g: Id<GNode>) -> bool {
        if self.fixed_set_node(g, None).is_some() {
            return true;
        }
        let distance = ConstraintKind::DISTANCE;
        let mut stack = Vec::new();
        self.store_all_active_of_kinds(g, [ConstraintKind::COINCIDENT, distance, distance], None, &mut stack);
        let not_equal = |h: Id<Bond>| !self.an_internal_equal_distance(self.bonds[h].d_node);
        stack
            .into_iter()
            .rev()
            .any(|h| match self.d_nodes[self.bonds[h].d_node].kind {
                ConstraintKind::DISTANCE => not_equal(h),
                ConstraintKind::COINCIDENT => {
                    let other = self.other_node(h);
                    match self.geometry(other).kind.0 {
                        2 | 3 | 12 => true,
                        1 => {
                            let mut distances = Vec::new();
                            self.store_active_bonds_of_kind(other, distance, None, &mut distances);
                            distances.into_iter().rev().any(not_equal)
                        }
                        _ => false,
                    }
                }
                _ => false,
            })
    }

    /// `DCM2_zero_diamonds::impose_coincidents_from_stacks(system_dimension_list, a2)` (0x37bbf0). The result is the
    /// count of the new constraints. O(k) for k diamonds, plus the bond data and the callees.
    ///
    /// For the diamond k (the item k from the top of each stack) with the bonds A, B, C, and D, the middles M1 (the
    /// node of A) and M2 (the other node of B), the start S (the other node of A), and the end E (the node of D):
    ///
    /// 1. A passive bond (+52) skips the diamond. The manager globals byte +29 is 0 in the slice, thus the tests of the
    ///    type classes do not occur. Two identical middles, or an identical start and end, skip the diamond.
    /// 2. If S is not a circle (the type 2 or 12, `have_same_singular_tangent_points`), the path `LABEL_29`
    ///    ([`Self::impose_point_diamond`]) follows. Else the four `DCM2_temp_move_transforms::apply_to` (0x6ff650) act
    ///    only with the last command 4 or 7.
    /// 3. The bond data (`DCM2_collect_bond_data`, 0x61e030, which is slot 326 with no value) of the pair of A, of B, of
    ///    the pair of C, and of D. `tangent_to(S, E, &h)` (0x5f2d20) gives the TANGENT bond h of S to E, and slot 326 of
    ///    its d node gives the fifth bond data.
    /// 4. `DCM2_st_zero_tangent_diamond_tan_c` ([`Self::st_zero_tangent_diamond_tan_c`]) gives 2. The result 1 goes to
    ///    the path `LABEL_29` with `have_same_singular_tangent_points` true.
    /// 5. S and E are circles, and `equal_radius(S, E, false)` (0x48d110) is `false`: the diamond gives no constraint.
    ///
    /// Measured with `gdb` in `x2_comsol_circles`: one diamond in each solve, `tangent_to` is `true`, `tan_c` gives 2,
    /// and `equal_radius` gives 0.
    ///
    /// # Panics
    ///
    /// - For two circles that are not tangent: `circle_class` and `DCM2_st_zero_tangent_diamond` (0xa842d0), task G.7.
    /// - For the result 0 of `tan_c`: `circles_and_lines_have_same_singular_tangent_points`, task G.7.
    /// - For two circles of equal radius: the PARALLEL path (`get_angle_path` and `make_constraint`), task G.7.
    /// - For the last command 4 or 7: `DCM2_temp_move_transforms::apply_to`, task G.7.
    /// - For the panics of [`Self::impose_point_diamond`].
    fn impose_coincidents_from_stacks(&mut self, p: Id<Partition>, zd: &mut ZeroDiamonds, a2: bool) -> i32 {
        let n = zd.stacks[0].len();
        let mut count = 0;
        for k in 0..n {
            let item = |j: usize| {
                let stack = &zd.stacks[j];
                stack[stack.len() - 1 - k]
            };
            let (a, b, c, d) = (item(0), item(1), item(2), item(3));
            if [a, b, c, d].into_iter().any(|h| self.bonds[h].passive) {
                continue;
            }
            let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
            let (m1, s) = (self.bonds[a].g_node, self.other_node(a));
            let (m2, e) = (self.other_node(b), self.bonds[d].g_node);
            if (class(m1) > 0 && class(m2) == class(m1)) || (class(s) > 0 && class(e) == class(s)) {
                continue;
            }
            if !matches!(self.geometry(s).kind.0, 2 | 12) {
                count += self.impose_point_diamond(p, zd, [a, b, c, d], false, a2);
                continue;
            }
            match self.circle_diamond(p, [a, b, c, d]) {
                Some(1) => count += self.impose_point_diamond(p, zd, [a, b, c, d], true, a2),
                Some(_) => {}
                None => panic!(
                    "the PARALLEL of two lines tangent to two circles of equal radius (0x37cbc4) comes with task G.7"
                ),
            }
        }
        count
    }

    /// The circle path of [`Self::impose_coincidents_from_stacks`] (steps 2 thru 5) for the diamond with the bonds
    /// `bonds`. The result is the result of `tan_c` (1 or 2), or `None` for the PARALLEL path of two circles of equal
    /// radius. O(1) plus the bond data.
    ///
    /// # Panics
    ///
    /// Refer to [`Self::impose_coincidents_from_stacks`].
    fn circle_diamond(&self, p: Id<Partition>, [a, b, c, d]: [Id<Bond>; 4]) -> Option<i32> {
        let pair = |h: Id<Bond>| self.bonds[h].pair.expect("a bond of a d node has a pair");
        let circle = |g: Id<GNode>| matches!(self.geometry(g).kind.0, 2 | 12);
        let s = self.other_node(a);
        let e = self.bonds[d].g_node;
        {
            assert!(
                !matches!(self.partitions[p].last_command, 4 | 7),
                "DCM2_temp_move_transforms::apply_to (0x6ff650) of impose_coincidents_from_stacks (0x37bbf0) with the \
                 last command 4 or 7 comes with task G.7"
            );
            let bond = |h: Id<Bond>| self.load_into_bond(h, false).0;
            let bonds = [bond(pair(a)), bond(b), bond(pair(c)), bond(d)];
            let tangent = self.tangent_bond(self.bonds[b].g_node, e).unwrap_or_else(|| {
                panic!(
                    "circle_class and DCM2_st_zero_tangent_diamond (0xa842d0) in impose_coincidents_from_stacks \
                     (0x37bbf0) come with task G.7"
                )
            });
            let result = self.st_zero_tangent_diamond_tan_c(&bonds, &bond(tangent));
            assert!(
                result != 0,
                "circles_and_lines_have_same_singular_tangent_points in impose_coincidents_from_stacks (0x37bbf0) comes \
                 with task G.7"
            );
            if result == 1 || !circle(s) || !circle(e) || !self.equal_radius_classes(s, e) {
                return Some(result);
            }
            None
        }
    }

    /// `DCM2_g_node::tangent_to(g, &h, null)` (0x5f2d20) of `a`: the active TANGENT bond of `a` (`store_all_active(7)`,
    /// from the top of the stack) to a node with the identity class (+144, more than 0) of `g`. O(b) in the bonds of
    /// `a` and its identicals.
    fn tangent_bond(&self, a: Id<GNode>, g: Id<GNode>) -> Option<Id<Bond>> {
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(a, ConstraintKind::TANGENT, None, &mut bonds);
        let class = self.g_nodes[g].identity_class;
        bonds.into_iter().rev().find(|&h| {
            let other = self.g_nodes[self.other_node(h)].identity_class;
            other > 0 && other == class
        })
    }

    /// `DCM2_st_zero_tangent_diamond_tan_c(a1, a2, a3, a4, a5)` (0xa89760): the four bonds of a diamond of two lines
    /// tangent to two circles, and the TANGENT `a5` of the two circles. The result is 0, 1, or 2. O(1).
    ///
    /// 1. The result is 0 if `A > |d1 · d2|` (`comisd` with `jbe` at 0xa897d2), with d1 and d2 the directions of the
    ///    partners of `a1` and `a2` (`gm_direction_f`). `·` is `D3U_vec2::operator%`.
    /// 2. The values (`gm_value`) v1, v4, v2, and v3 of `a1`, `a4`, `a2`, and `a3`. The result is 0 if `L > |v1 − v4|`
    ///    or `L > |v2 − v3|` (`ja` at 0xa898a9 and 0xa898c3).
    /// 3. `best_help_points` of `a5` ([`Self::best_help_points`]) gives h1 and h2. The result is 1 if
    ///    `(v1 − h1) · (v4 − h2) > 0` (`ja` at 0xa8993e).
    /// 4. Else the result is [`tan_c_rays`].
    ///
    /// Measured with `gdb` in `x2_comsol_circles`: the dot products `0x3FEFC7E3C6B23870` (abort 8825) and
    /// `0x3FE8E38E38E38E3A` (abort 9620), the two lengths `0x3FF8000000000000`, the help points `0x3FF3E28BBBCC4A00
    /// 0x3FE5555555555556` (the two the same), the product `0xBFE0000000000001`, four results `false` of
    /// `intersection_between_points` (each `intersects` is `true`), and the result 2.
    fn st_zero_tangent_diamond_tan_c(&self, bonds: &[BondData; 4], a5: &BondData) -> i32 {
        let [a1, a2, a3, a4] = bonds;
        let (linear, angular) = (a1.globals.linear, a1.globals.angular);
        let (d2, d1) = (a2.gm_direction_f(), a1.gm_direction_f());
        if !jbe(angular, d1.dot(d2).abs()) {
            return 0;
        }
        let values = [a1.gm_value(), a4.gm_value(), a2.gm_value(), a3.gm_value()];
        let [v23, v24, v25, v26] = values;
        if !jbe(linear, (v23 - v24).length()) || !jbe(linear, (v25 - v26).length()) {
            return 0;
        }
        let (h1, h2) = self.best_help_points(a5);
        if !jbe((v23 - h1).dot(v24 - h2), 0.0) {
            return 1;
        }
        tan_c_rays(a1, a2, a3, values)
    }

    /// `DCM2_bond_data::best_help_points(&h1, &h2)` (0x2bf150): new help points of the geometry that moves and of the
    /// partner (`DCM2_help_point(g, false)`, 0x61c740), then `DCM2_dm_best_dimension_points(g1, g2, data, .., root,
    /// false, 0)` (0x390540) with g1 the geometry that moves if the order byte +40 is set, else the partner. The result
    /// is `vector(true)` of the two help points, first of the geometry that moves. O(1).
    ///
    /// `DCM2_dm_best_dimension_points` with a help point of the data at g1 or g2 (`help_point_available`), no readout
    /// bit (byte +122, bit 0x40), and `a7` false gives `failed_dimension_points` (0x38fd90). For two geometries with a
    /// radius (the type bits 0x404) and the g2 globals byte +32 at 0, that function moves the geometries to their start
    /// positions, calls `DCM2_get_dimension_points` (0x38dea0, [`get_dimension_points_with_tolerances`]), and moves them
    /// back. With the result 3 and two identity transforms (`am_i_identity`), the help points are the result.
    ///
    /// Measured with `gdb` in `x2_comsol_circles`: the order byte 0, the root 70, a help point at g1, the byte +122 0,
    /// the byte +32 0, the type bits 4 of the two circles, the result 3, and an identity transform. Interpretation from
    /// reading: in the prune, the transforms from the start are the identity, as for `apply_to`.
    ///
    /// # Panics
    ///
    /// - For a bond data with no geometry or no dimension data, and for a geometry with no help vector: task G.7.
    /// - For no help point (`DCM2_gm_near_point`), for the readout bit (`DCM2_readout_dimension_points`), for a
    ///   geometry with no radius, and for a result that is not 3 (`find_help_points` and the second call): task G.7.
    /// - For the panics of [`get_dimension_points_with_tolerances`].
    fn best_help_points(&self, b: &BondData) -> (Vec2, Vec2) {
        let (Some(gm), Some(gf), Some(data)) = (b.moving.as_ref(), b.fixed.as_ref(), b.dimension.as_ref()) else {
            panic!("DCM2_bond_data::best_help_points (0x2bf150) of a bond data with no geometry comes with task G.7");
        };
        let new = |g: &BondGeometry| {
            HelpVector::new(g.kind).unwrap_or_else(|| {
                panic!(
                    "DCM2_bond_data::best_help_points (0x2bf150) of a geometry with no help vector comes with task G.7"
                )
            })
        };
        let (mut hm, mut hf) = (new(gm), new(gf));
        if b.order {
            self.best_dimension_points(b, [gm, gf], data, &mut hm, &mut hf);
        } else {
            self.best_dimension_points(b, [gf, gm], data, &mut hf, &mut hm);
        }
        let state = b.globals.view.state;
        (hm.vector(state, true), hf.vector(state, true))
    }

    /// The measured path of `DCM2_dm_best_dimension_points(g1, g2, data, h1, h2, root, false, 0)` (0x390540) in
    /// [`Self::best_help_points`]. O(1).
    ///
    /// # Panics
    ///
    /// Refer to [`Self::best_help_points`].
    fn best_dimension_points(
        &self,
        b: &BondData,
        [g1, g2]: [&BondGeometry; 2],
        data: &DimensionData,
        h1: &mut HelpVector,
        h2: &mut HelpVector,
    ) {
        assert!(
            help_point_available(data, g1.kind) || help_point_available(data, g2.kind),
            "DCM2_gm_near_point in DCM2_dm_best_dimension_points (0x390540) comes with task G.7"
        );
        assert!(
            data.flags & DATA_READOUT == 0,
            "DCM2_readout_dimension_points in DCM2_dm_best_dimension_points (0x390540) comes with task G.7"
        );
        let radius =
            |g: &BondGeometry| u32::try_from(g.kind.0).is_ok_and(|t| t < 32 && (1 << t) & RADIUS_TYPE_BITS != 0);
        assert!(
            radius(g1) || radius(g2),
            "failed_dimension_points (0x38fd90) of two geometries with no radius comes with task G.7"
        );
        let globals = b.globals;
        let tol = PointTolerances {
            linear: globals.linear,
            accuracy: globals.accuracy,
            prepare_undone: self.globals.prepare_undone,
            circle_help_points: globals.circle_help_points,
        };
        let result = get_dimension_points_with_tolerances(g1, g2, data, b.root_argument, h1, h2, &globals.view, tol);
        assert!(
            result == 3,
            "find_help_points in failed_dimension_points (0x38fd90) after the result {result} comes with task G.7"
        );
    }
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::{heap_order, intersection_between_points, ray_intersects};
    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::{FixedState, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// The point of the bits `x` and `y`.
    fn bits(x: u64, y: u64) -> Vec2 {
        Vec2::new(f64::from_bits(x), f64::from_bits(y))
    }

    /// The shape of the diamond of `x2_comsol_circles`: the circles 1 (class 28, centre (12/7, 0.5), radius 0.5) and
    /// 2 (class 29, centre (0.3, 1), radius 1) with a TANGENT, the line 3 (class 3, the x axis) and the line 4 (class
    /// 24) with a TANGENT to each circle, and the points 5 and 6 with a COINCIDENT to the line 4.
    fn circles() -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let shapes = [
            Shape::Circle([12.0 / 7.0, 0.5], 0.5),
            Shape::Circle([0.3, 1.0], 1.0),
            Shape::Line([-0.5, 0.0], [1.0, 0.0]),
            Shape::Line([-0.2, 2.07], [0.993, -0.117]),
            Shape::Point([0.0, 2.0]),
            Shape::Point([1.0, 1.9]),
        ];
        for (a, shape) in (1..).zip(shapes) {
            s.app.shapes.insert(a, shape);
        }
        let g: Vec<_> = (1..=6).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let pairs = [
            (10, DType::Tangent, g[0], g[1]),
            (11, DType::Tangent, g[2], g[0]),
            (12, DType::Tangent, g[2], g[1]),
            (13, DType::Tangent, g[3], g[0]),
            (14, DType::Tangent, g[3], g[1]),
            (15, DType::Coincident, g[4], g[3]),
            (16, DType::Coincident, g[5], g[3]),
        ];
        for (a, kind, x, y) in pairs {
            s.app.dimensions.insert(a, (kind, 0.0));
            let d = s.add_d(AppPtr::from_addr(a), x, y).expect("a constraint");
            s.activate(d);
        }
        for (&x, class) in g.iter().zip([28, 29, 3, 24, 6, 7]) {
            s.g_nodes[x].identity_class = class;
        }
        (s, g)
    }

    #[test]
    fn the_heap_sorts_the_measured_coincident_triples() {
        // The (start, end, middle) classes of the 28 COINCIDENT triples of `x2_comsol_circles` in the order of
        // `make_arrays`, measured with `gdb` at the abort 8825.
        let made: [[i32; 3]; 28] = [
            [4, 5, 3],
            [18, 21, 22],
            [13, 21, 22],
            [19, 21, 22],
            [11, 21, 22],
            [13, 18, 22],
            [18, 19, 22],
            [11, 18, 22],
            [13, 19, 22],
            [11, 13, 22],
            [11, 19, 22],
            [12, 20, 23],
            [8, 20, 23],
            [8, 12, 23],
            [6, 7, 24],
            [10, 20, 25],
            [9, 20, 25],
            [9, 10, 25],
            [16, 21, 26],
            [15, 21, 26],
            [17, 21, 26],
            [14, 21, 26],
            [15, 16, 26],
            [16, 17, 26],
            [14, 16, 26],
            [15, 17, 26],
            [14, 15, 26],
            [14, 17, 26],
        ];
        let sorted: Vec<[i32; 3]> = heap_order(&made).into_iter().map(|i| made[i]).collect();
        // The order after `order_triples`, measured at the same abort.
        let measured: [[i32; 3]; 28] = [
            [4, 5, 3],
            [6, 7, 24],
            [8, 12, 23],
            [8, 20, 23],
            [9, 10, 25],
            [9, 20, 25],
            [10, 20, 25],
            [11, 13, 22],
            [11, 18, 22],
            [11, 19, 22],
            [11, 21, 22],
            [12, 20, 23],
            [13, 18, 22],
            [13, 19, 22],
            [13, 21, 22],
            [14, 15, 26],
            [14, 16, 26],
            [14, 17, 26],
            [14, 21, 26],
            [15, 16, 26],
            [15, 17, 26],
            [15, 21, 26],
            [16, 17, 26],
            [16, 21, 26],
            [17, 21, 26],
            [18, 19, 22],
            [18, 21, 22],
            [19, 21, 22],
        ];
        assert_eq!(sorted, measured);
    }

    #[test]
    fn equal_keys_keep_the_order_of_the_heap() {
        // Three equal keys: the last insert is the root, then `move_down` takes the left child.
        assert_eq!(heap_order(&[[1, 1, 1]; 3]), [2, 0, 1]);
    }

    #[test]
    fn two_lines_tangent_to_two_circles_give_one_diamond() {
        let (s, g) = circles();
        let nodes = g.clone();
        let zd = s.find_zero_diamonds(&nodes);
        let class = |h: Id<crate::system::nodes::Bond>| {
            (
                s.g_nodes[s.bonds[h].g_node].identity_class,
                s.g_nodes[s.other_node(h)].identity_class,
            )
        };
        let keys: Vec<[i32; 3]> = zd.tangent.iter().map(|&t| s.triple_key(t)).collect();
        assert_eq!(keys, [[28, 29, 3], [28, 29, 24]]);
        assert_eq!(zd.coincident.len(), 1);
        let cycle: Vec<_> = zd.stacks.iter().map(|stack| class(stack[0])).collect();
        // The cycle of the measured diamond: M1 to S, S to M2, M2 to E, and E to M1.
        assert_eq!(cycle, [(3, 28), (28, 24), (24, 29), (29, 3)]);
        assert!(zd.stacks.iter().all(|stack| stack.len() == 1));
    }

    #[test]
    fn identical_middles_give_no_diamond() {
        let (mut s, g) = circles();
        s.g_nodes[g[3]].identity_class = 3;
        let zd = s.find_zero_diamonds(&g);
        assert!(zd.stacks.iter().all(Vec::is_empty));
    }

    /// The radial shape of the seed 79505: the circle 1, the point 2 on the circle, the point 3 at its centre (a
    /// CONCENTRIC, with the same concentric class +152), and the point 4 with an identity COINCIDENT to the point 2.
    fn radial() -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let shapes = [
            Shape::Circle([0.0, 0.0], 1.0),
            Shape::Point([1.0, 0.0]),
            Shape::Point([0.0, 0.0]),
            Shape::Point([1.0, 0.0]),
        ];
        for (a, shape) in (1..).zip(shapes) {
            s.app.shapes.insert(a, shape);
        }
        let g: Vec<_> = (1..=4).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let pairs = [
            (10, DType::Coincident, g[1], g[0]),
            (11, DType::Concentric, g[2], g[0]),
            (12, DType::Coincident, g[3], g[1]),
        ];
        let mut d = Vec::new();
        for (a, kind, x, y) in pairs {
            s.app.dimensions.insert(a, (kind, 0.0));
            d.push(s.add_d(AppPtr::from_addr(a), x, y).expect("a constraint"));
            s.activate(d[d.len() - 1]);
        }
        s.d_nodes[d[2]].flags |= super::D_IDENTITY;
        for (&x, class) in g.iter().zip([1, 2, 3, 2]) {
            s.g_nodes[x].identity_class = class;
        }
        for &x in &[g[0], g[2]] {
            s.g_nodes[x].classes[1] = 4;
        }
        (s, g)
    }

    #[test]
    fn the_radius_test_finds_the_circle_of_a_radial_coincident() {
        let (mut s, g) = radial();
        assert_eq!(s.radius_implied_node(g[1], g[2]), Some(g[0]));
        assert_eq!(s.radius_implied_node(g[2], g[1]), None, "a CONCENTRIC is not radial");
        assert_eq!(
            s.radius_implied_node(g[3], g[2]),
            Some(g[0]),
            "through the identity d node"
        );
        s.g_nodes[g[1]].identity_class = 1;
        assert_eq!(s.radius_implied_node(g[1], g[2]), None, "the same identity class");
    }

    #[test]
    fn the_radius_test_of_a_circle_runs_the_core_and_a_fixed_circle_has_a_radius() {
        let (mut s, g) = radial();
        // The second radius test of the core finds the circle 1.
        s.order_stacks_core([g[2], g[1], g[0], g[0]]);
        // With no rigid radius, no active radius, and no fixed point, only the callback decides.
        assert_eq!(s.implied_non_zero_radius(g[0]), !s.allow_zero_radius(g[0]));
        s.fix(g[0]);
        assert_eq!(s.rigid_radius(g[0]), Some(1.0));
        assert!(s.implied_non_zero_radius(g[0]));
    }

    #[test]
    fn fod_calc_finds_a_fixed_set_or_a_distance() {
        let (mut s, g) = circles();
        // A circle with only TANGENT bonds, and a line with COINCIDENT bonds to points.
        assert!(!s.fod_calc(g[0]));
        assert!(!s.fod_calc(g[3]));
        s.g_nodes[g[2]].fixed = FixedState::FIXED;
        assert!(s.fod_calc(g[2]));
        s.app.dimensions.insert(20, (DType::Distance, 1.0));
        let d = s.add_d(AppPtr::from_addr(20), g[1], g[4]).expect("a DISTANCE");
        s.activate(d);
        assert!(s.fod_calc(g[1]));
    }

    #[test]
    fn the_measured_rays_do_not_cross_between_the_centres() {
        // The centres and the line of the class 3 at the abort 8825 of `x2_comsol_circles`.
        let c1 = bits(0x3FFB_6D6B_334C_089A, 0x3FE0_0000_0000_0000);
        let c2 = bits(0x3FD3_3333_3333_3333, 0x3FF0_0000_0000_0000);
        let (q, d) = (bits(0xBFE0_0000_0000_0000, 0), bits(0x3FF0_0000_0000_0000, 0));
        let length = (c1 - c2).length();
        let difference = c1 - c2;
        let direction = Vec2::new(difference.x / length, difference.y / length);
        let x = ray_intersects(q, d, c1, direction, 1.0e-11).expect("the lines cross");
        assert_eq!((x.x.to_bits(), x.y.to_bits()), (0x4009_0704_CCE5_A234, 0));
        assert!(!intersection_between_points(q, d, c1, c2, 1.0e-8, 1.0e-11));
        // The line of the class 24 at the same abort.
        let (q, d) = (
            bits(0xBFCA_1BF2_59C5_8555, 0x4000_878D_A6B5_7792),
            bits(0x3FEF_C7E3_C6B2_3870, 0xBFBD_E94E_D920_3521),
        );
        let x = ray_intersects(q, d, c1, direction, 1.0e-11).expect("the lines cross");
        assert_eq!(
            (x.x.to_bits(), x.y.to_bits()),
            (0xC00F_BEE2_5F05_80A8, 0x4004_1282_BC85_9A6F)
        );
        assert!(!intersection_between_points(q, d, c1, c2, 1.0e-8, 1.0e-11));
        // A line through the segment of the two centres crosses between them.
        assert!(intersection_between_points(
            Vec2::new(1.0, 0.0),
            Vec2::new(0.0, 1.0),
            c1,
            c2,
            1.0e-8,
            1.0e-11
        ));
    }

    #[test]
    fn the_measured_help_point_product_is_negative() {
        let c1 = bits(0x3FFB_6D6B_334C_089A, 0x3FE0_0000_0000_0000);
        let c2 = bits(0x3FD3_3333_3333_3333, 0x3FF0_0000_0000_0000);
        let h = bits(0x3FF3_E28B_BBCC_4A00, 0x3FE5_5555_5555_5556);
        assert_eq!((c1 - h).dot(c2 - h).to_bits(), 0xBFE0_0000_0000_0001);
    }

    /// The count of the abort tests in the log of `s`, and an empty log. O(l) in the log.
    fn abort_count(s: &mut System<TestApp>) -> usize {
        s.app.take_log().iter().filter(|e| e.starts_with("abort_dcm")).count()
    }

    #[test]
    fn order_stacks_does_one_abort_test_for_each_diamond() {
        let (mut s, g) = circles();
        s.globals.options.set_key(crate::options::keys::CALL_ABORT, 1, || false);
        let mut zd = s.find_zero_diamonds(&g);
        let before = zd.stacks.clone();
        s.app.take_log();
        s.order_stacks(&mut zd);
        assert_eq!(abort_count(&mut s), 1);
        assert_eq!(zd.stacks, before);
    }

    #[test]
    fn a_distanced_end_of_one_diamond_takes_label_17() {
        // The shape of the abort 9620: the circle E has a DISTANCE to a point.
        let (mut s, g) = circles();
        s.app.dimensions.insert(20, (DType::Distance, 1.0));
        let d = s.add_d(AppPtr::from_addr(20), g[1], g[4]).expect("a DISTANCE");
        s.activate(d);
        let mut zd = s.find_zero_diamonds(&g);
        let before = zd.stacks.clone();
        s.order_stacks(&mut zd);
        assert_eq!(zd.stacks, before);
        assert!(zd.fod.contains(&g[1]) && !zd.fod.contains(&g[0]));
    }

    #[test]
    fn a_distanced_end_of_three_diamonds_runs_the_core_and_keeps_the_diamonds() {
        let (mut s, mut g) = circles();
        s.app.shapes.insert(7, Shape::Line([0.0, 1.5], [0.6, 0.8]));
        g.push(s.add_g(AppPtr::from_addr(7)).unwrap());
        for (a, kind, x, y) in [
            (21, DType::Tangent, g[6], g[0]),
            (22, DType::Tangent, g[6], g[1]),
            (23, DType::Distance, g[1], g[4]),
        ] {
            s.app.dimensions.insert(a, (kind, 1.0));
            let d = s.add_d(AppPtr::from_addr(a), x, y).expect("a constraint");
            s.activate(d);
        }
        s.g_nodes[g[6]].identity_class = 30;
        let mut zd = s.find_zero_diamonds(&g);
        assert_eq!(zd.stacks[0].len(), 3);
        let mut before = zd.stacks.clone();
        s.order_stacks(&mut zd);
        let mut after = zd.stacks.clone();
        for stack in before.iter_mut().chain(after.iter_mut()) {
            stack.sort();
        }
        assert_eq!(before, after, "the order changes, the diamonds stay");
    }

    #[test]
    fn possibly_fixed_or_distanced_keeps_its_first_result() {
        let (mut s, g) = circles();
        let mut zd = super::ZeroDiamonds::default();
        assert!(!s.possibly_fixed_or_distanced(&mut zd, g[2]));
        // The flag +1128 of the first call keeps the result, also after a change of the node.
        s.g_nodes[g[2]].fixed = FixedState::FIXED;
        assert!(!s.possibly_fixed_or_distanced(&mut zd, g[2]));
        assert!(zd.visited.contains(&g[2]));
        let mut fresh = super::ZeroDiamonds::default();
        assert!(s.possibly_fixed_or_distanced(&mut fresh, g[2]));
    }

    #[test]
    fn tangent_bond_gives_the_tangent_of_two_nodes() {
        let (s, g) = circles();
        let h = s.tangent_bond(g[0], g[1]).expect("the TANGENT of the two circles");
        assert_eq!((s.bonds[h].g_node, s.other_node(h)), (g[0], g[1]));
        assert!(s.tangent_bond(g[3], g[0]).is_some());
        assert_eq!(s.tangent_bond(g[4], g[0]), None);
    }

    #[test]
    fn the_rays_of_the_measured_diamond_give_2() {
        use crate::construct::bond::BondData;
        use crate::construct::bond::tests::{circle, data, globals, line};
        use crate::model::kinds::ConstraintKind;

        let c1 = bits(0x3FFB_6D6B_334C_089A, 0x3FE0_0000_0000_0000);
        let c2 = bits(0x3FD3_3333_3333_3333, 0x3FF0_0000_0000_0000);
        let line3 = line((-0.5, 0.0), (1.0, 0.0));
        let q = bits(0xBFCA_1BF2_59C5_8555, 0x4000_878D_A6B5_7792);
        let d = bits(0x3FEF_C7E3_C6B2_3870, 0xBFBD_E94E_D920_3521);
        let line24 = line((q.x, q.y), (d.x, d.y));
        let bond = |c: Vec2, r: f64, l| {
            let moving = circle(c.x, c.y, r);
            BondData::new(
                Some(moving),
                Some(l),
                Some(data(ConstraintKind::TANGENT, 0.0)),
                true,
                0.0,
                None,
                globals(),
            )
        };
        let (a1, a2, a3) = (bond(c1, 0.5, line3), bond(c1, 0.5, line24), bond(c2, 1.0, line24));
        assert_eq!(super::tan_c_rays(&a1, &a2, &a3, [c1, c2, c1, c2]), 2);
        // A line through the segment of the two centres at a1 and not at a2 gives 0.
        let across = bond(c1, 0.5, line((1.0, 0.0), (0.0, 1.0)));
        assert_eq!(super::tan_c_rays(&across, &a2, &a3, [c1, c2, c1, c2]), 0);
    }

    #[test]
    #[should_panic(expected = "DCM2_gm_near_point in DCM2_dm_best_dimension_points (0x390540)")]
    fn impose_stops_at_a_tangent_with_no_help_point() {
        // The TANGENT of the two circles of the test has no help point, thus `best_help_points` stops.
        let (mut s, g) = circles();
        let mut zd = s.find_zero_diamonds(&g);
        let main = s.main;
        s.impose_coincidents_from_stacks(main, &mut zd, false);
    }

    #[test]
    fn parallel_rays_do_not_intersect() {
        let (q, d) = (Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0));
        assert_eq!(ray_intersects(q, d, Vec2::new(0.0, 1.0), d, 1.0e-11), None);
    }
}
