//! `DCM2_between_fixed::add_identicals(DCM2_g_node_list *)` (0x259230) and `make_identical` (0x258d00), with the
//! identity finder of the fixed geometries (`DCM2_identity_finder`, vtable 0xd8fc10).
//!
//! The finder holds an entry for each geometry of the list: the g node, the measure, and the index. The measure is
//! the distance from the reference point (0, 0) to the projection of (0, 0) onto a line, or to the value (slot 169)
//! of the other types. The entries are sorted by the measure. A query reads only the entries with a measure in a
//! band of the linear resolution L around the measure of the query, and then calls `DCM2_geometry::identical` with
//! the resolutions L and A.
//!
//! Measured with `gdb` in `x2_comsol_pattern` (the six calls with a pair, from `prune_overconstrained`): the vtable
//! slots 0 to 5 are `equivalent` (0x48a5a0), `tolerance` (0x489f20), `equivalence_measure` (0x48a0f0),
//! `valid_g_node`, `is_valid` (0x489f30, always 1), and `setup` (empty). The tolerance (+64) is the linear resolution
//! (manager globals +88), and the reference point (+48) is (0, 0).

use std::collections::HashSet;

use d3u::geom::Vec2;
use d3u::sort::heapsort;
use dcm_frustum::app::Application;

use super::BetweenFixed;
use crate::branch;
use crate::construct::identical::identical;
use crate::construct::spline_root::PN_DEFAULT;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::system::System;
use crate::system::compute::ln_projected_point;
use crate::system::nodes::GNode;

/// The type bits (+28) of the geometries that the identity finder holds: the mask 0xF047F of
/// `DCM2_equivalence_finder::initialise(DCM2_g_node_list *)` (0x48b140).
const FINDER_TYPES: u32 = 0x000F_047F;

/// One entry of the identity finder (24 bytes in the original): the g node (+0), the measure (+8), and the index
/// (+16).
#[derive(Clone, Copy, Debug)]
pub(crate) struct FinderEntry {
    /// The g node
    pub(crate) node: Id<GNode>,
    /// The measure (`equivalence_measure`, slot 2)
    pub(crate) measure: f64,
    /// The position in the list from the head, among the nodes of the finder types
    pub(crate) index: i32,
}

/// `value_sort_fn` (0x489fe0): the sequence of two entries by their measures. Two equal measures give 0. Else the
/// result is 1 if the second measure is less than or equal to the first (`v3 <= v2`), and −1 if not. Thus a NaN
/// gives −1. O(1).
pub(crate) fn value_sort(a: &FinderEntry, b: &FinderEntry) -> i32 {
    if a.measure == b.measure {
        0
    } else if b.measure <= a.measure {
        1
    } else {
        -1
    }
}

/// `index_sort_fn` (0x48a010): the sequence of two entries by their indices, the smaller index first. O(1).
fn index_sort(a: &FinderEntry, b: &FinderEntry) -> i32 {
    if a.index == b.index {
        0
    } else if a.index >= b.index {
        1
    } else {
        -1
    }
}

/// The scan of `DCM2_equivalence_finder::stack_equivalent(g, true, stack, …)` (0x48b320) over the `entries` of a
/// finder, sorted by their measures, for a query with the measure `m`: the entries of the band that `accept` takes,
/// in the sequence from the top of the stack. O(k log k) for k entries in the band, plus a binary search.
///
/// t is the tolerance of the finder (slot 1):
///
/// 1. If the first measure is not less than m (`comisd` with `jnb`), the scan starts at the entry 0 and goes up.
///    Else, if m is not less than the last measure (`jb` not taken), the scan goes down from the last entry. Else a
///    binary search gives the last entry i with a measure not more than m (`cmovbe`), and the scan goes down from
///    i and then up from i + 1.
/// 2. Down: the scan stops when t < m − m(i) (`comisd` with `jnb`, thus a NaN stops it). Up: the scan stops when t <
///    m(j) − m (`jb`). `accept` is the test of the caller: a different geometry, and slot 0 (`equivalent`) of the
///    finder for the argument a4 `true`.
/// 3. With two found entries or more (and the argument a2 `true`), `D3U_heapsort` with [`index_sort`] sorts them. The
///    push goes from the last entry to the first, thus the smallest index is at the top.
pub(crate) fn stack_equivalent_band(
    entries: &[FinderEntry],
    m: f64,
    tolerance: f64,
    mut accept: impl FnMut(&FinderEntry) -> bool,
) -> Vec<Id<GNode>> {
    if entries.is_empty() {
        return Vec::new();
    }
    let mut found = Vec::new();
    let mut test = |e: &FinderEntry| {
        if accept(e) {
            found.push(*e);
        }
    };
    let n = entries.len();
    let (down, up) = if !branch::jb(entries[0].measure, m) {
        (None, 0)
    } else if !branch::jb(m, entries[n - 1].measure) {
        (Some(n - 1), n)
    } else {
        let (mut lo, mut hi) = (0, n - 1);
        while hi - lo > 1 {
            let mid = usize::midpoint(lo, hi);
            if branch::jbe(entries[mid].measure, m) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        (Some(lo), lo + 1)
    };
    if let Some(start) = down {
        for e in entries[..=start].iter().rev() {
            if branch::jb(tolerance, m - e.measure) {
                break;
            }
            test(e);
        }
    }
    for e in &entries[up..] {
        if branch::jb(tolerance, e.measure - m) {
            break;
        }
        test(e);
    }
    if found.len() > 1 {
        heapsort(&mut found, index_sort);
    }
    found.into_iter().map(|e| e.node).collect()
}

/// The entries of a `DCM2_identity_finder` after `initialise(list, null)` (0x48b140 and 0x48ac20), sorted by
/// their measures (`D3U_heapsort` with [`value_sort`]).
#[derive(Debug)]
pub(super) struct IdentityFinder {
    /// The sorted entries (+16)
    entries: Vec<FinderEntry>,
}

impl<F: Application> System<F> {
    /// `DCM2_between_fixed::add_identicals(DCM2_g_node_list *)` (0x259230) on the list "g_fixed" of
    /// `add_identicals(D)` (0x259530). O(f² + f log f) for f fixed geometries, plus the reads of the identity finder.
    ///
    /// With 1 node or less, the function does nothing. Else:
    ///
    /// 1. The identity finder of the list ([`Self::identity_finder`]).
    /// 2. Each node g of the list, from the head, that has no flag: g gets the flag and goes on the stack of the
    ///    flagged nodes. Then `stack_identical(g, true, stack, true)` ([`Self::stack_identical`]) gives the identical
    ///    geometries. Each one, from the top of that stack, that has no flag gets `make_identical(g, x)`
    ///    ([`Self::make_fixed_identical`]), the flag, and a place on the stack of the flagged nodes.
    /// 3. Each node goes to the head of the temporary list "g_temp". Then each pop of the flagged nodes (0x5009b0, the
    ///    last push first) goes to the head of the list. Thus the list has the sequence of the pushes: each identical
    ///    comes just after the first node of its class.
    ///
    /// The test before `make_identical` (0x25937f) gives `true` for the slice: it is `x +140 != 0`, or `g +140 != 0`,
    /// or `my_set(head)` is null. `add_identicals(D)` stops for a set before this function, thus `my_set` is null.
    /// A fixed node that is not a geometry (`stack_identicals_no_geom`, 0x2597f0) also stops there.
    ///
    /// Measured with `gdb` in `x2_comsol_pattern`: the list [point 22, line 45, line 46, line 47] becomes [22, 45,
    /// 47, 46], with the IDENTICAL of the lines 45 and 47.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::identity_finder`], [`Self::stack_identical`], and [`Self::make_fixed_identical`].
    pub(super) fn add_identicals_of_list(&mut self, b: BetweenFixed, list: Id<NodeList<GNode>>) {
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, list);
        if nodes.len() <= 1 {
            return;
        }
        let finder = self.identity_finder(&nodes);
        let mut flagged = HashSet::new();
        let mut pushed = Vec::with_capacity(nodes.len());
        for &g in &nodes {
            if !flagged.insert(g) {
                continue;
            }
            pushed.push(g);
            for x in self.stack_identical(&finder, g) {
                if !flagged.insert(x) {
                    continue;
                }
                self.make_fixed_identical(b, g, x);
                pushed.push(x);
            }
        }
        let temp = self.temporary_list();
        while let Some(g) = self.g_lists[list].head() {
            self.ph(g, temp);
        }
        for &g in pushed.iter().rev() {
            self.ph(g, list);
        }
        self.drop_list(temp);
    }

    /// `DCM2_between_fixed::make_identical(a1, a2)` (0x258d00): an IDENTICAL of the two fixed geometries, and a
    /// PARALLEL for two lines. O(1).
    ///
    /// 1. `DCM2_g_node::make_constraint(a1, a2, 6, D, null, true, null, true, NOT_SPECIFIED, 3, false)` (0x5f0ff0), with
    ///    the arguments of `make_bond` for the types other than 4 and 5. Then bit 2 (the value 2) of +296. Thus the d
    ///    node is [`Self::make_between_fixed`] of the type 6 (`COINCIDENT`). Its flags are 0x103.
    /// 2. If a1 is a line (type 1): `make_bond(a1, a2, PARALLEL)` (0x258c20).
    /// 3. If `original_set(a1)` is not null and is the set of a2: `merge_type_classes` of each sub class. The slice has
    ///    no set (refer to [`Self::add_identicals_of_list`]).
    ///
    /// Measured with `gdb` in `x2_comsol_pattern`: the IDENTICAL has the flags 0x103 and the properties 5, and the
    /// PARALLEL has the flags 2, the properties 8, and the alignment 2 (`ALIGN`). The identity classes (+144) of the
    /// two lines stay 0.
    ///
    /// For two points or two circles, the IDENTICAL is the only d node. Measured with `gdb` in the generated CAD
    /// models of the seeds 5111 and 3128 (the size 30): `make_constraint` gives the flags 0x101 and the properties 7
    /// for two fixed points with the classes 0. The identity bit puts a2 into "gfil" of `add_equivalents`, thus
    /// `add_concentrics` does not test it (seed 5111: A1 is [point 1], A2 is [circle 2], and the CONCENTRIC of point 1
    /// and circle 2 has the flags 0x100 and the properties 2).
    ///
    /// A part child with no cache (`frustum_reads`) calls the application at each read of the make. In the CAD model
    /// of the seed 33611 (size 30), the COINCIDENT of a part child and a fixed line reads the part child in this
    /// sequence: `load_into_bond` of `DCM2_rigid_set_g_root` (the direction, then the base point),
    /// `DCM2_r_l_l_d` (the base point), `DCM2_dm_line_line_root` (the direction), `DCM2_dir_type_class::satisfied`
    /// (the direction), and `DCM2_pos_type_class::satisfied` (`DCM2_geometry::identical` of the line class: the
    /// direction, then the base point). Measured with `gdb` in the CAD model of the seed 17186 (size 30), for two part
    /// children: `load_into_bond` reads the two directions, then the base point of the own line, then the base point
    /// of the far line.
    ///
    /// # Panics
    ///
    /// As [`Self::make_between_fixed`].
    fn make_fixed_identical(&mut self, b: BetweenFixed, a1: Id<GNode>, a2: Id<GNode>) {
        self.make_between_fixed(b, a1, a2, ConstraintKind::COINCIDENT);
        if self.geometry(a1).kind == GeometryKind::LINE {
            self.make_between_fixed(b, a1, a2, ConstraintKind::PARALLEL);
        }
    }

    /// `DCM2_identity_finder::equivalence_measure(g, &m)` (0x48a0f0) with the reference point (0, 0): the distance
    /// from the reference point to the projection of the reference point onto a line (`DCM2_ln_projected_point`), or
    /// to the value of the geometry (slot 169 with `true`) for the other types. O(1), or O(p²) in the degree p of a
    /// spline.
    ///
    /// A spline (the type 5) gives no distance: slot 66 gives the limits (hi, lo), and slot 61 (with `transformed`
    /// and the side 2) the points P(hi) and P(lo). The measure is the x of P(hi) if P(hi).x < P(lo).x − L (`cmpltsd`
    /// and `blendvpd`, thus a NaN gives P(lo).x), else the x of P(lo). L is the linear resolution (manager globals
    /// +88).
    ///
    /// # Panics
    ///
    /// Where [`crate::construct::geometry::BondGeometry::value`] and
    /// [`crate::construct::geometry::BondGeometry::spline_evaluator`] panic.
    fn equivalence_measure(&self, g: Id<GNode>) -> f64 {
        let view = self.bond_globals().view;
        let geometry = self.bond_geometry(g);
        let point = match geometry.kind {
            GeometryKind::LINE => ln_projected_point(Vec2::ZERO, &geometry, &view),
            GeometryKind::SPLINE => {
                let limits = geometry.spline_limits();
                let hi = geometry.spline_evaluator(&view, limits.hi, true, PN_DEFAULT).point;
                let lo = geometry.spline_evaluator(&view, limits.lo, true, PN_DEFAULT).point;
                return if hi.x < lo.x - self.globals.resolutions.linear {
                    hi.x
                } else {
                    lo.x
                };
            }
            _ => geometry.value(&view),
        };
        (point - Vec2::ZERO).length()
    }

    /// The identity finder of a list (`DCM2_identity_finder` C2 0x48b980, then `initialise(list, null)` 0x48b140).
    /// O(f log f) for f nodes.
    ///
    /// `initialise(list)` pushes each node of the finder types ([`FINDER_TYPES`]) from the tail, thus the head is at
    /// the top of the stack. `filter` (0x48a8d0) reads the measure of each node from the top and keeps the sequence.
    /// Then `initialise(stack)` (0x48ac20) gives the entry i to the node i from the top, with its measure, and sorts
    /// the entries with `D3U_heapsort` and [`value_sort`]. Thus the index is the position from the head.
    ///
    /// A part child (a geometry with no cache, 0x5b4110) calls the application at each read: `filter` and `initialise`
    /// read its measure two times (`DCM2_ln_projected_point`: the base point, then the direction), and each query of
    /// [`Self::stack_identical`] reads it again. Measured with `gdb` in the generated CAD model of the seed 154 (the
    /// size 30), for two part children in the identity finders of `partition()` and of `prune_overconstrained`.
    ///
    /// A spline gets an entry with its measure (refer to [`Self::equivalence_measure`]). The entry changes the
    /// sequence of the heap sort, thus the sequence of the tests of the other entries with equal measures (measured with
    /// `gdb` in the wide model of the seed 7710, size 30: the entries of a spline and three lines with the measure 0).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::equivalence_measure`].
    pub(super) fn identity_finder(&self, nodes: &[Id<GNode>]) -> IdentityFinder {
        let held: Vec<Id<GNode>> = nodes
            .iter()
            .copied()
            .filter(|&g| self.geometries[self.g_nodes[g].geometry].type_bit & FINDER_TYPES != 0)
            .collect();
        // `filter` reads the measure of each node from the top, and `initialise` reads it again. A geometry with a cache
        // gives the same value two times. A part child calls the application at each read (0x5b4110), and so does a
        // parametric curve of the application (`DCM2_parametric::value`, 0x76d280, evaluates the curve at its lower
        // limit, measured with `gdb` in `cb_parametric_closed`).
        for &g in &held {
            let kind = self.geometry(g).kind;
            if self.geometry(g).frustum_reads || kind == GeometryKind::PARAMETRIC {
                let _ = self.equivalence_measure(g);
            }
        }
        let mut entries = Vec::with_capacity(held.len());
        for (i, &g) in held.iter().enumerate() {
            let index = i32::try_from(i).expect("the finder count fits in an int");
            entries.push(FinderEntry {
                node: g,
                measure: self.equivalence_measure(g),
                index,
            });
        }
        heapsort(&mut entries, value_sort);
        IdentityFinder { entries }
    }

    /// `DCM2_identity_finder::stack_identical(g, true, stack, true)` (0x48ba80, that is
    /// `DCM2_equivalence_finder::stack_equivalent`, 0x48b320): the nodes of the finder that are identical to `g`, in
    /// the sequence from the top of the stack. O(k log k) for k entries in the band of `g`, plus a binary search.
    ///
    /// The scan is [`stack_equivalent_band`] with the measure m of g and the tolerance (slot 1) L, the linear
    /// resolution. Each entry of the scan with a different geometry gets `equivalent(g, x)` (slot 0, 0x48a5a0):
    /// `DCM2_geometry::identical(g, x, L, A, false)`.
    ///
    /// # Panics
    ///
    /// Where [`Self::equivalence_measure`] and `identical` panic: for example two splines in one band
    /// (`DCM2_splines_identical`, task B.3).
    pub(super) fn stack_identical(&self, finder: &IdentityFinder, g: Id<GNode>) -> Vec<Id<GNode>> {
        let entries = &finder.entries;
        if entries.is_empty() {
            return Vec::new();
        }
        let globals = self.bond_globals();
        let (linear, angular) = (globals.linear, globals.angular);
        let m = self.equivalence_measure(g);
        let own = self.g_nodes[g].geometry;
        let query = self.bond_geometry(g);
        stack_equivalent_band(entries, m, linear, |e| {
            self.g_nodes[e.node].geometry != own
                && identical(
                    &query,
                    &self.bond_geometry(e.node),
                    linear,
                    angular,
                    false,
                    &globals.view,
                )
        })
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::*;
    use crate::system::nodes::DNode;
    use crate::system::test_app::{Shape, TestApp};

    /// The result of [`fixed`]: the system, the g nodes, the list "g_fixed", and the object.
    type Fixture = (System<TestApp>, Vec<Id<GNode>>, Id<NodeList<GNode>>, BetweenFixed);

    /// A system with the fixed geometries `shapes` (the pointers 1, 2, …) in the list "g_fixed" with the sequence of
    /// `shapes` from the head, and the object of `prune_overconstrained` on main.
    fn fixed(shapes: &[Shape]) -> Fixture {
        let mut app = TestApp::default();
        for (i, &shape) in shapes.iter().enumerate() {
            app.shapes.insert(i + 1, shape);
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=shapes.len())
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        for &x in &g {
            s.fix(x);
        }
        let list = s.temporary_list();
        for &x in g.iter().rev() {
            s.ph(x, list);
        }
        let main = s.main;
        let b = BetweenFixed {
            system: main,
            list: s.temporary_d_list(main),
            in_partition: false,
        };
        (s, g, list, b)
    }

    /// The application pointers of a g node list from the head.
    fn pointers(s: &System<TestApp>, list: Id<NodeList<GNode>>) -> Vec<usize> {
        nodes_of(&s.g_nodes, &s.g_lists, list)
            .into_iter()
            .map(|g| s.geometry(g).app.addr())
            .collect()
    }

    /// The type, the flags, and the two application pointers of each d node of a list from the head.
    fn d_list(s: &System<TestApp>, list: Id<NodeList<DNode>>) -> Vec<(i32, u32, [usize; 2])> {
        nodes_of(&s.d_nodes, &s.d_lists, list)
            .into_iter()
            .map(|d| {
                let node = &s.d_nodes[d];
                let ends = node.bonds.map(|h| s.geometry(s.bonds[h].g_node).app.addr());
                (node.kind.0, node.flags, ends)
            })
            .collect()
    }

    #[test]
    fn the_sort_functions_give_the_sequence_of_the_original() {
        let (_, g, ..) = fixed(&[Shape::Point([0.0, 0.0])]);
        let at = |measure: f64, index: i32| FinderEntry {
            node: g[0],
            measure,
            index,
        };
        assert_eq!(value_sort(&at(1.0, 0), &at(2.0, 1)), -1);
        assert_eq!(value_sort(&at(2.0, 0), &at(1.0, 1)), 1);
        assert_eq!(value_sort(&at(1.0, 0), &at(1.0, 1)), 0);
        // `v3 <= v2` is false for a NaN: −1 in the two directions.
        assert_eq!(value_sort(&at(f64::NAN, 0), &at(1.0, 1)), -1);
        assert_eq!(value_sort(&at(1.0, 0), &at(f64::NAN, 1)), -1);
        assert_eq!(index_sort(&at(0.0, 3), &at(0.0, 1)), 1);
        assert_eq!(index_sort(&at(0.0, 1), &at(0.0, 3)), -1);
        assert_eq!(index_sort(&at(0.0, 2), &at(0.0, 2)), 0);
    }

    #[test]
    fn the_measure_is_the_distance_of_the_projection_or_of_the_value() {
        let (s, g, ..) = fixed(&[
            Shape::Line([4.0, 3.0], [1.0, 0.0]),
            Shape::Point([3.0, 4.0]),
            Shape::Circle([0.0, -2.0], 1.0),
        ]);
        assert_eq!(s.equivalence_measure(g[0]).to_bits(), 3.0_f64.to_bits());
        assert_eq!(s.equivalence_measure(g[1]).to_bits(), 5.0_f64.to_bits());
        assert_eq!(s.equivalence_measure(g[2]).to_bits(), 2.0_f64.to_bits());
    }

    #[test]
    fn the_identical_line_comes_just_after_its_first_line() {
        // The measured shape of x2_comsol_pattern: [point, line, line, line] with the lines 2 and 4 identical.
        let (mut s, g, list, b) = fixed(&[
            Shape::Point([3.0, 7.0]),
            Shape::Line([0.0, 1.0], [1.0, 0.0]),
            Shape::Line([0.0, 2.0], [1.0, 0.0]),
            Shape::Line([5.0, 1.0], [-2.0, 0.0]),
        ]);
        let finder = s.identity_finder(&g);
        assert_eq!(s.stack_identical(&finder, g[1]), [g[3]]);
        assert_eq!(s.stack_identical(&finder, g[3]), [g[1]]);
        assert!(s.stack_identical(&finder, g[2]).is_empty());
        assert!(s.stack_identical(&finder, g[0]).is_empty());
        s.add_identicals_of_list(b, list);
        assert_eq!(pointers(&s, list), [1, 2, 4, 3]);
        // The newest d node is at the head: the PARALLEL of make_bond, then the IDENTICAL (the type 6).
        assert_eq!(d_list(&s, b.list), [(4, 0x2, [2, 4]), (6, 0x103, [2, 4])]);
        let parallel = s.d_lists[b.list].head().expect("the parallel");
        // The direction of the line 4 is opposite: `ANTI_ALIGN` (3). The measured lines have `ALIGN` (2).
        assert_eq!(s.d_nodes[parallel].data.alignments[0], 3);
        assert_eq!(s.g_nodes[g[1]].identity_class, 0);
        assert_eq!(s.g_nodes[g[3]].identity_class, 0);
    }

    #[test]
    fn the_partners_of_a_line_come_from_the_top_with_the_smallest_index() {
        // Three identical lines: the line 1 gets the two partners in the sequence of the list.
        let (mut s, g, list, b) = fixed(&[
            Shape::Line([0.0, 1.0], [1.0, 0.0]),
            Shape::Line([7.0, 1.0], [1.0, 0.0]),
            Shape::Line([-3.0, 1.0], [-1.0, 0.0]),
        ]);
        let finder = s.identity_finder(&g);
        assert_eq!(s.stack_identical(&finder, g[0]), [g[1], g[2]]);
        assert_eq!(s.stack_identical(&finder, g[2]), [g[0], g[1]]);
        s.add_identicals_of_list(b, list);
        assert_eq!(pointers(&s, list), [1, 2, 3]);
        assert_eq!(
            d_list(&s, b.list),
            [
                (4, 0x2, [1, 3]),
                (6, 0x103, [1, 3]),
                (4, 0x2, [1, 2]),
                (6, 0x103, [1, 2])
            ]
        );
    }

    #[test]
    fn a_line_out_of_the_band_of_the_linear_resolution_is_not_identical() {
        // The measures are 1 and 1 + 2e-8: the band of 1e-8 does not hold the second line.
        let (mut s, g, list, b) = fixed(&[
            Shape::Line([0.0, 1.0], [1.0, 0.0]),
            Shape::Line([0.0, 1.0 + 2.0e-8], [1.0, 0.0]),
        ]);
        let finder = s.identity_finder(&g);
        assert!(s.stack_identical(&finder, g[0]).is_empty());
        s.add_identicals_of_list(b, list);
        assert_eq!(pointers(&s, list), [1, 2]);
        assert!(d_list(&s, b.list).is_empty());
    }

    #[test]
    fn the_finder_reads_a_part_child_at_each_measure_and_each_test() {
        use crate::system::nodes::Geometry;
        // The line 1 at the measure 1, and the part child of the line 2 (the line x = 1) at the same measure.
        let (mut s, g, list, b) = fixed(&[Shape::Line([0.0, 1.0], [1.0, 0.0]), Shape::Line([1.0, 3.0], [0.0, 1.0])]);
        let bonds = s.bond_lists.insert(NodeList::new());
        let child = s.insert_g_node(Geometry::part_copy_of(s.geometry(g[1])), bonds);
        s.g_nodes[child].part_parent = Some(g[1]);
        s.g_nodes[g[1]].part_children.push(child);
        s.g_nodes[child].fixed = s.g_nodes[g[1]].fixed;
        let temp = s.temporary_list();
        s.ph(g[1], temp);
        s.ph(child, list);
        s.app.take_log();
        s.add_identicals_of_list(b, list);
        s.send_frustum_reads();
        let (p, d) = ("line_point(2)", "line_direction(2)");
        // The list is [child, line 1]. `filter` and `initialise` (two measures), the query of the child (its measure,
        // then its direction in `DCM2_geometries_parallel`), then the query of the line 1 (the direction of the child).
        assert_eq!(s.app.take_log(), [p, d, p, d, p, d, d, d]);
        s.assert_no_frustum_reads();
    }

    #[test]
    fn two_identical_fixed_points_get_only_the_identical() {
        // The measured shape of the generated CAD model of the seed 5111: two fixed points at one position, and a
        // fixed circle with its centre there. The circle is not identical to a point.
        let (mut s, g, list, b) = fixed(&[
            Shape::Point([1.9, 1.6]),
            Shape::Circle([1.9, 1.6], 0.4),
            Shape::Point([1.9, 1.6]),
        ]);
        s.add_identicals_of_list(b, list);
        assert_eq!(pointers(&s, list), [1, 3, 2]);
        assert_eq!(d_list(&s, b.list), [(6, 0x103, [1, 3])]);
        let identical = s.d_lists[b.list].head().expect("the identical");
        assert_eq!(s.d_nodes[identical].properties, 7);
        assert_eq!(s.g_nodes[g[0]].identity_class, 0);
    }

    #[test]
    fn the_identical_of_a_part_child_reads_it_in_the_make() {
        use crate::system::nodes::Geometry;
        // The line 1, and the part child of the line 2 on the same line.
        let (mut s, g, list, b) = fixed(&[Shape::Line([0.0, 1.0], [1.0, 0.0]), Shape::Line([3.0, 1.0], [1.0, 0.0])]);
        let bonds = s.bond_lists.insert(NodeList::new());
        let child = s.insert_g_node(Geometry::part_copy_of(s.geometry(g[1])), bonds);
        s.g_nodes[child].part_parent = Some(g[1]);
        s.g_nodes[g[1]].part_children.push(child);
        s.g_nodes[child].fixed = s.g_nodes[g[1]].fixed;
        let temp = s.temporary_list();
        s.ph(g[1], temp);
        s.ph(child, list);
        s.app.take_log();
        s.add_identicals_of_list(b, list);
        s.send_frustum_reads();
        let (p, d) = ("line_point(2)", "line_direction(2)");
        // The finder (four reads), then the query of the child: its measure, its direction, and its base point in
        // `DCM2_geometry::identical`. The other reads come from the make of the COINCIDENT and the PARALLEL of the
        // child and the line 1.
        assert_eq!(s.app.take_log(), [p, d, p, d, p, d, d, p, d, p, d, p, d, d, d]);
        assert_eq!(d_list(&s, b.list).len(), 2);
        s.assert_no_frustum_reads();
    }

    #[test]
    fn the_identical_of_partition_goes_at_the_erase_of_add_simple_constraints() {
        // `partition()` gives one list to `add_identicals(D)` and `add_simple_constraints(D)`: the second erases the
        // IDENTICAL and the PARALLEL of the first (measured in the generated COMSOL model of the seed 13707). Then
        // `add_equivalents` makes the PARALLEL of the two lines again.
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        app.shapes.insert(2, Shape::Line([3.0, 1.0], [1.0, 0.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        for a in 1..=2 {
            let g = s.add_g(AppPtr::from_addr(a)).expect("a line");
            s.fix(g);
        }
        assert!(s.partition());
        assert_eq!(s.globals.node_counter, 3);
        assert!(s.d_lists[s.partitions[s.main].system_dimensions].is_empty());
    }
}
