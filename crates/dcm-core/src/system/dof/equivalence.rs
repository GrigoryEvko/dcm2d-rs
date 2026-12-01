//! `DCM2_slist_gn_remove_equiv(list, out)` (0x420750) with its two equivalence finders: the
//! `DCM2_centre_concentric_finder` (vtable 0xd8fcb0) and the `DCM2_parallel_finder` (vtable 0xd8fc60).
//!
//! A finder holds an entry for each node of the list that its validity function accepts: the node, the measure
//! (slot 2), and the index. The entries are sorted by the measure. A query reads only the entries with a measure in
//! the band of the tolerance (slot 1) around the measure of the query (`DCM2_equivalence_finder::stack_equivalent`,
//! 0x48b320, refer to [`stack_equivalent_band`]).
//!
//! The vtable slots 0 to 5 (measured in the relocations of the two vtables):
//!
//! | Slot | Concentric finder | Parallel finder |
//! | - | - | - |
//! | 0, `equivalent` | 0x48a5e0 | 0x48a270 |
//! | 1, `tolerance` | 0x489f20 (+64, the linear resolution) | 0x489f40 (manager globals +96, the angular resolution) |
//! | 2, `equivalence_measure` | 0x48a030 | 0x48a510 |
//! | 3, `valid_g_node` | 0x48a4f0 | 0x48a4f0 |
//! | 4, `is_valid` | 0x489f50 | 0x48a310 |
//! | 5, `setup` | 0x48bec0 (empty) | 0x48bec0 (empty) |
//!
//! `initialise(list, f)` sets the external validity function f (+40), thus `valid_g_node` calls f and not
//! `is_valid`.
//!
//! A geometry with no cache (a part child, or a copy of a part child) calls the application at each read of its
//! direction. Thus the reads of the parallel finder go into the read log of the bond geometry, in the sequence of the
//! original. Measured with `gdb` in the CAD seed 14664 (size 30): for the list of the four lines [app#2, app#3, l3,
//! l4] (app#2 and app#3 with no cache, l3 and l4 parallel to app#3), the original reads app#2, app#3 (`filter`),
//! app#2, app#3 (`initialise`), app#2 (the query of app#2), and app#3 three times (the query of app#3, then
//! `DCM2_geometries_parallel` of l3 and of l4). Then l3 and l4 get the flag.

use std::collections::HashSet;

use d3u::geom::Vec2;
use d3u::sort::heapsort;
use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::system::System;
use crate::system::effectively_fixed::directed;
use crate::system::failure::rig::{geometries_concentric, geometries_parallel};
use crate::system::nodes::GNode;
use crate::system::partition::identicals::{FinderEntry, stack_equivalent_band, value_sort};
use crate::system::patterns::map_into_range;

/// The direction of `DCM2_parallel_finder` (0x48ba90) before `D3U_vec2::normalise`: `D3U_vec2(1.63535675,
/// -0.98776276)`.
const PARALLEL_REFERENCE: Vec2 = Vec2::new(1.635_356_75, -0.987_762_76);

/// The factor of the linear accuracy in the concentric test of `DCM2_slist_gn_remove_equiv` (`10.0 *` g2 globals
/// +88).
const CONCENTRIC_ACCURACY_FACTOR: f64 = 10.0;

/// The two finders of `DCM2_slist_gn_remove_equiv`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum FinderKind {
    /// `DCM2_centre_concentric_finder` with `is_a_point_circle_or_ellipse` (0x41ff40)
    CentreConcentric,
    /// `DCM2_parallel_finder` with `is_a_line` (0x41ff70)
    Parallel,
}

impl FinderKind {
    /// The external validity function of the finder for a geometry of the type `kind`. O(1).
    ///
    /// - `is_a_point_circle_or_ellipse` (0x41ff40): a type of 12 or less with its bit clear in −4110 (0x…EFF2), thus
    ///   the types 0, 2, 3, and 12.
    /// - `is_a_line` (0x41ff70): the type 1.
    const fn holds(self, kind: GeometryKind) -> bool {
        match self {
            Self::CentreConcentric => matches!(kind.0, 0 | 2 | 3 | 12),
            Self::Parallel => kind.0 == GeometryKind::LINE.0,
        }
    }
}

/// A `DCM2_equivalence_finder` after `initialise(list, f)`: the kind and the entries, sorted by their measures.
#[derive(Debug)]
struct EquivalenceFinder {
    /// The kind of the finder
    kind: FinderKind,
    /// The sorted entries (+16)
    entries: Vec<FinderEntry>,
}

impl<F: Application> System<F> {
    /// `DCM2_slist_gn_remove_equiv(list, out)` (0x420750): the originals of the list, with no original twice and
    /// with no original that is equivalent to an earlier original. O(n log n + n·k) for n nodes and k entries in the
    /// band of a query.
    ///
    /// An empty list gives an empty result. Else the function makes the two finders of the list
    /// (`equivalence_finder`): first the concentric finder, then the parallel finder. Then, for each node n of the
    /// list from the head, with o its original (slot 62):
    ///
    /// 1. If o is skipped (`equivalence_skipped`), or o has the flag of the function, n gives nothing.
    /// 2. A line o: `stack_parallel(o, true, stack, true)` (`finder_stack_equivalent`) gives the nodes of the finder
    ///    that are parallel to o. Each one, from the top of the stack, that is not skipped gets the flag.
    /// 3. A point, a circle, an ellipse, or the type 12 o: `stack_concentric(o, true, stack, false)` gives the nodes
    ///    of the band of o, with no test of slot 0. Each one, from the top of the stack, that is not skipped, that is
    ///    a point, and that is concentric with o (`DCM2_geometries_concentric(o, m, 10·a, A)`, with a the linear
    ///    accuracy of the g2 globals) gets the flag.
    /// 4. The types 4 thru 11 and the types more than 12 use no finder.
    /// 5. o goes into the result and gets the flag.
    ///
    /// The flag goes to the nodes of the finder (the nodes of the list), but step 1 reads the flag of the original o.
    /// Thus a split child with the flag does not stop its original.
    ///
    /// # Panics
    ///
    /// Where `BondGeometry::value` and `BondGeometry::direction` panic in a measure, and for a read of a geometry
    /// with no cache that is not a line (task K.3).
    pub fn slist_remove_equiv(&self, list: &[Id<GNode>]) -> Vec<Id<GNode>> {
        if list.is_empty() {
            return Vec::new();
        }
        let concentric = self.equivalence_finder(FinderKind::CentreConcentric, list);
        let parallel = self.equivalence_finder(FinderKind::Parallel, list);
        let view = self.bond_globals().view;
        let accuracy = CONCENTRIC_ACCURACY_FACTOR * self.globals.linear_accuracy;
        let mut flagged = HashSet::new();
        let mut out = Vec::new();
        for &n in list {
            let o = self.split_original(n);
            if self.equivalence_skipped(o) || flagged.contains(&o) {
                continue;
            }
            let kind = self.geometry(o).kind;
            if kind == GeometryKind::LINE {
                for x in self.finder_stack_equivalent(&parallel, o, true) {
                    if !self.equivalence_skipped(x) {
                        flagged.insert(x);
                    }
                }
            } else if FinderKind::CentreConcentric.holds(kind) {
                let a = self.bond_geometry(o);
                for x in self.finder_stack_equivalent(&concentric, o, false) {
                    if self.equivalence_skipped(x) || self.geometry(x).kind != GeometryKind::POINT {
                        continue;
                    }
                    if geometries_concentric(&a, &self.bond_geometry(x), accuracy, &view) {
                        flagged.insert(x);
                    }
                }
            }
            out.push(o);
            flagged.insert(o);
        }
        out
    }

    /// The skip of a node in `DCM2_slist_gn_remove_equiv` (0x420750): the original oo (slot 62) of `g` is a system
    /// node (slot 55, `system(false)`), and slot 3 (`ig_dir_dist_line`) of its object +336 is null. O(d) in the depth
    /// of the split children.
    ///
    /// Slot 3 is not null only for a `DCM2_ig_dir_dist_line`: a line of a directed distance. The base
    /// `DCM2_int_geometry_base` (0x663530) and a null object give the skip.
    fn equivalence_skipped(&self, g: Id<GNode>) -> bool {
        let oo = self.split_original(g);
        self.system_node(oo) && self.g_nodes[oo].dir_dist_line.is_none()
    }

    /// The finder `kind` of `list` after `DCM2_equivalence_finder::initialise(list, f)` (0x48adf0). O(n log n) for n
    /// nodes, plus two measures of each held node.
    ///
    /// `initialise(list)` pushes each node from the head, and then moves them onto a second stack: thus the head is at
    /// the top. `initialise(stack)` (0x48ac20) calls `filter` (0x48a8d0), which keeps each node from the top that the
    /// validity function ([`FinderKind::holds`]) accepts and whose measure (slot 2) gives `true`, in the same
    /// sequence. Then `setup` (slot 5) does nothing, and each kept node i from the top gets the entry i with its
    /// measure, which the function reads again. With two entries or more, `D3U_heapsort` with [`value_sort`] sorts
    /// them.
    ///
    /// The second read of the measure ignores the result of slot 2, and a measure that gives `false` writes 0.
    fn equivalence_finder(&self, kind: FinderKind, list: &[Id<GNode>]) -> EquivalenceFinder {
        let held: Vec<Id<GNode>> = list
            .iter()
            .copied()
            .filter(|&n| kind.holds(self.geometry(n).kind) && self.finder_measure(kind, n).is_some())
            .collect();
        let mut entries: Vec<FinderEntry> = (0..)
            .zip(&held)
            .map(|(index, &node)| FinderEntry {
                node,
                measure: self.finder_measure(kind, node).unwrap_or(0.0),
                index,
            })
            .collect();
        if entries.len() > 1 {
            heapsort(&mut entries, value_sort);
        }
        EquivalenceFinder { kind, entries }
    }

    /// Slot 2 (`equivalence_measure(geometry, &m)`) of the finder `kind` for the geometry of `g`, or `None` if the
    /// slot gives `false`. O(1).
    ///
    /// - `DCM2_centre_concentric_finder::equivalence_measure` (0x48a030): |v − (0, 0)|, with v the value of the
    ///   geometry (slot 169 with `true`) and (0, 0) the reference point (+48). The result is always `true`.
    /// - `DCM2_parallel_finder::equivalence_measure` (0x48a510): `false` for a geometry that is not directed
    ///   (`DCM2_geometry::directed`, 0x5c12c0). Else `DCM2_map_into_range(a, 0, π)`, with a the
    ///   `DCM2_vec_2d::measured_angle(u, r)` (0xb80130, `atan2(u × r, u · r)`) of the direction u (slot 172 with
    ///   `(true, true)`) and the unit reference direction r (+48) of the finder.
    ///
    /// # Panics
    ///
    /// Where [`crate::construct::geometry::BondGeometry::value`] and
    /// [`crate::construct::geometry::BondGeometry::direction`] panic.
    fn finder_measure(&self, kind: FinderKind, g: Id<GNode>) -> Option<f64> {
        let view = self.bond_globals().view;
        let geometry = self.bond_geometry(g);
        match kind {
            FinderKind::CentreConcentric => Some((geometry.value(&view) - Vec2::ZERO).length()),
            FinderKind::Parallel => {
                if !directed(geometry.kind) {
                    return None;
                }
                let u = geometry.direction(&view);
                let r = PARALLEL_REFERENCE.normalised();
                let a = d3u::maths::atan2(u.cross(r), u.dot(r));
                Some(map_into_range(a, 0.0, std::f64::consts::PI))
            }
        }
    }

    /// `DCM2_equivalence_finder::stack_equivalent(o, true, stack, test)` (0x48b320) for the geometry of `o`: the
    /// nodes of the finder in the band of the measure of `o`, in the sequence from the top of the stack. O(k log k)
    /// for k entries in the band, plus a binary search.
    ///
    /// A finder with no entry, or a measure of `o` that gives `false`, gives nothing (the empty finder reads no
    /// measure). Else the scan is [`stack_equivalent_band`] with the tolerance (slot 1) of the finder. An entry with
    /// the geometry of `o` is not found. With `test`, an entry must also pass slot 0 (`equivalent(o, x)`):
    ///
    /// - The parallel finder (0x48a270): `DCM2_geometries_parallel(o, x, 0, A)`, with A the angular resolution.
    /// - The concentric finder (0x48a5e0): `DCM2_geometries_concentric(o, x, L, A)`, with L the linear resolution.
    fn finder_stack_equivalent(&self, finder: &EquivalenceFinder, o: Id<GNode>, test: bool) -> Vec<Id<GNode>> {
        if finder.entries.is_empty() {
            return Vec::new();
        }
        let Some(m) = self.finder_measure(finder.kind, o) else {
            return Vec::new();
        };
        let globals = self.bond_globals();
        let tolerance = match finder.kind {
            FinderKind::CentreConcentric => globals.linear,
            FinderKind::Parallel => globals.angular,
        };
        let own = self.g_nodes[o].geometry;
        let query = self.bond_geometry(o);
        stack_equivalent_band(&finder.entries, m, tolerance, |e| {
            if self.g_nodes[e.node].geometry == own {
                return false;
            }
            if !test {
                return true;
            }
            let other = self.bond_geometry(e.node);
            match finder.kind {
                FinderKind::CentreConcentric => geometries_concentric(&query, &other, tolerance, &globals.view),
                FinderKind::Parallel => geometries_parallel(&query, &other, tolerance, &globals.view),
            }
        })
    }
}

#[cfg(test)]
mod tests {
    use dcm_frustum::app::AppPtr;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with one geometry for each shape, in the sequence of the shapes.
    fn system(shapes: &[Shape]) -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let g = shapes
            .iter()
            .zip(1..)
            .map(|(&shape, app)| {
                s.app.shapes.insert(app, shape);
                s.add_g(AppPtr::from_addr(app)).expect("add_g gives a node")
            })
            .collect();
        (s, g)
    }

    #[test]
    fn a_line_parallel_to_an_earlier_line_leaves_the_list() {
        let (s, g) = system(&[
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Line([0.0, 1.0], [0.0, 1.0]),
            Shape::Line([0.0, 2.0], [-2.0, 0.0]),
        ]);
        assert_eq!(s.slist_remove_equiv(&g), [g[0], g[1]]);
        assert_eq!(s.slist_remove_equiv(&[g[2], g[0], g[1]]), [g[2], g[1]]);
    }

    #[test]
    fn a_circle_removes_a_concentric_point_but_a_point_does_not_remove_a_circle() {
        let (s, g) = system(&[
            Shape::Circle([1.0, 1.0], 2.0),
            Shape::Point([1.0, 1.0]),
            Shape::Point([1.0, 3.0]),
        ]);
        assert_eq!(s.slist_remove_equiv(&g), [g[0], g[2]]);
        assert_eq!(s.slist_remove_equiv(&[g[1], g[0], g[2]]), [g[1], g[0], g[2]]);
    }

    #[test]
    fn the_parallel_measure_is_the_angle_to_the_reference_direction_in_zero_to_pi() {
        let (s, g) = system(&[
            Shape::Line([0.0, 0.0], [1.635_356_75, -0.987_762_76]),
            Shape::Line([0.0, 0.0], [0.987_762_76, 1.635_356_75]),
            Shape::Point([3.0, 4.0]),
        ]);
        let measure = |n| s.finder_measure(FinderKind::Parallel, n);
        assert_eq!(measure(g[0]), Some(0.0));
        let right = measure(g[1]).expect("a line is directed");
        assert!((right - std::f64::consts::FRAC_PI_2).abs() < 1.0e-12);
        assert_eq!(measure(g[2]), None);
        assert_eq!(s.finder_measure(FinderKind::CentreConcentric, g[2]), Some(5.0));
    }

    /// Measured with `gdb` in the CAD seed 14664: the reference direction (+48) of the parallel finder, and the
    /// measure of the line app#2 with the direction (1, 0).
    #[test]
    fn the_parallel_reference_and_measure_have_the_bits_of_the_original() {
        let r = PARALLEL_REFERENCE.normalised();
        assert_eq!(
            (r.x.to_bits(), r.y.to_bits()),
            (0x3feb_6429_dc7d_65e7, 0xbfe0_8b60_c445_d461)
        );
        let (s, g) = system(&[Shape::Line([0.0, 0.0], [1.0, 0.0])]);
        let m = s
            .finder_measure(FinderKind::Parallel, g[0])
            .expect("a line is directed");
        assert_eq!(m.to_bits(), 0x4004_c92e_db54_0552);
    }

    #[test]
    fn the_finder_holds_the_nodes_of_its_types_in_the_sequence_of_the_measures() {
        let (s, g) = system(&[
            Shape::Point([3.0, 4.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Point([1.0, 0.0]),
            Shape::Ellipse([0.0, 2.0], [1.0, 0.0], 2.0, 1.0),
        ]);
        let finder = s.equivalence_finder(FinderKind::CentreConcentric, &g);
        let held: Vec<_> = finder.entries.iter().map(|e| (e.node, e.measure, e.index)).collect();
        assert_eq!(held, [(g[2], 1.0, 1), (g[3], 2.0, 2), (g[0], 5.0, 0)]);
    }
}
